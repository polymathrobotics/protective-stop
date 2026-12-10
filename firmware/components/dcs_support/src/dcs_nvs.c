// SPDX-FileCopyrightText: 2026 Polymath Robotics
// SPDX-License-Identifier: Apache-2.0

/**
 * @file dcs_nvs.c
 * @brief All NVS read/write for the dcs_app namespace.
 *
 * Keys (namespace = "dcs_app"):
 *   usb_en    u8   USB-NCM tether enabled (default 1)
 *   ts_boot   u8   Tailscale active at boot (default 1: fresh units auto-join)
 *   boot_cnt  u16  CRASH-class boots since last age-out
 *   ps_ip     u32  pstop peer IPv4 in host byte order
 *   ps_port   u16  pstop peer UDP port
 *   ring_off  u8   LED-ring rotation: physical pixel index of LED 1 (default 0)
 *   ps_peers  blob multi-machine peer table: version byte + per-slot records
 *                  (absent -> migrate legacy ps_ip/ps_port into slot 0)
 *   clear_bonds u8   1 = erase ps_peers at boot so the remote does not rebond until reconfigured (default 0)
 *   adm_allow blob admission allowlist: count byte + u32 ids
 *   adm_deny  blob admission denylist: same layout
 *   adm_pin   blob WG pin list: same layout (seeded once from the legacy operators blob)
 *   operators blob LEGACY operator list — migrated into adm_pin then erased at boot
 *   wifi_txp  u8   WiFi max TX power, quarter-dBm (8..84); 0/absent = config default
 *   led_bri   u8   master LED brightness, 0..100%; absent/corrupt = default 50
 *   ctrl_rst  u8   one-shot controlled-reset cause crumb (DCS_CTRL_RST_*)
 *   role      u8   remote self-role (pstop_aux_role_t): absent/corrupt = stop_only
 */

#include <string.h>

#include "dcs_internal.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "pstop_aux_channel.h"

static const char * TAG = "dcs_nvs";

/* Every dcs-side READWRITE handle is timed from open to close: any NVS
 * program/erase suspends flash-resident execution on BOTH cores, so every write
 * path — not only the health blob — must show up in the nvs_dcs gauge that the
 * lockstep-mismatch attribution is correlated against. Start and duration are
 * published as ONE 64-bit word (start << 32 | duration) plus a max-hold. */
static esp_err_t nvs_open_rw(nvs_handle_t * h, uint32_t * t0_ms)
{
  *t0_ms = (uint32_t)(esp_timer_get_time() / 1000);
  return nvs_open(DCS_NVS_NS, NVS_READWRITE, h);
}

static void nvs_close_rw(nvs_handle_t h, uint32_t t0_ms)
{
  nvs_close(h);
  const uint32_t dur = (uint32_t)(esp_timer_get_time() / 1000) - t0_ms;
  atomic_store(&g_dcs_nvs_write, ((uint64_t)t0_ms << 32) | (uint64_t)dur);
  if (dur > (uint32_t)atomic_load(&g_dcs_nvs_write_max)) {
    atomic_store(&g_dcs_nvs_write_max, dur);
  }
}

bool dcs_nvs_read_usb_enabled(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return true;
  uint8_t v = 1;
  (void)nvs_get_u8(h, DCS_NVS_KEY_USB_EN, &v); /* absent -> default */
  nvs_close(h);
  return v != 0u;
}

esp_err_t dcs_nvs_write_usb_enabled(bool enable)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u8(h, DCS_NVS_KEY_USB_EN, enable ? 1 : 0);
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

bool dcs_nvs_read_ts_boot_en(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
  uint8_t v = 1; /* absent -> default ON: fresh units auto-join Tailscale */
  (void)nvs_get_u8(h, DCS_NVS_KEY_TS_BOOT_EN, &v); /* explicit 0 still honored */
  nvs_close(h);
  return v != 0u;
}

esp_err_t dcs_nvs_write_ts_boot_en(bool enable)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u8(h, DCS_NVS_KEY_TS_BOOT_EN, enable ? 1 : 0);
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

uint16_t dcs_nvs_read_boot_count(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return 0;
  uint16_t v = 0;
  (void)nvs_get_u16(h, DCS_NVS_KEY_BOOT_COUNT, &v); /* absent -> default */
  nvs_close(h);
  return v;
}

esp_err_t dcs_nvs_write_boot_count(uint16_t v)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u16(h, DCS_NVS_KEY_BOOT_COUNT, v);
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

uint32_t dcs_nvs_read_pstop_peer_ip(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
    return DCS_PSTOP_PEER_DEFAULT_IP;
  }
  uint32_t v = DCS_PSTOP_PEER_DEFAULT_IP;
  (void)nvs_get_u32(h, DCS_NVS_KEY_PSTOP_IP, &v); /* absent -> default */
  nvs_close(h);
  return v;
}

uint16_t dcs_nvs_read_pstop_peer_port(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
    return DCS_PSTOP_PEER_DEFAULT_PORT;
  }
  uint16_t v = DCS_PSTOP_PEER_DEFAULT_PORT;
  (void)nvs_get_u16(h, DCS_NVS_KEY_PSTOP_PORT, &v); /* absent -> default */
  nvs_close(h);
  return v;
}

esp_err_t dcs_nvs_write_pstop_peer(uint32_t ip, uint16_t port)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u32(h, DCS_NVS_KEY_PSTOP_IP, ip);
  if (r == ESP_OK) {
    r = nvs_set_u16(h, DCS_NVS_KEY_PSTOP_PORT, port);
  }
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

/* xc_det: one-shot XCHECK detail crumb, (code<<4)|stalled_core. Same lifecycle
 * as ctrl_rst — written at fault announce, taken (and erased) at next boot. */
void dcs_nvs_set_xcheck_detail(uint8_t detail)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  if (nvs_open_rw(&h, &t0) != ESP_OK) {
    ESP_LOGW(TAG, "xc_det: nvs_open failed");
    return;
  }
  if (nvs_set_u8(h, "xc_det", detail) != ESP_OK || nvs_commit(h) != ESP_OK) {
    ESP_LOGW(TAG, "xc_det: write failed");
  }
  nvs_close_rw(h, t0);
}

uint8_t dcs_nvs_take_xcheck_detail(void)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  uint8_t v = 0;
  if (nvs_open_rw(&h, &t0) != ESP_OK) return 0;
  if (nvs_get_u8(h, "xc_det", &v) == ESP_OK) {
    if (nvs_erase_key(h, "xc_det") != ESP_OK || nvs_commit(h) != ESP_OK) {
      ESP_LOGW(TAG, "xc_det: erase failed");
    }
  }
  nvs_close_rw(h, t0);
  return v;
}

void dcs_nvs_set_ctrl_reset_cause(uint8_t cause)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  if (nvs_open_rw(&h, &t0) != ESP_OK) {
    ESP_LOGW(TAG, "ctrl-reset crumb open failed (cause %u will be lost)", (unsigned)cause);
    return;
  }
  if (nvs_set_u8(h, DCS_NVS_KEY_CTRL_RST, cause) != ESP_OK || nvs_commit(h) != ESP_OK) {
    ESP_LOGW(TAG, "ctrl-reset crumb write failed (cause %u will be lost)", (unsigned)cause);
  }
  nvs_close_rw(h, t0);
}

uint8_t dcs_nvs_take_ctrl_reset_cause(void)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  if (nvs_open_rw(&h, &t0) != ESP_OK) return 0;
  uint8_t v = 0;
  if (nvs_get_u8(h, DCS_NVS_KEY_CTRL_RST, &v) == ESP_OK) {
    /* One-shot: a stale crumb must not mislabel a later POWERON/panic. The
     * caller additionally gates on reset_reason==SW as the backstop for a
     * failed erase here. */
    if (nvs_erase_key(h, DCS_NVS_KEY_CTRL_RST) != ESP_OK || nvs_commit(h) != ESP_OK) {
      ESP_LOGW(TAG, "ctrl-reset crumb erase failed (stale value may persist)");
    }
  }
  nvs_close_rw(h, t0);
  return v;
}

void dcs_nvs_push_reset_reason(uint8_t reason)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  if (nvs_open_rw(&h, &t0) != ESP_OK) return;
  uint8_t hist[DCS_RST_HIST_LEN] = {0};
  size_t len = sizeof(hist);
  (void)nvs_get_blob(h, DCS_NVS_KEY_RST_HIST, hist, &len); /* absent -> stays zeroed */
  (void)memmove(hist, hist + 1, DCS_RST_HIST_LEN - 1); /* drop oldest */
  hist[DCS_RST_HIST_LEN - 1] = reason; /* newest at the end */
  if (nvs_set_blob(h, DCS_NVS_KEY_RST_HIST, hist, sizeof(hist)) == ESP_OK) {
    if (nvs_commit(h) != ESP_OK) {
      ESP_LOGW(TAG, "reset-history commit failed");
    }
  }
  nvs_close_rw(h, t0);
}

uint8_t dcs_nvs_read_pstop_unit_num(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return 0;
  uint8_t v = 0;
  (void)nvs_get_u8(h, DCS_NVS_KEY_PSTOP_NUM, &v); /* absent -> default */
  nvs_close(h);
  return v;
}

esp_err_t dcs_nvs_write_pstop_unit_num(uint8_t n)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u8(h, DCS_NVS_KEY_PSTOP_NUM, n);
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

uint8_t dcs_nvs_read_ring_offset(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return 0;
  uint8_t v = 0;
  (void)nvs_get_u8(h, DCS_NVS_KEY_RING_OFF, &v); /* absent -> default */
  nvs_close(h);
  return (uint8_t)(v & 0x0Fu); /* corrupt value degrades to a valid rotation */
}

esp_err_t dcs_nvs_write_ring_offset(uint8_t off)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u8(h, DCS_NVS_KEY_RING_OFF, (uint8_t)(off & 0x0Fu));
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

uint8_t dcs_nvs_read_wifi_tx_power(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return 0;
  uint8_t v = 0; /* absent -> 0 = "use config default" */
  (void)nvs_get_u8(h, DCS_NVS_KEY_WIFI_TXP, &v);
  nvs_close(h);
  /* Reject out-of-range persisted values (corruption / older schema) rather
   * than pushing an invalid level into esp_wifi_set_max_tx_power. */
  if ((v < 8u) || (v > 84u)) return 0;
  return v;
}

esp_err_t dcs_nvs_write_wifi_tx_power(uint8_t quarter_dbm)
{
  if ((quarter_dbm < 8u) || (quarter_dbm > 84u)) return ESP_ERR_INVALID_ARG;
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u8(h, DCS_NVS_KEY_WIFI_TXP, quarter_dbm);
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

uint8_t dcs_nvs_read_led_brightness(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return DCS_LED_BRIGHTNESS_DEFAULT;
  uint8_t v = DCS_LED_BRIGHTNESS_DEFAULT;
  (void)nvs_get_u8(h, DCS_NVS_KEY_LED_BRIGHT, &v); /* absent -> default */
  nvs_close(h);
  if (v > 100u) return DCS_LED_BRIGHTNESS_DEFAULT; /* corrupt/older schema degrades to default */
  /* Floor self-heals a persisted sub-floor value (e.g. 0 from a pre-floor
   * build) so the ring can never boot dark. */
  return dcs_led_brightness_floor(v);
}

esp_err_t dcs_nvs_write_led_brightness(uint8_t pct)
{
  if (pct > 100u) return ESP_ERR_INVALID_ARG;
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u8(h, DCS_NVS_KEY_LED_BRIGHT, pct);
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

uint8_t dcs_nvs_read_role(void)
{
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return PSTOP_AUX_ROLE_STOP_ONLY;
  uint8_t v = PSTOP_AUX_ROLE_STOP_ONLY;
  (void)nvs_get_u8(h, DCS_NVS_KEY_ROLE, &v); /* absent -> stop_only */
  nvs_close(h);
  /* Fail-safe: only an explicit OPERATOR value grants re-arm capability; any
   * other stored value (unset, corrupt, unknown schema) degrades to stop_only. */
  return (v == PSTOP_AUX_ROLE_OPERATOR) ? PSTOP_AUX_ROLE_OPERATOR : PSTOP_AUX_ROLE_STOP_ONLY;
}

esp_err_t dcs_nvs_write_role(uint8_t role)
{
  if ((role != PSTOP_AUX_ROLE_STOP_ONLY) && (role != PSTOP_AUX_ROLE_OPERATOR)) {
    return ESP_ERR_INVALID_ARG;
  }
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u8(h, DCS_NVS_KEY_ROLE, role);
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

/* ps_peers blob layout (byte-serialized, no struct padding on the wire):
 *   [0]            format version (1)
 *   per slot, DCS_PSTOP_MAX_MACHINES records of 11 bytes:
 *   [0]            used (0/1)
 *   [1..4]         ip, big-endian, host-order value
 *   [5..6]         port, big-endian
 *   [7..10]        machine_id, big-endian
 */
#define PS_PEERS_VER 1u
#define PS_PEERS_REC_LEN 11
#define PS_PEERS_BLOB_LEN (1 + (DCS_PSTOP_MAX_MACHINES * PS_PEERS_REC_LEN))

static void ps_peers_put_u32(uint8_t * p, uint32_t v)
{
  p[0] = (uint8_t)(v >> 24);
  p[1] = (uint8_t)(v >> 16);
  p[2] = (uint8_t)(v >> 8);
  p[3] = (uint8_t)v;
}

static uint32_t ps_peers_get_u32(const uint8_t * p)
{
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

esp_err_t dcs_nvs_read_pstop_peers(dcs_pstop_peer_rec_t out[DCS_PSTOP_MAX_MACHINES])
{
  (void)memset(out, 0, DCS_PSTOP_MAX_MACHINES * sizeof(out[0]));

  uint8_t blob[PS_PEERS_BLOB_LEN] = {0};
  size_t len = sizeof(blob);
  nvs_handle_t h;
  esp_err_t r = nvs_open(DCS_NVS_NS, NVS_READONLY, &h);
  if (ESP_OK == r) {
    r = nvs_get_blob(h, DCS_NVS_KEY_PSTOP_PEERS, blob, &len);
    nvs_close(h);
  }
  /* A missing namespace or key is a table never written, and a blob too long for this layout is one this firmware
   * does not recognise: both fall through to the legacy migration below, like a wrong-size or wrong-version blob.
   * Any other error means the table could not be read: report it with the table zeroed, never a legacy copy, which
   * may be a stale mirror of slot 0. */
  if ((ESP_OK != r) && (ESP_ERR_NVS_NOT_FOUND != r) && (ESP_ERR_NVS_INVALID_LENGTH != r)) {
    return r;
  }

  if ((r == ESP_OK) && (len == sizeof(blob)) && (blob[0] == PS_PEERS_VER)) {
    for (int i = 0; i < DCS_PSTOP_MAX_MACHINES; i++) {
      const uint8_t * rec = &blob[1 + (i * PS_PEERS_REC_LEN)];
      out[i].configured = (rec[0] != 0u);
      out[i].ip = ps_peers_get_u32(&rec[1]);
      out[i].port = (uint16_t)(((uint16_t)rec[5] << 8) | (uint16_t)rec[6]);
      out[i].machine_id = ps_peers_get_u32(&rec[7]);
      if ((out[i].ip == 0u) || (out[i].port == 0u)) {
        out[i].configured = false; /* corrupt/cleared record degrades to empty */
      }
    }
    return ESP_OK;
  }

  /* Blob absent (first boot on this firmware) or unrecognised: migrate a
   * legacy single peer into slot 0 so existing installs keep working — but
   * ONLY if one was actually persisted. A blank NVS (fresh production flash,
   * fleet-only remote with no machine yet) has no ps_ip key; the legacy
   * readers would substitute a hardcoded DEFAULT ip/port, fabricating a
   * configured-but-unreachable machine slot that lights the safety ring
   * yellow (UNREACHABLE) instead of white (IDLE). So probe for the real key:
   * migrate only when it exists, otherwise leave the table zeroed = no
   * machine configured. */
  nvs_handle_t lh;
  bool have_legacy = false;
  uint32_t legacy_ip = 0;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &lh) == ESP_OK) {
    /* Value check, not key-exists: the writer mirrors a slot-0 CLEAR as
     * ip=0, and migrating that would fabricate a configured 0.0.0.0 peer. */
    have_legacy = (nvs_get_u32(lh, DCS_NVS_KEY_PSTOP_IP, &legacy_ip) == ESP_OK) && legacy_ip != 0;
    nvs_close(lh);
  }
  if (have_legacy) {
    out[0].configured = true;
    out[0].ip = legacy_ip;
    out[0].port = dcs_nvs_read_pstop_peer_port();
    out[0].machine_id = DCS_PSTOP_DEFAULT_MACHINE_ID;
  }
  /* else: no legacy peer -> whole table stays zeroed (no machine configured). */
  return ESP_OK;
}

/* RAM copy of the flag: /state.json is polled every 250 ms and must not read flash each time.
 * -1 = not loaded yet; only a successful NVS read or write fills it, so a failed open is retried. */
static atomic_int s_clear_bonds_cache = -1;

bool dcs_nvs_read_pstop_clear_bonds_on_boot(void)
{
  int cached = atomic_load(&s_clear_bonds_cache);
  if (cached >= 0) return cached != 0;
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
  uint8_t v = 0; /* absent -> default OFF: rebond at boot */
  const esp_err_t r = nvs_get_u8(h, DCS_NVS_KEY_PSTOP_CLEAR_BONDS_ON_BOOT, &v);
  nvs_close(h);
  if ((ESP_OK != r) && (ESP_ERR_NVS_NOT_FOUND != r)) {
    return false; /* unreadable: report off but leave the cache unloaded, so the next call reads again */
  }
  /* Fill only an unloaded cache: a write that landed during the flash read holds the newer value. */
  int loaded = (v != 0u) ? 1 : 0;
  int unloaded = -1;
  if (!atomic_compare_exchange_strong(&s_clear_bonds_cache, &unloaded, loaded)) {
    loaded = unloaded;
  }
  return loaded != 0;
}

esp_err_t dcs_nvs_write_pstop_clear_bonds_on_boot(bool enable)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_u8(h, DCS_NVS_KEY_PSTOP_CLEAR_BONDS_ON_BOOT, enable ? 1 : 0);
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  if (ESP_OK == r) {
    atomic_store(&s_clear_bonds_cache, enable ? 1 : 0);
  }
  return r;
}

esp_err_t dcs_nvs_write_pstop_peers(const dcs_pstop_peer_rec_t recs[DCS_PSTOP_MAX_MACHINES])
{
  uint8_t blob[PS_PEERS_BLOB_LEN] = {0};
  blob[0] = PS_PEERS_VER;
  for (int i = 0; i < DCS_PSTOP_MAX_MACHINES; i++) {
    uint8_t * rec = &blob[1 + (i * PS_PEERS_REC_LEN)];
    rec[0] = recs[i].configured ? 1u : 0u;
    ps_peers_put_u32(&rec[1], recs[i].ip);
    rec[5] = (uint8_t)(recs[i].port >> 8);
    rec[6] = (uint8_t)recs[i].port;
    ps_peers_put_u32(&rec[7], recs[i].machine_id);
  }

  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_blob(h, DCS_NVS_KEY_PSTOP_PEERS, blob, sizeof(blob));
  if (r == ESP_OK) {
    /* Mirror slot 0 to the legacy keys UNCONDITIONALLY so a firmware ROLLBACK
     * (old image reads only ps_ip/ps_port) tracks slot 0 exactly — including a
     * CLEAR (ip=0/port=0 when unconfigured). Gating on configured left stale
     * legacy keys behind /api/pstop_peer?clear=1, silently resurrecting the
     * cleared peer after a rollback. */
    r = nvs_set_u32(h, DCS_NVS_KEY_PSTOP_IP, recs[0].configured ? recs[0].ip : 0u);
    if (r == ESP_OK) {
      r = nvs_set_u16(h, DCS_NVS_KEY_PSTOP_PORT, recs[0].configured ? recs[0].port : 0u);
    }
  }
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

esp_err_t dcs_nvs_erase_pstop_peers(void)
{
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t open_r = nvs_open_rw(&h, &t0);
  if (open_r != ESP_OK) return open_r;
  /* NVS writes apply immediately: zero the legacy mirror first and erase the blob last, so a
   * failure never leaves the blob gone with ps_ip set (the reader would migrate it back). */
  esp_err_t r = nvs_set_u32(h, DCS_NVS_KEY_PSTOP_IP, 0u);
  if (r == ESP_OK) {
    r = nvs_set_u16(h, DCS_NVS_KEY_PSTOP_PORT, 0u);
  }
  if (r == ESP_OK) {
    r = nvs_erase_key(h, DCS_NVS_KEY_PSTOP_PEERS);
    if (ESP_ERR_NVS_NOT_FOUND == r) {
      r = ESP_OK;
    }
  }
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

static void peer_rec_from_ram(dcs_pstop_peer_rec_t * rec, uint64_t ep, uint32_t id)
{
  rec->configured = (ep & PSTOP_EP_CONFIGURED) != 0ULL;
  rec->ip = (uint32_t)((ep >> 16) & 0xFFFFFFFFULL);
  rec->port = (uint16_t)(ep & 0xFFFFULL);
  rec->machine_id = id;
}

uint32_t dcs_nvs_load_pstop_peers_at_boot(dcs_pstop_peer_rec_t peers[DCS_PSTOP_MAX_MACHINES], bool clear_bonds)
{
  const esp_err_t rerr = dcs_nvs_read_pstop_peers(peers);
  /* A read table is the whole persisted table, so RAM will hold every slot. An unreadable one leaves RAM empty
   * while NVS may still hold machines: no slot is RAM's until an edit makes it so. */
  uint32_t ram_slots = (ESP_OK == rerr) ? DCS_PSTOP_ALL_SLOTS : 0u;
  if (ESP_OK != rerr) {
    ESP_LOGW(TAG, "peer table unreadable at boot (%s); starting with no machines configured", esp_err_to_name(rerr));
  }
  if (!clear_bonds) {
    return ram_slots;
  }
  /* An unreadable table may still hold bonds, so it is cleared too. A read table that is already empty is left
   * alone to spare flash. */
  bool any = (ESP_OK != rerr);
  for (int i = 0; i < DCS_PSTOP_MAX_MACHINES; i++) {
    any = any || peers[i].configured;
  }
  if (!any) {
    return ram_slots;
  }
  (void)memset(peers, 0, DCS_PSTOP_MAX_MACHINES * sizeof(peers[0]));
  /* The normal writer zeroes the legacy ps_ip/ps_port mirror too; the erase is its fallback. */
  if (ESP_OK == dcs_nvs_write_pstop_peers(peers)) {
    ESP_LOGW(TAG, "clear bonds on boot: machine peer table erased");
  } else if (ESP_OK == dcs_nvs_erase_pstop_peers()) {
    ESP_LOGW(TAG, "clear bonds on boot: NVS write failed; peer table erased instead");
  } else {
    ESP_LOGE(TAG, "clear bonds on boot: NVS write and erase failed; peers cleared for this boot only");
  }
  /* Whatever NVS holds now, the intended table is the empty one in RAM: the next save persists all of it. */
  return DCS_PSTOP_ALL_SLOTS;
}

esp_err_t dcs_nvs_save_pstop_peers(
  uint32_t ram_slots, const uint64_t ram_ep[DCS_PSTOP_MAX_MACHINES], const uint32_t ram_id[DCS_PSTOP_MAX_MACHINES])
{
  dcs_pstop_peer_rec_t peers[DCS_PSTOP_MAX_MACHINES] = {0};
  if (DCS_PSTOP_ALL_SLOTS != (ram_slots & DCS_PSTOP_ALL_SLOTS)) {
    /* Slots RAM does not hold keep their persisted value. Without it the save cannot know them, so it must not
     * write at all: a rebuilt table would erase those machines. */
    const esp_err_t rerr = dcs_nvs_read_pstop_peers(peers);
    if (ESP_OK != rerr) {
      ESP_LOGW(TAG, "peer table unreadable (%s); edit applied live but not saved", esp_err_to_name(rerr));
      return rerr;
    }
  }
  for (int i = 0; i < DCS_PSTOP_MAX_MACHINES; i++) {
    if (0u != (ram_slots & (1u << i))) {
      peer_rec_from_ram(&peers[i], ram_ep[i], ram_id[i]);
    }
  }
  return dcs_nvs_write_pstop_peers(peers);
}

/* admission list blob layout (byte-serialized):
 *   [0]            count (0..DCS_MAX_LIST_IDS)
 *   per id, big-endian u32
 * Absent/corrupt -> empty list. */
#define LIST_BLOB_LEN (1 + (DCS_MAX_LIST_IDS * 4))

static const char * list_key(dcs_list_t which)
{
  if (which == DCS_LIST_DENY) return DCS_NVS_KEY_DENYLIST;
  if (which == DCS_LIST_PIN) return DCS_NVS_KEY_PINLIST;
  return DCS_NVS_KEY_ALLOWLIST;
}

int dcs_nvs_read_list(dcs_list_t which, uint32_t out[DCS_MAX_LIST_IDS])
{
  (void)memset(out, 0, DCS_MAX_LIST_IDS * sizeof(out[0]));

  uint8_t blob[LIST_BLOB_LEN] = {0};
  size_t len = sizeof(blob);
  nvs_handle_t h;
  esp_err_t r = ESP_FAIL;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
    r = nvs_get_blob(h, list_key(which), blob, &len);
    nvs_close(h);
  }
  if ((r != ESP_OK) || (len < 1u)) {
    return 0; /* blank NVS: empty list */
  }
  int count = blob[0];
  if (count > DCS_MAX_LIST_IDS) {
    count = DCS_MAX_LIST_IDS; /* corrupt length degrades safely (never over-reads) */
  }
  int n = 0;
  for (int i = 0; i < count; i++) {
    size_t off = (size_t)1 + ((size_t)i * 4u);
    if ((off + 4u) > len) {
      break; /* truncated blob: stop at what we have */
    }
    uint32_t id = ps_peers_get_u32(&blob[off]);
    if (id != 0u) {
      out[n++] = id; /* skip cleared/zero slots */
    }
  }
  return n;
}

/* The pre-admission "operators" blob meant "may RE-ARM" (and those remotes were
 * WG-pinned as a side effect). The admission allowlist means "may BOND", so the
 * blob must NOT be read as one: on a machine with a populated operator list that
 * would refuse every other remote after an OTA. What must survive the upgrade
 * is the pinning — losing it reopens the cold-bond ENOTCONN wedge on a large
 * tailnet — so the ids move into the PIN list (no admission effect), and the
 * legacy key is erased. Idempotent: absent key => nothing to do. */
int dcs_nvs_migrate_legacy_operators(void)
{
  uint8_t blob[LIST_BLOB_LEN] = {0};
  size_t len = sizeof(blob);
  nvs_handle_t h;
  uint32_t t0 = 0;
  if (nvs_open_rw(&h, &t0) != ESP_OK) {
    return 0;
  }
  esp_err_t r = nvs_get_blob(h, DCS_NVS_KEY_LEGACY_OPERATORS, blob, &len);
  if (r != ESP_OK) {
    nvs_close_rw(h, t0);
    return 0; /* no legacy list: normal */
  }
  int count = (len >= 1u) ? blob[0] : 0;
  if (count > DCS_MAX_LIST_IDS) count = DCS_MAX_LIST_IDS;
  uint32_t pins[DCS_MAX_LIST_IDS];
  int n = dcs_nvs_read_list(DCS_LIST_PIN, pins);
  int migrated = 0;
  for (int i = 0; i < count; i++) {
    size_t off = (size_t)1 + ((size_t)i * 4u);
    if ((off + 4u) > len) break;
    uint32_t id = ps_peers_get_u32(&blob[off]);
    if (id == 0u) continue;
    bool present = false;
    for (int k = 0; k < n; k++) {
      if (pins[k] == id) present = true;
    }
    if (!present && (n < DCS_MAX_LIST_IDS)) {
      pins[n++] = id;
      migrated++;
    }
  }
  if (migrated > 0) {
    (void)dcs_nvs_write_list(DCS_LIST_PIN, pins, n);
  }
  if (nvs_erase_key(h, DCS_NVS_KEY_LEGACY_OPERATORS) == ESP_OK) {
    (void)nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  ESP_LOGW(
    TAG,
    "legacy 'operators' list: %d id(s) migrated to the WG pin list (admission stays open; re-arm authority is the "
    "remote's own role)",
    migrated);
  return migrated;
}

esp_err_t dcs_nvs_write_list(dcs_list_t which, const uint32_t ids[DCS_MAX_LIST_IDS], int count)
{
  if ((count < 0) || (count > DCS_MAX_LIST_IDS)) {
    return ESP_ERR_INVALID_ARG;
  }
  uint8_t blob[LIST_BLOB_LEN] = {0};
  blob[0] = (uint8_t)count;
  for (int i = 0; i < count; i++) {
    ps_peers_put_u32(&blob[1 + (i * 4)], ids[i]);
  }
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_blob(h, list_key(which), blob, sizeof(blob));
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}

int dcs_nvs_read_reset_history(uint8_t * out, int max)
{
  if ((out == NULL) || (max <= 0)) return 0;
  nvs_handle_t h;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) != ESP_OK) return 0;
  uint8_t hist[DCS_RST_HIST_LEN] = {0};
  size_t len = sizeof(hist);
  esp_err_t r = nvs_get_blob(h, DCS_NVS_KEY_RST_HIST, hist, &len);
  nvs_close(h);
  if (r != ESP_OK) return 0;
  int n = (max < DCS_RST_HIST_LEN) ? max : DCS_RST_HIST_LEN;
  (void)memcpy(out, hist, (size_t)n);
  return n;
}

/* Lifetime health counters: one versioned blob (layout in dcs_health_logic.h)
 * so a flush is a single commit. Absent/corrupt -> false, caller keeps zeroed
 * counters ("new unit"); never a hard failure. */
bool dcs_nvs_read_health(dcs_health_counters_t * out)
{
  uint8_t blob[DCS_HEALTH_BLOB_LEN] = {0};
  size_t len = sizeof(blob);
  nvs_handle_t h;
  esp_err_t r = ESP_FAIL;
  if (nvs_open(DCS_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
    r = nvs_get_blob(h, DCS_NVS_KEY_HEALTH, blob, &len);
    nvs_close(h);
  }
  if (r != ESP_OK) {
    return false;
  }
  return dcs_health_decode(blob, len, out);
}

esp_err_t dcs_nvs_write_health(const dcs_health_counters_t * c)
{
  uint8_t blob[DCS_HEALTH_BLOB_LEN];
  dcs_health_encode(c, blob);
  nvs_handle_t h;
  uint32_t t0 = 0;
  esp_err_t r = nvs_open_rw(&h, &t0);
  if (r != ESP_OK) return r;
  r = nvs_set_blob(h, DCS_NVS_KEY_HEALTH, blob, sizeof(blob)); /* flash program/erase happens HERE (commit = no-op) */
  if (r == ESP_OK) {
    r = nvs_commit(h);
  }
  nvs_close_rw(h, t0);
  return r;
}
