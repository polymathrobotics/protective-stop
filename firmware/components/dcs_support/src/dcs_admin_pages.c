// SPDX-FileCopyrightText: 2026 Polymath Robotics
// SPDX-License-Identifier: Apache-2.0

/**
 * @file dcs_admin_pages.c
 * @brief HTTP handlers for the admin/diagnostic web UI.
 *
 * Routes registered here (unauthenticated diagnostic/config server):
 *   GET  /                        Static HTML (k_index_html)
 *   GET  /state.json              Telemetry JSON (incl. derp_region = effective
 *                                 home region in use, derp_region_locked =
 *                                 configured lock: 0 = auto else pinned region)
 *   GET  /api/last_log            Last boot's tail-of-log (from RTC_NOINIT)
 *   POST /api/derp                Toggle DERP TX worker (microlink_pause_derp)
 *   POST /api/wg                  REMOVED — 410 Gone (see api_wg_toggle)
 *   POST /api/derp_delay?ms=N     Set DERP loop yield
 *   POST /api/wifi_tx_power?q=N   Set WiFi max TX power
 *   POST /api/iface/eth|wifi|usb  Select the active uplink
 *   POST /api/usb_enable          Flip NVS dcs_app/usb_en flag and reboot
 *   POST /api/ts_boot             Flip NVS dcs_app/ts_boot flag (next reboot)
 *   POST /api/pstop_peer?ip&port  Set + persist pstop peer target
 *   GET/POST /api/pstop_clear_bonds_on_boot  Read (open) or set (admin auth) erase-machine-peers-at-boot
 *   POST /api/pstop_num?n=N       Set USB "PSTOPxx" unit number (0 = auto)
 *   POST /api/pstop_peers?slot..  Multi-machine peer table (set/clear slot)
 *   POST /api/ring_offset?n=N     Set + persist LED-ring rotation (physical LED 1)
 *   POST /api/led_brightness?pct=N  Set + persist master LED brightness (0..100%)
 *   POST /api/ring_led1?on=0|1    Locate mode: only LED 1 white (auto-expires)
 *   POST /api/enter_download      Enter USB download (flashing) mode
 *   GET/POST /api/role            Read or persist role; POST reboots to apply
 *
 * The admin routes (/admin/...) live in microlink (ml_config_httpd.c, ml_app.c).
 * Full reference for both servers: docs/guides/http_api.md.
 *
 * All handlers are pure HTTP plumbing — telemetry values come from the
 * dcs_internal.h atomics that main.c populates via dcs_publish_*.
 */

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dcs_admin_html.h"
#include "dcs_internal.h"
#include "dcs_support.h"
#include "esp_core_dump.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "microlink.h"
#include "ml_app.h"
#include "ml_dev_tether.h"
#include "ml_usb_tx.h"
#include "panic_log.h"
#include "pstop_aux_channel.h"
#include "wireguardif.h"

#include "wireguard-platform.h" /* wireguard_tai64n_epoch() */

static const char * TAG = "dcs_admin";

/* === GET / =============================================================== */
static esp_err_t page_index(httpd_req_t * req)
{
  (void)httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, k_index_html, HTTPD_RESP_USE_STRLEN);
}

/* === GET /state.json ===================================================== */

static int emit_bucket(char * buf, int cap, const dcs_task_bucket_t * b)
{
  int len = snprintf(buf, cap, "[");
  if ((len < 0) || (len >= cap)) {
    return len;
  }
  for (int i = 0; (i < (int)b->n) && (len < cap); i++) {
    const char * sep = (i == 0) ? "" : ",";
    len += snprintf(buf + len, cap - len, "%s[\"%s\",%lu]", sep, b->tasks[i].name, (unsigned long)b->tasks[i].pct);
  }
  if (len < cap) {
    len += snprintf(buf + len, cap - len, "]");
  }
  return len;
}

/* IPv4 of a netif (by if_key) as a raw (network-order) u32 for /state.json,
 * 0 if the netif is absent or has no address. Lets callers see which
 * interfaces are up even when they don't currently own the default route. */
static uint32_t netif_ip_by_key(const char * key)
{
  esp_netif_t * n = esp_netif_get_handle_from_ifkey(key);
  if (!n) return 0;
  esp_netif_ip_info_t ip;
  if (esp_netif_get_ip_info(n, &ip) != ESP_OK) return 0;
  return ip.ip.addr;
}

static esp_err_t page_state(httpd_req_t * req)
{
  uint32_t lograte[3] = {0};
  panic_log_get_rate_diag(lograte);
  dcs_task_breakdown_t snap;
  dcs_telemetry_snapshot(&snap);

  /* microlink_get_rssi_dbm() calls esp_wifi_sta_get_ap_info(), which (like
     * esp_wifi_get_max_tx_power below) NULL-derefs inside current_task_is_wifi_task
     * when the WiFi driver was never esp_wifi_init'd (wired-Ethernet path skips it
     * for RAM). THIS is the call that crash-looped the device on a /state.json
     * poll (HIL coredump: httpd in current_task_is_wifi_task). Guard with the
     * WiFi-up flag; rssi reports 0 on the eth/idle path. */
  int rssi_dbm = dcs_wifi_is_enabled() ? microlink_get_rssi_dbm() : 0;
  int8_t tx_q = 0;
  /* esp_wifi_get_max_tx_power() NULL-derefs inside current_task_is_wifi_task
     * when the WiFi driver was never esp_wifi_init'd — and the wired-Ethernet
     * path deliberately skips esp_wifi_init to save RAM. A /state.json poll on
     * the pure-eth path therefore crashed the httpd task (PANIC), and the admin
     * panel auto-refreshing /state.json turned that into a crash/boot loop
     * (HIL-confirmed via coredump: PC=current_task_is_wifi_task, excvaddr=0xa4).
     * Only query tx power when WiFi is actually up; on eth/idle tx_q stays 0. */
  if (dcs_wifi_is_enabled()) {
    (void)esp_wifi_get_max_tx_power(&tx_q);
  }
  uint32_t free_heap = 0, largest = 0;
  (void)microlink_get_heap_info(&free_heap, &largest);

  int ml_state = -1;
  uint32_t ml_reconnects = 0; /* control-plane reconnects since boot (soak flap tracking) */
  uint32_t vpn_ip = 0;
  uint32_t public_ip = 0; /* STUN egress IP — for rough management-side geolocation */
  int derp_region = 0; /* effective DERP home region in use — coarse locality hint */
  /* Configured lock (0 = auto, else pinned region). Emitted alongside the
   * effective region so the UI shows AUTO vs LOCKED without guessing — the
   * region-9 (dfw) misroute guard. */
  int derp_region_locked = 0;
  /* Q2 auto-apply surfacing (region auto-negotiation): who chose the current
   * region ("auto"|"locked"|"auto-primary"|"auto-fleet"), the region the
   * negotiator last applied, an apply counter + uptime-seconds stamp so an
   * operator/monitor can see THAT an auto-apply occurred, when, and from
   * which source — plus the live MBB state + rolling-hour switch count. */
  microlink_region_autoneg_t an;
  (void)memset(&an, 0, sizeof(an));
  if (g_dcs.ml_handle != NULL) {
    ml_state = (int)microlink_get_state(g_dcs.ml_handle);
    uint32_t cc = microlink_get_connect_count(g_dcs.ml_handle);
    ml_reconnects = (cc > 0U) ? (cc - 1U) : 0U;
    vpn_ip = microlink_get_vpn_ip(g_dcs.ml_handle);
    public_ip = microlink_get_public_ip(g_dcs.ml_handle);
    derp_region = (int)microlink_get_derp_region(g_dcs.ml_handle);
    derp_region_locked = (int)microlink_get_derp_region_locked(g_dcs.ml_handle);
    microlink_get_region_autoneg(g_dcs.ml_handle, &an);
  }

  uint32_t heap_min_internal = atomic_load(&g_dcs_heap_min_internal);
  /* Instantaneous INTERNAL-SRAM health, alongside the lifetime watermark:
     * heap_free_int trends down over hours = leak; heap_lfb_int (largest free
     * block) shrinking while free holds = fragmentation. The watermark alone
     * cannot distinguish a boot transient from either. */
  uint32_t heap_free_int = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  uint32_t heap_lfb_int = (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
  uint32_t pbuf_fails = wireguardif_pbuf_alloc_fails;

  extern uint32_t ml_wg_mgr_get_dedup_drops(void);
  uint32_t wg_dedup_drops = ml_wg_mgr_get_dedup_drops();

  int wifi_disc = 0, wifi_conn = 0, wifi_idx = -1, wifi_n = 0;
  dcs_wifi_status(&wifi_disc, &wifi_conn, &wifi_idx, &wifi_n);

  /* device-side gateway-ping RTT (active uplink, doesn't traverse the host) */
  uint32_t gw_rtt = 0, gw_rtt_max = 0, gw_ok = 0, gw_loss = 0;
  dcs_net_liveness_stats(&gw_rtt, &gw_rtt_max, &gw_ok, &gw_loss);

  /* crash diagnostics: reset-reason history (newest last) + running OTA state */
  uint8_t rhist[DCS_RST_HIST_LEN];
  int rn = dcs_nvs_read_reset_history(rhist, DCS_RST_HIST_LEN);
  /* Worst case: 16 entries x "255," = 4 chars each + brackets/NUL. Sized
     * for corrupt-NVS values (uint8 max), and rp is clamped after every
     * append — otherwise a would-have-written snprintf return can push rp
     * past the buffer and `sizeof - rp` underflows as size_t (OOB write). */
  char rsth[(4 * DCS_RST_HIST_LEN) + 4];
  int rp = snprintf(rsth, sizeof(rsth), "[");
  for (int i = 0; i < rn; i++) {
    rp += snprintf(rsth + rp, sizeof(rsth) - (size_t)rp, "%s%u", (i != 0) ? "," : "", rhist[i]);
    if (rp > (int)(sizeof(rsth) - 1U)) {
      rp = (int)(sizeof(rsth) - 1U);
    }
  }
  (void)snprintf(rsth + rp, sizeof(rsth) - (size_t)rp, "]");
  esp_ota_img_states_t ota_st = ESP_OTA_IMG_UNDEFINED;
  (void)esp_ota_get_state_partition(esp_ota_get_running_partition(), &ota_st);
  int pstop_num = dcs_nvs_read_pstop_unit_num(); /* 0 = auto (chip-ID derived) */

  /* Running-build identity, so test harnesses (HIL/CI) can verify the DUT is
     * actually executing the build under test before trusting a result:
     * fw_ver = PROJECT_VER (git short hash), fw_sha = truncated ELF SHA-256
     * (unique per build even when two builds share a dirty version tag). */
  const esp_app_desc_t * app_desc = esp_app_get_description();
  char fw_sha[17] = "";
  (void)esp_app_get_elf_sha256(fw_sha, sizeof(fw_sha));

  /* local_ip = the IP of the currently active uplink (eth/usb/wifi). The
     * per-iface fields below already carry each one, but a single "which LAN
     * address am I actually on right now" value is what management tooling shows and
     * what the same-subnet direct-path logic keys off of. 0 = no uplink. */
  uint32_t local_ip = 0;
  switch ((int)atomic_load(&g_dcs_active_iface)) {
    case 1:
      local_ip = netif_ip_by_key("DCS_ETH");
      break;
    case 2:
      local_ip = netif_ip_by_key("USB_NCM");
      break;
    case 3:
      local_ip = netif_ip_by_key("WIFI_STA_DEF");
      break;
    default:
      local_ip = 0;
      break;
  }

  /* Build into a PSRAM buffer (off the httpd task stack, and off the
     * internal heap which runs tight on this build).  Crash/xcheck/log-rate surfacing (2026-08-19: ctrl_reset_cause,
   * crash_present/pc/task/sha, xcheck_last_detail, log_lines_s/peak/skipped)
   * adds <= ~250 B worst case — still inside the 4096 cap with margin.
   */
  enum
  {
    JSON_CAP = 4864 /* + 5 usb_tx_* counters (<= ~120 B). eth-watchdog fields + bonded-remote stop_only + operator list
                       + instantaneous internal-heap fields (heap_free_int/heap_lfb_int).
                       remote_stop_id + restart_state add <= 47 B worst case against
                       ~940 B live headroom (measured 2026-08-09). derp_region_locked
                       adds <= 27 B. Region auto-negotiation surfacing (source string
                       + auto_applied + counters + mbb_state + switches_1h) adds
                       <= ~160 B worst case — bumped 3776 -> 4096 to keep comfortable
                       headroom rather than shave the measured margin. Lockstep-mismatch
                       attribution (pstop_mm_timeout/content/last, pstop_core_lat_max_ms,
                       nvs_pf, nvs_dcs) adds <= ~230 B worst case: 4352 -> 4864. */
  };

  char * buf = heap_caps_malloc(JSON_CAP, MALLOC_CAP_SPIRAM);
  if (!buf) buf = malloc(JSON_CAP); /* fall back to internal if no PSRAM */
  if (!buf) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"oom\"}");
  }
  const int cap = JSON_CAP;
  ml_usb_tx_diag_t usb_tx;
  ml_usb_tx_get_diag(&usb_tx); /* zeros until the tether has ever started */
  extern void ml_peer_nvs_get_flush_diag(uint32_t out[4]); /* peer-cache flash flush: last/max/count/start ms */
  uint32_t pf[4] = {0};
  ml_peer_nvs_get_flush_diag(pf); /* seqlock-consistent copy (ml_peer_nvs.c) */
  uint32_t mm[7] = {0};
  dcs_pstop_mm_snapshot(mm); /* seqlock-consistent copy of the comparator's record */
  const uint64_t nvs_w = (uint64_t)atomic_load(&g_dcs_nvs_write);
  int n = snprintf(
    buf,
    cap,
    "{\"t0\":%lu,\"t1\":%lu,\"l0\":%d,\"l1\":%d,"
    "\"xcheck_fault\":%lu,\"xcheck_hb0\":%lu,\"xcheck_hb1\":%lu,"
    "\"gpio_cfg_fault\":%lu,"
    "\"load0\":%lu,\"load1\":%lu,"
    "\"e_hi0\":%lu,\"e_lo0\":%lu,\"e_hi1\":%lu,\"e_lo1\":%lu,"
    "\"active_iface\":%d,\"net_sup_kicks\":%lu,\"eth_link\":%d,"
    "\"eth_recoveries\":%lu,\"eth_rec_r1\":%lu,\"eth_rec_r2\":%lu,\"eth_rec_r3\":%lu,"
    "\"eth_rec_reason\":%lu,\"eth_spi_err\":%lu,\"eth_int_low_ticks\":%lu,\"eth_int_low_max_ms\":%lu,"
    "\"eth_en\":%d,\"wifi_en\":%d,\"usbncm_en\":%d,"
    "\"wifi_disc\":%d,\"wifi_conn\":%d,\"wifi_idx\":%d,\"wifi_n\":%d,"
    "\"eth_ip\":%lu,\"usb_ip\":%lu,\"wifi_ip\":%lu,\"local_ip\":%lu,"
    "\"rgb_cycles\":%lu,"
    "\"derp_paused\":%d,\"derp_delay_ms\":%d,\"wg_paused\":%d,"
    "\"usb_enabled\":%d,\"ts_boot_en\":%d,\"derp_only\":%d,"
    "\"usb_tx_sent\":%lu,\"usb_tx_busy_retries\":%lu,\"usb_tx_expired\":%lu,\"usb_tx_full_drops\":%lu,\"usb_tx_"
    "pending\":%lu,\"usb_tx_timeout_uncertain\":%lu,"
    "\"boot_count\":%u,\"reset_reason\":%u,\"ctrl_reset_cause\":%u,"
    "\"crash_present\":%d,\"crash_pc\":%lu,\"crash_task\":\"%s\",\"crash_sha\":\"%s\","
    "\"xcheck_last_detail\":%u,\"log_lines_s\":%lu,\"log_lines_s_peak\":%lu,\"log_console_skipped\":%lu,"
    "\"health\":%d,\"fw_ver\":\"%s\",\"fw_sha\":\"%s\","
    "\"ml_state\":%d,\"ml_reconnects\":%lu,\"wg_epoch\":%lu,\"vpn_ip\":%lu,\"public_ip\":%lu,\"derp_region\":%d,"
    "\"derp_region_locked\":%d,"
    "\"derp_region_source\":\"%s\",\"derp_region_auto_applied\":%d,"
    "\"derp_auto_applies\":%lu,\"derp_auto_apply_s\":%lu,"
    "\"derp_mbb_state\":%d,\"derp_switches_1h\":%lu,"
    "\"pstop_peer_ip\":%lu,\"pstop_peer_port\":%lu,"
    "\"pstop_sent\":%lu,\"pstop_replies\":%lu,\"pstop_last_msg\":%lu,\"pstop_mismatch\":%lu,"
    "\"pstop_mm_timeout\":%lu,\"pstop_mm_content\":%lu,\"pstop_mm_last\":[%lu,%lu,%lu],"
    "\"pstop_core_lat_max_ms\":[%lu,%lu],\"nvs_pf\":[%lu,%lu,%lu],\"nvs_dcs\":[%lu,%lu,%lu],"
    "\"pstop_send_fail\":%lu,\"pstop_sf_nomem\":%lu,\"pstop_sf_route\":%lu,"
    "\"pstop_sf_txdrv\":%lu,\"pstop_sf_txdrv_recovered\":%lu,\"pstop_sf_other\":%lu,"
    "\"pstop_sf_enotconn\":%lu,\"pstop_sf_enotconn_kicks\":%lu,\"pstop_sf_errno\":%d,\"pstop_"
    "rebonds\":%lu,"
    "\"pstop_rtt_ms\":%lu,\"pstop_last_reply_ms\":%llu,"
    "\"rssi\":%d,\"tx_q\":%d,\"free_heap\":%lu,\"largest\":%lu,"
    "\"heap_min_int\":%lu,\"heap_free_int\":%lu,\"heap_lfb_int\":%lu,"
    "\"wg_pbuf_fails\":%lu,\"wg_dedup_drops\":%lu,"
    "\"gw_rtt_ms\":%lu,\"gw_rtt_max_ms\":%lu,\"gw_ok\":%lu,\"gw_loss\":%lu,"
    "\"inet_down\":%d,\"inet_silent_ms\":%lu,"
    "\"rst_hist\":%s,\"ota_state\":%d,\"pstop_num\":%d,"
    "\"relay_fault_a\":%lu,\"relay_fault_b\":%lu,\"relay_stop\":%lu,\"relay_feedback_monitored\":%lu,"
    "\"remote_stop_id\":%lu,\"restart_state\":%lu,"
    "\"ring_offset\":%d,\"ring_led1\":%d,\"led_brightness\":%d,\"pstop_machines\":",
    (unsigned long)atomic_load(&g_dcs_core_tick[0]),
    (unsigned long)atomic_load(&g_dcs_core_tick[1]),
    (int)atomic_load(&g_dcs_core_verdict[0]),
    (int)atomic_load(&g_dcs_core_verdict[1]),
    (unsigned long)atomic_load(&g_dcs_xcheck_fault),
    (unsigned long)atomic_load(&g_dcs_xcheck_hb[0]),
    (unsigned long)atomic_load(&g_dcs_xcheck_hb[1]),
    (unsigned long)atomic_load(&g_dcs_gpio_cfg_fault),
    (unsigned long)atomic_load(&g_dcs_load_pct[0]),
    (unsigned long)atomic_load(&g_dcs_load_pct[1]),
    (unsigned long)atomic_load(&g_dcs_estop_high_ok[0]),
    (unsigned long)atomic_load(&g_dcs_estop_low_ok[0]),
    (unsigned long)atomic_load(&g_dcs_estop_high_ok[1]),
    (unsigned long)atomic_load(&g_dcs_estop_low_ok[1]),
    (int)atomic_load(&g_dcs_active_iface),
    (unsigned long)dcs_net_supervisor_kicks(),
    dcs_eth_link_up() ? 1 : 0,
    (unsigned long)atomic_load(&g_dcs_eth_recoveries),
    (unsigned long)atomic_load(&g_dcs_eth_rec_r1),
    (unsigned long)atomic_load(&g_dcs_eth_rec_r2),
    (unsigned long)atomic_load(&g_dcs_eth_rec_r3),
    (unsigned long)atomic_load(&g_dcs_eth_rec_reason),
    (unsigned long)atomic_load(&g_dcs_eth_spi_err),
    (unsigned long)atomic_load(&g_dcs_eth_int_low_ticks),
    (unsigned long)atomic_load(&g_dcs_eth_int_low_max_ms),
    dcs_eth_is_enabled() ? 1 : 0,
    dcs_wifi_is_enabled() ? 1 : 0,
    dcs_usb_is_enabled() ? 1 : 0,
    wifi_disc,
    wifi_conn,
    wifi_idx,
    wifi_n,
    (unsigned long)netif_ip_by_key("DCS_ETH"),
    (unsigned long)netif_ip_by_key("USB_NCM"),
    (unsigned long)netif_ip_by_key("WIFI_STA_DEF"),
    (unsigned long)local_ip,
    (unsigned long)atomic_load(&g_dcs_rgb_cycles),
    microlink_is_derp_paused() ? 1 : 0,
    microlink_get_derp_loop_delay_ms(),
    atomic_load(&g_dcs_wg_paused),
    g_dcs.usb_enabled ? 1 : 0,
    g_dcs.ts_boot_en ? 1 : 0,
    g_dcs.derp_only_mode ? 1 : 0,
    (unsigned long)usb_tx.sent,
    (unsigned long)usb_tx.busy_retries,
    (unsigned long)usb_tx.expired,
    (unsigned long)usb_tx.full_drops,
    (unsigned long)usb_tx.pending,
    (unsigned long)usb_tx.timeout_uncertain,
    (unsigned int)g_dcs.boot_count,
    (unsigned int)g_dcs.reset_reason,
    (unsigned int)g_dcs.ctrl_reset_cause,
    g_dcs.crash_present ? 1 : 0,
    (unsigned long)g_dcs.crash_pc,
    g_dcs.crash_task,
    g_dcs.crash_sha,
    (unsigned int)g_dcs.xcheck_detail,
    (unsigned long)lograte[0],
    (unsigned long)lograte[1],
    (unsigned long)lograte[2],
    (int)dcs_health_overall(),
    (app_desc != NULL) ? app_desc->version : "",
    fw_sha,
    ml_state,
    (unsigned long)ml_reconnects,
    (unsigned long)wireguard_tai64n_epoch(), /* 0 = handshake epoch not persisted this boot (#157 degraded) */
    (unsigned long)vpn_ip,
    (unsigned long)public_ip,
    derp_region,
    derp_region_locked,
    microlink_region_source_str(an.source),
    (int)an.auto_applied_region,
    (unsigned long)an.auto_apply_count,
    (unsigned long)an.last_auto_apply_s,
    (int)an.mbb_state,
    (unsigned long)an.switches_1h,
    (unsigned long)atomic_load(&g_dcs_pstop_peer_ip),
    (unsigned long)atomic_load(&g_dcs_pstop_peer_port),
    (unsigned long)atomic_load(&g_dcs_pstop_sent),
    (unsigned long)atomic_load(&g_dcs_pstop_replies),
    (unsigned long)atomic_load(&g_dcs_pstop_last_msg),
    (unsigned long)atomic_load(&g_dcs_pstop_mismatch),
    (unsigned long)mm[0],
    (unsigned long)mm[1],
    (unsigned long)mm[2], /* packed detail — layout in dcs_internal.h */
    (unsigned long)mm[3], /* late core's actual publish latency ms */
    (unsigned long)mm[4], /* last event uptime ms */
    (unsigned long)mm[5],
    (unsigned long)mm[6],
    (unsigned long)pf[3], /* nvs_pf: start uptime ms, duration ms, max duration ms */
    (unsigned long)pf[0],
    (unsigned long)pf[1],
    (unsigned long)(uint32_t)(nvs_w >> 32), /* nvs_dcs: start uptime ms, duration ms (one 64-bit word), max ms */
    (unsigned long)(uint32_t)(nvs_w & 0xFFFFFFFFu),
    (unsigned long)atomic_load(&g_dcs_nvs_write_max),
    (unsigned long)atomic_load(&g_dcs_pstop_send_fail),
    (unsigned long)atomic_load(&g_dcs_pstop_sf_nomem),
    (unsigned long)atomic_load(&g_dcs_pstop_sf_route),
    (unsigned long)atomic_load(&g_dcs_pstop_sf_txdrv),
    (unsigned long)atomic_load(&g_dcs_pstop_sf_txdrv_recovered),
    (unsigned long)atomic_load(&g_dcs_pstop_sf_other),
    (unsigned long)atomic_load(&g_dcs_pstop_sf_enotconn),
    (unsigned long)atomic_load(&g_dcs_pstop_sf_enotconn_kicks),
    (int)atomic_load(&g_dcs_pstop_sf_last_errno),
    (unsigned long)atomic_load(&g_dcs_pstop_rebonds),
    (unsigned long)atomic_load(&g_dcs_pstop_rtt_ms),
    (unsigned long long)atomic_load(&g_dcs_pstop_last_reply_ms),
    rssi_dbm,
    (int)tx_q,
    (unsigned long)free_heap,
    (unsigned long)largest,
    (unsigned long)heap_min_internal,
    (unsigned long)heap_free_int,
    (unsigned long)heap_lfb_int,
    (unsigned long)pbuf_fails,
    (unsigned long)wg_dedup_drops,
    (unsigned long)gw_rtt,
    (unsigned long)gw_rtt_max,
    (unsigned long)gw_ok,
    (unsigned long)gw_loss,
    dcs_net_inet_down() ? 1 : 0,
    (unsigned long)dcs_net_inet_silent_ms(),
    rsth,
    (int)ota_st,
    pstop_num,
    (unsigned long)atomic_load(&g_dcs_relay_fault_a),
    (unsigned long)atomic_load(&g_dcs_relay_fault_b),
    (unsigned long)atomic_load(&g_dcs_relay_stop),
    (unsigned long)atomic_load(&g_dcs_relay_feedback_monitored),
    (unsigned long)atomic_load(&g_dcs_machn_arm_owner),
    (unsigned long)atomic_load(&g_dcs_machn_restart_state),
    (int)dcs_pstop_ring_get_offset(),
    dcs_pstop_ring_locate_active() ? 1 : 0,
    (int)dcs_pstop_ring_get_brightness());

/* Clamp the running offset after EVERY append so `buf + n` and `cap - n`
     * can never run past the buffer. snprintf() returns the length it WOULD
     * have written, so n can exceed cap on a large task list — leaving
     * `cap - n` to underflow as size_t and the next append to scribble past
     * the buffer. That OOB write was corrupting memory and panicking the chip
     * whenever /state.json grew large enough (boot-loop -> OTA rollback). */
#define CLAMP_N()               \
  do {                          \
    if (n < 0) {                \
      n = 0;                    \
    } else if (n > (cap - 1)) { \
      n = cap - 1;              \
    }                           \
  } while (0)
  CLAMP_N();
  /* Per-machine session array (multi-machine support). Every slot is
     * emitted, configured or not, so indices are stable for consumers. */
  n += snprintf(buf + n, cap - n, "[");
  CLAMP_N();
  for (int i = 0; i < DCS_PSTOP_MAX_MACHINES; i++) {
    bool cfg = false;
    uint32_t mip = 0, mid = 0;
    uint16_t mport = 0;
    uint32_t wg_age = 0;
    bool wg_dir = false;
    dcs_get_pstop_peer_slot(i, &cfg, &mip, &mport, &mid);
    n += snprintf(
      buf + n,
      cap - n,
      "%s{\"cfg\":%d,\"ip\":%lu,\"port\":%u,\"id\":%lu,\"state\":%lu,"
      "\"sent\":%lu,\"replies\":%lu,\"send_fail\":%lu,\"rebonds\":%lu,"
      "\"rtt_ms\":%lu,\"hb_ms\":%lu,\"last_msg\":%lu,\"last_reply_ms\":%llu,"
      "\"wg_rtt_ms\":%lu,\"wg_rtt_age_ms\":%lu,\"wg_direct\":%d}",
      (i != 0) ? "," : "",
      cfg ? 1 : 0,
      (unsigned long)mip,
      mport,
      (unsigned long)mid,
      (unsigned long)atomic_load(&g_dcs_pstop_m_state[i]),
      (unsigned long)atomic_load(&g_dcs_pstop_m_sent[i]),
      (unsigned long)atomic_load(&g_dcs_pstop_m_replies[i]),
      (unsigned long)atomic_load(&g_dcs_pstop_m_send_fail[i]),
      (unsigned long)atomic_load(&g_dcs_pstop_m_rebonds[i]),
      (unsigned long)atomic_load(&g_dcs_pstop_m_rtt_ms[i]),
      (unsigned long)atomic_load(&g_dcs_pstop_m_hb_ms[i]),
      (unsigned long)atomic_load(&g_dcs_pstop_m_last_msg[i]),
      (unsigned long long)atomic_load(&g_dcs_pstop_m_last_reply_ms[i]),
      (unsigned long)((g_dcs.ml_handle != NULL) && cfg ? microlink_get_peer_rtt(g_dcs.ml_handle, mip, &wg_age, &wg_dir)
                                                       : 0u),
      (unsigned long)wg_age,
      wg_dir ? 1 : 0);
    CLAMP_N();
  }
  /* Machine-role bonded remotes (empty array on remotes). */
  n += snprintf(buf + n, cap - n, "],\"bonded_remotes\":[");
  CLAMP_N();
  {
    bool first = true;
    for (int i = 0; i < DCS_MACHN_MAX_REMOTES; i++) {
      uint32_t rid = (uint32_t)atomic_load(&g_dcs_machn_r_id[i]);
      if (rid == 0u) {
        continue;
      }
      uint32_t rip = (uint32_t)atomic_load(&g_dcs_machn_r_ip[i]);
      uint32_t wg_age2 = 0;
      bool wg_dir2 = false;
      uint32_t wg_rtt2 =
        (g_dcs.ml_handle != NULL) ? microlink_get_peer_rtt(g_dcs.ml_handle, rip, &wg_age2, &wg_dir2) : 0u;
      n += snprintf(
        buf + n,
        cap - n,
        "%s{\"id\":%lu,\"ip\":%lu,\"state\":%lu,\"stop_only\":%d,\"age_ms\":%lu,\"rtt_ms\":%lu,"
        "\"wg_rtt_ms\":%lu,\"wg_rtt_age_ms\":%lu,\"wg_direct\":%d}",
        first ? "" : ",",
        (unsigned long)rid,
        (unsigned long)rip,
        (unsigned long)atomic_load(&g_dcs_machn_r_state[i]),
        (int)atomic_load(&g_dcs_machn_r_stop_only[i]),
        (unsigned long)atomic_load(&g_dcs_machn_r_age_ms[i]),
        (unsigned long)atomic_load(&g_dcs_machn_r_rtt_ms[i]),
        (unsigned long)wg_rtt2,
        (unsigned long)wg_age2,
        wg_dir2 ? 1 : 0);
      CLAMP_N();
      first = false;
    }
  }
  /* Admission lists (machine-role): which 32-bit pstop ids may BOND. Both
     * empty => every remote admitted. Observable so config tooling and HIL can
     * confirm the active policy. Authority (re-arm) is NOT here: it is the
     * remote's own announced role. */
  n += snprintf(buf + n, cap - n, "],\"allowlist\":[");
  CLAMP_N();
  {
    uint32_t ids[DCS_MAX_LIST_IDS];
    int nids = dcs_list_get(DCS_LIST_ALLOW, ids);
    for (int i = 0; i < nids; i++) {
      n += snprintf(buf + n, cap - n, "%s%lu", (i != 0) ? "," : "", (unsigned long)ids[i]);
      CLAMP_N();
    }
    n += snprintf(buf + n, cap - n, "],\"denylist\":[");
    CLAMP_N();
    nids = dcs_list_get(DCS_LIST_DENY, ids);
    for (int i = 0; i < nids; i++) {
      n += snprintf(buf + n, cap - n, "%s%lu", (i != 0) ? "," : "", (unsigned long)ids[i]);
      CLAMP_N();
    }
  }
  /* Remote self-role: the role this device announces to machines (live —
     * changes apply on the next frame). Inert on machine-role builds. */
  n += snprintf(buf + n, cap - n, "],\"role\":\"%s\",", pstop_aux_role_str((pstop_aux_role_t)dcs_role_get()));
  CLAMP_N();
#ifndef DCS_PAGE_MACHINE
  /* Remote only, like the /api/pstop_clear_bonds_on_boot routes that set it. */
  n += snprintf(
    buf + n, cap - n, "\"clear_bonds_on_boot\":%s,", dcs_nvs_read_pstop_clear_bonds_on_boot() ? "true" : "false");
  CLAMP_N();
#endif
  n += snprintf(buf + n, cap - n, "\"tk0\":");
  CLAMP_N();
  n += emit_bucket(buf + n, cap - n, &snap.b[0]);
  CLAMP_N();
  n += snprintf(buf + n, cap - n, ",\"oth0\":%lu,\"tk1\":", (unsigned long)snap.b[0].other_pct);
  CLAMP_N();
  n += emit_bucket(buf + n, cap - n, &snap.b[1]);
  CLAMP_N();
  n += snprintf(buf + n, cap - n, ",\"oth1\":%lu,\"tks\":", (unsigned long)snap.b[1].other_pct);
  CLAMP_N();
  n += emit_bucket(buf + n, cap - n, &snap.b[2]);
  CLAMP_N();
  /* Sample uptime after reply timestamps so concurrent RX cannot put them
   * in the future. Older reply samples only overestimate their age. */
  n += snprintf(
    buf + n,
    cap - n,
    ",\"oths\":%lu,\"uptime_ms\":%llu}",
    (unsigned long)snap.b[2].other_pct,
    (unsigned long long)esp_timer_get_time() / 1000ULL);
  CLAMP_N();
#undef CLAMP_N

  (void)httpd_resp_set_type(req, "application/json");
  (void)httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t send_rc = httpd_resp_send(req, buf, n);
  free(buf);
  return send_rc;
}

/* === POST /api/derp ====================================================== */
static esp_err_t api_derp_toggle(httpd_req_t * req)
{
  bool now_paused = !microlink_is_derp_paused();
  microlink_pause_derp(now_paused);
  char buf[48];
  int n = snprintf(buf, sizeof(buf), "{\"ok\":true,\"paused\":%d}", now_paused ? 1 : 0);
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, n);
}

/* === POST /api/wg — REMOVED (410 Gone) ==================================== *
 * The runtime suspend/resume toggle did a bare vTaskSuspend on ml_wg_mgr from
 * the httpd task. ml_wg_mgr takes LOCK_TCPIP_CORE (wireguardif_periodic, the
 * netif shutdown path) and the peer-NVS flash mutex mid-loop; a suspend landing
 * inside such a window parks the task WITH the lock held, wedging every lwIP
 * user (httpd, DERP TLS, pstop UDP) until the task WDT panics the chip —
 * bench-proven 2026-08-09.
 *
 * Removed rather than rebuilt as a loop-top quiesce flag: the toggle was a
 * bench isolation hook with no production use, and equivalent SAFE controls
 * already exist — /api/ts_boot (persistent pause, applied at boot through
 * dcs_support_finalize's sequenced pause: DERP off first, 500 ms drain, THEN
 * suspend, when the task is provably idle at its loop top) and /api/derp (live
 * DERP TX pause). A quiesce flag would add a new cross-component API surface to
 * keep a hook the no-test-hooks-in-prod policy says shouldn't ship. The
 * remaining vTaskSuspend call sites are deliberate and stay: boot
 * (dcs_support_finalize, sequenced as above) and the pre-restart quiesce paths
 * (api_usb_enable_toggle + the esp_restart shutdown handler), where the chip is
 * about to reset regardless.
 *
 * The route stays registered so callers get an explicit 410 + pointer, not a
 * 404. The /state.json wg_paused field keeps working — it reports the
 * boot-path suspend state, which is all it could truthfully report before. */
static esp_err_t api_wg_toggle(httpd_req_t * req)
{
  (void)httpd_resp_set_status(req, "410 Gone");
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(
    req,
    "{\"ok\":false,\"error\":\"runtime WG suspend removed (task-WDT wedge risk: "
    "suspend could land while ml_wg_mgr held LOCK_TCPIP_CORE); use /api/ts_boot "
    "(persistent, safe boot-path pause) or /api/derp\"}");
}

/* === POST /api/wifi_tx_power?q=N ========================================= */
static esp_err_t api_wifi_tx_power(httpd_req_t * req)
{
  char query[64];
  char val[8];
  if (
    (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) ||
    (httpd_query_key_value(query, "q", val, sizeof(val)) != ESP_OK))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"missing ?q=N\"}");
  }
  int q = (int)strtol(val, NULL, 10);
  if ((q < 8) || (q > 84)) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"q must be 8..84 (0.25 dBm units)\"}");
  }
  /* Same WiFi-not-init NULL-deref guard as /state.json: never call esp_wifi_*
     * unless the driver is up (wired/idle path skips esp_wifi_init). */
  if (!dcs_wifi_is_enabled()) {
    (void)httpd_resp_set_status(req, "409 Conflict");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"WiFi not active (wired/idle) — tx power unavailable\"}");
  }
  esp_err_t err = esp_wifi_set_max_tx_power((int8_t)q);
  if (err != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"esp_wifi_set_max_tx_power failed\"}");
  }
  /* Persist so the override survives power loss; re-applied at WIFI_EVENT_STA_START
   * (dcs_wifi.c). Best-effort: a failed NVS write must not fail an applied change. */
  (void)dcs_nvs_write_wifi_tx_power((uint8_t)q);
  int8_t now_q = 0;
  (void)esp_wifi_get_max_tx_power(&now_q);
  char buf[48];
  int n = snprintf(buf, sizeof(buf), "{\"ok\":true,\"q\":%d}", now_q);
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, n);
}

/* === POST /api/derp_delay?ms=N =========================================== */
static esp_err_t api_derp_delay(httpd_req_t * req)
{
  char query[64];
  char val[8];
  if (
    (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) ||
    (httpd_query_key_value(query, "ms", val, sizeof(val)) != ESP_OK))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"missing ?ms=N\"}");
  }
  int ms = (int)strtol(val, NULL, 10);
  if (microlink_set_derp_loop_delay_ms(ms) != ESP_OK) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"ms must be 1..100\"}");
  }
  char buf[48];
  int n = snprintf(buf, sizeof(buf), "{\"ok\":true,\"ms\":%d}", microlink_get_derp_loop_delay_ms());
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, n);
}

/* === POST /api/pstop_peer?ip=A.B.C.D&port=N ============================== */
static esp_err_t api_pstop_peer(httpd_req_t * req)
{
  char query[96];
  char ipstr[20];
  char portstr[8];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"missing ?ip=A.B.C.D&port=N\"}");
  }
  /* ?clear=1 empties the legacy target (slot 0) — mirrors /api/pstop_peers'
   * clear semantics. Previously this handler demanded ip+port even to clear,
   * forcing the dummy-peer (127.0.0.1:1) workaround to unbond a remote. */
  if ((httpd_query_key_value(query, "clear", ipstr, sizeof(ipstr)) == ESP_OK) && (ipstr[0] == '1')) {
    esp_err_t r = dcs_pstop_set_peer_slot(0, false, 0, 0, 0);
    char resp[64];
    int n = snprintf(resp, sizeof(resp), "{\"ok\":%s,\"cleared\":true}", (r == ESP_OK) ? "true" : "false");
    if (r != ESP_OK) {
      (void)httpd_resp_set_status(req, "500 Internal Server Error");
    }
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, n);
  }
  if (
    (httpd_query_key_value(query, "ip", ipstr, sizeof(ipstr)) != ESP_OK) ||
    (httpd_query_key_value(query, "port", portstr, sizeof(portstr)) != ESP_OK))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"need both ip and port (or clear=1)\"}");
  }
  unsigned int a, b, c, d;
  if ((sscanf(ipstr, "%u.%u.%u.%u", &a, &b, &c, &d) != 4) || (a > 255U) || (b > 255U) || (c > 255U) || (d > 255U)) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"bad ip\"}");
  }
  int port = (int)strtol(portstr, NULL, 10);
  if ((port < 1) || (port > 65535)) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"bad port\"}");
  }
  uint32_t ip = ((uint32_t)a << 24) | ((uint32_t)b << 16) | ((uint32_t)c << 8) | (uint32_t)d;
  dcs_publish_pstop_peer(ip, (uint16_t)port); /* also persists to NVS */

  char resp[96];
  int n = snprintf(resp, sizeof(resp), "{\"ok\":true,\"ip\":\"%u.%u.%u.%u\",\"port\":%d}", a, b, c, d, port);
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, resp, n);
}

#ifndef DCS_PAGE_MACHINE /* remote only: registered in dcs_admin_pages_register() on remote builds */
static bool admin_required(httpd_req_t * req); /* defined with /api/admission below */

/* === /api/pstop_clear_bonds_on_boot — erase the machine peer table at boot ======= *
 *   GET  /api/pstop_clear_bonds_on_boot             -> {"ok":true,"clear_bonds_on_boot":false}
 *   POST /api/pstop_clear_bonds_on_boot?enable=0|1  persist; applies at the next boot.
 * GET is open, like the same flag in /state.json; POST is admin-authenticated.
 * Default off: the remote rebonds to its saved machines. */
static esp_err_t clear_on_boot_send(httpd_req_t * req)
{
  char buf[64];
  int len = snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":true,\"clear_bonds_on_boot\":%s}",
    dcs_nvs_read_pstop_clear_bonds_on_boot() ? "true" : "false");
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, len);
}

static esp_err_t api_pstop_clear_bonds_on_boot_get(httpd_req_t * req)
{
  return clear_on_boot_send(req);
}

static esp_err_t api_pstop_clear_bonds_on_boot_post(httpd_req_t * req)
{
  if (!admin_required(req)) {
    return ESP_OK;
  }
  (void)httpd_resp_set_type(req, "application/json");
  char query[32];
  char val[4];
  if (
    (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) ||
    (httpd_query_key_value(query, "enable", val, sizeof(val)) != ESP_OK) || (('0' != val[0]) && ('1' != val[0])) ||
    ('\0' != val[1]))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"need ?enable=0|1\"}");
  }
  if (ESP_OK != dcs_nvs_write_pstop_clear_bonds_on_boot('1' == val[0])) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"NVS write failed\"}");
  }
  return clear_on_boot_send(req);
}
#endif

/* === POST /api/pstop_peers?slot=N&ip=A.B.C.D&port=P[&id=HEX] ============== *
 * Multi-machine peer table. slot = 0..DCS_PSTOP_MAX_MACHINES-1; id is the
 * machine's device id (pstop_msg.receiver_id), default 0x01020304 to match
 * machine_app_runner's default machine_device_id. ?slot=N&clear=1 empties a
 * slot; ?slot=N&rebond=1 restarts that slot's bond (the only way out of the
 * REJECTED state after the machine answered UNBOND). Applies live (comparator
 * picks the change up within one tick) and persists to NVS. Slot 0 mirrors the
 * legacy /api/pstop_peer target. */
static esp_err_t api_pstop_peers(httpd_req_t * req)
{
  char query[128];
  char val[20];
  (void)httpd_resp_set_type(req, "application/json");
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(
      req, "{\"ok\":false,\"error\":\"missing ?slot=N&ip=A.B.C.D&port=P (or &clear=1 / &rebond=1)\"}");
  }
  if (httpd_query_key_value(query, "slot", val, sizeof(val)) != ESP_OK) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"missing slot\"}");
  }
  int slot = (int)strtol(val, NULL, 10);
  if ((slot < 0) || (slot >= DCS_PSTOP_MAX_MACHINES)) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"slot out of range\"}");
  }

  if ((httpd_query_key_value(query, "rebond", val, sizeof(val)) == ESP_OK) && (val[0] == '1')) {
    /* Manual rebond: the only way out of REJECTED (machine answered UNBOND). */
    dcs_pstop_request_rebond(slot);
    char resp[64];
    int n = snprintf(resp, sizeof(resp), "{\"ok\":true,\"slot\":%d,\"rebond\":true}", slot);
    return httpd_resp_send(req, resp, n);
  }

  if ((httpd_query_key_value(query, "clear", val, sizeof(val)) == ESP_OK) && (val[0] == '1')) {
    esp_err_t r = dcs_pstop_set_peer_slot(slot, false, 0, 0, 0);
    char resp[64];
    int n =
      snprintf(resp, sizeof(resp), "{\"ok\":%s,\"slot\":%d,\"cleared\":true}", (r == ESP_OK) ? "true" : "false", slot);
    if (r != ESP_OK) {
      (void)httpd_resp_set_status(req, "500 Internal Server Error");
    }
    return httpd_resp_send(req, resp, n);
  }

  char ipstr[20], portstr[8];
  if (
    (httpd_query_key_value(query, "ip", ipstr, sizeof(ipstr)) != ESP_OK) ||
    (httpd_query_key_value(query, "port", portstr, sizeof(portstr)) != ESP_OK))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"need ip and port (or clear=1)\"}");
  }
  unsigned int a, b, c, d;
  if ((sscanf(ipstr, "%u.%u.%u.%u", &a, &b, &c, &d) != 4) || (a > 255U) || (b > 255U) || (c > 255U) || (d > 255U)) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"bad ip\"}");
  }
  int port = (int)strtol(portstr, NULL, 10);
  if ((port < 1) || (port > 65535)) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"bad port\"}");
  }
  uint32_t machine_id = DCS_PSTOP_DEFAULT_MACHINE_ID;
  if (httpd_query_key_value(query, "id", val, sizeof(val)) == ESP_OK) {
    machine_id = (uint32_t)strtoul(val, NULL, 0); /* accepts 0x... hex */
    if (machine_id == 0u) {
      (void)httpd_resp_set_status(req, "400 Bad Request");
      return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"bad id\"}");
    }
  }

  uint32_t ip = ((uint32_t)a << 24) | ((uint32_t)b << 16) | ((uint32_t)c << 8) | (uint32_t)d;
  esp_err_t r = dcs_pstop_set_peer_slot(slot, true, ip, (uint16_t)port, machine_id);
  char resp[128];
  int n = snprintf(
    resp,
    sizeof(resp),
    "{\"ok\":%s,\"slot\":%d,\"ip\":\"%u.%u.%u.%u\",\"port\":%d,\"id\":%lu}",
    (r == ESP_OK) ? "true" : "false",
    slot,
    a,
    b,
    c,
    d,
    port,
    (unsigned long)machine_id);
  if (r != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
  }
  return httpd_resp_send(req, resp, n);
}

/* === POST /api/ts_boot =================================================== */
static esp_err_t api_ts_boot_toggle(httpd_req_t * req)
{
  bool new_state = !g_dcs.ts_boot_en;
  esp_err_t r = dcs_nvs_write_ts_boot_en(new_state);
  (void)httpd_resp_set_type(req, "application/json");
  if (r != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"NVS write failed\"}");
  }
  g_dcs.ts_boot_en = new_state;
  char buf[96];
  int n = snprintf(
    buf, sizeof(buf), "{\"ok\":true,\"ts_boot_en\":%d,\"message\":\"takes effect on next reboot\"}", new_state ? 1 : 0);
  return httpd_resp_send(req, buf, n);
}

/* === POST /api/usb_enable ================================================ */
static esp_err_t api_usb_enable_toggle(httpd_req_t * req)
{
  bool new_state = !g_dcs.usb_enabled;
  esp_err_t r = dcs_nvs_write_usb_enabled(new_state);
  (void)httpd_resp_set_type(req, "application/json");
  if (r != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"NVS write failed\"}");
  }
  char buf[96];
  int n = snprintf(
    buf, sizeof(buf), "{\"ok\":true,\"usb_enabled\":%d,\"message\":\"rebooting in 500 ms\"}", new_state ? 1 : 0);
  (void)httpd_resp_send(req, buf, n);

  /* v15.27: pre-restart quiesce. Pause DERP and suspend the WG manager
     * BEFORE the 500 ms delay so no Tailscale packet processing is in
     * flight when esp_restart() fires. Mitigates a rare race observed
     * once on the WiFi→USB transition where the chip panic-rebooted
     * during the 500 ms window (backtrace lost — no serial cable on
     * the test rig). Same applies to admin restart and the safety-
     * ladder auto-restart path via the shutdown hook registered in
     * dcs_support_init(). */
  microlink_pause_derp(true);
  if (g_dcs_wg_handle != NULL) {
    vTaskSuspend(g_dcs_wg_handle);
    atomic_store(&g_dcs_wg_paused, 1);
  }
  vTaskDelay(pdMS_TO_TICKS(500));
  esp_restart();
  return ESP_OK;
}

/* === GET /api/perf ====================================================== */
static esp_err_t page_perf(httpd_req_t * req)
{
  char q[32] = {0};
  int iters = 20;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    char v[8] = {0};
    if (httpd_query_key_value(q, "iters", v, sizeof(v)) == ESP_OK) {
      iters = atoi(v);
    }
  }
  char body[160];
  (void)microlink_perf_bench(iters, body, sizeof(body));
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, body);
}

/* === GET /api/last_log =================================================== */
/* GET /api/coredump — stream the raw coredump image from flash (task #57/#60:
 * full espcoredump decode without bench esptool access). 404 when none. The
 * image persists until the next crash, so this is idempotent and read-only. */
static esp_err_t api_coredump(httpd_req_t * req)
{
  /* A coredump is a raw RAM image — task stacks can hold WG/Noise/machine key
   * material — so this is admin-gated like enter_download/admission (review 🔴). */
  if (!ml_app_check_admin_auth(req)) {
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"pstop admin\"");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"admin auth required\"}");
  }
#if CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH
  size_t cd_addr = 0;
  size_t cd_size = 0;
  const esp_partition_t * cd_part =
    esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, NULL);
  if ((cd_part == NULL) || (esp_core_dump_image_get(&cd_addr, &cd_size) != ESP_OK) || (cd_size == 0u)) {
    (void)httpd_resp_set_status(req, "404 Not Found");
    return httpd_resp_sendstr(req, "no coredump in flash");
  }
  (void)httpd_resp_set_type(req, "application/octet-stream");
  char * buf = malloc(1024);
  if (buf == NULL) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "oom");
  }
  size_t off = 0;
  while (off < cd_size) {
    size_t n = ((cd_size - off) > 1024u) ? 1024u : (cd_size - off);
    if (esp_partition_read(cd_part, (cd_addr - cd_part->address) + off, buf, n) != ESP_OK) break;
    if (httpd_resp_send_chunk(req, buf, (ssize_t)n) != ESP_OK) break;
    off += n;
  }
  free(buf);
  return httpd_resp_send_chunk(req, NULL, 0);
#else
  (void)httpd_resp_set_status(req, "404 Not Found");
  return httpd_resp_sendstr(req, "coredump-to-flash not enabled");
#endif
}

static esp_err_t api_last_log(httpd_req_t * req)
{
  (void)httpd_resp_set_type(req, "text/plain");
  if (!panic_log_has_snapshot()) {
    return httpd_resp_sendstr(req, "");
  }
  /* Copy the FULL retained ring. A 4096-byte prefix discarded the newest
   * ~3 KiB, including the panic banner/backtrace we need after a reset.
   * HTTP-only scratch belongs in PSRAM, like the boot snapshot itself. */
  size_t cap = PANIC_LOG_BUF_SIZE + 1u;
  char * buf = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!buf) {
    /* Fragmented PSRAM: degrade to the old truncated export rather than fail
     * (same fallback every other PSRAM alloc in this file takes). */
    cap = 4096u;
    buf = malloc(cap);
  }
  if (!buf) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "malloc failed");
  }
  size_t n = panic_log_copy_snapshot(buf, cap);
  esp_err_t r = httpd_resp_send(req, buf, n);
  free(buf);
  return r;
}

/* === POST /api/iface/{eth,wifi,usb} — toggle an interface up/down ========= *
 * Live control for testing failover and (for WiFi) on-demand bring-up. Each
 * flips the interface's driver; dcs_net_supervisor then re-picks the highest-
 * priority usable netif on its next 1 Hz tick. */
static esp_err_t iface_toggle_reply(httpd_req_t * req, esp_err_t r, bool now_on)
{
  char buf[80];
  int n = snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":%s,\"enabled\":%d,\"err\":\"%s\"}",
    (r == ESP_OK) ? "true" : "false",
    now_on ? 1 : 0,
    esp_err_to_name(r));
  (void)httpd_resp_set_type(req, "application/json");
  if (r != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
  }
  return httpd_resp_send(req, buf, n);
}

static esp_err_t api_iface_eth(httpd_req_t * req)
{
  bool on = !dcs_eth_is_enabled();
  esp_err_t r = dcs_eth_set_enabled(on);
  return iface_toggle_reply(req, r, (r == ESP_OK) ? on : dcs_eth_is_enabled());
}

static esp_err_t api_iface_wifi(httpd_req_t * req)
{
  bool on = !dcs_wifi_is_enabled();
  esp_err_t r = dcs_wifi_set_enabled(on);
  return iface_toggle_reply(req, r, (r == ESP_OK) ? on : dcs_wifi_is_enabled());
}

static esp_err_t api_iface_usb(httpd_req_t * req)
{
  bool on = !dcs_usb_is_enabled();
  esp_err_t r = dcs_usb_set_enabled(on);
  /* Report the ACTUAL resulting state on failure, matching the eth/wifi
     * twins — the reply must not claim a state change that didn't happen. */
  return iface_toggle_reply(req, r, (r == ESP_OK) ? on : dcs_usb_is_enabled());
}

/* === POST /api/pstop_num?n=N — set the USB "PSTOPxx" unit number (0=auto). === *
 * Persisted in NVS; takes effect on the next reboot / USB re-enumerate, since
 * the USB descriptor is fixed at TinyUSB install. */
/* === POST /api/enter_download?confirm=1 ==================================
 * Headless recovery: hand the USB port to USB-Serial-JTAG so a host can reset
 * the chip into download mode and reflash it (bootloader, partition table,
 * app) without BOOT+RST access. The unit is offline until flashed, or until it
 * restarts itself after 60 s — hence admin auth and ?confirm=1. */
static esp_err_t api_enter_download(httpd_req_t * req)
{
  if (!ml_app_check_admin_auth(req)) {
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"pstop admin\"");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"admin auth required\"}");
  }
  char query[24], c[4] = {0};
  if (
    httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
    httpd_query_key_value(query, "confirm", c, sizeof(c)) != ESP_OK || strcmp(c, "1") != 0)
  {
    httpd_resp_set_status(req, "400 Bad Request");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(
      req,
      "{\"ok\":false,\"error\":\"needs ?confirm=1 — hands USB to a flasher, "
      "device offline until flashed or 60 s pass\"}");
  }
  ESP_LOGW(TAG, "ENTER DOWNLOAD MODE requested — USB handed to USB-Serial-JTAG for 60 s");
  httpd_resp_set_type(req, "application/json");
  (void)httpd_resp_sendstr(
    req, "{\"ok\":true,\"message\":\"USB handed to USB-Serial-JTAG; reset into download mode within 60 s.\"}");
  vTaskDelay(pdMS_TO_TICKS(200)); /* let the response flush */
  /* The host resets into download mode (esptool --before default-reset). That core reset keeps
   * the RTC WDT disabled; a system reset would re-arm its ~9 s flash-boot timeout, which Secure
   * Download Mode stops esptool from disabling. */
  ml_dev_tether_handover_to_usb_serial_jtag();
  vTaskDelay(pdMS_TO_TICKS(60000));
  ESP_LOGW(TAG, "no host took over USB-Serial-JTAG; restarting");
  esp_restart();
  return ESP_OK; /* not reached */
}

static esp_err_t api_pstop_num(httpd_req_t * req)
{
  char query[48], val[8];
  if (
    (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) ||
    (httpd_query_key_value(query, "n", val, sizeof(val)) != ESP_OK))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"missing ?n=0..99\"}");
  }
  int n = (int)strtol(val, NULL, 10);
  if ((n < 0) || (n > 99)) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"n must be 0..99 (0=auto)\"}");
  }
  esp_err_t r = dcs_nvs_write_pstop_unit_num((uint8_t)n);
  char buf[112];
  int len = snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":%s,\"pstop_num\":%d,\"note\":\"effective on next reboot\"}",
    (r == ESP_OK) ? "true" : "false",
    n);
  (void)httpd_resp_set_type(req, "application/json");
  if (r != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
  }
  return httpd_resp_send(req, buf, len);
}

/* === POST /api/ring_offset?n=0..15 ======================================== *
 * Set which PHYSICAL ring pixel is "LED 1" — the ring can be installed in any
 * of 16 rotations, so this is per-device. Applies immediately (next repaint)
 * and persists to NVS; survives reboots and firmware updates. Pair with
 * /api/ring_led1 to dial the value in visually during provisioning. */
static esp_err_t api_ring_offset(httpd_req_t * req)
{
  char query[48], val[8];
  if (
    (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) ||
    (httpd_query_key_value(query, "n", val, sizeof(val)) != ESP_OK))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"missing ?n=0..15\"}");
  }
  int n = (int)strtol(val, NULL, 10);
  if ((n < 0) || (n > 15)) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"n must be 0..15\"}");
  }
  esp_err_t r = dcs_nvs_write_ring_offset((uint8_t)n);
  if (r == ESP_OK) {
    dcs_pstop_ring_set_offset((uint8_t)n); /* live, next repaint */
  }
  char buf[80];
  int len = snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":%s,\"ring_offset\":%d}",
    (r == ESP_OK) ? "true" : "false",
    (int)dcs_pstop_ring_get_offset());
  (void)httpd_resp_set_type(req, "application/json");
  if (r != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
  }
  return httpd_resp_send(req, buf, len);
}

/* === POST /api/led_brightness?pct=0..100 ================================== *
 * Master LED brightness: a single 0..100% scale applied to ALL ring output.
 * Applies immediately (next repaint) and persists to NVS; survives reboots and
 * firmware updates. Absent key -> DCS_LED_BRIGHTNESS_DEFAULT. */
static esp_err_t api_led_brightness(httpd_req_t * req)
{
  char query[48], val[8];
  if (
    (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) ||
    (httpd_query_key_value(query, "pct", val, sizeof(val)) != ESP_OK))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"missing ?pct=0..100\"}");
  }
  int pct = (int)strtol(val, NULL, 10);
  if ((pct < 0) || (pct > 100)) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"pct must be 0..100 (values below 10 floor to 10)\"}");
  }
  pct = dcs_led_brightness_floor((uint8_t)pct); /* floor, not reject: response reports the effective value */
  esp_err_t r = dcs_nvs_write_led_brightness((uint8_t)pct);
  if (r == ESP_OK) {
    dcs_pstop_ring_set_brightness((uint8_t)pct); /* live, next repaint */
  }
  char buf[80];
  int len = snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":%s,\"led_brightness\":%d}",
    (r == ESP_OK) ? "true" : "false",
    (int)dcs_pstop_ring_get_brightness());
  (void)httpd_resp_set_type(req, "application/json");
  if (r != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
  }
  return httpd_resp_send(req, buf, len);
}

/* === POST /api/ring_led1?on=0|1 =========================================== *
 * Locate mode: only LED 1 lit, white — shows where the current ring_offset
 * puts LED 1 so an installer can verify/adjust it. Overrides the state
 * colours; auto-expires (DCS_RING_LOCATE_TIMEOUT_MS) so a forgotten locate
 * can't mask STOP/OK indefinitely. */
static esp_err_t api_ring_led1(httpd_req_t * req)
{
  char query[24], val[4];
  if (
    (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) ||
    (httpd_query_key_value(query, "on", val, sizeof(val)) != ESP_OK) ||
    ((strcmp(val, "0") != 0) && (strcmp(val, "1") != 0)))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    (void)httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"missing ?on=0|1\"}");
  }
  bool on = (val[0] == '1');
  dcs_pstop_ring_locate(on);
  char buf[112];
  int len = snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":true,\"ring_led1\":%d,\"ring_offset\":%d,"
    "\"timeout_ms\":%lu}",
    on ? 1 : 0,
    (int)dcs_pstop_ring_get_offset(),
    on ? (unsigned long)DCS_RING_LOCATE_TIMEOUT_MS : 0UL);
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, len);
}

/* === /api/admission — machine-role admission lists (OPTIONAL) ============= *
 * Admission decides only whether a remote may BOND. Re-arm authority is the
 * remote's own announced role (common/pstop_aux_channel.h) and is not gated
 * here. Both lists empty (blank NVS) => every remote is admitted. A non-empty
 * allowlist admits only listed ids ("paranoid" mode); the denylist always
 * refuses listed ids and wins over the allowlist. A refused BOND is answered
 * with UNBOND. Admin-authenticated (same Basic-auth as /admin).
 *
 *   GET  /api/admission                -> {"ok":true,"allowlist":[..],"denylist":[..],"pinlist":[..]}
 *   POST /api/admission?allow=<id>     add to allowlist   (hex 0x.. or dec)
 *   POST /api/admission?unallow=<id>   remove from allowlist
 *   POST /api/admission?deny=<id>      add to denylist
 *   POST /api/admission?undeny=<id>    remove from denylist
 *   POST /api/admission?pin=<id>       keep this remote's WG peer across netmap trims (no admission effect)
 *   POST /api/admission?unpin=<id>     remove from the pin list
 *
 * Applies live to the RAM cache AND persists to NVS. pstop_c re-runs admission
 * on EVERY frame, so denying an already-bonded remote evicts it on its next
 * heartbeat (it gets UNBOND and parks as REJECTED); the machine then STOPs via
 * liveness. Adding to the allowlist admits on the remote's next BOND. */
static bool admin_required(httpd_req_t * req)
{
  if (ml_app_check_admin_auth(req)) {
    return true;
  }
  (void)httpd_resp_set_status(req, "401 Unauthorized");
  (void)httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"pstop admin\"");
  (void)httpd_resp_set_type(req, "application/json");
  (void)httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"admin auth required\"}");
  return false;
}

static int admission_emit_list(char * buf, size_t cap, dcs_list_t which)
{
  uint32_t ids[DCS_MAX_LIST_IDS];
  int n = dcs_list_get(which, ids);
  int len = 0;
  for (int i = 0; (i < n) && ((size_t)len < cap); i++) {
    len += snprintf(buf + len, cap - (size_t)len, "%s%lu", (i != 0) ? "," : "", (unsigned long)ids[i]);
  }
  return len;
}

static esp_err_t admission_send(httpd_req_t * req)
{
  /* {"ok":true,"allowlist":[...],"denylist":[...],"pinlist":[...]} — 3 * 16 * 11 digits + commas */
  char buf[100 + (3 * DCS_MAX_LIST_IDS * 12)];
  int len = snprintf(buf, sizeof(buf), "{\"ok\":true,\"allowlist\":[");
  len += admission_emit_list(buf + len, sizeof(buf) - (size_t)len, DCS_LIST_ALLOW);
  if (len < (int)sizeof(buf)) {
    len += snprintf(buf + len, sizeof(buf) - (size_t)len, "],\"denylist\":[");
  }
  if (len < (int)sizeof(buf)) {
    len += admission_emit_list(buf + len, sizeof(buf) - (size_t)len, DCS_LIST_DENY);
  }
  if (len < (int)sizeof(buf)) {
    len += snprintf(buf + len, sizeof(buf) - (size_t)len, "],\"pinlist\":[");
  }
  if (len < (int)sizeof(buf)) {
    len += admission_emit_list(buf + len, sizeof(buf) - (size_t)len, DCS_LIST_PIN);
  }
  if (len < (int)sizeof(buf)) {
    len += snprintf(buf + len, sizeof(buf) - (size_t)len, "]}");
  }
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, len);
}

static esp_err_t api_admission_get(httpd_req_t * req)
{
  if (!admin_required(req)) {
    return ESP_OK;
  }
  return admission_send(req);
}

static esp_err_t api_admission_post(httpd_req_t * req)
{
  if (!admin_required(req)) {
    return ESP_OK;
  }
  char query[64], val[20];
  (void)httpd_resp_set_type(req, "application/json");
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"need ?allow=|unallow=|deny=|undeny=|pin=|unpin=<id>\"}");
  }

  static const struct
  {
    const char * key;
    dcs_list_t which;
    bool adding;
  } kOps[] = {
    {"allow", DCS_LIST_ALLOW, true},
    {"unallow", DCS_LIST_ALLOW, false},
    {"deny", DCS_LIST_DENY, true},
    {"undeny", DCS_LIST_DENY, false},
    {"pin", DCS_LIST_PIN, true},
    {"unpin", DCS_LIST_PIN, false},
  };

  int op = -1;
  for (int i = 0; i < (int)(sizeof(kOps) / sizeof(kOps[0])); i++) {
    if (httpd_query_key_value(query, kOps[i].key, val, sizeof(val)) == ESP_OK) {
      op = i;
      break;
    }
  }
  if (op < 0) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"need ?allow=|unallow=|deny=|undeny=|pin=|unpin=<id>\"}");
  }
  uint32_t id = (uint32_t)strtoul(val, NULL, 0); /* 0x.. hex or decimal */
  if (id == 0u) {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"bad id (nonzero 32-bit pstop id)\"}");
  }
  esp_err_t r = kOps[op].adding ? dcs_list_add(kOps[op].which, id) : dcs_list_del(kOps[op].which, id);
  if (r == ESP_ERR_NO_MEM) {
    (void)httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"list full\"}");
  }
  if (r != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"NVS write failed\"}");
  }
  return admission_send(req);
}

#ifndef DCS_PAGE_MACHINE
/* Remote self-role config: this remote announces stop-only vs operator in every
 * pstop frame (see common/pstop_aux_channel.h). The REMOTE alone owns its role;
 * the machine honours whatever is announced. Applies live: the next frame
 * carries the new role and the machine re-reads it per frame, so an armed
 * machine keeps running but refuses the next re-arm once every bonded remote
 * announces stop-only.
 *   GET  /api/role                            -> {"ok":true,"role":"stop_only"}
 *   POST /api/role?role=stop_only|operator    persist + apply (no reboot). */
static esp_err_t role_send(httpd_req_t * req, bool ok)
{
  char buf[64];
  int len = snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":%s,\"role\":\"%s\"}",
    ok ? "true" : "false",
    pstop_aux_role_str((pstop_aux_role_t)dcs_role_get()));
  (void)httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, len);
}

static esp_err_t api_role_get(httpd_req_t * req)
{
  if (!admin_required(req)) {
    return ESP_OK;
  }
  return role_send(req, true);
}

static esp_err_t api_role_post(httpd_req_t * req)
{
  if (!admin_required(req)) {
    return ESP_OK;
  }
  (void)httpd_resp_set_type(req, "application/json");
  char query[48], val[16];
  if (
    (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) ||
    (httpd_query_key_value(query, "role", val, sizeof(val)) != ESP_OK))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"need ?role=stop_only|operator\"}");
  }
  uint8_t role;
  if (strcmp(val, "operator") == 0) {
    role = PSTOP_AUX_ROLE_OPERATOR;
  } else if (strcmp(val, "stop_only") == 0) {
    role = PSTOP_AUX_ROLE_STOP_ONLY;
  } else {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"role must be stop_only or operator\"}");
  }
  if (dcs_role_set(role) != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"NVS write failed\"}");
  }
  char resp[112];
  int len = snprintf(
    resp,
    sizeof(resp),
    "{\"ok\":true,\"role\":\"%s\",\"message\":\"applied\"}",
    pstop_aux_role_str((pstop_aux_role_t)role));
  return httpd_resp_send(req, resp, len);
}
#endif

/* === GET /api/health, POST /api/health/reset ================================
 * Lifetime wear counters + the process-wide warning board (dcs_health.h).
 * GET is unauthenticated like /state.json; reset is admin-gated because it
 * destroys retirement evidence. */
static esp_err_t api_health_get(httpd_req_t * req)
{
  /* PSRAM first, internal as fallback: same rule as page_state — the internal
   * heap runs tight on this build and this route is unauthenticated. */
  dcs_health_snapshot_t * snap = heap_caps_calloc(1, sizeof(*snap), MALLOC_CAP_SPIRAM);
  if (snap == NULL) snap = calloc(1, sizeof(*snap));
  if (snap == NULL) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"oom\"}");
  }
  dcs_health_get_snapshot(snap);

  enum
  {
    CAP = 512 + (DCS_HEALTH_MAX_WARNINGS * (DCS_HEALTH_SRC_LEN + DCS_HEALTH_MSG_LEN + 80))
  };

  char * buf = heap_caps_malloc(CAP, MALLOC_CAP_SPIRAM);
  if (buf == NULL) buf = malloc(CAP);
  if (buf == NULL) {
    free(snap);
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"oom\"}");
  }
  const dcs_health_counters_t * c = &snap->counters;
  int n = snprintf(
    buf,
    CAP,
    "{\"ok\":true,\"level\":%d,"
#ifndef DCS_PAGE_MACHINE
    "\"presses\":%lu,\"mismatch_events\":%lu,\"button_swaps\":%u,"
    "\"button_rated_ops\":%lu,\"button_wear_pct\":%lu,"
#endif
    "\"uptime_s\":%lu,\"boots\":%lu,\"flashes\":%lu,\"otas\":%lu,"
    "\"fw_sha\":\"%02x%02x%02x%02x%02x%02x%02x%02x\","
    "\"nvs_flushes\":%lu,\"nvs_flush_fails\":%lu,\"last_flush_age_s\":%lu,"
    "\"dropped\":%lu,\"warnings\":[",
    (int)snap->level,
#ifndef DCS_PAGE_MACHINE
    (unsigned long)c->presses,
    (unsigned long)c->mismatch_events,
    (unsigned)c->button_swaps,
    (unsigned long)snap->button_rated_ops,
    (unsigned long)snap->button_wear_pct,
#endif
    (unsigned long)c->uptime_s,
    (unsigned long)c->boots,
    (unsigned long)c->flashes,
    (unsigned long)c->otas,
    c->fw_sha[0],
    c->fw_sha[1],
    c->fw_sha[2],
    c->fw_sha[3],
    c->fw_sha[4],
    c->fw_sha[5],
    c->fw_sha[6],
    c->fw_sha[7],
    (unsigned long)snap->nvs_flushes,
    (unsigned long)snap->nvs_flush_fails,
    (unsigned long)snap->last_flush_age_s,
    (unsigned long)snap->dropped);
  if (n < 0) {
    n = 0;
  } else if (n > (CAP - 1)) {
    n = CAP - 1;
  }
  uint64_t now = (uint64_t)esp_timer_get_time() / 1000ULL;
  for (int i = 0; (i < snap->n_warnings) && (n < (CAP - 1)); i++) {
    const dcs_health_warning_t * w = &snap->warnings[i];
    /* src/msg are firmware-authored ASCII (no quotes); no escaping needed. */
    n += snprintf(
      buf + n,
      (size_t)(CAP - n),
      "%s{\"src\":\"%s\",\"level\":%d,\"msg\":\"%s\",\"count\":%lu,\"age_s\":%lu}",
      (i != 0) ? "," : "",
      w->src,
      (int)w->level,
      w->msg,
      (unsigned long)w->count,
      (unsigned long)((now > w->first_ms) ? ((now - w->first_ms) / 1000ULL) : 0ULL));
    if (n > (CAP - 1)) {
      n = CAP - 1;
    }
  }
  if (n < (CAP - 3)) {
    n += snprintf(buf + n, (size_t)(CAP - n), "]}");
  }
  free(snap);
  (void)httpd_resp_set_type(req, "application/json");
  (void)httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t r = httpd_resp_send(req, buf, n);
  free(buf);
  return r;
}

static esp_err_t api_health_reset(httpd_req_t * req)
{
  if (!admin_required(req)) {
    return ESP_OK;
  }
  (void)httpd_resp_set_type(req, "application/json");
  char query[48], what[12], confirm[4];
  if (
    (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) ||
    (httpd_query_key_value(query, "what", what, sizeof(what)) != ESP_OK) ||
    (httpd_query_key_value(query, "confirm", confirm, sizeof(confirm)) != ESP_OK) || (strcmp(confirm, "1") != 0))
  {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"need ?what=button|all&confirm=1\"}");
  }
  esp_err_t r;
  if (strcmp(what, "button") == 0) {
    r = dcs_health_reset_button();
  } else if (strcmp(what, "all") == 0) {
    r = dcs_health_reset_all();
  } else {
    (void)httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"what must be button or all\"}");
  }
  if (r != ESP_OK) {
    (void)httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"NVS write failed\"}");
  }
  return api_health_get(req);
}

/* === Public registration =================================================== */
void dcs_admin_pages_register(ml_app_t * app)
{
  if (!app) {
    ESP_LOGE(TAG, "dcs_admin_pages_register: app is NULL");
    return;
  }
  (void)ml_app_add_page(app, "/", HTTP_GET, page_index);
  (void)ml_app_add_page(app, "/state.json", HTTP_GET, page_state);
  (void)ml_app_add_page(app, "/api/perf", HTTP_GET, page_perf);
  (void)ml_app_add_page(app, "/api/derp", HTTP_POST, api_derp_toggle);
  (void)ml_app_add_page(app, "/api/derp_delay", HTTP_POST, api_derp_delay);
  (void)ml_app_add_page(app, "/api/wg", HTTP_POST, api_wg_toggle);
  (void)ml_app_add_page(app, "/api/wifi_tx_power", HTTP_POST, api_wifi_tx_power);
  (void)ml_app_add_page(app, "/api/usb_enable", HTTP_POST, api_usb_enable_toggle);
  (void)ml_app_add_page(app, "/api/ts_boot", HTTP_POST, api_ts_boot_toggle);
  (void)ml_app_add_page(app, "/api/pstop_peer", HTTP_POST, api_pstop_peer);
  (void)ml_app_add_page(app, "/api/pstop_peers", HTTP_POST, api_pstop_peers);
#ifndef DCS_PAGE_MACHINE
  (void)ml_app_add_page(app, "/api/pstop_clear_bonds_on_boot", HTTP_GET, api_pstop_clear_bonds_on_boot_get);
  (void)ml_app_add_page(app, "/api/pstop_clear_bonds_on_boot", HTTP_POST, api_pstop_clear_bonds_on_boot_post);
#endif
  (void)ml_app_add_page(app, "/api/last_log", HTTP_GET, api_last_log);
  (void)ml_app_add_page(app, "/api/coredump", HTTP_GET, api_coredump);
  (void)ml_app_add_page(app, "/api/iface/eth", HTTP_POST, api_iface_eth);
  (void)ml_app_add_page(app, "/api/iface/wifi", HTTP_POST, api_iface_wifi);
  (void)ml_app_add_page(app, "/api/iface/usb", HTTP_POST, api_iface_usb);
  (void)ml_app_add_page(app, "/api/pstop_num", HTTP_POST, api_pstop_num);
  (void)ml_app_add_page(app, "/api/ring_offset", HTTP_POST, api_ring_offset);
  (void)ml_app_add_page(app, "/api/led_brightness", HTTP_POST, api_led_brightness);
  (void)ml_app_add_page(app, "/api/ring_led1", HTTP_POST, api_ring_led1);
  (void)ml_app_add_page(app, "/api/enter_download", HTTP_POST, api_enter_download);
  (void)ml_app_add_page(app, "/api/admission", HTTP_GET, api_admission_get);
  (void)ml_app_add_page(app, "/api/admission", HTTP_POST, api_admission_post);
  (void)ml_app_add_page(app, "/api/health", HTTP_GET, api_health_get);
  (void)ml_app_add_page(app, "/api/health/reset", HTTP_POST, api_health_reset);
#ifndef DCS_PAGE_MACHINE
  (void)ml_app_add_page(app, "/api/role", HTTP_GET, api_role_get);
  (void)ml_app_add_page(app, "/api/role", HTTP_POST, api_role_post);
#endif
}
