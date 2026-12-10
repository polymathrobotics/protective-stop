// SPDX-FileCopyrightText: 2026 Polymath Robotics
// SPDX-License-Identifier: Apache-2.0
//
// Host regression tests for the persisted machine peer table: reads that fail, boot-time clearing, and saves that
// must keep saved machines RAM does not hold.

#include <stdio.h>
#include <string.h>

#include "dcs_internal.h"
#include "nvs.h"

#define MAX_KEYS 16
#define MAX_VAL 64

typedef struct
{
  char key[16];
  uint8_t val[MAX_VAL];
  size_t len;
  int used;
} fake_entry_t;

static fake_entry_t g_store[MAX_KEYS];
static int g_ops;  // successful-or-failed mutating calls so far
static int g_fail_at = -1;  // 0-based mutating op index that fails; -1 = never
static bool g_fail_all;  // every mutating op fails
static esp_err_t g_get_blob_err = ESP_OK;  // returned by nvs_get_blob when set
static esp_err_t g_get_u8_err = ESP_OK;  // returned by nvs_get_u8 when set
static void (*g_on_get_u8)(void);  // runs inside nvs_get_u8, i.e. mid-read

atomic_uint_fast64_t g_dcs_nvs_write;
atomic_uint_fast32_t g_dcs_nvs_write_max;

static fake_entry_t * find(const char * k)
{
  for (int i = 0; i < MAX_KEYS; i++) {
    if (g_store[i].used && 0 == strcmp(g_store[i].key, k)) return &g_store[i];
  }
  return NULL;
}

static esp_err_t put(const char * k, const void * v, size_t len)
{
  if (g_ops++ == g_fail_at || g_fail_all) return ESP_FAIL;
  fake_entry_t * e = find(k);
  for (int i = 0; NULL == e && i < MAX_KEYS; i++) {
    if (!g_store[i].used) e = &g_store[i];
  }
  e->used = 1;
  snprintf(e->key, sizeof(e->key), "%s", k);
  memcpy(e->val, v, len);
  e->len = len;
  return ESP_OK;
}

static esp_err_t get(const char * k, void * v, size_t len)
{
  fake_entry_t * e = find(k);
  if (NULL == e) return ESP_ERR_NVS_NOT_FOUND;
  memcpy(v, e->val, len < e->len ? len : e->len);
  return ESP_OK;
}

esp_err_t nvs_open(const char * ns, nvs_open_mode_t mode, nvs_handle_t * h)
{
  (void)ns;
  (void)mode;
  *h = 1;
  return ESP_OK;
}

void nvs_close(nvs_handle_t h)
{
  (void)h;
}

esp_err_t nvs_commit(nvs_handle_t h)
{
  (void)h;
  return ESP_OK;
}

esp_err_t nvs_erase_key(nvs_handle_t h, const char * key)
{
  (void)h;
  if (g_ops++ == g_fail_at || g_fail_all) return ESP_FAIL;
  fake_entry_t * e = find(key);
  if (NULL == e) return ESP_ERR_NVS_NOT_FOUND;
  e->used = 0;
  return ESP_OK;
}

esp_err_t nvs_set_u8(nvs_handle_t h, const char * k, uint8_t v)
{
  (void)h;
  return put(k, &v, sizeof(v));
}

esp_err_t nvs_set_u16(nvs_handle_t h, const char * k, uint16_t v)
{
  (void)h;
  return put(k, &v, sizeof(v));
}

esp_err_t nvs_set_u32(nvs_handle_t h, const char * k, uint32_t v)
{
  (void)h;
  return put(k, &v, sizeof(v));
}

esp_err_t nvs_set_blob(nvs_handle_t h, const char * k, const void * v, size_t len)
{
  (void)h;
  return put(k, v, len);
}

esp_err_t nvs_get_u8(nvs_handle_t h, const char * k, uint8_t * v)
{
  (void)h;
  esp_err_t r = get(k, v, sizeof(*v));
  if (NULL != g_on_get_u8) g_on_get_u8();
  return (ESP_OK != g_get_u8_err) ? g_get_u8_err : r;
}

esp_err_t nvs_get_u16(nvs_handle_t h, const char * k, uint16_t * v)
{
  (void)h;
  return get(k, v, sizeof(*v));
}

esp_err_t nvs_get_u32(nvs_handle_t h, const char * k, uint32_t * v)
{
  (void)h;
  return get(k, v, sizeof(*v));
}

esp_err_t nvs_get_blob(nvs_handle_t h, const char * k, void * v, size_t * len)
{
  (void)h;
  if (ESP_OK != g_get_blob_err) return g_get_blob_err;
  fake_entry_t * e = find(k);
  if (NULL == e) return ESP_ERR_NVS_NOT_FOUND;
  if (NULL != v) memcpy(v, e->val, e->len < *len ? e->len : *len);
  *len = e->len;
  return ESP_OK;
}

static int g_checks = 0;
static int g_fails = 0;
#define CHECK(cond, what)             \
  do {                                \
    g_checks++;                       \
    if (!(cond)) {                    \
      g_fails++;                      \
      printf("  FAIL: %s\n", (what)); \
    }                                 \
  } while (0)

static void write_clear_bonds_on(void)
{
  g_on_get_u8 = NULL;
  (void)dcs_nvs_write_pstop_clear_bonds_on_boot(true);
}

static int configured_count(void)
{
  dcs_pstop_peer_rec_t recs[DCS_PSTOP_MAX_MACHINES];
  dcs_nvs_read_pstop_peers(recs);
  int n = 0;
  for (int i = 0; i < DCS_PSTOP_MAX_MACHINES; i++) n += recs[i].configured ? 1 : 0;
  return n;
}

/// True when slot 0 is the seeded machine, not a legacy-migrated copy.
static bool slot0_is_original(void)
{
  dcs_pstop_peer_rec_t recs[DCS_PSTOP_MAX_MACHINES];
  dcs_nvs_read_pstop_peers(recs);
  return recs[0].configured && 0x0A000001u == recs[0].ip && 4242 == recs[0].port && 7 == recs[0].machine_id;
}

static void seed_one_machine(void)
{
  memset(g_store, 0, sizeof(g_store));
  g_ops = 0;
  g_fail_at = -1;
  dcs_pstop_peer_rec_t recs[DCS_PSTOP_MAX_MACHINES] = {0};
  recs[0].configured = true;
  recs[0].ip = 0x0A000001u;
  recs[0].port = 4242;
  recs[0].machine_id = 7;
  (void)dcs_nvs_write_pstop_peers(recs);
  g_ops = 0;
}

static void fill_machine(dcs_pstop_peer_rec_t * rec, int i)
{
  rec->configured = true;
  rec->ip = 0x0A000001u + (uint32_t)i;
  rec->port = (uint16_t)(5000 + i);
  rec->machine_id = 10u + (uint32_t)i;
}

static bool is_machine(const dcs_pstop_peer_rec_t * rec, int i)
{
  return rec->configured && (0x0A000001u + (uint32_t)i) == rec->ip && (5000 + i) == rec->port &&
         (10u + (uint32_t)i) == rec->machine_id;
}

/// Reset the fake NVS and persist machine i in each slot whose bit is set in @p mask.
static void seed_slots(uint32_t mask)
{
  memset(g_store, 0, sizeof(g_store));
  g_fail_at = -1;
  g_fail_all = false;
  g_get_blob_err = ESP_OK;
  dcs_pstop_peer_rec_t recs[DCS_PSTOP_MAX_MACHINES] = {0};
  for (int i = 0; i < DCS_PSTOP_MAX_MACHINES; i++) {
    if (0u != (mask & (1u << i))) fill_machine(&recs[i], i);
  }
  (void)dcs_nvs_write_pstop_peers(recs);
  g_ops = 0;
}

/// Pack machine i (or an empty slot) the way g_dcs_pstop_slot_ep/_id hold it.
static void ram_slot(uint64_t ram_ep[], uint32_t ram_id[], int i, bool configured)
{
  ram_ep[i] =
    configured ? (PSTOP_EP_CONFIGURED | ((uint64_t)(0x0A000001u + (uint32_t)i) << 16) | (uint64_t)(5000 + i)) : 0ULL;
  ram_id[i] = configured ? 10u + (uint32_t)i : 0u;
}

static void read_nvs(dcs_pstop_peer_rec_t recs[DCS_PSTOP_MAX_MACHINES])
{
  const esp_err_t saved = g_get_blob_err;
  g_get_blob_err = ESP_OK;
  (void)dcs_nvs_read_pstop_peers(recs);
  g_get_blob_err = saved;
}

int main(void)
{
  // An unreadable flag reports off without filling the cache; the race check below needs the cache still unloaded.
  g_get_u8_err = ESP_FAIL;
  CHECK(!dcs_nvs_read_pstop_clear_bonds_on_boot(), "unreadable flag reads as off");
  g_get_u8_err = ESP_OK;

  // First read of the clear-bonds flag races a write that lands during the flash read (flash still says off).
  g_on_get_u8 = write_clear_bonds_on;
  (void)dcs_nvs_read_pstop_clear_bonds_on_boot();
  CHECK(dcs_nvs_read_pstop_clear_bonds_on_boot(), "cached read reports the value written during the first read");

  seed_one_machine();
  CHECK(1 == configured_count(), "seeded machine reads back");

  // Success path: erase clears the machine.
  CHECK(ESP_OK == dcs_nvs_erase_pstop_peers(), "erase succeeds");
  CHECK(0 == configured_count(), "machine gone after successful erase");

  // Fail each mutating step: the table must stay untouched or empty, never a migrated copy.
  for (int step = 0; step < 4; step++) {
    seed_one_machine();
    g_fail_at = step;
    esp_err_t r = dcs_nvs_erase_pstop_peers();
    g_fail_at = -1;
    char what[96];
    if (ESP_OK != r) {
      snprintf(what, sizeof(what), "failure at step %d: table is untouched or empty, not a migrated copy", step);
      CHECK(0 == configured_count() || slot0_is_original(), what);
    } else {
      snprintf(what, sizeof(what), "step %d: erase reported OK so machine must be gone", step);
      CHECK(0 == configured_count(), what);
    }
  }

  // A failed read reports the error with the table zeroed, never the legacy slot-0 mirror the writer left behind.
  {
    seed_slots(0x3u);
    g_get_blob_err = ESP_FAIL;
    dcs_pstop_peer_rec_t recs[DCS_PSTOP_MAX_MACHINES];
    memset(recs, 0xA5, sizeof(recs));
    CHECK(ESP_FAIL == dcs_nvs_read_pstop_peers(recs), "read failure is reported");
    bool zeroed = true;
    for (int i = 0; i < DCS_PSTOP_MAX_MACHINES; i++) zeroed = zeroed && !recs[i].configured && 0u == recs[i].ip;
    CHECK(zeroed, "read failure: no machine configured, not a migrated legacy copy");

    // A blob too long for this layout is unrecognised, like a wrong-size one: migrated, and the save may replace it.
    g_get_blob_err = ESP_ERR_NVS_INVALID_LENGTH;
    CHECK(ESP_OK == dcs_nvs_read_pstop_peers(recs), "oversized blob is not a read failure");
    CHECK(recs[0].configured && 0x0A000001u == recs[0].ip, "oversized blob: legacy slot 0 migrated");
  }

  // Boot load.
  {
    dcs_pstop_peer_rec_t peers[DCS_PSTOP_MAX_MACHINES];
    dcs_pstop_peer_rec_t nvs[DCS_PSTOP_MAX_MACHINES];

    seed_slots(0x5u);
    CHECK(DCS_PSTOP_ALL_SLOTS == dcs_nvs_load_pstop_peers_at_boot(peers, false), "boot read: RAM holds every slot");
    CHECK(is_machine(&peers[0], 0) && !peers[1].configured && is_machine(&peers[2], 2), "boot read: table loaded");

    seed_slots(0x5u);
    g_get_blob_err = ESP_FAIL;
    CHECK(0u == dcs_nvs_load_pstop_peers_at_boot(peers, false), "boot read failure: RAM holds no slot");
    CHECK(!peers[0].configured && !peers[2].configured, "boot read failure: no machine loaded");
    read_nvs(nvs);
    CHECK(is_machine(&nvs[0], 0) && is_machine(&nvs[2], 2), "boot read failure without clear: NVS untouched");

    // The clear runs even when the table could not be read, since it may still hold bonds.
    seed_slots(0x5u);
    g_get_blob_err = ESP_FAIL;
    CHECK(DCS_PSTOP_ALL_SLOTS == dcs_nvs_load_pstop_peers_at_boot(peers, true), "clear: RAM holds every slot");
    read_nvs(nvs);
    CHECK(!nvs[0].configured && !nvs[2].configured, "clear after a read failure: NVS emptied");

    // Write and erase both fail: RAM (empty) is still the intended table, so the next save persists all of it.
    seed_slots(0x5u);
    g_fail_all = true;
    CHECK(DCS_PSTOP_ALL_SLOTS == dcs_nvs_load_pstop_peers_at_boot(peers, true), "failed clear: RAM holds every slot");
    CHECK(!peers[0].configured && !peers[2].configured, "failed clear: no machine loaded");
  }

  // Saves.
  {
    uint64_t ram_ep[DCS_PSTOP_MAX_MACHINES] = {0};
    uint32_t ram_id[DCS_PSTOP_MAX_MACHINES] = {0};
    dcs_pstop_peer_rec_t nvs[DCS_PSTOP_MAX_MACHINES];

    // Boot read failed (RAM holds nothing), then slot 3 is set: saved slots 0-2 survive.
    seed_slots(0x7u);
    ram_slot(ram_ep, ram_id, 3, true);
    CHECK(ESP_OK == dcs_nvs_save_pstop_peers(1u << 3, ram_ep, ram_id), "partial RAM save succeeds");
    read_nvs(nvs);
    CHECK(is_machine(&nvs[0], 0) && is_machine(&nvs[1], 1) && is_machine(&nvs[2], 2), "slots not in RAM keep NVS");
    CHECK(is_machine(&nvs[3], 3), "edited slot saved");

    // Same, but the table still cannot be read: nothing is written rather than erasing slots 0-2.
    seed_slots(0x7u);
    g_get_blob_err = ESP_FAIL;
    CHECK(ESP_FAIL == dcs_nvs_save_pstop_peers(1u << 3, ram_ep, ram_id), "unreadable table: save refused");
    CHECK(0 == g_ops, "unreadable table: nothing written");
    read_nvs(nvs);
    CHECK(is_machine(&nvs[0], 0) && is_machine(&nvs[2], 2) && !nvs[3].configured, "unreadable table: NVS untouched");

    // RAM holds every slot, and differs from NVS where earlier saves failed: RAM wins, for slot 0 too.
    seed_slots(0x2u);
    memset(ram_ep, 0, sizeof(ram_ep));
    memset(ram_id, 0, sizeof(ram_id));
    ram_slot(ram_ep, ram_id, 0, true);  // live slot 0 the blob lacks
    ram_slot(ram_ep, ram_id, 1, false);  // cleared live, clear never saved
    ram_slot(ram_ep, ram_id, 2, true);  // set live, never saved
    for (int edited = 0; edited < 2; edited++) {
      CHECK(ESP_OK == dcs_nvs_save_pstop_peers(DCS_PSTOP_ALL_SLOTS, ram_ep, ram_id), "full RAM save succeeds");
      read_nvs(nvs);
      CHECK(is_machine(&nvs[0], 0), edited ? "edit of slot 0 saved" : "live slot 0 saved");
      CHECK(!nvs[1].configured, "cleared slot stays cleared");
      CHECK(is_machine(&nvs[2], 2), "unsaved live slot saved");
      ram_ep[0] = PSTOP_EP_CONFIGURED | ((uint64_t)0x0A000001u << 16) | 5000u;  // re-edit slot 0, same value
    }

    // RAM holds every slot: the save does not depend on reading NVS.
    g_get_blob_err = ESP_FAIL;
    CHECK(ESP_OK == dcs_nvs_save_pstop_peers(DCS_PSTOP_ALL_SLOTS, ram_ep, ram_id), "full RAM save needs no read");
    g_get_blob_err = ESP_OK;
  }

  printf("%d checks, %d failures\n", g_checks, g_fails);
  return g_fails ? 1 : 0;
}
