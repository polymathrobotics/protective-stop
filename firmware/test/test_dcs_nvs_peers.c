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
  return get(k, v, sizeof(*v));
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
  // Clear-bonds flag: absent reads as off; a write reads back.
  CHECK(!dcs_nvs_read_pstop_clear_bonds_on_boot(), "absent flag reads as off");
  CHECK(ESP_OK == dcs_nvs_write_pstop_clear_bonds_on_boot(true), "flag write succeeds");
  CHECK(dcs_nvs_read_pstop_clear_bonds_on_boot(), "flag reads back on");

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

  // A failed read is reported, and still falls back to the legacy slot-0 mirror as it always has.
  {
    seed_slots(0x3u);
    g_get_blob_err = ESP_FAIL;
    dcs_pstop_peer_rec_t recs[DCS_PSTOP_MAX_MACHINES];
    CHECK(ESP_FAIL == dcs_nvs_read_pstop_peers(recs), "read failure is reported");
    CHECK(recs[0].configured && 0x0A000001u == recs[0].ip && !recs[1].configured, "read failure: legacy slot 0");

    // A blob too long for this layout is unrecognised, like a wrong-size one: migrated, and a save may replace it.
    g_get_blob_err = ESP_ERR_NVS_INVALID_LENGTH;
    CHECK(ESP_OK == dcs_nvs_read_pstop_peers(recs), "oversized blob is not a read failure");
    CHECK(recs[0].configured && 0x0A000001u == recs[0].ip, "oversized blob: legacy slot 0 migrated");
  }

  // Boot load.
  {
    dcs_pstop_peer_rec_t peers[DCS_PSTOP_MAX_MACHINES];
    dcs_pstop_peer_rec_t nvs[DCS_PSTOP_MAX_MACHINES];

    seed_slots(0x5u);
    dcs_nvs_load_pstop_peers_at_boot(peers, false);
    CHECK(is_machine(&peers[0], 0) && !peers[1].configured && is_machine(&peers[2], 2), "boot: table loaded");

    seed_slots(0x5u);
    dcs_nvs_load_pstop_peers_at_boot(peers, true);
    read_nvs(nvs);
    CHECK(!peers[0].configured && !peers[2].configured, "clear: no machine loaded");
    CHECK(!nvs[0].configured && !nvs[2].configured, "clear: NVS emptied");

    // The clear runs even when the table could not be read, since it may still hold bonds. Slot 0 is empty, so the
    // legacy fallback yields no machine either: only the read error says there may be bonds to clear.
    seed_slots(0x4u);
    g_get_blob_err = ESP_FAIL;
    dcs_nvs_load_pstop_peers_at_boot(peers, true);
    read_nvs(nvs);
    CHECK(!peers[0].configured && !peers[2].configured, "clear after a read failure: no machine loaded");
    CHECK(!nvs[2].configured, "clear after a read failure: NVS emptied");

    // An empty table is not rewritten.
    seed_slots(0u);
    dcs_nvs_load_pstop_peers_at_boot(peers, true);
    CHECK(0 == g_ops, "clear of an empty table writes nothing");

    // The erase fails: this boot still starts empty.
    seed_slots(0x5u);
    g_fail_all = true;
    dcs_nvs_load_pstop_peers_at_boot(peers, true);
    g_fail_all = false;
    CHECK(!peers[0].configured && !peers[2].configured, "failed clear: no machine loaded");
  }

  // Saves.
  {
    dcs_pstop_peer_rec_t rec = {0};
    dcs_pstop_peer_rec_t nvs[DCS_PSTOP_MAX_MACHINES];
    uint64_t ram_ep[DCS_PSTOP_MAX_MACHINES] = {0};
    uint32_t ram_id[DCS_PSTOP_MAX_MACHINES] = {0};
    fill_machine(&rec, 3);

    seed_slots(0x7u);
    CHECK(ESP_OK == dcs_nvs_save_pstop_peer_slot(3, &rec, 0ULL, 0u), "save succeeds");
    read_nvs(nvs);
    CHECK(is_machine(&nvs[0], 0) && is_machine(&nvs[1], 1) && is_machine(&nvs[2], 2), "other slots kept");
    CHECK(is_machine(&nvs[3], 3), "edited slot saved");

    // The table cannot be read: nothing is written rather than replacing slots 0-2 with the legacy copy.
    seed_slots(0x7u);
    g_get_blob_err = ESP_FAIL;
    CHECK(ESP_FAIL == dcs_nvs_save_pstop_peer_slot(3, &rec, 0ULL, 0u), "unreadable table: save refused");
    CHECK(0 == g_ops, "unreadable table: nothing written");
    read_nvs(nvs);
    CHECK(is_machine(&nvs[1], 1) && is_machine(&nvs[2], 2) && !nvs[3].configured, "unreadable table: NVS untouched");

    // Blob slot 0 unconfigured, live slot 0 configured: seeded when another slot is saved.
    seed_slots(0x2u);
    ram_slot(ram_ep, ram_id, 0, true);
    CHECK(ESP_OK == dcs_nvs_save_pstop_peer_slot(3, &rec, ram_ep[0], ram_id[0]), "save with live slot 0 succeeds");
    read_nvs(nvs);
    CHECK(is_machine(&nvs[0], 0) && is_machine(&nvs[1], 1) && is_machine(&nvs[3], 3), "live slot 0 seeded");

    // Editing slot 0 itself saves the edit, not the live value.
    seed_slots(0x2u);
    fill_machine(&rec, 2);
    CHECK(ESP_OK == dcs_nvs_save_pstop_peer_slot(0, &rec, ram_ep[0], ram_id[0]), "slot 0 save succeeds");
    read_nvs(nvs);
    CHECK(0x0A000003u == nvs[0].ip && is_machine(&nvs[1], 1), "slot 0 edit saved");
  }

  printf("%d checks, %d failures\n", g_checks, g_fails);
  return g_fails ? 1 : 0;
}
