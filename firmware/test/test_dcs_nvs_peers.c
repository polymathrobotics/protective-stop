// SPDX-FileCopyrightText: 2026 Polymath Robotics
// SPDX-License-Identifier: Apache-2.0
//
// Host regression test: dcs_nvs_erase_pstop_peers() failing part-way must not resurrect a cleared peer.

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
  if (g_ops++ == g_fail_at) return ESP_FAIL;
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
  if (g_ops++ == g_fail_at) return ESP_FAIL;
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
  return r;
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

int main(void)
{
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

  // Stale NVS (boot-time clear failed): the next slot save must keep every live RAM slot, not just 0 and the edited one.
  {
    uint64_t ram_ep[DCS_PSTOP_MAX_MACHINES] = {0};
    uint32_t ram_id[DCS_PSTOP_MAX_MACHINES] = {0};
    for (int i = 0; i < 3; i++) {
      ram_ep[i] = PSTOP_EP_CONFIGURED | ((uint64_t)(0x0A000001u + i) << 16) | (uint64_t)(5000 + i);
      ram_id[i] = 10u + (uint32_t)i;
    }
    dcs_pstop_peer_rec_t peers[DCS_PSTOP_MAX_MACHINES] = {0};
    dcs_pstop_peers_seed_from_ram(peers, true, 3, ram_ep, ram_id);
    bool keeps_all = true;
    for (int i = 0; i < 3; i++) {
      keeps_all = keeps_all && peers[i].configured && (0x0A000001u + i) == peers[i].ip && (5000 + i) == peers[i].port &&
                  (10u + (uint32_t)i) == peers[i].machine_id;
    }
    CHECK(keeps_all, "stale: live slots 0-2 survive a save of slot 3");
    CHECK(!peers[3].configured, "stale: unused slot stays empty");

    // Not stale: NVS is authoritative, only an unseeded slot 0 is filled from RAM.
    dcs_pstop_peer_rec_t blob[DCS_PSTOP_MAX_MACHINES] = {0};
    blob[1].configured = true;
    blob[1].ip = 0x0B000001u;
    dcs_pstop_peers_seed_from_ram(blob, false, 3, ram_ep, ram_id);
    CHECK(blob[0].configured && 0x0A000001u == blob[0].ip && 10u == blob[0].machine_id, "slot 0 seeded from RAM");
    CHECK(!blob[2].configured && 0x0B000001u == blob[1].ip, "non-stale: other slots come from NVS, not RAM");
    dcs_pstop_peers_seed_from_ram(blob, false, 0, ram_ep, ram_id);
    CHECK(0x0A000001u == blob[0].ip, "editing slot 0 leaves the table alone");
  }

  printf("%d checks, %d failures\n", g_checks, g_fails);
  return g_fails ? 1 : 0;
}
