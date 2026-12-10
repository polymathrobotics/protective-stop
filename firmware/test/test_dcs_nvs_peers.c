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

int main(void)
{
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

  printf("%d checks, %d failures\n", g_checks, g_fails);
  return g_fails ? 1 : 0;
}
