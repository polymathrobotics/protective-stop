// SPDX-FileCopyrightText: 2026 Polymath Robotics
// SPDX-License-Identifier: Apache-2.0
// Host fake of the NVS API used by dcs_nvs.c. As on target, sets/erases apply immediately.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

typedef int nvs_handle_t;

typedef enum
{
  NVS_READONLY,
  NVS_READWRITE
} nvs_open_mode_t;

#define ESP_ERR_NVS_NOT_FOUND 0x1102
#define ESP_ERR_NVS_INVALID_LENGTH 0x110c

esp_err_t nvs_open(const char * ns, nvs_open_mode_t mode, nvs_handle_t * h);
void nvs_close(nvs_handle_t h);
esp_err_t nvs_commit(nvs_handle_t h);
esp_err_t nvs_erase_key(nvs_handle_t h, const char * key);
esp_err_t nvs_set_u8(nvs_handle_t h, const char * key, uint8_t v);
esp_err_t nvs_set_u16(nvs_handle_t h, const char * key, uint16_t v);
esp_err_t nvs_set_u32(nvs_handle_t h, const char * key, uint32_t v);
esp_err_t nvs_set_blob(nvs_handle_t h, const char * key, const void * v, size_t len);
esp_err_t nvs_get_u8(nvs_handle_t h, const char * key, uint8_t * v);
esp_err_t nvs_get_u16(nvs_handle_t h, const char * key, uint16_t * v);
esp_err_t nvs_get_u32(nvs_handle_t h, const char * key, uint32_t * v);
esp_err_t nvs_get_blob(nvs_handle_t h, const char * key, void * v, size_t * len);
