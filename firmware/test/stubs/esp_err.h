// SPDX-FileCopyrightText: 2026 Polymath Robotics
// SPDX-License-Identifier: Apache-2.0
// Host stub: just the esp_err_t codes the NVS tests need.
#pragma once
#include <stdint.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL (-1)
#define ESP_ERR_INVALID_ARG 0x102

static inline const char * esp_err_to_name(esp_err_t e)
{
  (void)e;
  return "esp_err";
}
