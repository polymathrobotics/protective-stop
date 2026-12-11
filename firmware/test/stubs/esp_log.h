// SPDX-FileCopyrightText: 2026 Polymath Robotics
// SPDX-License-Identifier: Apache-2.0
// Host stub: log output is discarded, but the arguments are still evaluated
// (as on target) and the format is checked, so side effects in log arguments
// run in host tests.
#pragma once

static inline __attribute__((format(printf, 2, 3))) void esp_log_stub_discard(const char * tag, const char * fmt, ...)
{
  (void)tag;
  (void)fmt;
}

#define ESP_LOGW(tag, ...) esp_log_stub_discard((tag), __VA_ARGS__)
#define ESP_LOGI(tag, ...) esp_log_stub_discard((tag), __VA_ARGS__)
#define ESP_LOGE(tag, ...) esp_log_stub_discard((tag), __VA_ARGS__)
