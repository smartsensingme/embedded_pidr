#ifndef PIDR_TEST_STUB_ESP_ERR_H_
#define PIDR_TEST_STUB_ESP_ERR_H_

/* Minimal host-only stub to compile unmodified ESP-IDF reference components
 * (esp_pid, esp_pr, esp_anti_windup) in Phase 1+ regression tests.
 * Never included by the portable embedded_pidr production core. */

#include <stddef.h>

typedef int esp_err_t;

#define ESP_OK 0
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103

#endif /* PIDR_TEST_STUB_ESP_ERR_H_ */
