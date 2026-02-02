#include <string.h>
#include <stdlib.h>

#include "esp_log.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"

#include "rtos/ipc.hpp"

static uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

static bool parse_uwb_line(const char* s, float* out_dA, float* out_dB) {
  const char* p = s;

  float a = 0.0f, b = 0.0f;

  const char* da = strstr(p, "DA=");
  const char* db = strstr(p, "DB=");
  if (da && db) {
    a = strtof(da + 3, nullptr);
    b = strtof(db + 3, nullptr);
    *out_dA = a;
    *out_dB = b;
    return (a > 0.01f && b > 0.01f);
  }

  char* end = nullptr;
  a = strtof(p, &end);
  if (!end || *end != ',') return false;
  b = strtof(end + 1, nullptr);

  *out_dA = a;
  *out_dB = b;
  return (a > 0.01f && b > 0.01f);
}

static void uwb_task(void* arg) {
  const char* TAG = "uwb_task";
  auto* ipc = reinterpret_cast<const rtos::Ipc*>(arg);

  const uart_port_t uart_num = (uart_port_t)ipc->hw.uwb_uart_num;

  uart_config_t cfg = {};
  cfg.baud_rate = ipc->hw.uwb_uart_baud;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity = UART_PARITY_DISABLE;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;

  ESP_ERROR_CHECK(uart_driver_install(uart_num, 2048, 0, 0, nullptr, 0));
  ESP_ERROR_CHECK(uart_param_config(uart_num, &cfg));
  ESP_ERROR_CHECK(uart_set_pin(uart_num,
                               ipc->hw.uwb_uart_tx_gpio,
                               ipc->hw.uwb_uart_rx_gpio,
                               UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

  ESP_LOGI(TAG, "start (UART%d rx=%d tx=%d baud=%d)",
           (int)uart_num, ipc->hw.uwb_uart_rx_gpio, ipc->hw.uwb_uart_tx_gpio, ipc->hw.uwb_uart_baud);

  char line[128];
  size_t len = 0;

  rover::UwbFix last_good{};
  while (true) {
    uint8_t ch;
    int n = uart_read_bytes(uart_num, &ch, 1, pdMS_TO_TICKS(50));
    if (n <= 0) continue;

    if (ch == '\n' || ch == '\r') {
      line[len] = '\0';
      len = 0;

      float dA = 0.0f, dB = 0.0f;
      if (parse_uwb_line(line, &dA, &dB)) {
        rover::UwbFix fix{};
        fix.dA_m = dA;
        fix.dB_m = dB;
        fix.t_ms = now_ms();
        fix.quality = 1.0f;

        if (last_good.quality > 0.5f) {
          float jA = fabsf(fix.dA_m - last_good.dA_m);
          float jB = fabsf(fix.dB_m - last_good.dB_m);
          if (jA > 1.0f || jB > 1.0f) {
            continue;
          }
        }

        last_good = fix;
        xQueueOverwrite(ipc->q_uwb, &fix);
      }
      continue;
    }

    if (len + 1 < sizeof(line)) {
      line[len++] = (char)ch;
    } else {
      len = 0;
    }
  }
}

namespace tasks_internal {
void start_uwb_task(const rtos::Ipc& ipc) {
  xTaskCreatePinnedToCore(uwb_task, "uwb_task", 4096, (void*)&ipc, 16, nullptr, 0);
}
}
