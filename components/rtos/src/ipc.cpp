#include "rtos/ipc.hpp"
#include "esp_log.h"

namespace rtos {

Ipc create_ipc() {
  const char* TAG = "ipc";
  Ipc ipc{};

  ipc.events = xEventGroupCreate();
  ipc.q_uwb = xQueueCreate(1, sizeof(rover::UwbFix));
  ipc.q_sample_req = xQueueCreate(8, sizeof(rover::SampleRequest));
  ipc.q_samples = xQueueCreate(16, sizeof(rover::SampleRecord));

  if (!ipc.events || !ipc.q_uwb || !ipc.q_sample_req || !ipc.q_samples) {
    ESP_LOGE(TAG, "IPC allocation failed");
  } else {
    ESP_LOGI(TAG, "IPC ready");
  }
  return ipc;
}

}
