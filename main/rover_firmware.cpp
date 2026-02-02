#include "esp_log.h"
#include "esp_err.h"
#include "esp_vfs_spiffs.h"
#include "esp_spiffs.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "rtos/ipc.hpp"
#include "tasks/tasks.hpp"

static bool mount_spiffs() {
  const char* TAG = "spiffs";

  esp_vfs_spiffs_conf_t conf = {};
  conf.base_path = "/spiffs";
  conf.partition_label = nullptr;
  conf.max_files = 5;
  conf.format_if_mount_failed = true;

  esp_err_t err = esp_vfs_spiffs_register(&conf);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_vfs_spiffs_register failed: %s", esp_err_to_name(err));
    return false;
  }

  size_t total = 0, used = 0;
  err = esp_spiffs_info(nullptr, &total, &used);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_spiffs_info failed: %s", esp_err_to_name(err));
    return false;
  }

  ESP_LOGI(TAG, "mounted: total=%u used=%u", (unsigned)total, (unsigned)used);
  return true;
}

extern "C" void app_main() {
  const char* TAG = "app";
  ESP_LOGI(TAG, "boot");

  if (!mount_spiffs()) {
    ESP_LOGE(TAG, "SPIFFS mount failed; storage will fail until fixed.");
  }

  rtos::Ipc ipc = rtos::create_ipc();
  tasks::start_all(ipc);

  ESP_LOGI(TAG, "started");
  while (true) { vTaskDelay(pdMS_TO_TICKS(1000)); }
}
