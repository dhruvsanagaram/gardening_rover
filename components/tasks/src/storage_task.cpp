#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "rtos/ipc.hpp"

static void storage_task(void* arg) {
  const char* TAG = "storage_task";
  auto* ipc = reinterpret_cast<const rtos::Ipc*>(arg);

  ESP_LOGI(TAG, "start");

  FILE* f = fopen("/spiffs/run.csv", "a");
  if (!f) {
    ESP_LOGE(TAG, "failed to open /spiffs/run.csv (SPIFFS mount?)");
  } else {
    long pos = ftell(f);
    if (pos == 0) {
      fprintf(f, "t_ms,waypoint,ph,moisture,temp_c,heading_err_rad,dist_to_target_m,nav_quality\n");
      fflush(f);
    }
  }

  rover::SampleRecord rec{};
  while (true) {
    if (xQueueReceive(ipc->q_samples, &rec, portMAX_DELAY) != pdTRUE) continue;
    if (!f) continue;

    fprintf(f, "%u,%u,%.3f,%.3f,%.3f,%.6f,%.3f,%.3f\n",
            rec.t_ms,
            rec.waypoint_idx,
            rec.ph,
            rec.moisture,
            rec.temp_c,
            rec.nav.heading_err_rad,
            rec.nav.dist_to_target_m,
            rec.nav.quality);

    fflush(f);
  }
}

namespace tasks_internal {
void start_storage_task(const rtos::Ipc& ipc) {
  xTaskCreatePinnedToCore(storage_task, "storage_task", 4096, (void*)&ipc, 6, nullptr, 1);
}
}
