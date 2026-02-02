#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#include "rover/types.hpp"

namespace rtos {

static constexpr EventBits_t EVT_ABORT       = (1 << 0);
static constexpr EventBits_t EVT_SAMPLE_DONE = (1 << 1);

struct Ipc {
  QueueHandle_t q_uwb = nullptr;
  QueueHandle_t q_sample_req = nullptr;
  QueueHandle_t q_samples = nullptr;
  EventGroupHandle_t events = nullptr;

  rover::Config cfg;
  rover::HwConfig hw;
};

Ipc create_ipc();

}
