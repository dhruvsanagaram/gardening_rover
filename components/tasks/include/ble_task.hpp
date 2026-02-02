#pragma once

#include "rtos/ipc.hpp"

namespace tasks {

void start_ble_task(const rtos::Ipc& ipc);

}
