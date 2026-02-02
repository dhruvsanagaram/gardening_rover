#pragma once
#include <stdint.h>

#include "esp_adc/adc_types.h"

namespace rover {
struct HwConfig {
  int uwb_uart_num = 1;        
  int uwb_uart_tx_gpio = 17;   
  int uwb_uart_rx_gpio = 18;   
  int uwb_uart_baud = 115200;

  int act_dir_gpio = 4;
  int act_pwm_gpio = 5;
  int act_en_gpio  = 6;

  int mL_dir_gpio = 7;
  int mL_pwm_gpio = 8;
  int mL_en_gpio  = 9;

  int mR_dir_gpio = 10;
  int mR_pwm_gpio = 11;
  int mR_en_gpio  = 12;

  adc_channel_t ph_adc_ch    = ADC_CHANNEL_0;
  adc_channel_t moist_adc_ch = ADC_CHANNEL_1;
  adc_channel_t temp_adc_ch  = ADC_CHANNEL_2;
};

// ======================
// Core message types
// ======================

struct UwbFix {
  float dA_m = 0.0f;
  float dB_m = 0.0f;
  uint32_t t_ms = 0;
  float quality = 0.0f; // 0..1
};

struct NavEstimate {
  float heading_err_rad = 0.0f;   // desired bearing (rad) minus yaw_est (rad)
  float dist_to_target_m = 0.0f;  // distance to midpoint target
  float quality = 0.0f;           // 0..1
  uint32_t t_ms = 0;
};

struct SampleRequest {
  uint16_t waypoint_idx = 0;
  NavEstimate nav;
  uint32_t t_ms = 0;
};

struct SampleRecord {
  uint16_t waypoint_idx = 0;
  float ph = 0.0f;
  float moisture = 0.0f;
  float temp_c = 0.0f;
  NavEstimate nav;
  uint32_t t_ms = 0;
};

struct Config {
  float anchor_separation_m = 2.0f;
  float stop_radius_m = 0.25f;

  // Waypoints
  uint16_t num_waypoints = 4;
  float waypoint_dwell_ms = 250;

  // Control loop
  float control_hz = 50.0f;

  // Sampling timing
  uint32_t actuator_extend_ms = 350;
  uint32_t actuator_retract_ms = 350;
  uint32_t sensor_settle_ms = 150;

  float ph_m = -5.7f;
  float ph_b = 15.51f;

  float moist_v_dry = 3.0f;
  float moist_v_wet = 1.0f;

  float temp_v_at_0c = 0.5f;
  float temp_v_per_c = 0.01f;
};

}
