#include <algorithm>

#include "esp_log.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#include "rtos/ipc.hpp"

static uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

static float clamp01(float x) { return (x < 0.f) ? 0.f : (x > 1.f) ? 1.f : x; }

struct Adc {
  adc_oneshot_unit_handle_t unit = nullptr;
  adc_cali_handle_t cal = nullptr;
  bool have_cal = false;
};

static bool adc_init(Adc* a) {
  adc_oneshot_unit_init_cfg_t unit_cfg = {};
  unit_cfg.unit_id = ADC_UNIT_1;
  if (adc_oneshot_new_unit(&unit_cfg, &a->unit) != ESP_OK) return false;

  // Try calibration
  adc_cali_curve_fitting_config_t cal_cfg = {};
  cal_cfg.unit_id = ADC_UNIT_1;
  cal_cfg.atten = ADC_ATTEN_DB_11;
  cal_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;

  if (adc_cali_create_scheme_curve_fitting(&cal_cfg, &a->cal) == ESP_OK) {
    a->have_cal = true;
  }
  return true;
}

static bool adc_config_channel(Adc* a, adc_channel_t ch) {
  adc_oneshot_chan_cfg_t cfg = {};
  cfg.atten = ADC_ATTEN_DB_11;         // 0-3.3V-ish
  cfg.bitwidth = ADC_BITWIDTH_DEFAULT; // usually 12-bit
  return adc_oneshot_config_channel(a->unit, ch, &cfg) == ESP_OK;
}

static int adc_read_raw(Adc* a, adc_channel_t ch) {
  int raw = 0;
  adc_oneshot_read(a->unit, ch, &raw);
  return raw;
}

static float adc_read_voltage_v(Adc* a, adc_channel_t ch) {
  const int N = 12;
  long sum = 0;
  for (int i = 0; i < N; i++) sum += adc_read_raw(a, ch);
  int raw = (int)(sum / N);

  if (a->have_cal) {
    int mv = 0;
    if (adc_cali_raw_to_voltage(a->cal, raw, &mv) == ESP_OK) {
      return (float)mv / 1000.0f;
    }
  }

  return (float)raw * (3.3f / 4095.0f);
}

static void ledc_init_pwm(int gpio_pwm, int channel, int timer, int freq_hz) {
  ledc_timer_config_t tcfg = {};
  tcfg.speed_mode = LEDC_LOW_SPEED_MODE;
  tcfg.timer_num = (ledc_timer_t)timer;
  tcfg.duty_resolution = LEDC_TIMER_10_BIT;
  tcfg.freq_hz = freq_hz;
  tcfg.clk_cfg = LEDC_AUTO_CLK;
  ESP_ERROR_CHECK(ledc_timer_config(&tcfg));

  ledc_channel_config_t ccfg = {};
  ccfg.gpio_num = gpio_pwm;
  ccfg.speed_mode = LEDC_LOW_SPEED_MODE;
  ccfg.channel = (ledc_channel_t)channel;
  ccfg.intr_type = LEDC_INTR_DISABLE;
  ccfg.timer_sel = (ledc_timer_t)timer;
  ccfg.duty = 0;
  ccfg.hpoint = 0;
  ESP_ERROR_CHECK(ledc_channel_config(&ccfg));
}

static void ledc_set_duty_0to1(int channel, float duty01) {
  duty01 = clamp01(duty01);
  const uint32_t duty = (uint32_t)(duty01 * 1023.0f);
  ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)channel, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)channel);
}

static void actuator_set(bool en, bool dir_extend, int gpio_en, int gpio_dir, int pwm_channel, float duty01) {
  gpio_set_level((gpio_num_t)gpio_en, en ? 1 : 0);
  gpio_set_level((gpio_num_t)gpio_dir, dir_extend ? 1 : 0);
  ledc_set_duty_0to1(pwm_channel, en ? duty01 : 0.0f);
}

static float ph_from_v(const rover::Config& cfg, float v) {
  return cfg.ph_m * v + cfg.ph_b;
}

static float moisture_from_v(const rover::Config& cfg, float v) {
  float t = (v - cfg.moist_v_wet) / (cfg.moist_v_dry - cfg.moist_v_wet);
  return clamp01(1.0f - t);
}

static float tempc_from_v(const rover::Config& cfg, float v) {
  // placeholder linear conversion
  return (v - cfg.temp_v_at_0c) / cfg.temp_v_per_c;
}

static void sampling_task(void* arg) {
  const char* TAG = "sampling_task";
  auto* ipc = reinterpret_cast<const rtos::Ipc*>(arg);

  gpio_config_t io = {};
  io.mode = GPIO_MODE_OUTPUT;
  io.pin_bit_mask =
    (1ULL << ipc->hw.act_en_gpio) |
    (1ULL << ipc->hw.act_dir_gpio);
  ESP_ERROR_CHECK(gpio_config(&io));

  const int ACT_PWM_CH = 0;
  ledc_init_pwm(ipc->hw.act_pwm_gpio, ACT_PWM_CH, 0, 2000);

  Adc adc{};
  if (!adc_init(&adc)) {
    ESP_LOGE(TAG, "ADC init failed");
    vTaskDelete(nullptr);
  }
  adc_config_channel(&adc, (adc_channel_t)ipc->hw.ph_adc_ch);
  adc_config_channel(&adc, (adc_channel_t)ipc->hw.moist_adc_ch);
  adc_config_channel(&adc, (adc_channel_t)ipc->hw.temp_adc_ch);

  ESP_LOGI(TAG, "start (real actuator + real ADC)");

  rover::SampleRequest req{};
  while (true) {
    if (xQueueReceive(ipc->q_sample_req, &req, portMAX_DELAY) != pdTRUE) continue;

    actuator_set(true, true, ipc->hw.act_en_gpio, ipc->hw.act_dir_gpio, ACT_PWM_CH, 0.65f);
    vTaskDelay(pdMS_TO_TICKS(ipc->cfg.actuator_extend_ms));
    actuator_set(false, true, ipc->hw.act_en_gpio, ipc->hw.act_dir_gpio, ACT_PWM_CH, 0.0f);

    vTaskDelay(pdMS_TO_TICKS(ipc->cfg.sensor_settle_ms));

    float v_ph    = adc_read_voltage_v(&adc, (adc_channel_t)ipc->hw.ph_adc_ch);
    float v_moist = adc_read_voltage_v(&adc, (adc_channel_t)ipc->hw.moist_adc_ch);
    float v_temp  = adc_read_voltage_v(&adc, (adc_channel_t)ipc->hw.temp_adc_ch);

    rover::SampleRecord rec{};
    rec.t_ms = now_ms();
    rec.waypoint_idx = req.waypoint_idx;
    rec.nav = req.nav;
    rec.ph = ph_from_v(ipc->cfg, v_ph);
    rec.moisture = moisture_from_v(ipc->cfg, v_moist);
    rec.temp_c = tempc_from_v(ipc->cfg, v_temp);

    actuator_set(true, false, ipc->hw.act_en_gpio, ipc->hw.act_dir_gpio, ACT_PWM_CH, 0.65f);
    vTaskDelay(pdMS_TO_TICKS(ipc->cfg.actuator_retract_ms));
    actuator_set(false, false, ipc->hw.act_en_gpio, ipc->hw.act_dir_gpio, ACT_PWM_CH, 0.0f);

    xQueueSend(ipc->q_samples, &rec, portMAX_DELAY);
    xEventGroupSetBits(ipc->events, rtos::EVT_SAMPLE_DONE);
  }
}

namespace tasks_internal {
void start_sampling_task(const rtos::Ipc& ipc) {
  xTaskCreatePinnedToCore(sampling_task, "sampling_task", 6144, (void*)&ipc, 12, nullptr, 1);
}
}
