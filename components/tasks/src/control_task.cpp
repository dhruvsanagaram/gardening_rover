#include <math.h>

#include "esp_log.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/ledc.h"

#include "rtos/ipc.hpp"
#include "tasks/tasks.hpp"

namespace tasks_internal {
void start_uwb_task(const rtos::Ipc& ipc);
void start_sampling_task(const rtos::Ipc& ipc);
void start_storage_task(const rtos::Ipc& ipc);
}

static uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

//Normalizes angle to [-pi, pi]
static float wrap_pi(float a) {
  while (a > (float)M_PI) a -= 2.f * (float)M_PI;
  while (a < -(float)M_PI) a += 2.f * (float)M_PI;
  return a;
}

struct PID {
  float kp=0.f, ki=0.f, kd=0.f;
  float integ=0.f;
  float prev=0.f;
  bool has_prev=false;

  float step(float e, float dt) {
    integ += e * dt;
    float d = has_prev ? (e - prev) / dt : 0.f;
    prev = e; has_prev = true;
    return kp*e + ki*integ + kd*d;
  }
};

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

static void ledc_set_duty01(int channel, float duty01) {
  if (duty01 < 0.f) duty01 = 0.f;
  if (duty01 > 1.f) duty01 = 1.f;
  uint32_t duty = (uint32_t)(duty01 * 1023.f);
  ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)channel, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)channel);
}

static void motor_set(bool en, bool dir_fwd, int gpio_en, int gpio_dir, int pwm_ch, float duty01) {
  gpio_set_level((gpio_num_t)gpio_en, en ? 1 : 0);
  gpio_set_level((gpio_num_t)gpio_dir, dir_fwd ? 1 : 0);
  ledc_set_duty01(pwm_ch, en ? duty01 : 0.f);
}

static void solve_xy(float dA, float dB, float s, float* out_x, float* out_y) {
  const float half = 0.5f * s;
  float x = (dA*dA - dB*dB) / (2.f * s);
  float y2 = dA*dA - (x + half)*(x + half);
  if (y2 < 0.f) y2 = 0.f;
  float y = sqrtf(y2);
  *out_x = x;
  *out_y = y;
}

static void control_task(void* arg) {
  const char* TAG = "control_task";
  auto* ipc = reinterpret_cast<const rtos::Ipc*>(arg);

  gpio_config_t io = {};
  io.mode = GPIO_MODE_OUTPUT;
  io.pin_bit_mask =
    (1ULL << ipc->hw.mL_en_gpio) | (1ULL << ipc->hw.mL_dir_gpio) |
    (1ULL << ipc->hw.mR_en_gpio) | (1ULL << ipc->hw.mR_dir_gpio);
  ESP_ERROR_CHECK(gpio_config(&io));

  const int ML_CH = 1, MR_CH = 2;
  ledc_init_pwm(ipc->hw.mL_pwm_gpio, ML_CH, 1, 20000);
  ledc_init_pwm(ipc->hw.mR_pwm_gpio, MR_CH, 1, 20000);

  ESP_LOGI(TAG, "start");

  PID yaw_pid{ .kp = 1.8f, .ki = 0.0f, .kd = 0.08f };
  float yaw_est = 0.f; 

  bool have_plan = false;
  float start_dist = 0.f;
  float step = 0.f;
  uint16_t next_wp = 1;

  const float dt = 1.f / ipc->cfg.control_hz;
  TickType_t period = pdMS_TO_TICKS((uint32_t)(1000.f / ipc->cfg.control_hz));
  TickType_t last = xTaskGetTickCount();

  rover::UwbFix fix{};
  bool have_fix = false;

  while (true) {
    vTaskDelayUntil(&last, period);

    rover::UwbFix tmp{};
    if (xQueueReceive(ipc->q_uwb, &tmp, 0) == pdTRUE) {
      fix = tmp;
      have_fix = (fix.quality >= 0.5f);
    }
    if (!have_fix) {
      motor_set(false, true, ipc->hw.mL_en_gpio, ipc->hw.mL_dir_gpio, ML_CH, 0.f);
      motor_set(false, true, ipc->hw.mR_en_gpio, ipc->hw.mR_dir_gpio, MR_CH, 0.f);
      continue;
    }

    float x=0.f, y=0.f;
    solve_xy(fix.dA_m, fix.dB_m, ipc->cfg.anchor_separation_m, &x, &y);

    rover::NavEstimate nav{};
    nav.t_ms = now_ms();
    nav.dist_to_target_m = sqrtf(x*x + y*y);
    nav.quality = fix.quality;

    float bearing = atan2f(-y, -x);
    float heading_err = wrap_pi(bearing - yaw_est);
    nav.heading_err_rad = heading_err;

    if (!have_plan) {
      start_dist = nav.dist_to_target_m;
      step = start_dist / (float)ipc->cfg.num_waypoints;
      next_wp = 1;
      have_plan = true;
      ESP_LOGI(TAG, "plan start_dist=%.2f step=%.2f wps=%u",
               start_dist, step, ipc->cfg.num_waypoints);
    }

    bool aligned = fabsf(heading_err) < 0.25f;
    float omega = yaw_pid.step(heading_err, dt);
    if (omega > 1.f) omega = 1.f;
    if (omega < -1.f) omega = -1.f;

    float fwd = aligned ? 0.45f : 0.0f;
    float turn = omega * 0.35f;          // yaw -> differential (tune)

    float left  = fwd - turn;
    float right = fwd + turn;

    bool l_fwd = (left >= 0.f);
    bool r_fwd = (right >= 0.f);
    motor_set(true, l_fwd, ipc->hw.mL_en_gpio, ipc->hw.mL_dir_gpio, ML_CH, fabsf(left));
    motor_set(true, r_fwd, ipc->hw.mR_en_gpio, ipc->hw.mR_dir_gpio, MR_CH, fabsf(right));

    yaw_est = wrap_pi(yaw_est + omega * dt * 0.8f);

    // Waypoint trigger based on distance thresholds
    float cross = start_dist - (float)next_wp * step;
    if (next_wp <= ipc->cfg.num_waypoints && nav.dist_to_target_m <= cross) {
      // stop motors
      motor_set(false, true, ipc->hw.mL_en_gpio, ipc->hw.mL_dir_gpio, ML_CH, 0.f);
      motor_set(false, true, ipc->hw.mR_en_gpio, ipc->hw.mR_dir_gpio, MR_CH, 0.f);

      rover::SampleRequest req{};
      req.waypoint_idx = next_wp;
      req.nav = nav;
      req.t_ms = nav.t_ms;

      xEventGroupClearBits(ipc->events, rtos::EVT_SAMPLE_DONE);
      xQueueSend(ipc->q_sample_req, &req, portMAX_DELAY);

      (void)xEventGroupWaitBits(ipc->events, rtos::EVT_SAMPLE_DONE,
                                pdTRUE, pdFALSE, pdMS_TO_TICKS(5000));

      vTaskDelay(pdMS_TO_TICKS((uint32_t)ipc->cfg.waypoint_dwell_ms));
      next_wp++;
    }

    if (nav.dist_to_target_m <= ipc->cfg.stop_radius_m) {
      ESP_LOGI(TAG, "done dist=%.2f", nav.dist_to_target_m);
      motor_set(false, true, ipc->hw.mL_en_gpio, ipc->hw.mL_dir_gpio, ML_CH, 0.f);
      motor_set(false, true, ipc->hw.mR_en_gpio, ipc->hw.mR_dir_gpio, MR_CH, 0.f);
      have_plan = false;
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
  }
}

namespace tasks {

void start_all(const rtos::Ipc& ipc) {
  tasks_internal::start_uwb_task(ipc);
  tasks_internal::start_storage_task(ipc);
  tasks_internal::start_sampling_task(ipc);
  tasks_internal::start_ble_task(ipc);


  xTaskCreatePinnedToCore(control_task, "control_task", 8192, (void*)&ipc, 20, nullptr, 0);
}

}
