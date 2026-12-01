/**
 * @file motion_task.cpp
 * @brief Owns wheel-speed control and applies motion and braking commands.
 */
#include "../include/motion_task.hpp"
#include "../include/autonomous_control.hpp"
#include "../include/main.hpp"
#include "../include/manual_control.hpp"
#include "../include/motion_strategy.hpp"
#include "../include/shared_state.hpp"
#include "../lib/tb6612_encoder/tb6612_encoder.hpp"
#include "../lib/velocity_pid/velocity_pid.hpp"
#include <cmath>
#include <driver/gpio.h>
#include <esp_timer.h>

#if CONTROL_MODE == 1
static ManualControl motion_controller;
#else
static AutonomousControl motion_controller;
#endif

extern Tb6612Encoder motor_left;
extern Tb6612Encoder motor_right;
extern VelocityPid pid_left;
extern VelocityPid pid_right;

/**
 * @brief Main motion control task routine.
 *
 * Runs at a nominal 100 Hz. Uses measured elapsed time for wheel-speed
 * control. The autonomous strategy updates its steering targets at 20 Hz.
 *
 * @param pvParameters Pointer to the global SharedRobotState.
 */
void motion_task_routine(void *pvParameters) {
  SharedRobotState *state = static_cast<SharedRobotState *>(pvParameters);
  
  float target_rpm_l = 0.0f;
  float target_rpm_r = 0.0f;
  float current_e2 = 0.0f;

  bool prev_system_running = false;

  TickType_t last_wake_time = xTaskGetTickCount();
  const TickType_t freq_ticks = pdMS_TO_TICKS(10); // 100Hz

  int64_t last_time_us = esp_timer_get_time();
  int64_t last_pulse_l = 0;
  int64_t last_pulse_r = 0;
  int64_t enc_offset_l = 0;
  int64_t enc_offset_r = 0;

  motor_left.get_pulse_count(last_pulse_l);
  motor_right.get_pulse_count(last_pulse_r);

  uint32_t loop_counter = 0;
  uint32_t stop_hold_ticks = 0;

  gpio_config_t io_conf = {};
  io_conf.pin_bit_mask = (1ULL << GPIO_NUM_0);
  io_conf.mode = GPIO_MODE_INPUT;
  io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
  io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io_conf.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&io_conf);

  while (true) {
    int64_t current_pulse_l = 0;
    int64_t current_pulse_r = 0;
    motor_left.get_pulse_count(current_pulse_l);
    motor_right.get_pulse_count(current_pulse_r);

    int64_t current_time_us = esp_timer_get_time();
    int64_t delta_time_us = current_time_us - last_time_us;

    if (delta_time_us > 0) {
      float dt_s = static_cast<float>(delta_time_us) / 1000000.0f;
      float raw_rpm_l = 0.0f;
      float raw_rpm_r = 0.0f;

      motor_left.get_current_rpm(current_pulse_l, last_pulse_l, delta_time_us,
                                 raw_rpm_l);
      motor_right.get_current_rpm(current_pulse_r, last_pulse_r, delta_time_us,
                                  raw_rpm_r);

      // PCNT counts all four quadrature edges per encoder pulse.
      const float rpm_l = raw_rpm_l * 0.25f;
      const float rpm_r = raw_rpm_r * 0.25f;

      bool is_test_mode = false;
      float test_target_rpm_l_val = 0.0f;
      float test_target_rpm_r_val = 0.0f;
      
      StateSnapshot snap;
      portENTER_CRITICAL(&state->spinlock);
      for (int i = 0; i < ROBOT_NUM_SENSORS; i++) {
        snap.adc_raw[i] = state->adc_raw[i];
      }
      snap.line_calib = state->line_calib;
      snap.physical_config = state->physical_config;
      snap.manual_cmd_l = state->manual_cmd_l;
      snap.manual_cmd_r = state->manual_cmd_r;
      snap.loadcell_weight = state->loadcell_weight;
      snap.track_config = state->track_config;
      
      is_test_mode = state->test_mode_active;
      test_target_rpm_l_val = state->test_target_rpm_l;
      test_target_rpm_r_val = state->test_target_rpm_r;
      portEXIT_CRITICAL(&state->spinlock);

      // Route thresholds use raw quadrature counts relative to the start.
      int64_t relative_pulse_l = current_pulse_l - enc_offset_l;
      int64_t relative_pulse_r = current_pulse_r - enc_offset_r;
      snap.encoder_l = relative_pulse_l;
      snap.encoder_r = relative_pulse_r;

      // A wheel step test overrides the selected motion strategy.
      MotionOutput m_out;
      if (is_test_mode) {
        m_out.target_rpm_left = test_target_rpm_l_val;
        m_out.target_rpm_right = test_target_rpm_r_val;
        m_out.current_e2 = 0.0f;
        m_out.is_finished = false;
      } else {
        m_out = motion_controller.compute(snap, dt_s, loop_counter);
      }
      target_rpm_l = m_out.target_rpm_left;
      target_rpm_r = m_out.target_rpm_right;
      current_e2 = m_out.current_e2;

      bool current_system_running = false;
      bool current_soft_stop_req = false;
      portENTER_CRITICAL(&state->spinlock);
      current_system_running = state->system_running;
      current_soft_stop_req = state->soft_stop_request;
      portEXIT_CRITICAL(&state->spinlock);

      // Auto-stop logic when reaching the end of the track
      if (m_out.is_finished && current_system_running && !current_soft_stop_req) {
        portENTER_CRITICAL(&state->spinlock);
        state->soft_stop_request = true;
        current_soft_stop_req = true;
        portEXIT_CRITICAL(&state->spinlock);
      }

      // Treat releasing the active-low BOOT button as a start request.
      static uint32_t btn_press_ticks = 0;
      if (gpio_get_level(GPIO_NUM_0) == 0) {
        btn_press_ticks++;
      } else {
        // Require more than five 10 ms samples before accepting a press.
        if (btn_press_ticks > 5) {
          portENTER_CRITICAL(&state->spinlock);
          state->system_running = true; // Button ONLY starts the car
          state->soft_stop_request = false;
          current_system_running = true;
          current_soft_stop_req = false;
          portEXIT_CRITICAL(&state->spinlock);
        }
        btn_press_ticks = 0;
      }

      // Start each run with a fresh encoder reference and mission state.
      if (current_system_running && !prev_system_running) {
        enc_offset_l = current_pulse_l;
        enc_offset_r = current_pulse_r;
        stop_hold_ticks = 0;
        motion_controller.reset();
      }
      prev_system_running = current_system_running;

      float duty_l = 0.0f;
      float duty_r = 0.0f;

      if (!current_system_running) {
        // Idle leaves both motors free to roll.
        pid_left.reset();
        pid_right.reset();
        target_rpm_l = 0.0f;
        target_rpm_r = 0.0f;
        motor_left.coast();
        motor_right.coast();
      } else {
        if (current_soft_stop_req) {
          target_rpm_l = 0.0f;
          target_rpm_r = 0.0f;
        }

        // Hold the brake until both wheels stay below 2 RPM for 3 s.
        if (current_soft_stop_req) {
          if (std::abs(rpm_l) < 2.0f && std::abs(rpm_r) < 2.0f) {
            stop_hold_ticks++;
            if (stop_hold_ticks >= 300) {
              // Fully stopped, transition to IDLE
              portENTER_CRITICAL(&state->spinlock);
              state->system_running = false;
              state->soft_stop_request = false;
              current_system_running = false;
              portEXIT_CRITICAL(&state->spinlock);
              stop_hold_ticks = 0;
            }
          } else {
            stop_hold_ticks = 0;
          }
        } else {
          stop_hold_ticks = 0;
        }

        // A zero step-test target still passes through the wheel controller.
        if (target_rpm_l == 0.0f && target_rpm_r == 0.0f && !is_test_mode) {
          pid_left.reset();
          pid_right.reset();
          motor_left.short_brake();
          motor_right.short_brake();
        } else {
          // Apply the gains from the shared snapshot on the controller's core.
          const auto &config = snap.physical_config;
          pid_left.set_tunings(config.kp_l, config.ki_l, config.kd_l);
          pid_right.set_tunings(config.kp_r, config.ki_r, config.kd_r);
          pid_left.set_target_velocity(target_rpm_l);
          pid_right.set_target_velocity(target_rpm_r);
          duty_l = pid_left.compute(rpm_l, dt_s);
          duty_r = pid_right.compute(rpm_r, dt_s);
          motor_left.set_duty_cycle(duty_l);
          motor_right.set_duty_cycle(duty_r);
        }
      }

      // Atomically update state for the Telemetry Task
      portENTER_CRITICAL(&state->spinlock);
      state->encoder_left = relative_pulse_l;
      state->encoder_right = relative_pulse_r;
      state->pwm_left = duty_l;
      state->pwm_right = duty_r;
      state->target_rpm_left = target_rpm_l;
      state->target_rpm_right = target_rpm_r;
      state->actual_rpm_left = rpm_l;
      state->actual_rpm_right = rpm_r;
      state->current_e2 = current_e2;
      portEXIT_CRITICAL(&state->spinlock);
    }

    last_pulse_l = current_pulse_l;
    last_pulse_r = current_pulse_r;
    last_time_us = current_time_us;
    loop_counter++;

    vTaskDelayUntil(&last_wake_time, freq_ticks);
  }
}
