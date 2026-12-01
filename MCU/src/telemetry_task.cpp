/**
 * @file telemetry_task.cpp
 * @brief FreeRTOS task for sending telemetry data over UDP.
 *
 * Packages the robot's current state (RPM, PWM, encoder values, ADC, loadcell)
 * into a JSON string and sends it via Wi-Fi to a ground station for logging.
 */
#include "../include/telemetry_task.hpp"
#include "../include/main.hpp"
#include "../include/shared_state.hpp"
#include "../lib/wifi_manager/wifi_manager.hpp"
#include <cstdio>
#include <esp_timer.h>

extern wifi_manager::WifiManager wifi;

/**
 * @brief Sends dashboard telemetry at a nominal rate of 50 Hz.
 *
 * Serializes a locked snapshot outside the critical section and sends it over
 * UDP while Wi-Fi is connected.
 *
 * @param pvParameters Pointer to the global SharedRobotState.
 */
void telemetry_task_routine(void *pvParameters) {
  SharedRobotState *state = static_cast<SharedRobotState *>(pvParameters);
  const TickType_t freq_ticks = pdMS_TO_TICKS(20);
  TickType_t last_wake_time = xTaskGetTickCount();
  char json_buf[1024];

  while (true) {
    // Read isolated snapshot
    SharedRobotState local_state;
    portENTER_CRITICAL(&state->spinlock);
    local_state = *state;
    portEXIT_CRITICAL(&state->spinlock);

    // Keep the field names, units, and array ordering aligned with the UI.
    int len = snprintf(
        json_buf, sizeof(json_buf),
        "{\"ts\":%lu,\"enc\":[%lld,%lld],\"pwm\":[%.2f,%.2f],\"adc\":[%lu,%lu,%"
        "lu,%lu,%lu],\"rpm_tgt\":[%.2f,%.2f],\"rpm_act\":[%.2f,%.2f],\"e2\":%."
        "2f,\"weight\":%.2f,\"v_ref\":%.2f,\"v_ref_turn\":%.2f,\"pid\":{\"L\":["
        "%.4f,%.4f,%.4f],"
        "\"R\":[%.4f,%.4f,%.4f],\"T\":[%.4f,%.4f,%.4f],\"T1\":[%.4f,%.4f,%.4f],"
        "\"T2\":[%.4f,%.4f,%.4f],\"W\":[%.3f,%.3f]},"
        "\"fuzzy\":%d,\"blind\":{\"s1\":[%.2f,%.2f,%lld,%lld],\"s2\":[%.2f,%.2f,%lld,%lld],\"s3\":[%.2f,%.2f]}}",
        (uint32_t)(esp_timer_get_time() / 1000), local_state.encoder_left,
        local_state.encoder_right, local_state.pwm_left, local_state.pwm_right,
        local_state.adc_raw[0], local_state.adc_raw[1], local_state.adc_raw[2],
        local_state.adc_raw[3], local_state.adc_raw[4],
        local_state.target_rpm_left, local_state.target_rpm_right,
        local_state.actual_rpm_left, local_state.actual_rpm_right,
        local_state.current_e2, local_state.loadcell_weight,
        local_state.physical_config.v_ref,
        local_state.physical_config.v_ref_turn,
        local_state.physical_config.kp_l, local_state.physical_config.ki_l,
        local_state.physical_config.kd_l, local_state.physical_config.kp_r,
        local_state.physical_config.ki_r, local_state.physical_config.kd_r,
        local_state.physical_config.kp,
        local_state.physical_config.kd,
        local_state.physical_config.pid_tau,
        local_state.physical_config.kp_load1,
        local_state.physical_config.kd_load1,
        local_state.physical_config.pid_tau_load1,
        local_state.physical_config.kp_load2,
        local_state.physical_config.kd_load2,
        local_state.physical_config.pid_tau_load2,
        local_state.physical_config.sensor_weight_04,
        local_state.physical_config.sensor_weight_13,
        local_state.track_config.fuzzy_mode ? 1 : 0,
        local_state.track_config.blind_seg1_rpm_l,
        local_state.track_config.blind_seg1_rpm_r,
        local_state.track_config.blind_seg1_pulses_l,
        local_state.track_config.blind_seg1_pulses_r,
        local_state.track_config.blind_seg2_rpm_l,
        local_state.track_config.blind_seg2_rpm_r,
        local_state.track_config.blind_seg2_pulses_l,
        local_state.track_config.blind_seg2_pulses_r,
        local_state.track_config.blind_seg3_rpm_l,
        local_state.track_config.blind_seg3_rpm_r);

    // snprintf returns the full required length even if it truncates.
    if (len > 0 && static_cast<size_t>(len) < sizeof(json_buf) &&
        wifi.is_connected()) {
      wifi.send_log_data(UDP_TARGET_IP, UDP_TARGET_PORT,
                         reinterpret_cast<const uint8_t *>(json_buf), len);
    }

    vTaskDelayUntil(&last_wake_time, freq_ticks);
  }
}
