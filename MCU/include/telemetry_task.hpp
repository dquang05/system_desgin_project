#pragma once

/**
 * @brief Serializes and transmits the shared telemetry snapshot over UDP.
 * @param pvParameters Pointer to the shared robot state.
 */
void telemetry_task_routine(void *pvParameters);
