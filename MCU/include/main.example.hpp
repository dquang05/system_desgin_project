#pragma once

#include <stdint.h>
#include <driver/gpio.h>

// ==================== SYSTEM CONFIGURATION ====================

// --- Wi-Fi Target Selection ---
// Set to 1 to connect to Laptop Hotspot, 0 to connect to Home Router
#define USE_LAPTOP_HOTSPOT 1

// 0 selects autonomous operation. 1 selects the manual RPM strategy.
#define CONTROL_MODE 0

// --- Wi-Fi Credentials ---
constexpr char WIFI_HOTSPOT_SSID[] = "<YOUR_HOTSPOT_SSID>";
constexpr char WIFI_HOTSPOT_PASS[] = "<YOUR_HOTSPOT_PASSWORD>";

constexpr char WIFI_ROUTER_SSID[] = "<YOUR_ROUTER_SSID>";
constexpr char WIFI_ROUTER_PASS[] = "<YOUR_ROUTER_PASSWORD>";

// --- Telemetry Networking ---
#if USE_LAPTOP_HOTSPOT
// IP of the laptop when it is hosting a mobile hotspot (usually 192.168.137.1 on Windows)
constexpr char UDP_TARGET_IP[] = "<YOUR_DASHBOARD_HOTSPOT_IP>";
#else
constexpr char UDP_TARGET_IP[] = "<YOUR_DASHBOARD_LAN_IP>";
#endif

constexpr uint16_t UDP_TARGET_PORT = 54321;
constexpr uint16_t UDP_LISTEN_PORT = 54322;


// ==================== HARDWARE PIN MAPPING ====================

// --- TB6612FNG Motor Driver Pins ---
constexpr int PIN_MOTOR_L_PWM = 25;
constexpr int PIN_MOTOR_L_IN1 = 26;
constexpr int PIN_MOTOR_L_IN2 = 27;

constexpr int PIN_MOTOR_R_PWM = 14;
constexpr int PIN_MOTOR_R_IN1 = 16;
constexpr int PIN_MOTOR_R_IN2 = 17;

// --- JGB37-520 Encoder Pins (Must support interrupts) ---
constexpr int PIN_ENC_L_A = 18;
constexpr int PIN_ENC_L_B = 19;

constexpr int PIN_ENC_R_A = 22;
constexpr int PIN_ENC_R_B = 21;

// --- 5-Channel Line Sensor Pins ---
// The ADC1 channels are declared in adc_dma.hpp. app_main maps logical
// sensor order to GPIO 33, 32, 35, 34, and 36 for the production board.

// --- HX711 Loadcell Pins ---
constexpr gpio_num_t PIN_LOADCELL_DT = GPIO_NUM_23;
constexpr gpio_num_t PIN_LOADCELL_SCK = GPIO_NUM_13;

// --- Wi-Fi Switch Pin ---
constexpr gpio_num_t PIN_WIFI_SWITCH = GPIO_NUM_4;


// ==================== INITIAL DEFAULT PID & PHYSICS ====================
// Geometry is used directly. The tunable defaults apply until NVS is loaded.

constexpr float DEFAULT_PHYS_WHEEL_BASE_MM = 260.0f;
constexpr float DEFAULT_PHYS_WHEEL_RADIUS_MM = 40.0f;
constexpr float DEFAULT_PHYS_SENSOR_DISTANCE_MM = 17.0f;
constexpr int PHYS_ENCODER_PPR = 330;

// Wheel-speed gains. Set both Kd values to zero for PI control.
constexpr float DEFAULT_KP_L = 1.0f;
constexpr float DEFAULT_KI_L = 0.1f;
constexpr float DEFAULT_KD_L = 0.05f;

constexpr float DEFAULT_KP_R = 1.0f;
constexpr float DEFAULT_KI_R = 0.1f;
constexpr float DEFAULT_KD_R = 0.05f;

// Line-tracker profiles for normal segments, the curve, and the exit.
constexpr float DEFAULT_KP = 0.0f;
constexpr float DEFAULT_KD = 0.0f;
constexpr float DEFAULT_PID_TAU = 0.05f;
constexpr float DEFAULT_KP_LOAD1 = 0.0f;
constexpr float DEFAULT_KD_LOAD1 = 0.0f;
constexpr float DEFAULT_PID_TAU_LOAD1 = 0.05f;
constexpr float DEFAULT_KP_LOAD2 = 0.0f;
constexpr float DEFAULT_KD_LOAD2 = 0.0f;
constexpr float DEFAULT_PID_TAU_LOAD2 = 0.05f;
constexpr float DEFAULT_SENSOR_WEIGHT_04 = 4.0f;
constexpr float DEFAULT_SENSOR_WEIGHT_13 = 2.0f;

// Optional encoder-guided segments after pickup.
constexpr bool DEFAULT_FUZZY_MODE = false;
constexpr float DEFAULT_BLIND_SEG1_RPM_L = 80.0f;
constexpr float DEFAULT_BLIND_SEG1_RPM_R = 80.0f;
constexpr int64_t DEFAULT_BLIND_SEG1_PULSES_L = 1000;
constexpr int64_t DEFAULT_BLIND_SEG1_PULSES_R = 1000;
constexpr float DEFAULT_BLIND_SEG2_RPM_L = 60.0f;
constexpr float DEFAULT_BLIND_SEG2_RPM_R = 100.0f;
constexpr int64_t DEFAULT_BLIND_SEG2_PULSES_L = 1500;
constexpr int64_t DEFAULT_BLIND_SEG2_PULSES_R = 1500;
constexpr float DEFAULT_BLIND_SEG3_RPM_L = 80.0f;
constexpr float DEFAULT_BLIND_SEG3_RPM_R = 80.0f;
