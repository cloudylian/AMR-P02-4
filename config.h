// =====================================================================
//  Konfigurasi robot AMR — ubah sesuai hardware Anda
// =====================================================================
#pragma once

// ---------- micro-ROS agent (komputer yang menjalankan scripts/agent.sh) ----------
// IP komputer di jaringan WiFi yang sama dengan ESP32. Cek dengan: ip -4 addr
#define AGENT_IP    IPAddress(10, 17, 36, 197)
#define AGENT_PORT  8888
#define NODE_NAME   "amr_esp32"
#define OTA_HOSTNAME "amr-esp32"    // upload WiFi: ./scripts/fw.sh ota  (alamat amr-esp32.local)
#define LOG_PORT    23              // log lewat WiFi: ./scripts/fw.sh monitor

// ---------- Pilih driver motor ----------
#define DRIVER_TB6612   1
#define DRIVER_BTS7960  2
#define MOTOR_DRIVER    DRIVER_TB6612      // ganti ke DRIVER_BTS7960 bila perlu

// ---------- Pin motor (hindari GPIO 0,3,19,20,26-37,45,46 pada N16R8) ----------
#if MOTOR_DRIVER == DRIVER_TB6612
  // TB6612FNG: motor A = kiri, motor B = kanan
  #define L_PWM_PIN   4    // PWMA
  #define L_IN1_PIN   5    // AIN1
  #define L_IN2_PIN   6    // AIN2
  #define R_PWM_PIN   7    // PWMB
  #define R_IN1_PIN   15   // BIN1
  #define R_IN2_PIN   16   // BIN2
  #define STBY_PIN    17   // STBY
#elif MOTOR_DRIVER == DRIVER_BTS7960
  // BTS7960: R_EN dan L_EN disambung ke 3.3V
  #define L_RPWM_PIN  4    // kiri maju
  #define L_LPWM_PIN  5    // kiri mundur
  #define R_RPWM_PIN  6    // kanan maju
  #define R_LPWM_PIN  7    // kanan mundur
#endif

// ---------- Pin encoder (kuadratur A/B) ----------
#define L_ENC_A_PIN  10
#define L_ENC_B_PIN  11
#define R_ENC_A_PIN  12
#define R_ENC_B_PIN  13

// Balik arah bila robot berputar/mundur saat disuruh maju
#define L_MOTOR_INVERT  false
#define R_MOTOR_INVERT  false
#define L_ENC_INVERT    false
#define R_ENC_INVERT    false

// ---------- Mekanik robot ----------
#define WHEEL_RADIUS      0.0325f   // meter (roda diameter 65 mm)
#define WHEEL_SEPARATION  0.200f    // meter, jarak tengah roda kiri-kanan
#define TICKS_PER_REV     1320.0f   // tick per 1 putaran RODA (PPR x gear ratio x 4)
#define MAX_WHEEL_SPEED   0.50f     // m/s, kecepatan maksimal roda

// ---------- PWM ----------
#define PWM_FREQ_HZ   20000
#define PWM_BITS      10
#define PWM_MAX       1023

// ---------- PID kecepatan roda (satuan: PWM per m/s) ----------
#define PID_FF        (PWM_MAX / MAX_WHEEL_SPEED)  // feed-forward
#define PID_KP        600.0f
#define PID_KI        3000.0f
#define PID_I_LIMIT   0.15f      // batas integral (m)
#define PWM_DEADBAND  60         // PWM minimum agar motor mulai berputar

// ---------- Timing ----------
#define CONTROL_HZ          50     // loop PID & odometri
#define ODOM_PUBLISH_HZ     20     // publish /odom
#define CMD_VEL_TIMEOUT_MS  500    // motor berhenti bila /cmd_vel tidak datang

// ---------- LED RGB bawaan (GPIO48) ----------
#define STATUS_LED_ENABLE  true    // true = LED menunjukkan status koneksi

// ---------- Frame TF ----------
#define ODOM_FRAME  "odom"
#define BASE_FRAME  "base_link"
