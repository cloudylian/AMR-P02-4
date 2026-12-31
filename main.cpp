// =====================================================================
//  Robot AMR differential drive — micro-ROS (ROS 2 Jazzy) di ESP32-S3
//
//  Subscribe : /cmd_vel  (geometry_msgs/Twist)   -> kecepatan robot
//  Publish   : /odom     (nav_msgs/Odometry)     -> posisi & kecepatan
//  (/tf odom->base_link dibuat di sisi ROS oleh scripts/odom_tf.py)
//
//  Struktur:
//   - controlTask (core 1, 50 Hz): baca encoder, PID roda, hitung odometri.
//     Tetap jalan walau WiFi/agent putus, dan motor berhenti otomatis.
//   - loop(): urus koneksi micro-ROS (reconnect otomatis) dan publish.
// =====================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>

#include <ESP32Encoder.h>
#include <ArduinoOTA.h>

#include "config.h"
#include "wifi_secrets.h"

#if !defined(MICRO_ROS_TRANSPORT_ARDUINO_WIFI)
#error "Set board_microros_transport = wifi di platformio.ini"
#endif

// ---------------------------------------------------------------------
//  Status LED (RGB bawaan devkit, GPIO48)
// ---------------------------------------------------------------------
static void led(uint8_t r, uint8_t g, uint8_t b) {
#ifdef RGB_BUILTIN
  if (!STATUS_LED_ENABLE) { r = g = b = 0; }   // LED dimatikan
  neopixelWrite(RGB_BUILTIN, r, g, b);
#endif
}

// ---------------------------------------------------------------------
//  Log: ke Serial (USB) dan ke klien WiFi di port 23 (./scripts/fw.sh monitor)
// ---------------------------------------------------------------------
static WiFiServer logServer(LOG_PORT);
static WiFiClient logClient;

static void logf(const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.print(buf);
  if (logClient && logClient.connected()) logClient.print(buf);
}

static void logPoll() {
  if (logServer.hasClient()) {
    if (logClient) logClient.stop();          // hanya satu penonton log
    logClient = logServer.available();
    logClient.setNoDelay(true);
    logClient.printf("=== Log AMR ESP32 %s (Ctrl+C untuk keluar) ===\n",
                     WiFi.localIP().toString().c_str());
  }
}

// ---------------------------------------------------------------------
//  Motor
// ---------------------------------------------------------------------
enum { CH_L_A = 0, CH_L_B = 1, CH_R_A = 2, CH_R_B = 3 };

static void pwmAttach(int pin, int ch) {
  ledcSetup(ch, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(pin, ch);
  ledcWrite(ch, 0);
}

static void motorsInit() {
#if MOTOR_DRIVER == DRIVER_TB6612
  pinMode(L_IN1_PIN, OUTPUT); pinMode(L_IN2_PIN, OUTPUT);
  pinMode(R_IN1_PIN, OUTPUT); pinMode(R_IN2_PIN, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);  digitalWrite(STBY_PIN, HIGH);
  pwmAttach(L_PWM_PIN, CH_L_A);
  pwmAttach(R_PWM_PIN, CH_R_A);
#else
  pwmAttach(L_RPWM_PIN, CH_L_A); pwmAttach(L_LPWM_PIN, CH_L_B);
  pwmAttach(R_RPWM_PIN, CH_R_A); pwmAttach(R_LPWM_PIN, CH_R_B);
#endif
}

// pwm: -PWM_MAX .. +PWM_MAX (positif = maju)
static void motorWrite(bool left, int pwm) {
  if (left ? L_MOTOR_INVERT : R_MOTOR_INVERT) pwm = -pwm;
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  int duty = abs(pwm);
#if MOTOR_DRIVER == DRIVER_TB6612
  int in1 = left ? L_IN1_PIN : R_IN1_PIN;
  int in2 = left ? L_IN2_PIN : R_IN2_PIN;
  int ch  = left ? CH_L_A : CH_R_A;
  if (pwm > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else if (pwm < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else              { digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); }  // rem
  ledcWrite(ch, duty);
#else
  int chFwd = left ? CH_L_A : CH_R_A;
  int chRev = left ? CH_L_B : CH_R_B;
  ledcWrite(chFwd, pwm > 0 ? duty : 0);
  ledcWrite(chRev, pwm < 0 ? duty : 0);
#endif
}

// ---------------------------------------------------------------------
//  PID kecepatan roda
// ---------------------------------------------------------------------
struct Pid { float integ = 0; };

static int pidStep(Pid &p, float target, float meas, float dt) {
  if (fabsf(target) < 0.005f) { p.integ = 0; return 0; }   // berhenti
  float err = target - meas;
  p.integ = constrain(p.integ + err * dt, -PID_I_LIMIT, PID_I_LIMIT);
  float out = PID_FF * target + PID_KP * err + PID_KI * p.integ;
  int pwm = (int)out;
  if (pwm > 0 && pwm < PWM_DEADBAND)  pwm = PWM_DEADBAND;
  if (pwm < 0 && pwm > -PWM_DEADBAND) pwm = -PWM_DEADBAND;
  return constrain(pwm, -PWM_MAX, PWM_MAX);
}

// ---------------------------------------------------------------------
//  State bersama antara controlTask dan loop()
// ---------------------------------------------------------------------
struct RobotState {
  float x = 0, y = 0, th = 0;   // pose di frame odom
  float v = 0, w = 0;           // kecepatan terukur
};

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static RobotState state;
static volatile float cmdV = 0, cmdW = 0;
static volatile uint32_t lastCmdMs = 0;
static volatile bool otaActive = false;   // true saat firmware baru sedang diterima lewat WiFi

static ESP32Encoder encL, encR;
static const float M_PER_TICK = (2.0f * PI * WHEEL_RADIUS) / TICKS_PER_REV;

static void controlTask(void *) {
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
  TickType_t wake = xTaskGetTickCount();
  int64_t prevL = 0, prevR = 0;
  uint32_t prevUs = micros();
  float vLf = 0, vRf = 0;   // kecepatan roda tersaring
  Pid pidL, pidR;
  RobotState s;

  for (;;) {
    vTaskDelayUntil(&wake, period);
    uint32_t nowUs = micros();
    float dt = (nowUs - prevUs) * 1e-6f;
    prevUs = nowUs;
    if (dt <= 0) continue;

    // --- encoder ---
    int64_t cL = encL.getCount(), cR = encR.getCount();
    if (L_ENC_INVERT) cL = -cL;
    if (R_ENC_INVERT) cR = -cR;
    float dL = (cL - prevL) * M_PER_TICK;
    float dR = (cR - prevR) * M_PER_TICK;
    prevL = cL; prevR = cR;
    vLf = 0.7f * vLf + 0.3f * (dL / dt);
    vRf = 0.7f * vRf + 0.3f * (dR / dt);

    // --- target kecepatan roda dari /cmd_vel ---
    float v = cmdV, w = cmdW;
    if (millis() - lastCmdMs > CMD_VEL_TIMEOUT_MS) { v = 0; w = 0; }
    float tL = v - w * WHEEL_SEPARATION / 2.0f;
    float tR = v + w * WHEEL_SEPARATION / 2.0f;
    float m = fmaxf(fabsf(tL), fabsf(tR));
    if (m > MAX_WHEEL_SPEED) { tL *= MAX_WHEEL_SPEED / m; tR *= MAX_WHEEL_SPEED / m; }

    if (otaActive) { motorWrite(true, 0); motorWrite(false, 0); continue; }   // diam saat update OTA
    motorWrite(true,  pidStep(pidL, tL, vLf, dt));
    motorWrite(false, pidStep(pidR, tR, vRf, dt));

    // --- odometri ---
    float d   = (dL + dR) / 2.0f;
    float dth = (dR - dL) / WHEEL_SEPARATION;
    s.x  += d * cosf(s.th + dth / 2.0f);
    s.y  += d * sinf(s.th + dth / 2.0f);
    s.th  = atan2f(sinf(s.th + dth), cosf(s.th + dth));
    s.v   = (vLf + vRf) / 2.0f;
    s.w   = (vRf - vLf) / WHEEL_SEPARATION;

    portENTER_CRITICAL(&mux);
    state = s;
    portEXIT_CRITICAL(&mux);
  }
}

// ---------------------------------------------------------------------
//  micro-ROS
// ---------------------------------------------------------------------
static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rcl_subscription_t cmdSub;
static rcl_publisher_t odomPub;
static rclc_executor_t executor;

static geometry_msgs__msg__Twist cmdMsg;
static nav_msgs__msg__Odometry odomMsg;

static char odomFrame[] = ODOM_FRAME;
static char baseFrame[] = BASE_FRAME;

enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static AgentState agentState = WAITING_AGENT;

#define RCCHECK(fn) { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) { \
  logf("micro-ROS gagal: %s (rc=%d)\n", #fn, (int)rc); return false; } }
#define EVERY_MS(ms, body) do { static uint32_t _t = 0; \
  if (millis() - _t >= (ms)) { _t = millis(); body; } } while (0)

static void setStr(rosidl_runtime_c__String &s, char *buf) {
  s.data = buf; s.size = strlen(buf); s.capacity = s.size + 1;
}

static void cmdVelCallback(const void *msgin) {
  const auto *m = (const geometry_msgs__msg__Twist *)msgin;
  cmdV = m->linear.x;
  cmdW = m->angular.z;
  lastCmdMs = millis();
}

static void initMessages() {
  setStr(odomMsg.header.frame_id, odomFrame);
  setStr(odomMsg.child_frame_id, baseFrame);
  // kovarian: x, y, yaw cukup yakin; z/roll/pitch tidak dipakai (2D)
  const double big = 1e6;
  double pc[6] = {0.01, 0.01, big, big, big, 0.05};
  double tc[6] = {0.01, big, big, big, big, 0.05};
  for (int i = 0; i < 6; i++) {
    odomMsg.pose.covariance[i * 7]  = pc[i];
    odomMsg.twist.covariance[i * 7] = tc[i];
  }
}

static bool createEntities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, NODE_NAME, "", &support));
  RCCHECK(rclc_subscription_init_default(&cmdSub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
  RCCHECK(rclc_publisher_init_default(&odomPub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
  executor = rclc_executor_get_zero_initialized_executor();
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &cmdSub, &cmdMsg,
      &cmdVelCallback, ON_NEW_DATA));
  rmw_uros_sync_session(1000);   // samakan jam ESP32 dengan komputer
  return true;
}

static void destroyEntities() {
  rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
  (void)rcl_publisher_fini(&odomPub, &node);
  (void)rcl_subscription_fini(&cmdSub, &node);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

static void publishOdom() {
  RobotState s;
  portENTER_CRITICAL(&mux);
  s = state;
  portEXIT_CRITICAL(&mux);

  int64_t ns = rmw_uros_epoch_nanos();
  builtin_interfaces__msg__Time stamp;
  stamp.sec = (int32_t)(ns / 1000000000LL);
  stamp.nanosec = (uint32_t)(ns % 1000000000LL);

  float qz = sinf(s.th / 2.0f), qw = cosf(s.th / 2.0f);

  odomMsg.header.stamp = stamp;
  odomMsg.pose.pose.position.x = s.x;
  odomMsg.pose.pose.position.y = s.y;
  odomMsg.pose.pose.orientation.z = qz;
  odomMsg.pose.pose.orientation.w = qw;
  odomMsg.twist.twist.linear.x = s.v;
  odomMsg.twist.twist.angular.z = s.w;
  (void)rcl_publish(&odomPub, &odomMsg, NULL);
}

// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== AMR micro-ROS ESP32-S3 ===");
  led(20, 0, 0);   // merah: belum konek

  motorsInit();
  motorWrite(true, 0);
  motorWrite(false, 0);

  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  encL.attachFullQuad(L_ENC_A_PIN, L_ENC_B_PIN);
  encR.attachFullQuad(R_ENC_A_PIN, R_ENC_B_PIN);
  encL.clearCount();
  encR.clearCount();

  xTaskCreatePinnedToCore(controlTask, "control", 4096, NULL, 5, NULL, 1);

  // --- Diagnosa WiFi: daftar jaringan terlihat + alasan gagal konek ---
  WiFi.mode(WIFI_STA);
  int n = WiFi.scanNetworks();
  Serial.printf("Scan WiFi: %d jaringan terlihat\n", n);
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) == WIFI_SSID)
      Serial.printf("  -> \"%s\" ditemukan, sinyal %d dBm, channel %d\n",
                    WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i));
  }
  WiFi.scanDelete();
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    uint8_t r = info.wifi_sta_disconnected.reason;
    const char *why = (r == 201) ? "SSID tidak ditemukan"
                    : (r == 15 || r == 202 || r == 2 || r == 204) ? "password salah / autentikasi gagal"
                    : "lainnya";
    Serial.printf("WiFi gagal konek, alasan %d (%s)\n", r, why);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);

  Serial.printf("Konek WiFi \"%s\" ...\n", WIFI_SSID);
  static char ssid[] = WIFI_SSID;
  static char pass[] = WIFI_PASSWORD;
  set_microros_wifi_transports(ssid, pass, AGENT_IP, AGENT_PORT);
  WiFi.setSleep(false);   // latensi lebih rendah

  // --- Upload firmware lewat WiFi (OTA) ---
  ArduinoOTA.setHostname(OTA_HOSTNAME);          // -> OTA_HOSTNAME.local
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() {
    otaActive = true;
    cmdV = 0; cmdW = 0;
    logf("OTA: menerima firmware baru, motor dihentikan...\n");
  });
  ArduinoOTA.onEnd([]() { logf("\nOTA: selesai, restart.\n"); });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    static int last = -1;
    int pct = done * 100 / total;
    if (pct / 10 != last) { last = pct / 10; logf("OTA: %d%%\n", pct); }
  });
  ArduinoOTA.onError([](ota_error_t e) {
    otaActive = false;
    logf("OTA gagal (kode %u)%s\n", e, e == OTA_AUTH_ERROR ? ": password OTA salah" : "");
  });
  ArduinoOTA.begin();
  logServer.begin();
  logServer.setNoDelay(true);
  logf("OTA siap: %s.local / %s\n", OTA_HOSTNAME, WiFi.localIP().toString().c_str());
  logf("WiFi OK, IP ESP32: %s, agent: %s:%d\n",
                WiFi.localIP().toString().c_str(),
                AGENT_IP.toString().c_str(), AGENT_PORT);

  initMessages();
  led(20, 10, 0);  // kuning: menunggu agent
}

static void logStatus() {
  static const char *names[] = {"menunggu agent", "agent ada", "TERSAMBUNG", "terputus"};
  RobotState s;
  portENTER_CRITICAL(&mux);
  s = state;
  portEXIT_CRITICAL(&mux);
  logf("[%lus] ROS: %s | WiFi %d dBm | odom x=%.2f y=%.2f th=%.0f deg | cmd v=%.2f w=%.2f\n",
       millis() / 1000, names[agentState], WiFi.RSSI(), s.x, s.y, s.th * 57.2958f,
       (float)cmdV, (float)cmdW);
}

void loop() {
  ArduinoOTA.handle();
  logPoll();
  EVERY_MS(10000, logStatus());
  if (otaActive) return;
  switch (agentState) {
    case WAITING_AGENT:
      EVERY_MS(500, agentState = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
                                     ? AGENT_AVAILABLE : WAITING_AGENT);
      break;

    case AGENT_AVAILABLE:
      if (createEntities()) {
        agentState = AGENT_CONNECTED;
        logf("Tersambung ke micro-ROS agent\n");
        led(0, 20, 0);   // hijau: tersambung
      } else {
        destroyEntities();
        agentState = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:
      EVERY_MS(1000, agentState = (rmw_uros_ping_agent(100, 3) == RMW_RET_OK)
                                      ? AGENT_CONNECTED : AGENT_DISCONNECTED);
      if (agentState == AGENT_CONNECTED) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2));
        EVERY_MS(1000 / ODOM_PUBLISH_HZ, publishOdom());
        EVERY_MS(60000, rmw_uros_sync_session(100));
      }
      break;

    case AGENT_DISCONNECTED:
      logf("Agent terputus, mencoba lagi...\n");
      cmdV = 0; cmdW = 0;
      destroyEntities();
      agentState = WAITING_AGENT;
      led(20, 10, 0);
      break;
  }
  delay(1);
}
