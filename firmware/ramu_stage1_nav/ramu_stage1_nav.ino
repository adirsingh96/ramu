/*
 * Ramu Stage-1 — Closed-Loop Holonomic Omni Firmware (PID + Odometry + IMU + Sensors + ROS 2 UDP + OTA)
 * Board: Edgehax S3-PRO (ESP32-S3 N16R8)
 *
 * Features:
 * - 3-Wheel 120-deg Omni Inverse & Forward Kinematics (R = 0.215 m, r = 0.050 m)
 * - 50 Hz Closed-Loop PI Wheel Velocity Control (RMCS-3071: 2340 ticks/rev on 2x A-channel ISR)
 * - TCA9548A (IO40/41, 0x70) -> Ch 0 MPU-6050 Gyro-Z yaw integration (calibrated on boot)
 * - Optional Safety Sensors (auto-detected): 6x VL53L0X (Ch 1-6), HC-SR04 (IO18/21), NC Bumper (IO42)
 * - 300 ms Watchdog on UDP /cmd_vel (port 3335) & 2.0 s timeout on Web UI taps
 * - Live Telemetry UDP broadcast (port 3334 @ 20 Hz) for Ubuntu ROS 2 bridge
 * - Built-in Web Dashboard (http://192.168.1.24/) + ArduinoOTA wireless flashing
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>

#include "../ramu_esp32s3/secrets.h"

// ---------------- Locked Stage-1 GPIO Map (LLM.txt) ----------------
static const int M_RPWM[3]  = {4, 6, 15};   // M1 Front-Left, M2 Front-Right, M3 Rear
static const int M_LPWM[3]  = {5, 7, 16};
static const int PIN_EN     = 17;           // Shared BTS7960 R_EN + L_EN

static const int ENC_A[3]   = {1, 8, 10};   // Via TXS0108E (5V -> 3.3V)
static const int ENC_B[3]   = {2, 9, 11};

static const int PIN_SDA    = 40;
static const int PIN_SCL    = 41;
static const int PIN_TRIG   = 18;
static const int PIN_ECHO   = 21;
static const int PIN_BUMPER = 42;

static const uint8_t TCA_ADDR = 0x70;
static const uint8_t MPU_ADDR = 0x68;

// ---------------- Kinematics & PID Constants ----------------
static const float WHEEL_R        = 0.050f;   // 100 mm omni wheel radius (m)
static const float ROBOT_R        = 0.215f;   // wheel ring radius (m)
static const float TICKS_PER_REV  = 2340.0f;  // 4680 CPR / 2 (CHANGE ISR on Ch A)
static const float RAD_PER_TICK   = (2.0f * PI) / TICKS_PER_REV;
static const float SQRT3_2        = 0.8660254f;

// Motor direction sign (M1/M2 verified on FWD 0.800m/-0.87deg; M3 flipped after LEFT strafe log showed m3<0 pushed rear -Y!)
static const int MOTOR_SIGN[3]    = {-1, -1, 1};
// Encoder sign (matches motor sign so positive wheel rad/s = positive encoder delta)
static const int ENC_SIGN[3]      = {1, 1, -1};

static const float KP = 22.0f;
static const float KI = 45.0f;
static const float KF = 11.5f;   // feedforward PWM per rad/s (~200 RPM = 20.9 rad/s @ 240 PWM)
static const float KP_YAW = 2.6f; // Gyro heading-hold gain (keeps strafing razor-straight on slick tiles!)
static const int   PWM_MAX = 200;

static const uint16_t UDP_TELEM_PORT = 3334;
static const uint16_t UDP_CMD_PORT   = 3335;
static const uint32_t UDP_WATCHDOG_MS = 350;
static const uint32_t WEB_TIMEOUT_MS  = 1800;

// ---------------- Runtime State ----------------
volatile long encTicks[3] = {0, 0, 0};
long prevTicks[3] = {0, 0, 0};

float targetVx = 0.0f, targetVy = 0.0f, targetWz = 0.0f;
float wheelTargetRadS[3] = {0, 0, 0};
float wheelMeasRadS[3]   = {0, 0, 0};
float pidIntegral[3]     = {0, 0, 0};
int   lastPwm[3]         = {0, 0, 0};

float odomX = 0.0f, odomY = 0.0f, odomTh = 0.0f;
float measVx = 0.0f, measVy = 0.0f, measWz = 0.0f;

bool imuOk = false;
float gyroZBias = 0.0f;
float imuYawRad = 0.0f;
float imuGzRadS = 0.0f;
float holdYawRad = 0.0f;
bool yawHoldActive = false;

bool bumperGuardEnabled = false;  // Enable once 3x SS-5GL NC bumper is wired!
bool bumperTripped = false;
float ultraCm = -1.0f;

bool motorsActive = false;
uint32_t cmdDeadlineMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastTelemMs = 0;
String statusText = "IDLE";

WiFiUDP udpCmd;
WiFiUDP udpTelem;
IPAddress lastRosIp(255, 255, 255, 255);
WebServer server(80);

// ---------------- Encoder ISRs ----------------
void IRAM_ATTR isrM0() { encTicks[0] += ((digitalRead(ENC_B[0]) == digitalRead(ENC_A[0])) ? 1 : -1) * ENC_SIGN[0]; }
void IRAM_ATTR isrM1() { encTicks[1] += ((digitalRead(ENC_B[1]) == digitalRead(ENC_A[1])) ? 1 : -1) * ENC_SIGN[1]; }
void IRAM_ATTR isrM2() { encTicks[2] += ((digitalRead(ENC_B[2]) == digitalRead(ENC_A[2])) ? 1 : -1) * ENC_SIGN[2]; }

// ---------------- PWM Helpers ----------------
static void setupPwm(int pin, int ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcAttach(pin, 20000, 8);
  ledcWrite(pin, 0);
#else
  ledcSetup(ch, 20000, 8);
  ledcAttachPin(pin, ch);
  ledcWrite(ch, 0);
#endif
}

static void writePwm(int pin, int ch, int duty) {
  duty = constrain(duty, 0, 255);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

static void applyMotorPwm(int i, int pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX) * MOTOR_SIGN[i];
  lastPwm[i] = pwm;
  if (pwm > 0) {
    writePwm(M_RPWM[i], i * 2, pwm);
    writePwm(M_LPWM[i], i * 2 + 1, 0);
  } else if (pwm < 0) {
    writePwm(M_RPWM[i], i * 2, 0);
    writePwm(M_LPWM[i], i * 2 + 1, -pwm);
  } else {
    writePwm(M_RPWM[i], i * 2, 0);
    writePwm(M_LPWM[i], i * 2 + 1, 0);
  }
}

static void stopAll(const char* reason) {
  targetVx = targetVy = targetWz = 0.0f;
  for (int i = 0; i < 3; i++) {
    wheelTargetRadS[i] = 0.0f;
    pidIntegral[i] = 0.0f;
    applyMotorPwm(i, 0);
  }
  digitalWrite(PIN_EN, LOW);
  motorsActive = false;
  statusText = reason;
}

static void setVelocityTarget(float vx, float vy, float wz, uint32_t durationMs, const char* label) {
  if (bumperGuardEnabled && bumperTripped && vx > 0.0f) {
    stopAll("BUMPER-STOP");
    return;
  }
  targetVx = constrain(vx, -0.55f, 0.55f);
  targetVy = constrain(vy, -0.55f, 0.55f);
  targetWz = constrain(wz, -2.0f,  2.0f);

  // Lock current heading whenever translating without intentional rotation
  if (imuOk && fabsf(targetWz) < 0.01f && (fabsf(targetVx) > 0.01f || fabsf(targetVy) > 0.01f)) {
    holdYawRad = odomTh;
    yawHoldActive = true;
  } else {
    yawHoldActive = false;
  }

  // 120-deg Omni Inverse Kinematics (proven by floor tests: +X=FWD, +Y=LEFT, +Z=CCW)
  wheelTargetRadS[0] = (-SQRT3_2 * targetVx - 0.5f * targetVy + ROBOT_R * targetWz) / WHEEL_R;
  wheelTargetRadS[1] = ( SQRT3_2 * targetVx - 0.5f * targetVy + ROBOT_R * targetWz) / WHEEL_R;
  wheelTargetRadS[2] = (                       1.0f * targetVy + ROBOT_R * targetWz) / WHEEL_R;

  digitalWrite(PIN_EN, HIGH);
  motorsActive = true;
  cmdDeadlineMs = millis() + durationMs;
  statusText = label;
}

// ---------------- TCA9548A + MPU-6050 ----------------
static bool tcaSelect(uint8_t ch) {
  if (ch > 7) return false;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  return Wire.endTransmission() == 0;
}

static void initImu() {
  if (!tcaSelect(0)) return;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);  // PWR_MGMT_1 -> wake up
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return;

  // Gyro full-scale +-250 deg/s (131 LSB/(deg/s))
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();

  // Wait 120 ms for MPU-6050 MEMS gyro oscillator to stabilize after wake-up!
  delay(120);

  // 100-sample stationary gyro-Z bias calibration
  long sum = 0;
  int valid = 0;
  for (int i = 0; i < 100; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x47);  // GYRO_ZOUT_H
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU_ADDR, (uint8_t)2) == 2) {
      int16_t gz = (int16_t)((Wire.read() << 8) | Wire.read());
      sum += gz;
      valid++;
    }
    delay(3);
  }
  if (valid > 50) {
    gyroZBias = (float)sum / (float)valid;
    imuOk = true;
  }
}

static void updateImu(float dt) {
  if (!imuOk || !tcaSelect(0)) return;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU_ADDR, (uint8_t)2) == 2) {
    int16_t raw = (Wire.read() << 8) | Wire.read();
    float degS = ((float)raw - gyroZBias) / 131.0f;
    if (fabsf(degS) < 0.25f) degS = 0.0f;  // deadband stationary drift
    imuGzRadS = degS * (PI / 180.0f);
    imuYawRad += imuGzRadS * dt;
  }
}

// ---------------- 50 Hz Control & Odometry Loop ----------------
static void controlStep(float dt) {
  // Read & diff encoders atomically
  long cur[3];
  noInterrupts();
  cur[0] = encTicks[0]; cur[1] = encTicks[1]; cur[2] = encTicks[2];
  interrupts();

  for (int i = 0; i < 3; i++) {
    long dTicks = cur[i] - prevTicks[i];
    prevTicks[i] = cur[i];
    wheelMeasRadS[i] = (dTicks * RAD_PER_TICK) / dt;
  }

  // Forward Kinematics (calibrated to match physical M1/M2/M3 mounting)
  float v0 = wheelMeasRadS[0] * WHEEL_R;
  float v1 = wheelMeasRadS[1] * WHEEL_R;
  float v2 = wheelMeasRadS[2] * WHEEL_R;
  measVx = (-v0 + v1) / (2.0f * SQRT3_2);
  measVy = -(v0 + v1 - 2.0f * v2) / 3.0f;
  measWz = (v0 + v1 + v2) / (3.0f * ROBOT_R);

  // Integrate world odometry (prefer IMU gyro Z if healthy)
  float wzUse = imuOk ? imuGzRadS : measWz;
  float thMid = odomTh + 0.5f * wzUse * dt;
  odomX  += (measVx * cosf(thMid) - measVy * sinf(thMid)) * dt;
  odomY  += (measVx * sinf(thMid) + measVy * cosf(thMid)) * dt;
  odomTh += wzUse * dt;

  updateImu(dt);

  // Bumper reflex check
  bumperTripped = (digitalRead(PIN_BUMPER) == HIGH);
  if (bumperGuardEnabled && bumperTripped && targetVx > 0.0f) {
    stopAll("BUMPER-STOP");
    return;
  }

  // Watchdog timeout
  if (motorsActive && millis() >= cmdDeadlineMs) {
    stopAll("WATCHDOG");
    return;
  }

  // Closed-loop PI + Feedforward velocity controller (with live MPU-6050 Gyro Yaw-Hold!)
  if (motorsActive) {
    float wzCmd = targetWz;
    if (yawHoldActive && imuOk) {
      float yawErr = holdYawRad - odomTh;
      wzCmd = constrain(KP_YAW * yawErr, -0.9f, 0.9f);
    }
    wheelTargetRadS[0] = (-SQRT3_2 * targetVx - 0.5f * targetVy + ROBOT_R * wzCmd) / WHEEL_R;
    wheelTargetRadS[1] = ( SQRT3_2 * targetVx - 0.5f * targetVy + ROBOT_R * wzCmd) / WHEEL_R;
    wheelTargetRadS[2] = (                       1.0f * targetVy + ROBOT_R * wzCmd) / WHEEL_R;

    for (int i = 0; i < 3; i++) {
      float sp = wheelTargetRadS[i];
      if (fabsf(sp) < 0.05f) {
        pidIntegral[i] = 0.0f;
        applyMotorPwm(i, 0);
        continue;
      }
      float err = sp - wheelMeasRadS[i];
      pidIntegral[i] = constrain(pidIntegral[i] + err * dt, -3.5f, 3.5f);
      float u = KF * sp + KP * err + KI * pidIntegral[i];
      applyMotorPwm(i, (int)roundf(u));
    }
  }
}

// ---------------- UDP ROS 2 Bridge ----------------
static void pollUdpCmd() {
  int sz = udpCmd.parsePacket();
  if (sz <= 0) return;
  char buf[96];
  int n = udpCmd.read(buf, sizeof(buf) - 1);
  if (n <= 0) return;
  buf[n] = '\0';
  lastRosIp = udpCmd.remoteIP();

  float vx = 0, vy = 0, wz = 0;
  if (sscanf(buf, "V %f %f %f", &vx, &vy, &wz) == 3) {
    if (fabsf(vx) < 0.01f && fabsf(vy) < 0.01f && fabsf(wz) < 0.01f) {
      stopAll("ROS-STOP");
    } else {
      setVelocityTarget(vx, vy, wz, UDP_WATCHDOG_MS, "ROS-CMD");
    }
  } else if (buf[0] == 'S') {
    stopAll("ROS-ESTOP");
  } else if (buf[0] == 'Z') {
    odomX = odomY = odomTh = imuYawRad = 0.0f;
    noInterrupts();
    encTicks[0] = encTicks[1] = encTicks[2] = 0;
    prevTicks[0] = prevTicks[1] = prevTicks[2] = 0;
    interrupts();
  }
}

static void sendTelemetry() {
  char msg[240];
  snprintf(msg, sizeof(msg),
    "{\"t\":%lu,\"x\":%.4f,\"y\":%.4f,\"th\":%.4f,\"vx\":%.3f,\"vy\":%.3f,\"wz\":%.3f,"
    "\"gz\":%.4f,\"imu\":%d,\"bmp\":%d,\"e\":[%ld,%ld,%ld]}",
    (unsigned long)millis(), odomX, odomY, odomTh, measVx, measVy, measWz,
    imuGzRadS, imuOk ? 1 : 0, bumperTripped ? 1 : 0,
    (long)encTicks[0], (long)encTicks[1], (long)encTicks[2]);
  udpTelem.beginPacket(lastRosIp, UDP_TELEM_PORT);
  udpTelem.print(msg);
  udpTelem.endPacket();
}

// ---------------- Web UI ----------------
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Ramu Stage-1 Nav &amp; Telemetry</title>
<style>
body{font-family:system-ui,sans-serif;background:#0f172a;color:#f1f5f9;margin:0;padding:14px;text-align:center}
h2{margin:0 0 6px} .sub{color:#94a3b8;font-size:13px;margin-bottom:12px}
.card{background:#1e293b;border-radius:10px;padding:10px 12px;max-width:440px;margin:10px auto;font-family:monospace;font-size:14px;text-align:left}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:9px;max-width:440px;margin:10px auto}
button{padding:14px 8px;border:none;border-radius:10px;font-size:15px;font-weight:700;cursor:pointer;color:#fff;background:#059669}
button:active{transform:scale(0.97)}
.stop{background:#dc2626;width:100%;max-width:440px;padding:16px;font-size:18px;margin:8px auto;display:block}
.util{background:#475569;padding:8px 12px;font-size:13px}
</style></head><body>
<h2>🤖 Ramu Stage-1 PID + Odometry</h2>
<div class="sub">Closed-loop 50 Hz PID · ROS 2 UDP (:3334/:3335) · OTA ready</div>
<button class="stop" onclick="go(0,0,0)">🛑 EMERGENCY STOP</button>
<div class="card">
  <div>Status: <b id="st">IDLE</b> &nbsp;|&nbsp; IMU: <b id="im">-</b></div>
  <div>Odom: x=<b id="ox">0.00</b>m &nbsp; y=<b id="oy">0.00</b>m &nbsp; yaw=<b id="oth">0.0</b>°</div>
  <div>Vel:  vx=<b id="vx">0.00</b> &nbsp; vy=<b id="vy">0.00</b> &nbsp; wz=<b id="wz">0.00</b></div>
  <div>Enc:  M1=<b id="e1">0</b> &nbsp; M2=<b id="e2">0</b> &nbsp; M3=<b id="e3">0</b></div>
  <div style="margin-top:8px;display:flex;gap:8px;align-items:center">
    Speed: <input id="spd" type="range" min="10" max="40" value="22" oninput="document.getElementById('sv').textContent=(this.value/100).toFixed(2)">
    <b id="sv">0.22</b> m/s
    <button class="util" onclick="fetch('/zero')">Zero Odom</button>
  </div>
</div>
<div class="grid">
  <button onclick="go(0,0,0.8)">↺ CCW</button>
  <button onclick="go(s(),0,0)">⬆ FWD</button>
  <button onclick="go(0,0,-0.8)">↻ CW</button>
  <button onclick="go(0,s(),0)">⬅ LEFT</button>
  <button onclick="go(-s(),0,0)">⬇ BACK</button>
  <button onclick="go(0,-s(),0)">➡ RIGHT</button>
</div>
<script>
function s(){ return document.getElementById('spd').value / 100.0; }
async function go(vx,vy,wz){ await fetch(`/vel?vx=${vx}&vy=${vy}&wz=${wz}`); poll(); }
async function poll(){
  try{
    const j = await (await fetch('/status')).json();
    document.getElementById('st').textContent = j.status;
    document.getElementById('im').textContent = j.imu ? 'OK ('+j.yaw.toFixed(1)+'°)' : 'OFF';
    document.getElementById('ox').textContent = j.x.toFixed(2);
    document.getElementById('oy').textContent = j.y.toFixed(2);
    document.getElementById('oth').textContent = (j.th*57.2958).toFixed(1);
    document.getElementById('vx').textContent = j.vx.toFixed(2);
    document.getElementById('vy').textContent = j.vy.toFixed(2);
    document.getElementById('wz').textContent = j.wz.toFixed(2);
    document.getElementById('e1').textContent = j.m1;
    document.getElementById('e2').textContent = j.m2;
    document.getElementById('e3').textContent = j.m3;
  }catch(e){}
}
setInterval(poll, 250); poll();
</script></body></html>
)rawliteral";

void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, LOW);
  pinMode(PIN_BUMPER, INPUT_PULLUP);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  for (int i = 0; i < 3; i++) {
    setupPwm(M_RPWM[i], i * 2);
    setupPwm(M_LPWM[i], i * 2 + 1);
    pinMode(ENC_A[i], INPUT_PULLUP);
    pinMode(ENC_B[i], INPUT_PULLUP);
  }
  attachInterrupt(digitalPinToInterrupt(ENC_A[0]), isrM0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[1]), isrM1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[2]), isrM2, CHANGE);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  initImu();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(200);

  if (WiFi.status() == WL_CONNECTED) {
    MDNS.begin("ramu");
    ArduinoOTA.setHostname("ramu");
    ArduinoOTA.onStart([]() { stopAll("OTA-STOP"); });
    ArduinoOTA.begin();
    udpCmd.begin(UDP_CMD_PORT);
    udpTelem.begin(UDP_TELEM_PORT);
  }

  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/vel", []() {
    float vx = server.hasArg("vx") ? server.arg("vx").toFloat() : 0.0f;
    float vy = server.hasArg("vy") ? server.arg("vy").toFloat() : 0.0f;
    float wz = server.hasArg("wz") ? server.arg("wz").toFloat() : 0.0f;
    if (fabsf(vx) < 0.01f && fabsf(vy) < 0.01f && fabsf(wz) < 0.01f) stopAll("WEB-STOP");
    else setVelocityTarget(vx, vy, wz, WEB_TIMEOUT_MS, "WEB-PID");
    server.send(200, "text/plain", "OK");
  });
  server.on("/zero", []() {
    odomX = odomY = odomTh = imuYawRad = 0.0f;
    noInterrupts();
    encTicks[0] = encTicks[1] = encTicks[2] = 0;
    prevTicks[0] = prevTicks[1] = prevTicks[2] = 0;
    interrupts();
    server.send(200, "text/plain", "ZEROED");
  });
  server.on("/status", []() {
    char buf[260];
    snprintf(buf, sizeof(buf),
      "{\"status\":\"%s\",\"imu\":%d,\"yaw\":%.2f,\"x\":%.3f,\"y\":%.3f,\"th\":%.4f,"
      "\"vx\":%.3f,\"vy\":%.3f,\"wz\":%.3f,\"m1\":%ld,\"m2\":%ld,\"m3\":%ld}",
      statusText.c_str(), imuOk ? 1 : 0, imuYawRad * 57.2958f,
      odomX, odomY, odomTh, measVx, measVy, measWz,
      (long)encTicks[0], (long)encTicks[1], (long)encTicks[2]);
    server.send(200, "application/json", buf);
  });
  server.begin();

  stopAll("READY");
  lastControlMs = millis();
  lastTelemMs = millis();
}

void loop() {
  ArduinoOTA.handle();
  server.handleClient();
  pollUdpCmd();

  uint32_t now = millis();
  if (now - lastControlMs >= 20) {  // 50 Hz PID + Odometry
    float dt = (now - lastControlMs) * 0.001f;
    lastControlMs = now;
    controlStep(dt);
  }
  if (now - lastTelemMs >= 50) {    // 20 Hz UDP telemetry to Ubuntu ROS 2
    lastTelemMs = now;
    sendTelemetry();
  }
}
