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
#include <VL53L0X.h>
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
static const int PIN_TRIG   = 47;           // HC-SR04 TRIG (next to IO21; avoids USB IO19/20!)
static const int PIN_ECHO   = 21;           // HC-SR04 ECHO via TXS0108E B7->A7 (3.3V safe!)
static const int PIN_BUMPER = 42;           // 3x OMRON SS-5GL NC series chain (LOW=OK, HIGH=HIT)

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
// Optical 360-deg calibrated MPU-6050 gyro-Z scale (true_angle = sign*360 + err; CCW=1.0150, CW=1.0178 -> avg 1.0165)
static const float GYRO_Z_SCALE   = 1.0165f;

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

bool bumperGuardEnabled = false;  // Toggle via Web UI once all 8 sensors are verified!
bool bumperTripped = false;
float ultraCm = -1.0f;

// 6x VL53L0X on TCA9548A Channels 1..6: [0]=FL(Ch1), [1]=FR(Ch2), [2]=SL(Ch3), [3]=SR(Ch4), [4]=CL(Ch5), [5]=CR(Ch6)
VL53L0X tof[6];
bool tofOk[6] = {false, false, false, false, false, false};
int  tofMm[6] = {-1, -1, -1, -1, -1, -1};
int  tofHist[6][3] = {{-1,-1,-1},{-1,-1,-1},{-1,-1,-1},{-1,-1,-1},{-1,-1,-1},{-1,-1,-1}};
uint8_t tofHistIdx[6] = {0, 0, 0, 0, 0, 0};
uint8_t tofNearHits[6] = {0, 0, 0, 0, 0, 0};
uint32_t tofLastSampleMs[6] = {0, 0, 0, 0, 0, 0};
uint32_t tofLastRetryMs[6] = {0, 0, 0, 0, 0, 0};
uint8_t ultraNearHits = 0;
uint8_t tofNextIdx = 0;
uint32_t lastTofMs = 0;
uint32_t lastUltraMs = 0;

static int median3(int a, int b, int c) {
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

bool motorsActive = false;
uint32_t cmdDeadlineMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastTelemMs = 0;
String statusText = "IDLE";

WiFiUDP udpCmd;
WiFiUDP udpTelem;
IPAddress lastRosIp(192, 168, 1, 21);  // Ubuntu ROS 2 server (unicast = zero Wi-Fi broadcast lag!)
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

// Helper: last-millisecond hardware airbag when Guard is ON (Ubuntu Nav2 steers around obstacles at 45 cm!)
// Uses debounced 3-sample-median readings so dust/crosstalk spikes never slam brakes in open floor;
// mechanical bumper microswitch stays 0-latency instant.
static const char* checkSafetyReflex(float vx, float vy) {
  if (!bumperGuardEnabled) return nullptr;
  if (vx > 0.0f) {
    if (bumperTripped) return "BUMPER-STOP";
    if ((tofOk[0] && tofNearHits[0] >= 3) ||
        (tofOk[1] && tofNearHits[1] >= 3) ||
        (ultraNearHits >= 3)) {
      return "FRONT-OBST";
    }
    if ((tofOk[4] && tofNearHits[4] >= 3) || (tofOk[5] && tofNearHits[5] >= 3)) {
      return "CLIFF-STOP";
    }
  }
  if (vy > 0.0f && tofOk[2] && tofNearHits[2] >= 3) return "SIDE-L-OBST";
  if (vy < 0.0f && tofOk[3] && tofNearHits[3] >= 3) return "SIDE-R-OBST";
  return nullptr;
}

static void setVelocityTarget(float vx, float vy, float wz, uint32_t durationMs, const char* label) {
  const char* trip = checkSafetyReflex(vx, vy);
  if (trip != nullptr) {
    stopAll(trip);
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
    float degS = (((float)raw - gyroZBias) / 131.0f) * GYRO_Z_SCALE;
    if (fabsf(degS) < 0.25f) degS = 0.0f;  // deadband stationary drift
    imuGzRadS = degS * (PI / 180.0f);
    imuYawRad += imuGzRadS * dt;
  }
}

// ---------------- 6x VL53L0X (TCA9548A Ch 1..6) + HC-SR04 ----------------
static void initTofSensors() {
  for (int i = 0; i < 6; i++) {
    uint8_t ch = i + 1;
    if (!tcaSelect(ch)) continue;
    Wire.beginTransmission(0x29);
    if (Wire.endTransmission() != 0) {
      tofOk[i] = false;
      tofMm[i] = -1;
      continue;
    }
    tof[i].setTimeout(40);
    if (tof[i].init()) {
      tof[i].setMeasurementTimingBudget(33000);
      tof[i].startContinuous(50);
      tofOk[i] = true;
      tofMm[i] = 0;
      tofLastSampleMs[i] = millis();
    } else {
      tofOk[i] = false;
      tofMm[i] = -1;
    }
  }
  tcaSelect(0);
}

static void pollOneTof() {
  int i = tofNextIdx;
  tofNextIdx = (tofNextIdx + 1) % 6;
  uint32_t nowMs = millis();
  if (!tcaSelect(i + 1)) {
    tofNearHits[i] = 0;
    return;
  }

  // Per-channel stale-sample / hung-VL53L0X auto-recovery (rate-limited to 2.5 s)
  if (!tofOk[i] || (nowMs - tofLastSampleMs[i] > 1200)) {
    if (nowMs - tofLastRetryMs[i] > 2500) {
      tofLastRetryMs[i] = nowMs;
      tofNearHits[i] = 0;
      tofHist[i][0] = tofHist[i][1] = tofHist[i][2] = -1;
      Wire.beginTransmission(0x29);
      if (Wire.endTransmission() == 0) {
        tof[i].setTimeout(40);
        if (tof[i].init()) {
          tof[i].setMeasurementTimingBudget(33000);
          tof[i].startContinuous(50);
          tofOk[i] = true;
          tofLastSampleMs[i] = nowMs;
        } else {
          tofOk[i] = false;
          tofMm[i] = -1;
        }
      } else {
        tofOk[i] = false;
        tofMm[i] = -1;
      }
    }
    if (!tofOk[i]) return;
  }

  // Non-blocking check: only read if new sample is ready (< 0.6 ms!)
  if ((tof[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) != 0) {
    uint16_t mm = tof[i].readRangeContinuousMillimeters();
    if (!tof[i].timeoutOccurred() && mm > 0) {
      tofLastSampleMs[i] = nowMs;
      int clamped = (mm > 2000) ? 2000 : (int)mm;
      // 3-sample median filter kills single-frame dust / I2C spikes
      if (tofHist[i][0] < 0) {
        tofHist[i][0] = tofHist[i][1] = tofHist[i][2] = clamped;
      } else {
        tofHist[i][tofHistIdx[i]] = clamped;
        tofHistIdx[i] = (tofHistIdx[i] + 1) % 3;
      }
      int filt = median3(tofHist[i][0], tofHist[i][1], tofHist[i][2]);
      tofMm[i] = filt;

      // 3-hit debounce for safety airbag (ignores <20 mm lens-film/dust crosstalk on horizontal ToFs;
      // 132 mm cliff catches 2.5+ cm sunken washing-machine/bathroom tile drops while keeping +20 mm margin over 98-112 mm flat floor!)
      bool trip = false;
      if (i == 0 || i == 1)      trip = (filt > 20 && filt < 120);
      else if (i == 2 || i == 3) trip = (filt > 20 && filt < 110);
      else if (i == 4 || i == 5) trip = (filt > 132);
      if (trip) {
        if (tofNearHits[i] < 10) tofNearHits[i]++;
      } else {
        tofNearHits[i] = 0;
      }
    }
  }
  tcaSelect(0);
}

static void pollUltrasonic() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 12000);  // max ~200 cm, <= 12 ms
  if (us > 0) {
    ultraCm = (us * 0.0343f) * 0.5f;
    if (ultraCm > 2.0f && ultraCm < 12.0f) {
      if (ultraNearHits < 10) ultraNearHits++;
    } else {
      ultraNearHits = 0;
    }
  } else {
    ultraCm = -1.0f;
    ultraNearHits = 0;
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

  // Refresh MPU-6050 gyro sample first so odomTh uses the fresh current-tick angular rate (zero 1-tick lag!)
  updateImu(dt);

  // Integrate world odometry (prefer IMU gyro Z if healthy)
  float wzUse = imuOk ? imuGzRadS : measWz;
  float thMid = odomTh + 0.5f * wzUse * dt;
  odomX  += (measVx * cosf(thMid) - measVy * sinf(thMid)) * dt;
  odomY  += (measVx * sinf(thMid) + measVy * cosf(thMid)) * dt;
  odomTh += wzUse * dt;

  // Bumper + Obstacle + Cliff onboard safety reflex check (50 Hz!)
  bumperTripped = (digitalRead(PIN_BUMPER) == HIGH);
  if (motorsActive) {
    const char* trip = checkSafetyReflex(targetVx, targetVy);
    if (trip != nullptr) {
      stopAll(trip);
      return;
    }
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
  int gval = 0;
  if (sscanf(buf, "V %f %f %f", &vx, &vy, &wz) == 3) {
    if (fabsf(vx) < 0.01f && fabsf(vy) < 0.01f && fabsf(wz) < 0.01f) {
      stopAll("ROS-STOP");
    } else {
      setVelocityTarget(vx, vy, wz, UDP_WATCHDOG_MS, "ROS-CMD");
    }
  } else if (sscanf(buf, "W %f %f %f", &vx, &vy, &wz) == 3) {
    if (fabsf(vx) < 0.01f && fabsf(vy) < 0.01f && fabsf(wz) < 0.01f) {
      stopAll("WEB-STOP");
    } else {
      setVelocityTarget(vx, vy, wz, WEB_TIMEOUT_MS, "WEB-PID");
    }
  } else if (sscanf(buf, "G %d", &gval) == 1) {
    bumperGuardEnabled = (gval != 0);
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
  char msg[360];
  snprintf(msg, sizeof(msg),
    "{\"t\":%lu,\"st\":\"%s\",\"x\":%.4f,\"y\":%.4f,\"th\":%.4f,\"vx\":%.3f,\"vy\":%.3f,\"wz\":%.3f,"
    "\"gz\":%.4f,\"imu\":%d,\"bmp\":%d,\"guard\":%d,\"us\":%.1f,"
    "\"tof\":[%d,%d,%d,%d,%d,%d],\"e\":[%ld,%ld,%ld]}",
    (unsigned long)millis(), statusText.c_str(), odomX, odomY, odomTh, measVx, measVy, measWz,
    imuGzRadS, imuOk ? 1 : 0, bumperTripped ? 1 : 0, bumperGuardEnabled ? 1 : 0, ultraCm,
    tofMm[0], tofMm[1], tofMm[2], tofMm[3], tofMm[4], tofMm[5],
    (long)encTicks[0], (long)encTicks[1], (long)encTicks[2]);
  udpTelem.beginPacket(lastRosIp, UDP_TELEM_PORT);
  udpTelem.print(msg);
  udpTelem.endPacket();
}

// ---------------- Lightweight Redirect (Full UI Hosted on Ubuntu 192.168.1.21:8080/control) ----------------
static const char REDIRECT_HTML[] PROGMEM =
  "<!DOCTYPE html><html><head><meta http-equiv='refresh' content='0;url=http://192.168.1.21:8080/control'></head>"
  "<body style='background:#0f172a;color:#e2e8f0;font-family:sans-serif;padding:24px'>"
  "Redirecting to <a style='color:#38bdf8' href='http://192.168.1.21:8080/control'>Ramu Ubuntu Command Center</a>...</body></html>";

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
  Wire.setClock(100000);  // 100 kHz rock-solid across TCA9548A + 6x VL53L0X long jumper cables!
  initImu();
  initTofSensors();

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

  server.on("/", []() { server.send_P(200, "text/html", REDIRECT_HTML); });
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
  server.on("/guard", []() {
    bumperGuardEnabled = (server.hasArg("en") && server.arg("en").toInt() != 0);
    server.send(200, "text/plain", bumperGuardEnabled ? "ON" : "OFF");
  });
  server.on("/status", []() {
    char buf[384];
    snprintf(buf, sizeof(buf),
      "{\"status\":\"%s\",\"imu\":%d,\"yaw\":%.2f,\"x\":%.3f,\"y\":%.3f,\"th\":%.4f,"
      "\"vx\":%.3f,\"vy\":%.3f,\"wz\":%.3f,\"m1\":%ld,\"m2\":%ld,\"m3\":%ld,"
      "\"tof\":[%d,%d,%d,%d,%d,%d],\"us\":%.1f,\"bmp\":%d,\"guard\":%d}",
      statusText.c_str(), imuOk ? 1 : 0, imuYawRad * 57.2958f,
      odomX, odomY, odomTh, measVx, measVy, measWz,
      (long)encTicks[0], (long)encTicks[1], (long)encTicks[2],
      tofMm[0], tofMm[1], tofMm[2], tofMm[3], tofMm[4], tofMm[5],
      ultraCm, bumperTripped ? 1 : 0, bumperGuardEnabled ? 1 : 0);
    server.send(200, "application/json", buf);
  });
  server.begin();

  stopAll("READY");
  lastControlMs = millis();
  lastTelemMs = millis();
  lastTofMs = millis();
  lastUltraMs = millis();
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
  if (now - lastTofMs >= 25) {      // Non-blocking round-robin 6x VL53L0X
    lastTofMs = now;
    pollOneTof();
  }
  if (now - lastUltraMs >= 160) {   // ~6 Hz HC-SR04 front ultrasonic
    lastUltraMs = now;
    pollUltrasonic();
  }
  if (now - lastTelemMs >= 50) {    // 20 Hz UDP telemetry to Ubuntu ROS 2
    lastTelemMs = now;
    sendTelemetry();
  }
}
