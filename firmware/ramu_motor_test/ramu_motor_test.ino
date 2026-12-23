/*
 * Ramu Stage-1 — Wireless (Wi-Fi Web UI + OTA) & USB Motor + Encoder Bench Test
 * Board: Edgehax S3-PRO (ESP32-S3 N16R8), 115200 baud
 *
 * - Open http://ramu.local/ (or the IP printed on Serial) from your Mac or phone!
 * - Supports ArduinoOTA wireless flashing (hostname: "ramu") so you can run 100% untethered on battery!
 * - Default PWM = 35% (90/255) with automatic 2.0 s dead-man stop timeout.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>

#include "../ramu_esp32s3/secrets.h"

// Locked Stage-1 GPIO Map (LLM.txt)
static const int M1_RPWM = 4;   // Front-Left (Top bay)
static const int M1_LPWM = 5;
static const int M2_RPWM = 6;   // Front-Right (Bottom bay)
static const int M2_LPWM = 7;
static const int M3_RPWM = 15;  // Rear (Middle bay)
static const int M3_LPWM = 16;
static const int PIN_EN  = 17;  // Shared R_EN + L_EN across all 3 BTS7960s

// Quadrature Encoders (via TXS0108E 5V -> 3.3V, OE tied to 3.3V)
static const int M1_ENC_A = 1;
static const int M1_ENC_B = 2;
static const int M2_ENC_A = 8;
static const int M2_ENC_B = 9;
static const int M3_ENC_A = 10;
static const int M3_ENC_B = 11;

static const int PWM_FREQ = 20000;
static const int PWM_RES  = 8;
static int testDuty = 90;           // ~35% gentle bench-test speed
static const uint32_t AUTO_STOP_MS = 2000;

volatile long encCount[3] = {0, 0, 0};
uint32_t cmdDeadlineMs = 0;
bool motorsActive = false;
String lastAction = "IDLE";

WebServer server(80);

void IRAM_ATTR isrM1() { encCount[0] += (digitalRead(M1_ENC_B) == digitalRead(M1_ENC_A)) ? 1 : -1; }
void IRAM_ATTR isrM2() { encCount[1] += (digitalRead(M2_ENC_B) == digitalRead(M2_ENC_A)) ? 1 : -1; }
void IRAM_ATTR isrM3() { encCount[2] += (digitalRead(M3_ENC_B) == digitalRead(M3_ENC_A)) ? 1 : -1; }

static void setupPwmPin(int pin, int ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcAttach(pin, PWM_FREQ, PWM_RES);
  ledcWrite(pin, 0);
#else
  ledcSetup(ch, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, ch);
  ledcWrite(ch, 0);
#endif
}

static void writePwmPin(int pin, int ch, int duty) {
  duty = constrain(duty, 0, 255);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

static void setMotor(int idx, int speed) {
  static const int rPins[3] = {M1_RPWM, M2_RPWM, M3_RPWM};
  static const int lPins[3] = {M1_LPWM, M2_LPWM, M3_LPWM};
  // Invert once to match physical RMCS-3071 shaft polarity (+X = white electronics deck forward!)
  speed = -constrain(speed, -255, 255);
  if (speed > 0) {
    writePwmPin(rPins[idx], idx * 2, speed);
    writePwmPin(lPins[idx], idx * 2 + 1, 0);
  } else if (speed < 0) {
    writePwmPin(rPins[idx], idx * 2, 0);
    writePwmPin(lPins[idx], idx * 2 + 1, -speed);
  } else {
    writePwmPin(rPins[idx], idx * 2, 0);
    writePwmPin(lPins[idx], idx * 2 + 1, 0);
  }
}

static void stopAll(const char* reason = "STOP") {
  for (int i = 0; i < 3; i++) setMotor(i, 0);
  digitalWrite(PIN_EN, LOW);
  motorsActive = false;
  lastAction = reason;
  Serial.printf("[%s] Motors OFF | Enc M1=%ld  M2=%ld  M3=%ld\n",
                reason, encCount[0], encCount[1], encCount[2]);
}

static void runCommand(int m1, int m2, int m3, const char* label) {
  digitalWrite(PIN_EN, HIGH);
  setMotor(0, m1);
  setMotor(1, m2);
  setMotor(2, m3);
  motorsActive = true;
  cmdDeadlineMs = millis() + AUTO_STOP_MS;
  lastAction = label;
  Serial.printf("[RUN 2s] %-14s | M1=%d M2=%d M3=%d\n", label, m1, m2, m3);
}

static void handleCharCmd(char c) {
  int d = testDuty;
  int d87 = (int)(d * 0.866f);
  int d50 = d / 2;
  switch (c) {
    case 's': case 'S': case ' ': stopAll("E-STOP"); break;
    case '1': runCommand( d,  0,  0, "M1 FWD"); break;
    case '!': runCommand(-d,  0,  0, "M1 REV"); break;
    case '2': runCommand( 0,  d,  0, "M2 FWD"); break;
    case '@': runCommand( 0, -d,  0, "M2 REV"); break;
    case '3': runCommand( 0,  0,  d, "M3 FWD"); break;
    case '#': runCommand( 0,  0, -d, "M3 REV"); break;
    case 'w': case 'W': runCommand(-d87,  d87,   0, "OMNI FWD"); break;
    case 'x': case 'X': runCommand( d87, -d87,   0, "OMNI BACK"); break;
    case 'a': case 'A': runCommand( d50,  d50,  -d, "OMNI LEFT"); break;
    case 'd': case 'D': runCommand(-d50, -d50,   d, "OMNI RIGHT"); break;
    case 'q': case 'Q': runCommand(   d,    d,   d, "ROTATE CCW"); break;
    case 'e': case 'E': runCommand(  -d,   -d,  -d, "ROTATE CW"); break;
    case 'z': case 'Z':
      encCount[0] = encCount[1] = encCount[2] = 0;
      lastAction = "ZEROED";
      Serial.println("Encoders zeroed.");
      break;
    case 'p': case 'P':
      Serial.printf("Encoders: M1=%ld  M2=%ld  M3=%ld\n", encCount[0], encCount[1], encCount[2]);
      break;
    default: break;
  }
}

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Ramu Wi-Fi Motor Test</title>
<style>
body{font-family:system-ui,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:16px;text-align:center}
h2{margin:0 0 8px} .sub{color:#9ca3af;font-size:13px;margin-bottom:14px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;max-width:420px;margin:10px auto}
button{padding:14px 8px;border:none;border-radius:10px;font-size:15px;font-weight:700;cursor:pointer;color:#fff;background:#2563eb}
button:active{transform:scale(0.97)} .rev{background:#4f46e5} .omni{background:#059669}
.stop{background:#dc2626;width:100%;max-width:420px;padding:18px;font-size:19px;margin:12px auto;display:block}
.box{background:#1f2937;border-radius:10px;padding:12px;max-width:420px;margin:12px auto;font-family:monospace;font-size:15px}
input[type=range]{width:220px}
</style></head><body>
<h2>🤖 Ramu Wireless Motor Test</h2>
<div class="sub">2-second auto-stop per tap · OTA enabled (ramu.local)</div>
<button class="stop" onclick="cmd('s')">🛑 EMERGENCY STOP</button>
<div class="box">
  <div>Status: <b id="st">IDLE</b> | PWM: <b id="pv">90</b>/255</div>
  <div style="margin-top:6px">M1: <b id="e1">0</b> &nbsp;|&nbsp; M2: <b id="e2">0</b> &nbsp;|&nbsp; M3: <b id="e3">0</b></div>
  <div style="margin-top:8px"><input type="range" min="45" max="180" value="90" oninput="setPwm(this.value)">
  <button style="padding:6px 12px;font-size:12px;background:#4b5563" onclick="cmd('z')">Zero Enc</button></div>
</div>
<div class="grid">
  <button onclick="cmd('1')">M1 FWD</button><button onclick="cmd('2')">M2 FWD</button><button onclick="cmd('3')">M3 FWD</button>
  <button class="rev" onclick="cmd('!')">M1 REV</button><button class="rev" onclick="cmd('@')">M2 REV</button><button class="rev" onclick="cmd('#')">M3 REV</button>
</div>
<div class="grid">
  <button class="omni" onclick="cmd('q')">↺ CCW</button><button class="omni" onclick="cmd('w')">⬆ FWD</button><button class="omni" onclick="cmd('e')">↻ CW</button>
  <button class="omni" onclick="cmd('a')">⬅ LEFT</button><button class="omni" onclick="cmd('x')">⬇ BACK</button><button class="omni" onclick="cmd('d')">➡ RIGHT</button>
</div>
<script>
async function cmd(c){ await fetch('/cmd?c='+encodeURIComponent(c)); poll(); }
async function setPwm(v){ document.getElementById('pv').textContent=v; await fetch('/pwm?v='+v); }
async function poll(){
  try{
    const r = await fetch('/status'); const j = await r.json();
    document.getElementById('st').textContent = j.status;
    document.getElementById('pv').textContent = j.pwm;
    document.getElementById('e1').textContent = j.m1;
    document.getElementById('e2').textContent = j.m2;
    document.getElementById('e3').textContent = j.m3;
  }catch(e){}
}
setInterval(poll, 350); poll();
</script></body></html>
)rawliteral";

static void setupWifiAndOta() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connecting to Wi-Fi %s", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("Wi-Fi READY! Open http://%s/  or  http://ramu.local/\n",
                  WiFi.localIP().toString().c_str());
    MDNS.begin("ramu");
    ArduinoOTA.setHostname("ramu");
    ArduinoOTA.onStart([]() { stopAll("OTA-STOP"); });
    ArduinoOTA.begin();
  } else {
    Serial.println("Wi-Fi failed — USB Serial control still active.");
  }

  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/cmd", []() {
    if (server.hasArg("c") && server.arg("c").length() > 0) {
      handleCharCmd(server.arg("c")[0]);
    }
    server.send(200, "text/plain", "OK");
  });
  server.on("/pwm", []() {
    if (server.hasArg("v")) {
      testDuty = constrain(server.arg("v").toInt(), 45, 180);
    }
    server.send(200, "text/plain", String(testDuty));
  });
  server.on("/status", []() {
    char buf[160];
    snprintf(buf, sizeof(buf), "{\"status\":\"%s\",\"pwm\":%d,\"m1\":%ld,\"m2\":%ld,\"m3\":%ld}",
             lastAction.c_str(), testDuty, encCount[0], encCount[1], encCount[2]);
    server.send(200, "application/json", buf);
  });
  server.begin();
}

void setup() {
  Serial.begin(115200);
  delay(600);

  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, LOW);

  setupPwmPin(M1_RPWM, 0); setupPwmPin(M1_LPWM, 1);
  setupPwmPin(M2_RPWM, 2); setupPwmPin(M2_LPWM, 3);
  setupPwmPin(M3_RPWM, 4); setupPwmPin(M3_LPWM, 5);

  pinMode(M1_ENC_A, INPUT_PULLUP); pinMode(M1_ENC_B, INPUT_PULLUP);
  pinMode(M2_ENC_A, INPUT_PULLUP); pinMode(M2_ENC_B, INPUT_PULLUP);
  pinMode(M3_ENC_A, INPUT_PULLUP); pinMode(M3_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(M1_ENC_A), isrM1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_ENC_A), isrM2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M3_ENC_A), isrM3, CHANGE);

  stopAll("BOOT");
  setupWifiAndOta();
}

void loop() {
  if (motorsActive && millis() >= cmdDeadlineMs) {
    stopAll("AUTO-STOP");
  }
  ArduinoOTA.handle();
  server.handleClient();

  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c != '\r' && c != '\n') handleCharCmd(c);
  }
}
