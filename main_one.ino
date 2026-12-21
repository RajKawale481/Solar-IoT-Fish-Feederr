
#define BLYNK_TEMPLATE_ID "TMPL3JXmJpb46"
#define BLYNK_TEMPLATE_NAME "Water quality monitor main"
#define BLYNK_AUTH_TOKEN "0_QrynjYFbnwVc-AffaNcZ4vAMreWzRB"
#define BLYNK_PRINT Serial
#define DBG(...) Serial.printf(__VA_ARGS__)

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <time.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <ESP32Servo.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <WebServer.h>
#include <LittleFS.h>

// ===================== USER SETTINGS =====================
const char* WIFI_SSID    = "EXTC";
const char* WIFI_PASS    = "Extc@8085";
const char* FARMER_PHONE = "+918983800747";

const char* WELCOME_SMS = "Welcome to Smart Fish Feeder! System is ON and watching your pond. "
                          "You will get an SMS after every feeding. Reply STATUS for pond status or FEED to feed now.";

const bool DEMO_MODE = true;                    // true: stay awake and live. false: deep sleep (real use)
const unsigned long LIVE_MS            = 3000UL;      // sensor reading interval
const unsigned long DIST_MS            = 500UL;       // live distance update (0 = off)
const unsigned long BLYNK_HEARTBEAT_MS = 300000UL;    // resend an unchanged value to Blynk every 5 min
const unsigned long BAD_REMINDER_MS    = 10800000UL;  // repeat the BAD-water SMS every 3 hours
const unsigned long WARN_MIN_GAP_MS    = 600000UL;    // at least 10 min between two WARNING SMS (0 = no limit)
const int  FEED_HOURS[2]  = {8, 20};            // daily feeding at 8 AM and 8 PM IST
const long GMT_OFFSET_SEC = 19800;              // India UTC+5:30

// ---------- WATER QUALITY LIMITS (edit these to change when the status changes) ----------
// Temperature (C):  GOOD 25..32   WARNING 20..25 or 32..34   BAD below 20 or above 34
const float TEMP_GOOD_MIN = 25, TEMP_GOOD_MAX = 32;
const float TEMP_BAD_MIN  = 20, TEMP_BAD_MAX  = 34;
// TDS (ppm):        GOOD below 500   WARNING 500..1000   BAD above 1000
const float TDS_WARN = 500, TDS_BAD = 1000;
// Turbidity (%):    GOOD below 30    WARNING 30..60      BAD above 60
const float TURB_WARN = 30, TURB_BAD = 60;
// Estimated oxygen (mg/L): GOOD 6 or more   WARNING 4..6   BAD below 4
const float DO_WARN = 6.0, DO_BAD = 4.0;
// Overall status = the worst of the four.

// ---------- Calibration defaults (better: calibrate with the Serial commands, they are saved) ----------
const int   TDS_DRY_MV        = 200;   // TDS pin below this mV = probe dry / in air -> 0 ppm
const float TDS_FACTOR        = 0.5;   // DEFAULT EC -> TDS factor                  (Serial command: tds <ppm>)
const int   TDS_ZERO_MV        = 0;     // DEFAULT zero offset: probe voltage in pure water (Serial command: tdszero)
const float VOLT_DIVIDER      = 2.0;   // 100k + 100k divider on GPIO32 (pin V x 2 = real V)
const float HOPPER_EMPTY_MM   = 80;    // DEFAULT sensor-to-feed distance (mm) when hopper is empty  (Serial: empty)
const float HOPPER_FULL_MM    = 40;    // DEFAULT when hopper is full                                (Serial: full)
const float MIN_DROP_PCT      = 1.0;   // hopper level drop that counts as "feed dropped"

// ---------- Servo: disc turns SERVO_MOVE_DEG from its current angle, holds, returns ----------
const int  SERVO_OPEN = 180, SERVO_CLOSED = 0;   // allowed angle range
const int  SERVO_STEP_DEG = 3;                   // sweep step (smaller = smoother and slower)
const int  SERVO_STEP_MS  = 12;                  // delay per step
const int  SERVO_MOVE_DEG = 105;                 // rotation from the current angle (was 90, +15)
const int  SERVO_HOLD_MS  = 2000;                // stop at the rotated position (holes lined up)
const bool SMS_ON_FEED_DONE   = true;            // SMS after every servo run
const bool MANUAL_FEED_BYPASS = true;            // true: Feed Now / SMS FEED ignore the safety checks
const bool FEED_SMS_INSTANT   = true;            // true: "Feeding done" SMS goes out right after the servo returns; false: old way (SMS after the 3 s hopper check)

// ===================== PINS =====================
#define PIN_DS18B20 4
#define PIN_TDS     34   // ADC1
#define PIN_TURB    35   // ADC1
#define PIN_VOLT    32   // ADC1, voltage monitor through 100k/100k divider
#define PIN_SERVO   18
// SIM800L: TXD -> ESP32 GPIO16 (RX2), RXD -> ESP32 GPIO17 (TX2)   [Serial2]
// Two SEPARATE I2C buses (the OLED and the distance sensor never share wires):
//   VL53L0X distance sensor : bus Wire,  SDA = GPIO 25, SCL = GPIO 26
//   OLED display            : bus Wire1, SDA = GPIO 21, SCL = GPIO 22
#define LOX_BUS   Wire
#define LOX_SDA   25
#define LOX_SCL   26
#define OLED_BUS  Wire1
#define OLED_SDA  21
#define OLED_SCL  22

// ===================== OBJECTS / STATE =====================
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds(&oneWire);
Servo servo;
Adafruit_VL53L0X lox;
Adafruit_SSD1306 oled(128, 64, &Wire1, -1);   // OLED on the second bus
BlynkTimer timer;
Preferences prefs;
WebServer webServer(80);
bool webServerStarted = false;
bool webFsReady = false;
String lastPrintedWebIP = "";

float tempC = NAN, tdsPpm = 0, turbPct = 0, doEst = NAN, vbat = 0, levelPct = -1;
int   tdsMvNow = 0, turbMvNow = 0;
int   lvlTemp = 3, lvlTds = 0, lvlTurb = 0, lvlDo = 3;     // per sensor: 0 GOOD, 1 WARNING, 2 BAD, 3 NO DATA
int   status = 3;                                           // overall: 0 GOOD, 1 WARNING, 2 BAD, 3 NO DATA
const char* STATUS_TXT[4] = {"GOOD", "WARNING", "BAD", "NO DATA"};

bool  autoMode = true;                 // V8: 1 = AUTO, 0 = MANUAL
volatile bool manualCycleReq = false;  // V11: one rotate-hold-return in MANUAL mode
volatile bool feedNowReq = false;
int   portionPct = 100;
bool  oledOk = false, loxOk = false;
uint8_t oledAddr = 0;
float hopperEmptyMm = HOPPER_EMPTY_MM, hopperFullMm = HOPPER_FULL_MM;
float tdsFactor = TDS_FACTOR;
int   tdsZeroMv = TDS_ZERO_MV;
float distCm = -1;                     // live VL53L0X distance in cm (-1 = no reading)
String lastFeedText = "None";
int   servoRestAngle = SERVO_CLOSED;   // the position the servo returns to

volatile bool resendAll = true;        // full update to Blynk after (re)connecting
unsigned long lastBlynkSend[16] = {0};
float lastSent[16] = {0};
bool  sentOnce[16] = {false};
String lastStatusSent = "", lastFeedSent = "";

RTC_DATA_ATTR int  lastFeedKey[2] = {-1, -1};
RTC_DATA_ATTR bool lowFeedAlerted = false;
RTC_DATA_ATTR bool waterBadActive = false, waterWarnActive = false;
RTC_DATA_ATTR int  badCount = 0, goodCount = 0, warnCount = 0;
unsigned long lastBadSms = 0, lastWarnSms = 0;
unsigned long lastGoodDistMs = 0;      // when the distance sensor last gave a valid reading

// ===================== GSM (SIM800L) =====================
String simResp = "";          // recent text received from SIM800L
String simLine = "";          // line currently being received
bool   pendingCMT = false;    // true when the next line is an SMS body
bool   statusReq = false;     // farmer texted STATUS
bool   smsBtnReq = false;     // Blynk SMS button pressed
String smsTextFromApp = "";   // text typed in Blynk (V14)

// SMS queue: messages are sent one by one in the background (never blocks the system)
#define SMS_QUEUE_MAX 6
#define SMS_MAX_TRIES 12
#define SMS_RETRY_MS  5000UL
String smsQueue[SMS_QUEUE_MAX];
int    smsQCount = 0;
enum SmsState { SMS_IDLE, SMS_WAIT_PROMPT, SMS_WAIT_SENT };
SmsState smsState = SMS_IDLE;
unsigned long smsT0 = 0, smsRetryAt = 0;
int    smsTries = 0;

void handleSimLine(const String& line) {
  if (line.startsWith("+CMT:")) {                      // incoming SMS header
    String expected = String(FARMER_PHONE), expectedDigits = "";
    for (unsigned int i = 0; i < expected.length(); i++)
      if (isDigit(expected[i])) expectedDigits += expected[i];
    if (expectedDigits.length() > 10)
      expectedDigits = expectedDigits.substring(expectedDigits.length() - 10);

    String headerDigits = "";
    for (unsigned int i = 0; i < line.length(); i++)
      if (isDigit(line[i])) headerDigits += line[i];
    pendingCMT = (expectedDigits.length() == 10 && headerDigits.length() >= 10 &&
                  headerDigits.indexOf(expectedDigits) >= 0);
    if (!pendingCMT) DBG("[GSM] SMS from unknown number ignored\n");
    return;
  }
  if (pendingCMT) {                                   // this line is the SMS body
    pendingCMT = false;
    String b = line; b.trim(); b.toUpperCase();
    DBG("[GSM] SMS received: %s\n", b.c_str());
    if (b == "FEED")        feedNowReq = true;
    else if (b == "STATUS") statusReq  = true;
  }
}

// Read everything the SIM800L has sent. Never blocks.
void pumpSIM() {
  while (Serial2.available()) {
    char c = Serial2.read();
    simResp += c;
    if (c == '\n' || c == '\r') {
      if (simLine.length()) handleSimLine(simLine);
      simLine = "";
    } else simLine += c;
  }
  if (simResp.length() > 512) simResp = simResp.substring(simResp.length() - 256);
}

// Send one AT command and wait (briefly) for OK / ERROR. Used only for the quick set-up.
String simCmd(const String& cmd, uint32_t timeoutMs) {
  simResp = "";
  Serial2.println(cmd);
  unsigned long t0 = millis();
  while (millis() - t0 < timeoutMs) {
    pumpSIM();
    if (simResp.indexOf("OK") >= 0 || simResp.indexOf("ERROR") >= 0) break;
    delay(5);
  }
  return simResp;
}

void configSIM() {
  simCmd("ATE0", 600);                       // echo off
  simCmd("AT+CMGF=1", 600);                  // SMS text mode
  simCmd("AT+CSCS=\"GSM\"", 600);
  simCmd("AT+CNMI=2,2,0,0,0", 600);          // incoming SMS pushed to us as +CMT
}

// Quick set-up at power-up (about 1 s). No waiting for the network here.
void initSIM() {
  Serial2.begin(9600, SERIAL_8N1, 16, 17);
  delay(200);
  bool alive = false;
  for (int i = 0; i < 3 && !alive; i++) alive = simCmd("AT", 600).indexOf("OK") >= 0;
  if (!alive) { DBG("[GSM] no reply to AT yet - SMS will be retried automatically\n"); return; }
  configSIM();
  DBG("[GSM] module answered, SMS text mode set\n");
}

void queueSMS(const String& m) {
  String msg = m;
  if (msg.length() > 160) msg = msg.substring(0, 160);
  if (smsQCount >= SMS_QUEUE_MAX) {                   // queue full: drop the oldest
    for (int i = 1; i < SMS_QUEUE_MAX; i++) smsQueue[i - 1] = smsQueue[i];
    smsQCount--;
  }
  smsQueue[smsQCount++] = msg;
  DBG("[SMS] queued: %s\n", msg.c_str());
}

void smsPopFront() {
  for (int i = 1; i < smsQCount; i++) smsQueue[i - 1] = smsQueue[i];
  if (smsQCount > 0) smsQCount--;
  smsTries = 0;
  smsState = SMS_IDLE;
}

void smsFail(const char* why) {
  DBG("[SMS] failed (%s), try %d of %d\n", why, smsTries + 1, SMS_MAX_TRIES);
  Serial2.write(27);                                  // ESC: leave the '>' prompt if still in it
  smsTries++;
  if (smsTries >= SMS_MAX_TRIES) { DBG("[SMS] giving up on this message\n"); smsPopFront(); return; }
  smsState = SMS_IDLE;
  smsRetryAt = millis() + SMS_RETRY_MS;
  if (smsTries == 2) { delay(200); configSIM(); }     // module may have reset: set it up again
}

// Called many times per second. Sends the first queued SMS step by step.
void smsTick() {
  pumpSIM();
  if (smsState == SMS_IDLE) {
    if (smsQCount == 0 || millis() < smsRetryAt) return;
    simResp = "";
    Serial2.print("AT+CMGS=\"");
    Serial2.print(FARMER_PHONE);
    Serial2.print("\"\r");
    smsState = SMS_WAIT_PROMPT;
    smsT0 = millis();
  } else if (smsState == SMS_WAIT_PROMPT) {
    if (simResp.indexOf('>') >= 0) {
      Serial2.print(smsQueue[0]);
      Serial2.write(26);                              // Ctrl+Z = send
      simResp = "";
      smsState = SMS_WAIT_SENT;
      smsT0 = millis();
    } else if (simResp.indexOf("ERROR") >= 0 || millis() - smsT0 > 8000) smsFail("no prompt");
  } else if (smsState == SMS_WAIT_SENT) {
    if (simResp.indexOf("+CMGS") >= 0) { DBG("[SMS] sent OK\n"); smsPopFront(); }
    else if (simResp.indexOf("ERROR") >= 0 || millis() - smsT0 > 40000) smsFail("network");
  }
}

// Like delay(), but the SMS sender keeps running, so a queued SMS is never held back by a waiting step.
// (Not used while the servo moves: the SIM800L and the servo should not draw their peak current together.)
void waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  do { smsTick(); delay(1); } while (millis() - t0 < ms);
}

String statusText() {
  String s = String("Water:") + STATUS_TXT[status];
  if (!isnan(tempC)) s += " T:" + String(tempC, 1) + "C";
  s += " TDS:" + String(tdsPpm, 0) + " Turb:" + String(turbPct, 0) + "%";
  if (!isnan(doEst)) s += " DO:" + String(doEst, 1);
  s += " Hopper:" + (levelPct >= 0 ? String(levelPct, 0) + "%" : String("NA"));
  s += " LastFeed:" + lastFeedText;
  return s;
}

// Act on SMS and Blynk requests. Called from loop(), never from a callback.
void handleSmsRequests() {
  if (statusReq) { statusReq = false; queueSMS(statusText()); }
  if (smsBtnReq) {
    smsBtnReq = false;
    String m = smsTextFromApp; m.trim();
    if (m.length() == 0) m = "Test message from Smart Fish Feeder";
    queueSMS(m);
    if (Blynk.connected()) Blynk.virtualWrite(V13, 0);   // reset the button
  }
}

// ===================== BLYNK =====================
BLYNK_CONNECTED() { resendAll = true; Blynk.syncVirtual(V8, V9, V14); }
BLYNK_WRITE(V7) {
  int value = param.asInt();
  DBG("V7 button: %d\n", value);
  if (value == 1) feedNowReq = true;
}
BLYNK_WRITE(V8) {
  bool requestedAuto = (param.asInt() != 0);          // switch ON = automatic; OFF = manual
  if (requestedAuto != autoMode) {
    autoMode = requestedAuto;
    manualCycleReq = false;
    if (Blynk.connected()) Blynk.virtualWrite(V11, 0);
    DBG("Mode changed: %s\n", autoMode ? "AUTO" : "MANUAL");
  }
}
BLYNK_WRITE(V9)  { portionPct = constrain(param.asInt(), 25, 100); }
BLYNK_WRITE(V11) {
  bool pressed = (param.asInt() != 0);
  if (pressed && !autoMode)      { manualCycleReq = true; DBG("Manual servo: one cycle requested\n"); }
  else if (pressed && autoMode)  { DBG("V11 ignored: select MANUAL mode first\n"); }
  if (Blynk.connected()) Blynk.virtualWrite(V11, 0);  // so you can tap it again
}
BLYNK_WRITE(V13) { if (param.asInt() == 1) smsBtnReq = true; }
BLYNK_WRITE(V14) { smsTextFromApp = param.asStr(); }

// ===================== HELPERS =====================
int readMedianMv(int pin, int n = 15) {
  int a[40];
  n = min(n, 40);
  for (int i = 0; i < n; i++) { a[i] = analogReadMilliVolts(pin); waitMs(5); }
  for (int i = 1; i < n; i++) {                       // insertion sort
    int k = a[i], j = i - 1;
    while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
    a[j + 1] = k;
  }
  return a[n / 2];
}

bool i2cPresent(TwoWire& w, uint8_t a) {
  w.beginTransmission(a);
  return w.endTransmission() == 0;
}

// A reset in the middle of an I2C transfer can leave the sensor holding SDA low. The bus then looks dead until
// the power is removed. 9 clock pulses + a STOP release it. Pins only: call it before Wire.begin().
void i2cUnstick(int sda, int scl) {
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl, HIGH);
  for (int i = 0; i < 9 && digitalRead(sda) == LOW; i++) {
    digitalWrite(scl, LOW);  delayMicroseconds(10);
    digitalWrite(scl, HIGH); delayMicroseconds(10);
  }
  pinMode(sda, OUTPUT_OPEN_DRAIN);                     // STOP: SDA goes low -> high while SCL is high
  digitalWrite(sda, LOW);  delayMicroseconds(10);
  digitalWrite(scl, HIGH); delayMicroseconds(10);
  digitalWrite(sda, HIGH); delayMicroseconds(10);
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
}

void i2cBusRecover(TwoWire& w, int sda, int scl) {     // the same for a bus that is already running
  w.end();
  i2cUnstick(sda, scl);
  w.begin(sda, scl, 100000);
}

void i2cScan(TwoWire& w, const char* name) {
  DBG("I2C scan %s: ", name);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) if (i2cPresent(w, a)) { DBG("0x%02X ", a); found++; }
  if (!found) DBG("nothing answers");
  DBG("\n");
}

void notify(const char* event, const String& msg, bool sms) {
  DBG("%s: %s\n", event, msg.c_str());
  if (Blynk.connected()) Blynk.logEvent(event, msg);
  if (sms) queueSMS(msg);
}

String timeText() {
  struct tm ti;
  if (!getLocalTime(&ti, 0)) return "--:--";
  char b[8]; strftime(b, sizeof(b), "%H:%M", &ti);
  return String(b);
}

// ===================== SENSORS =====================
float levelFromMm(float mm) {
  float span = hopperEmptyMm - hopperFullMm;
  if (fabs(span) < 1) return 0;
  return constrain((hopperEmptyMm - mm) / span * 100.0, 0, 100);
}

float readVoltage() {                                 // display only, no logic depends on it
  vbat = readMedianMv(PIN_VOLT) * VOLT_DIVIDER / 1000.0;
  return vbat;
}

TwoWire* loxWire = &LOX_BUS;                           // the bus the VL53L0X answers on (25/26 first, else the OLED's 21/22)
int  loxLastErr = 0, loxLastStatus = -1, loxLastMm = 0;   // what the last failed read looked like (Serial Monitor only)

// Start the VL53L0X. It is searched on its own pins 25/26 first, then on the OLED's pins 21/22 (both can share
// one bus: different addresses). If it answers nowhere, a stuck bus is freed and the next cycle tries again.
bool startLox() {
  TwoWire* bus[2] = { &LOX_BUS, &OLED_BUS };
  for (int i = 0; i < 2; i++) {
    if (!i2cPresent(*bus[i], 0x29)) continue;
    if (lox.begin(VL53L0X_I2C_ADDR, false, bus[i])) { loxWire = bus[i]; return true; }
  }
  i2cBusRecover(LOX_BUS, LOX_SDA, LOX_SCL);
  return false;
}

// Free the bus the sensor is on (used when the sensor stops answering).
void loxResetBus() {
  bool onOled = (loxWire == &OLED_BUS);
  i2cBusRecover(*loxWire, onOled ? OLED_SDA : LOX_SDA, onOled ? OLED_SCL : LOX_SCL);
}

// One reading in mm. Only RangeStatus 0 ("range valid") is accepted: the other codes (sigma / signal /
// min-range / phase fail) give wrong, often far too large numbers.
bool loxRead(uint16_t& mm) {
  VL53L0X_RangingMeasurementData_t m;
  memset(&m, 0, sizeof(m));
  m.RangeStatus = 255;                                 // "no data" unless the sensor fills it in
  VL53L0X_Error e = lox.rangingTest(&m, false);
  if (e == VL53L0X_ERROR_NONE && m.RangeStatus == 0 && m.RangeMilliMeter > 0 && m.RangeMilliMeter < 2000) {
    mm = m.RangeMilliMeter;
    return true;
  }
  loxLastErr = (int)e; loxLastStatus = m.RangeStatus; loxLastMm = m.RangeMilliMeter;
  return false;
}

// Reads 5 times and uses the median of the valid readings. Returns the hopper level in %, or -1.
// If it fails, the previous distance is kept (distanceTick shows ERR only after 3 s without any reading).
float readLevelPct() {
  if (!loxOk) loxOk = startLox();                      // retry each cycle
  if (!loxOk) { distCm = -1; return -1; }
  float v[5]; int ok = 0;
  for (int i = 0; i < 5; i++) {
    uint16_t mm;
    if (loxRead(mm)) v[ok++] = mm;
    waitMs(40);
  }
  if (ok < 2) return -1;
  for (int i = 1; i < ok; i++) {                       // median
    float k = v[i]; int j = i - 1;
    while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; }
    v[j + 1] = k;
  }
  float mm = v[ok / 2];
  distCm = mm / 10.0;
  lastGoodDistMs = millis();
  return levelFromMm(mm);
}

int tempLevel(float t) {
  if (t < TEMP_BAD_MIN  || t > TEMP_BAD_MAX)  return 2;
  if (t < TEMP_GOOD_MIN || t > TEMP_GOOD_MAX) return 1;
  return 0;
}

void readSensors() {
  ds.requestTemperatures();
  float t = ds.getTempCByIndex(0);
  tempC = (t == DEVICE_DISCONNECTED_C || t < -50 || t > 100) ? NAN : t;

  // TDS: 0 when the probe is dry / in air, otherwise temperature-compensated
  tdsMvNow = readMedianMv(PIN_TDS, 30);
  if (tdsMvNow < TDS_DRY_MV) {
    tdsPpm = 0;
  } else {
    float v  = max(0, tdsMvNow - tdsZeroMv) / 1000.0;   // minus the zero offset (pure water)
    float tc = isnan(tempC) ? 25.0 : tempC;           // only used for the TDS correction
    float vc = v / (1.0 + 0.02 * (tc - 25.0));
    tdsPpm = (133.42 * vc * vc * vc - 255.86 * vc * vc + 857.39 * vc) * tdsFactor;
    if (tdsPpm < 0) tdsPpm = 0;
  }

  // Turbidity: plain reading. Higher sensor voltage = clearer water (3.3 V = 0 %, 0 V = 100 %)
  turbMvNow = readMedianMv(PIN_TURB, 20);
  turbPct = constrain(100.0 - turbMvNow * 100.0 / 3300.0, 0, 100);

  // Estimated dissolved oxygen: only with a real temperature reading
  doEst = isnan(tempC) ? NAN
        : (12.1 - 0.15 * tempC) * (1.0 - 0.3 * turbPct / 100.0) * (1.0 - tdsPpm / 100000.0);

  // Per-sensor level and overall status (worst of the four)
  lvlTemp = isnan(tempC) ? 3 : tempLevel(tempC);
  lvlTds  = (tdsPpm  >= TDS_BAD)  ? 2 : (tdsPpm  >= TDS_WARN)  ? 1 : 0;
  lvlTurb = (turbPct >= TURB_BAD) ? 2 : (turbPct >= TURB_WARN) ? 1 : 0;
  lvlDo   = isnan(doEst) ? 3 : (doEst < DO_BAD) ? 2 : (doEst < DO_WARN) ? 1 : 0;
  if (isnan(tempC)) status = 3;                       // NO DATA
  else status = max(max(lvlTemp, lvlTds), max(lvlTurb, lvlDo));

  float lp = readLevelPct();
  if (lp >= 0) levelPct = lp;                           // keep the last good level for 10 s if one reading fails
  else if (millis() - lastGoodDistMs > 10000) levelPct = -1;
  readVoltage();
  DBG("T=%.1f TDS=%.0f [%dmV] Turb=%.0f%% [%dmV] DO=%.1f Water=%s Hopper=%.0f%% (%.1f cm) V=%.2f\n",
      isnan(tempC) ? -99.0 : tempC, tdsPpm, tdsMvNow, turbPct, turbMvNow,
      isnan(doEst) ? -99.0 : doEst, STATUS_TXT[status], levelPct, distCm, vbat);
}

String badReasons() {
  String s = "";
  if (lvlTemp == 2) s += "Temp " + String(tempC, 1) + "C, ";
  if (lvlTds  == 2) s += "TDS " + String(tdsPpm, 0) + "ppm, ";
  if (lvlTurb == 2) s += "Turbidity " + String(turbPct, 0) + "%, ";
  if (lvlDo   == 2) s += "Oxygen " + String(doEst, 1) + "mg/L(est), ";
  if (s.length() >= 2) s.remove(s.length() - 2);
  return s;
}

String warnReasons() {
  String s = "";
  if (lvlTemp == 1) s += "Temp " + String(tempC, 1) + "C, ";
  if (lvlTds  == 1) s += "TDS " + String(tdsPpm, 0) + "ppm, ";
  if (lvlTurb == 1) s += "Turbidity " + String(turbPct, 0) + "%, ";
  if (lvlDo   == 1) s += "Oxygen " + String(doEst, 1) + "mg/L(est), ";
  if (s.length() >= 2) s.remove(s.length() - 2);
  return s;
}

// ===================== FEEDING =====================
float portionFactor() {                                // used only to decide if feeding is allowed
  if (isnan(tempC)) return 0;
  if (tempC >= 20 && tempC <= 32) return 1.0;
  return 0;                                            // too cold / too hot: fish do not eat
}

String feedBlockReason() {
  if (status == 2)                 return "water quality BAD";
  if (isnan(tempC))                return "temperature sensor error";
  if (levelPct < 0)                return "hopper sensor error";
  if (levelPct < 5)                return "hopper empty";
  if (portionFactor() <= 0)        return "temperature outside feeding range";
  return "";
}

// Smooth sweep between two angles (a sudden jump can brown-out the ESP32).
void servoSweep(int from, int to) {
  int step = (to > from) ? SERVO_STEP_DEG : -SERVO_STEP_DEG;
  int a = from;
  while (a != to) {
    a += step;
    if ((step > 0 && a > to) || (step < 0 && a < to)) a = to;
    servo.write(a);
    delay(SERVO_STEP_MS);
  }
}

// One move: turn the disc 90 degrees from the current angle, hold, return to the same angle.
void servoRun() {
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, 500, 2400);

  int startAngle = servoRestAngle;
  int targetAngle = startAngle + SERVO_MOVE_DEG;
  if (targetAngle > SERVO_OPEN) targetAngle = startAngle - SERVO_MOVE_DEG;   // stay inside 0..180

  servo.write(startAngle);  delay(400);
  servoSweep(startAngle, targetAngle);
  delay(SERVO_HOLD_MS);                                // holes lined up: feed drops
  servoSweep(targetAngle, startAngle);                 // holes closed again
  delay(400);
  servo.detach();
}

void attemptFeed(const char* why) {
  bool manual = (strcmp(why, "manual") == 0);
  bool bypass = manual && MANUAL_FEED_BYPASS;
  String block = bypass ? String("") : feedBlockReason();
  if (block.length()) {
    lastFeedText = "Skipped " + timeText();
    notify("feeding_skipped", "Feeding skipped at " + timeText() + ": " + block, true);
    return;
  }
  float before = levelPct;
  DBG("Feeding (%s): disc turns %d deg, holds %d ms, returns\n", why, SERVO_MOVE_DEG, SERVO_HOLD_MS);
  servoRun();
  String t = timeText();
  if (FEED_SMS_INSTANT && SMS_ON_FEED_DONE) queueSMS("Feeding done at " + t + ".");   // goes out right now
  waitMs(3000);                                        // let the feed settle (the SMS keeps sending meanwhile)
  float after = readLevelPct();

  String msg = "Feeding done at " + t + ".";
  if (after >= 0) { msg += " Hopper " + String(after, 0) + "%."; levelPct = after; }
  bool jam = (before >= 0 && after >= 0 && (before - after) < MIN_DROP_PCT);
  if (jam) msg += " Warning: hopper level did not drop, check the feeder.";
  lastFeedText = String(jam ? "CHECK " : "OK ") + t;
  // With FEED_SMS_INSTANT the first SMS is already on its way: only a jam needs a second one.
  notify(jam ? "feeding_failed" : "feeding_done", msg, SMS_ON_FEED_DONE && (!FEED_SMS_INSTANT || jam));
}

bool feedDueNow() {
  if (!autoMode) return false;
  struct tm ti;
  if (!getLocalTime(&ti, 0)) return false;             // no clock -> no scheduled feeding
  for (int i = 0; i < 2; i++) {
    int key = ti.tm_yday * 10 + i;
    if (ti.tm_hour == FEED_HOURS[i] && lastFeedKey[i] != key) { lastFeedKey[i] = key; return true; }
  }
  return false;
}

// ===================== DISPLAY / REPORT =====================
void oledSplash(const char* l1, const char* l2) {
  if (!oledOk) return;
  oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 20); oled.println(l1);
  oled.setCursor(0, 36); oled.println(l2);
  oled.display();
}

void showOled() {
  if (!oledOk) return;
  oled.ssd1306_command(SSD1306_DISPLAYON);
  oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);

  oled.setCursor(0, 0);
  if (isnan(tempC)) oled.print("T:--  "); else oled.printf("T:%.1fC ", tempC);
  oled.printf("TDS:%.0f", tdsPpm);

  oled.setCursor(0, 11);
  oled.printf("Turb:%.0f%% ", turbPct);
  if (isnan(doEst)) oled.print("DO:--"); else oled.printf("DO:%.1f", doEst);

  oled.setCursor(0, 22); oled.printf("Water: %s", STATUS_TXT[status]);

  oled.setCursor(0, 33);
  if (distCm < 0) oled.print("Dist: ERR");
  else {
    oled.printf("Dist:%.1fcm", distCm);
    if (levelPct >= 0) oled.printf(" %.0f%%", levelPct);
  }

  oled.setCursor(0, 44); oled.printf("Feed: %s", lastFeedText.c_str());

  oled.setCursor(0, 55);
  oled.print(WiFi.status() == WL_CONNECTED ? "WiFi OK " : "WiFi off ");
  oled.print(autoMode ? "AUTO " : "MANUAL ");
  oled.printf("%.1fV", vbat);
  oled.display();
}

// Send a number only if it changed enough, or at the heartbeat interval.
void pushNum(int vpin, float val, float minChange) {
  if (isnan(val) || vpin < 0 || vpin >= 16) return;
  unsigned long now = millis();
  if (!sentOnce[vpin] || fabs(val - lastSent[vpin]) >= minChange ||
      now - lastBlynkSend[vpin] >= BLYNK_HEARTBEAT_MS) {
    Blynk.virtualWrite(vpin, val);
    lastSent[vpin] = val; lastBlynkSend[vpin] = now; sentOnce[vpin] = true;
  }
}

void sendToBlynk() {
  if (!Blynk.connected()) { DBG("Blynk: NOT connected\n"); return; }
  if (resendAll) {                                     // after (re)connect: send everything once
    for (int i = 0; i < 16; i++) sentOnce[i] = false;
    lastStatusSent = ""; lastFeedSent = "";
    Blynk.virtualWrite(V11, 0);
    resendAll = false;
  }
  pushNum(0, tempC, 0.5);          // V0 temperature
  pushNum(1, tdsPpm, 10);          // V1 TDS
  pushNum(2, turbPct, 5);          // V2 turbidity %
  pushNum(3, doEst, 0.3);          // V3 estimated oxygen
  if (levelPct >= 0) pushNum(5, levelPct, 2);   // V5 hopper %
  pushNum(6, vbat, 0.1);           // V6 voltage
  String st = STATUS_TXT[status];
  if (st != lastStatusSent)         { Blynk.virtualWrite(V4, st);            lastStatusSent = st; }
  if (lastFeedText != lastFeedSent) { Blynk.virtualWrite(V10, lastFeedText); lastFeedSent = lastFeedText; }
}

// ===================== ALERTS =====================
void checkAlerts() {
  // ---- water quality: SMS when WARNING, SMS when BAD, reminder every 3 h, SMS when back to GOOD ----
  if (status != 3) {
    const int need = DEMO_MODE ? 3 : 1;                // number of readings in a row before we trust a change
    if (status == 2)      { badCount++;  goodCount = 0; warnCount = 0; }
    else if (status == 0) { goodCount++; badCount = 0;  warnCount = 0; }
    else                  { warnCount++; badCount = 0;  goodCount = 0; }   // WARNING
    unsigned long now = millis();
    if (!waterBadActive && badCount >= need) {
      waterBadActive = true; waterWarnActive = false; lastBadSms = now;
      notify("water_alert", "Water quality BAD: " + badReasons() + ". Please check the pond.", true);
    } else if (waterBadActive && status == 2 && now - lastBadSms >= BAD_REMINDER_MS) {
      lastBadSms = now;
      notify("water_alert", "Reminder: water quality still BAD: " + badReasons() + ".", true);
    } else if ((waterBadActive || waterWarnActive) && goodCount >= need) {
      waterBadActive = false; waterWarnActive = false;
      notify("water_alert", "Water quality is back to normal (GOOD).", true);
    } else if (!waterBadActive && !waterWarnActive && warnCount >= need &&
               (lastWarnSms == 0 || now - lastWarnSms >= WARN_MIN_GAP_MS)) {
      waterWarnActive = true; lastWarnSms = now;
      notify("water_alert", "Water quality WARNING: " + warnReasons() + ". Please keep an eye on the pond.", true);
    }
  }
  // ---- feed hopper low ----
  if (levelPct >= 0 && levelPct < 30 && !lowFeedAlerted) {
    notify("low_feed", "Feed low (" + String(levelPct, 0) + "%). Please refill the hopper.", true);
    lowFeedAlerted = true;
  } else if (levelPct > 40) lowFeedAlerted = false;
}

// ===================== MANUAL FEED / MANUAL SERVO =====================
void handleManualFeed() {
  if (!feedNowReq) return;
  feedNowReq = false;
  if (!autoMode) {
    DBG("Feed Now ignored in MANUAL mode; use the V11 manual servo button.\n");
    if (Blynk.connected()) Blynk.virtualWrite(V7, 0);
    return;
  }
  DBG(">>> FEED NOW (safety checks bypassed: %d)\n", MANUAL_FEED_BYPASS ? 1 : 0);
  attemptFeed("manual");
  if (Blynk.connected()) Blynk.virtualWrite(V7, 0);
  sendToBlynk();
  showOled();
}

void handleManualServoCycle() {
  if (!manualCycleReq) return;
  manualCycleReq = false;
  if (autoMode) { DBG("Manual servo cycle ignored: AUTO mode is active\n"); return; }
  DBG(">>> MANUAL SERVO: disc turns %d deg, holds, returns\n", SERVO_MOVE_DEG);
  servoRun();
  String t = timeText();
  lastFeedText = "Manual " + t;
  notify("feeding_done", "Feeding done at " + t + " (manual).", SMS_ON_FEED_DONE);
  if (Blynk.connected()) Blynk.virtualWrite(V11, 0);
  showOled();
}

// ===================== SERIAL COMMANDS =====================
void processSerialCommand(String cmd) {
  cmd.trim(); cmd.toLowerCase();
  if (cmd == "feed" || cmd == "f" || cmd == "1") { DBG("Serial command: FEED\n"); feedNowReq = true; }
  else if (cmd == "empty" || cmd == "full") {          // hopper calibration from the live distance
    if (distCm < 0) DBG("No distance reading - cannot calibrate\n");
    else {
      float mm = distCm * 10.0;
      if (cmd == "empty") { hopperEmptyMm = mm; prefs.putFloat("empty", mm); }
      else                { hopperFullMm  = mm; prefs.putFloat("full",  mm); }
      DBG("Saved %s = %.0f mm   (empty %.0f mm, full %.0f mm)\n", cmd.c_str(), mm, hopperEmptyMm, hopperFullMm);
    }
  }
  else if (cmd == "tdszero") {                          // probe in distilled / RO water: this voltage = 0 ppm
    if (tdsMvNow < TDS_DRY_MV) DBG("Probe looks dry (%d mV). Put it in distilled water first.\n", tdsMvNow);
    else { tdsZeroMv = tdsMvNow; prefs.putInt("tzero", tdsZeroMv); DBG("TDS zero saved: %d mV\n", tdsZeroMv); }
  }
  else if (cmd == "tdsreset") {                        // back to the default TDS calibration
    tdsZeroMv = TDS_ZERO_MV; tdsFactor = TDS_FACTOR;
    prefs.putInt("tzero", tdsZeroMv); prefs.putFloat("tdsf", tdsFactor);
    DBG("TDS calibration reset to default\n");
  }
  else if (cmd.startsWith("tds ")) {                   // TDS calibration against a reference meter
    float given = cmd.substring(4).toFloat();
    float raw = (tdsFactor > 0) ? tdsPpm / tdsFactor : 0;
    if (given <= 0 || raw < 1) DBG("Use:  tds 350   (probe in water, current reading above 0)\n");
    else { tdsFactor = given / raw; prefs.putFloat("tdsf", tdsFactor); DBG("TDS factor saved: %.3f\n", tdsFactor); }
  }
  else if (cmd == "help" || cmd == "?")
    DBG("Commands: feed | empty / full (hopper) | tdszero (TDS probe in distilled water) | tds 350 (probe in water, reference meter shows 350) | tdsreset\n");
  else if (cmd.length()) DBG("Unknown command '%s'. Type: help\n", cmd.c_str());
}

void checkSerialCommand() {
  static String buf = "";
  static unsigned long lastChar = 0;
  while (Serial.available()) {
    char c = Serial.read();
    lastChar = millis();
    if (c == '\n' || c == '\r') { if (buf.length()) { processSerialCommand(buf); buf = ""; } }
    else buf += c;
  }
  if (buf.length() && millis() - lastChar > 400) { processSerialCommand(buf); buf = ""; }   // works with "No line ending" too
}

// ===================== LIVE DISTANCE / WATCHDOG =====================
void distanceTick() {
  static unsigned long last = 0;
  static int fails = 0;
  if (DIST_MS == 0 || millis() - last < DIST_MS) return;
  last = millis();
  if (!loxOk) { distCm = -1; return; }                 // readLevelPct() retries starting the sensor every cycle
  uint16_t mm;
  if (loxRead(mm)) {
    fails = 0;
    distCm = mm / 10.0;
    lastGoodDistMs = millis();
    float lv = levelFromMm(mm);
    if (Blynk.connected()) pushNum(12, lv, 3);         // V12 live hopper %, only when it changes
    DBG("Distance: %.1f cm | Level: %.0f%%\n", distCm, lv);
  } else {
    DBG("Distance: no valid reading (error %d, status %d, raw %d mm)\n", loxLastErr, loxLastStatus, loxLastMm);
    if (millis() - lastGoodDistMs > 3000) distCm = -1; // show ERR only if it stays bad for 3 s
    bool gone = !i2cPresent(*loxWire, 0x29);           // does the sensor answer on the bus at all?
    if (gone || ++fails >= 20) {
      fails = 0; loxOk = false;
      loxResetBus();                                   // free a stuck bus; readLevelPct() then starts the sensor again
      DBG("VL53L0X: bus reset, restarting sensor%s\n", gone ? " (it was not answering)" : "");
    }
  }
  showOled();
}

// Every 5 s: if the OLED stopped answering, note it; when it answers again, start it again.
void i2cWatchdog() {
  static unsigned long last = 0;
  if (millis() - last < 5000) return;
  last = millis();
  if (oledAddr == 0) oledAddr = i2cPresent(OLED_BUS, 0x3C) ? 0x3C : (i2cPresent(OLED_BUS, 0x3D) ? 0x3D : 0);
  if (oledAddr == 0) return;
  bool present = i2cPresent(OLED_BUS, oledAddr);
  if (present && !oledOk)      { oledOk = oled.begin(SSD1306_SWITCHCAPVCC, oledAddr, true, false); DBG("OLED restarted: %d\n", oledOk); }
  else if (!present && oledOk) { oledOk = false; DBG("OLED stopped answering - check its wires\n"); }
}



// ===================== LOCAL WEB DASHBOARD (ADDITIVE ONLY) =====================
// This module reads the existing project variables. It does not read sensors,
// change calibration, or alter the original feeding / alert decision logic.
const unsigned long WEB_HISTORY_INTERVAL_MS = 30000UL;  // save one snapshot every 30 seconds
const size_t WEB_HISTORY_MAX_BYTES = 700000;            // rotate history file before it grows too large
unsigned long webLastHistoryMs = 0;
const char* WEB_HISTORY_FILE = "/history.csv";

String webJsonEscape(const String& input) {
  String out; out.reserve(input.length() + 8);
  for (size_t i = 0; i < input.length(); i++) {
    char c = input[i];
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if ((uint8_t)c >= 32) out += c;
  }
  return out;
}

String webTimestamp() {
  struct tm ti;
  if (getLocalTime(&ti, 0)) {
    char b[24]; strftime(b, sizeof(b), "%Y-%m-%d %H:%M:%S", &ti);
    return String(b);
  }
  return String("UPTIME-") + String(millis() / 1000UL);
}

String webCsvNumber(float value, int decimals) {
  if (isnan(value) || isinf(value)) return "";
  return String(value, decimals);
}

void webEnsureHistoryFile() {
  if (!LittleFS.exists(WEB_HISTORY_FILE)) {
    File f = LittleFS.open(WEB_HISTORY_FILE, "w");
    if (f) { f.println("time,temp,tds,turbidity,oxygen,hopper,distance,voltage,status,mode,portion"); f.close(); }
  }
}

void webRecordHistoryIfDue() {
  if (!webFsReady) return;
  unsigned long now = millis();
  if (webLastHistoryMs != 0 && now - webLastHistoryMs < WEB_HISTORY_INTERVAL_MS) return;
  webLastHistoryMs = now;
  webEnsureHistoryFile();
  if (LittleFS.exists(WEB_HISTORY_FILE)) {
    File old = LittleFS.open(WEB_HISTORY_FILE, "r");
    if (old && old.size() > WEB_HISTORY_MAX_BYTES) {
      old.close(); LittleFS.remove(WEB_HISTORY_FILE); webEnsureHistoryFile();
    } else if (old) old.close();
  }
  File f = LittleFS.open(WEB_HISTORY_FILE, "a");
  if (!f) { DBG("[WEB] Could not append history file\n"); return; }
  f.print(webTimestamp()); f.print(',');
  f.print(webCsvNumber(tempC, 2)); f.print(',');
  f.print(webCsvNumber(tdsPpm, 1)); f.print(',');
  f.print(webCsvNumber(turbPct, 1)); f.print(',');
  f.print(webCsvNumber(doEst, 2)); f.print(',');
  f.print(levelPct < 0 ? "" : webCsvNumber(levelPct, 1)); f.print(',');
  f.print(distCm < 0 ? "" : webCsvNumber(distCm, 2)); f.print(',');
  f.print(webCsvNumber(vbat, 2)); f.print(',');
  f.print(STATUS_TXT[status]); f.print(',');
  f.print(autoMode ? "AUTO" : "MANUAL"); f.print(',');
  f.println(portionPct);
  f.close();
}

void webSendLive() {
  String j = "{";
  j += "\"time\":\"" + webJsonEscape(webTimestamp()) + "\",";
  j += "\"temp\":" + (isnan(tempC) ? String("null") : String(tempC, 2)) + ",";
  j += "\"tds\":" + String(tdsPpm, 1) + ",";
  j += "\"turbidity\":" + String(turbPct, 1) + ",";
  j += "\"oxygen\":" + (isnan(doEst) ? String("null") : String(doEst, 2)) + ",";
  j += "\"hopper\":" + (levelPct < 0 ? String("null") : String(levelPct, 1)) + ",";
  j += "\"distance\":" + (distCm < 0 ? String("null") : String(distCm, 2)) + ",";
  j += "\"voltage\":" + String(vbat, 2) + ",";
  j += "\"status\":\"" + String(STATUS_TXT[status]) + "\",";
  j += "\"tempState\":\"" + String(STATUS_TXT[lvlTemp]) + "\",";
  j += "\"tdsState\":\"" + String(STATUS_TXT[lvlTds]) + "\",";
  j += "\"turbState\":\"" + String(STATUS_TXT[lvlTurb]) + "\",";
  j += "\"oxygenState\":\"" + String(STATUS_TXT[lvlDo]) + "\",";
  j += "\"mode\":\"" + String(autoMode ? "AUTO" : "MANUAL") + "\",";
  j += "\"portion\":" + String(portionPct) + ",";
  j += "\"lastFeed\":\"" + webJsonEscape(lastFeedText) + "\",";
  j += "\"wifi\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") + ",";
  j += "\"rssi\":" + String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0) + ",";
  j += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
  j += "\"blynk\":" + String(Blynk.connected() ? "true" : "false") + ",";
  j += "\"smsQueued\":" + String(smsQCount) + ",";
  j += "\"distanceSensor\":" + String(loxOk ? "true" : "false") + ",";
  j += "\"oled\":" + String(oledOk ? "true" : "false");
  j += "}";
  webServer.sendHeader("Cache-Control", "no-store");
  webServer.send(200, "application/json", j);
}

String webCsvColumn(const String& row, int column) {
  int start = 0;
  for (int i = 0; i < column; i++) {
    int comma = row.indexOf(',', start);
    if (comma < 0) return "";
    start = comma + 1;
  }
  int end = row.indexOf(',', start);
  if (end < 0) end = row.length();
  return row.substring(start, end);
}

String webJsonValue(const String& value, bool numeric) {
  if (value.length() == 0) return "null";
  if (numeric) return value;
  return String("\"") + webJsonEscape(value) + "\"";
}

void webSendHistory() {
  if (!webFsReady) { webServer.send(503, "application/json", "{\"error\":\"Storage unavailable\"}"); return; }
  if (!LittleFS.exists(WEB_HISTORY_FILE)) webEnsureHistoryFile();
  File f = LittleFS.open(WEB_HISTORY_FILE, "r");
  if (!f) { webServer.send(500, "application/json", "{\"error\":\"Cannot open history\"}"); return; }
  const int MAX_ROWS = 120;
  String rows[MAX_ROWS]; int count = 0;
  while (f.available()) {
    String line = f.readStringUntil('\n'); line.trim();
    if (!line.length() || line.startsWith("time,")) continue;
    if (count < MAX_ROWS) rows[count++] = line;
    else { for (int i = 1; i < MAX_ROWS; i++) rows[i - 1] = rows[i]; rows[MAX_ROWS - 1] = line; }
  }
  f.close();
  String j = "{\"records\":[";
  for (int i = 0; i < count; i++) {
    if (i) j += ',';
    String r = rows[i];
    j += "{\"time\":" + webJsonValue(webCsvColumn(r, 0), false);
    j += ",\"temp\":" + webJsonValue(webCsvColumn(r, 1), true);
    j += ",\"tds\":" + webJsonValue(webCsvColumn(r, 2), true);
    j += ",\"turbidity\":" + webJsonValue(webCsvColumn(r, 3), true);
    j += ",\"oxygen\":" + webJsonValue(webCsvColumn(r, 4), true);
    j += ",\"hopper\":" + webJsonValue(webCsvColumn(r, 5), true);
    j += ",\"distance\":" + webJsonValue(webCsvColumn(r, 6), true);
    j += ",\"voltage\":" + webJsonValue(webCsvColumn(r, 7), true);
    j += ",\"status\":" + webJsonValue(webCsvColumn(r, 8), false) + "}";
  }
  j += "]}";
  webServer.sendHeader("Cache-Control", "no-store");
  webServer.send(200, "application/json", j);
}

void webSendCsv() {
  if (!webFsReady || !LittleFS.exists(WEB_HISTORY_FILE)) {
    webServer.send(404, "text/plain", "No history file yet"); return;
  }
  File f = LittleFS.open(WEB_HISTORY_FILE, "r");
  if (!f) { webServer.send(500, "text/plain", "Cannot open history"); return; }
  webServer.sendHeader("Content-Disposition", "attachment; filename=pond-history.csv");
  webServer.streamFile(f, "text/csv");
  f.close();
}

void webHandleAction() {
  String cmd = webServer.arg("cmd"); cmd.toLowerCase();
  String result = "OK";
  if (cmd == "feed") { feedNowReq = true; result = "Feed request queued. Existing safety and mode logic will decide what happens."; }
  else if (cmd == "manual_servo") {
    if (autoMode) { webServer.send(409, "application/json", "{\"ok\":false,\"message\":\"Switch to MANUAL mode first.\"}"); return; }
    manualCycleReq = true; result = "Manual servo cycle requested.";
  }
  else if (cmd == "auto") { autoMode = true; manualCycleReq = false; if (Blynk.connected()) { Blynk.virtualWrite(V11, 0); Blynk.virtualWrite(V8, 1); } }
  else if (cmd == "manual") { autoMode = false; manualCycleReq = false; if (Blynk.connected()) { Blynk.virtualWrite(V11, 0); Blynk.virtualWrite(V8, 0); } }
  else if (cmd == "portion") { portionPct = constrain(webServer.arg("value").toInt(), 25, 100); if (Blynk.connected()) Blynk.virtualWrite(V9, portionPct); result = "Portion setting updated."; }
  else if (cmd == "sms") { smsTextFromApp = webServer.arg("message"); smsTextFromApp.trim(); if (!smsTextFromApp.length()) smsTextFromApp = "Test message from Smart Fish Feeder dashboard"; smsBtnReq = true; result = "SMS request queued."; }
  else { webServer.send(400, "application/json", "{\"ok\":false,\"message\":\"Unknown action.\"}"); return; }
  String response = String("{\"ok\":true,\"message\":\"") + webJsonEscape(result) + "\"}";
  webServer.send(200, "application/json", response);
}

const char WEB_DASHBOARD[] PROGMEM = R"PONDDASH(
<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta name="theme-color" content="#07111f"><title>AquaCore | Smart Pond Control</title>
<style>
:root{--bg:#031a26;--line:#17506180;--muted:#8fb8c2;--text:#eafcff;--cyan:#4fe3d6;--blue:#2b8cd6;--green:#5ee6a0;--amber:#ffc25c;--red:#ff7a6b;--koi:#ff8a3d;--shadow:0 14px 34px #0006}
*{box-sizing:border-box}body{margin:0;color:var(--text);background:linear-gradient(#0a4256,#062a3b 35%,#031a26 75%) fixed;font:14px/1.5 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
button,input{font:inherit}.app{max-width:1320px;margin:auto;padding:20px}
h1,h2,h3{font-family:"Trebuchet MS",system-ui,sans-serif}
.top,.topright,.brand,.sectionHead,.heroTitle,.heroBottom,.footer,.smsline,.pill{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
.top,.sectionHead,.heroTitle,.heroBottom,.footer{justify-content:space-between}.top{margin-bottom:16px}
.brand h1{margin:0;font-size:22px}.brand p,.eyebrow{margin:0;color:var(--muted);font-size:12px}.eyebrow{display:none}
.logo{width:46px;height:46px;border-radius:50%;display:grid;place-items:center;background:var(--koi);font-size:0}.logo:after{content:"🐟";font-size:25px}
.pill{border:1px solid var(--line);border-radius:99px;padding:7px 12px;background:#06293a;font-size:12px}
.dot{width:8px;height:8px;border-radius:50%;background:var(--red)}.dot.on{background:var(--green);box-shadow:0 0 10px var(--green)}
#tank{height:250px;position:relative;overflow:hidden;border-radius:26px;border:2px solid #7fe9ff40;margin-bottom:14px;background:linear-gradient(#1b9bb5,#0a5a78 55%,#06344c);box-shadow:var(--shadow)}
#murk{position:absolute;inset:0;background:#7a5a25;opacity:0;transition:opacity 2s;pointer-events:none}
.wave{position:absolute;left:0;top:0;width:200%;height:26px;background:radial-gradient(30px 14px at 30px 0,#cdf8ff55 98%,#0000) 0 0/60px 26px;animation:wave 5s linear infinite}
@keyframes wave{to{transform:translateX(-120px)}}
.fish{position:absolute;left:-90px;font-size:38px;animation:swim 18s linear infinite}.fish span{display:inline-block;transform:scaleX(-1)}
@keyframes swim{0%{left:-90px;transform:translateY(0)}25%{transform:translateY(14px)}50%{transform:translateY(-8px)}75%{transform:translateY(10px)}100%{left:105%}}
.bub{position:absolute;bottom:-20px;border-radius:50%;border:1px solid #fff9;animation:rise linear infinite}@keyframes rise{to{transform:translateY(-280px)}}
.pel{position:absolute;top:0;width:8px;height:8px;border-radius:50%;background:#d9963f;animation:sink 3s ease-in forwards}@keyframes sink{to{transform:translateY(230px);opacity:0}}
#tankText{position:absolute;left:18px;bottom:12px;font-weight:700;text-shadow:0 1px 6px #000}
.hero,.layout{display:grid;grid-template-columns:1.4fr 1fr;gap:14px;margin-bottom:14px}
.panel,.metric{background:#072a3acc;border:1px solid var(--line);border-radius:20px;box-shadow:var(--shadow);min-width:0}
.heroMain,.heroRight,.section{padding:18px}.heroTitle h2,.sectionHead h3{margin:0;font-size:16px}
.sub,.muted,.heroNote,.sectionHead span,.metricFoot,.sensorSub{color:var(--muted);font-size:12px}
.bigTemp{font-size:64px;font-weight:700;line-height:1.2}.bigTemp small{font-size:22px}
.status,.tag{font-size:11px;font-weight:700;border-radius:99px;padding:5px 10px;background:#124a3c;color:var(--green)}
.status.WARNING,.tag.WARNING{background:#4b3818;color:var(--amber)}.status.BAD,.tag.BAD{background:#4e2427;color:var(--red)}.status.NO,.tag.NO{background:#1d3d4b;color:#bcd}
.qualityRing{width:118px;height:118px;border-radius:50%;margin:8px auto;display:grid;place-items:center;position:relative}.qualityRing:before{content:"";position:absolute;inset:10px;border-radius:50%;background:#072a3a}.qualityRing strong{position:relative;font-size:20px}
.center{text-align:center}
.grid{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin-bottom:14px}
.metric{padding:16px;min-height:140px;position:relative;overflow:hidden;isolation:isolate}
.metric:before{content:"";position:absolute;z-index:-1;left:-50%;width:200%;height:200%;top:calc(100% - var(--p,0)*1%);border-radius:43%;background:#1fa7c444;animation:spin 9s linear infinite;transition:top 1.6s ease}
@keyframes spin{to{transform:rotate(360deg)}}
.metricTop{display:flex;justify-content:space-between;gap:8px;color:var(--muted);font-size:13px}.metricIcon{font-style:normal;color:var(--cyan);font-size:18px}
.value{font-size:30px;font-weight:700;margin-top:10px;font-variant-numeric:tabular-nums}.unit{font-size:13px;color:var(--muted)}
.sensorRows{display:grid;gap:9px}.sensorRow{display:grid;grid-template-columns:1fr auto auto;gap:10px;align-items:center;padding:10px 12px;background:#041e2b;border-radius:13px}
.chartWrap{height:240px}.chartWrap canvas{width:100%;height:100%}
.tabs{display:flex;gap:6px;flex-wrap:wrap;margin-bottom:8px}
.controlGrid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.btn,.smallBtn{border:1px solid var(--line);background:#0d4357;color:var(--text);border-radius:12px;padding:12px;cursor:pointer;font-weight:700;text-decoration:none}
.smallBtn{padding:6px 10px;font-size:12px}.smallBtn.on{background:var(--cyan);color:#032530}
.btn:hover{border-color:var(--cyan)}.btn:active{transform:scale(.96)}.btn:disabled{opacity:.4;cursor:not-allowed}
.btn.primary{background:var(--koi);color:#2b1000}.btn.warn{color:var(--amber)}
:focus-visible{outline:2px solid var(--cyan);outline-offset:2px}
.controlMeta{margin-top:12px;padding:12px;background:#041e2b;border-radius:12px}.rangeLine{display:flex;justify-content:space-between}input[type=range]{width:100%;accent-color:var(--koi)}
.smsline{margin-top:12px}.smsline input{flex:1;min-width:0;background:#031824;color:var(--text);border:1px solid var(--line);border-radius:12px;padding:11px}
.tableWrap{overflow:auto}table{width:100%;min-width:620px;border-collapse:collapse}th,td{text-align:left;padding:9px;border-bottom:1px solid var(--line);font-size:12px;white-space:nowrap}
.footer{color:var(--muted);font-size:11px;padding:10px 0}
.toast{position:fixed;right:16px;bottom:16px;max-width:320px;background:#0d4357;border:1px solid var(--cyan);border-radius:12px;padding:12px 16px;opacity:0;pointer-events:none;transition:.25s}.toast.show{opacity:1}
@media(max-width:1000px){.grid{grid-template-columns:1fr 1fr}.hero,.layout{grid-template-columns:minmax(0,1fr)}}
@media(max-width:520px){.app{padding:12px}.value{font-size:23px}.metric{padding:12px}#tank{height:200px}}
@media(prefers-reduced-motion:reduce){*{animation:none!important;transition:none!important}.fish{left:40%}.fish+.fish{left:65%}}
</style></head><body><div class="app">
<header class="top"><div class="brand"><div class="logo">◉</div><div><div class="eyebrow">AQUACORE / IOT CONTROL</div><h1>Smart Pond Intelligence</h1><p>Fish feeder · Water quality · Live telemetry</p></div></div><div class="topright"><div class="pill"><i class="dot" id="wifiDot"></i><span id="wifiText">Connecting</span></div><div class="pill"><i class="dot" id="blynkDot"></i><span id="blynkText">Blynk</span></div></div></header>
<div id="tank" role="img" aria-label="Animated fish tank showing water clarity"><div class="wave"></div><div id="murk"></div><div id="tankText">Waiting for water data…</div></div>
<section class="hero"><div class="panel heroMain"><div class="heroTitle"><div><h2>Water quality overview</h2><div class="sub">Live pond conditions · Auto refresh enabled</div></div><span class="status NO" id="overall">NO DATA</span></div><div class="heroBottom"><div><div class="bigTemp" id="heroTemp">--<small>°C</small></div><div class="heroNote">Water temperature · <span id="updated">Waiting for device…</span></div></div><div class="muted" style="text-align:right;font-size:12px">SYSTEM MODE<br><b id="heroMode" style="color:var(--cyan);font-size:18px">--</b></div></div></div><div class="panel heroRight"><div><div class="sectionHead"><h3>Water health index</h3><span>Based on device status</span></div><div class="qualityRing" id="qualityRing"><strong id="healthText">--</strong></div><div class="center muted" id="healthCaption">Awaiting sensor readings</div></div><div class="center muted" style="font-size:11px;margin-top:10px">This is a visual status indicator, not a laboratory water-quality score.</div></div></section>
<section class="grid"><div class="metric"><div class="metricTop"><span>Water temperature</span><i class="metricIcon">♨</i></div><div class="value" id="temp">-- <span class="unit">°C</span></div><div class="metricFoot" id="tempState">Sensor status —</div></div><div class="metric"><div class="metricTop"><span>Total dissolved solids</span><i class="metricIcon">◈</i></div><div class="value" id="tds">-- <span class="unit">ppm</span></div><div class="metricFoot" id="tdsState">Sensor status —</div></div><div class="metric"><div class="metricTop"><span>Turbidity</span><i class="metricIcon">◌</i></div><div class="value" id="turbidity">-- <span class="unit">%</span></div><div class="metricFoot" id="turbState">Sensor status —</div></div><div class="metric"><div class="metricTop"><span>Estimated dissolved oxygen</span><i class="metricIcon">⌁</i></div><div class="value" id="oxygen">-- <span class="unit">mg/L</span></div><div class="metricFoot" id="oxygenState">Estimated value · not a direct DO sensor</div></div><div class="metric"><div class="metricTop"><span>Feed hopper level</span><i class="metricIcon">▤</i></div><div class="value" id="hopper">-- <span class="unit">%</span></div><div class="metricFoot">Ultrasonic/ToF distance-based estimate</div></div><div class="metric"><div class="metricTop"><span>Distance sensor</span><i class="metricIcon">↕</i></div><div class="value" id="distance">-- <span class="unit">cm</span></div><div class="metricFoot" id="distanceState">VL53L0X</div></div><div class="metric"><div class="metricTop"><span>Supply voltage</span><i class="metricIcon">ϟ</i></div><div class="value" id="voltage">-- <span class="unit">V</span></div><div class="metricFoot">ESP32 voltage monitor input</div></div><div class="metric"><div class="metricTop"><span>Last feeding</span><i class="metricIcon">◷</i></div><div class="value" style="font-size:19px" id="lastFeed">None</div><div class="metricFoot">Latest feeder event</div></div></section>
<section class="layout"><div class="panel section"><div class="sectionHead"><div><h3>Live sensor trends</h3><span>Recent saved history · local device storage</span></div><a class="smallBtn" href="/download">EXPORT CSV ↓</a></div><div class="chartWrap"><canvas id="chart"></canvas></div></div><div class="panel section"><div class="sectionHead"><h3>Sensor diagnostics</h3><span>Existing project status</span></div><div class="sensorRows"><div class="sensorRow"><div><div class="sensorName">Temperature probe</div><div class="sensorSub">DS18B20</div></div><b class="sensorVal" id="diagTemp">--</b><span class="tag NO" id="tagTemp">--</span></div><div class="sensorRow"><div><div class="sensorName">TDS probe</div><div class="sensorSub">Analog input</div></div><b class="sensorVal" id="diagTds">--</b><span class="tag NO" id="tagTds">--</span></div><div class="sensorRow"><div><div class="sensorName">Turbidity sensor</div><div class="sensorSub">Analog input</div></div><b class="sensorVal" id="diagTurb">--</b><span class="tag NO" id="tagTurb">--</span></div><div class="sensorRow"><div><div class="sensorName">Oxygen estimate</div><div class="sensorSub">Calculated from existing model</div></div><b class="sensorVal" id="diagOxy">--</b><span class="tag NO" id="tagOxy">--</span></div><div class="sensorRow"><div><div class="sensorName">OLED / VL53L0X</div><div class="sensorSub">I²C peripherals</div></div><b class="sensorVal" id="diagI2c">--</b><span class="tag NO" id="tagI2c">--</span></div></div></div></section>
<section class="layout"><div class="panel section"><div class="sectionHead"><div><h3>Feeder control centre</h3><span>Commands use the existing ESP32 feeder flags and mode logic</span></div><span class="status" id="modeBadge">--</span></div><div class="controlGrid"><button class="btn primary" onclick="act('feed')">↗ &nbsp; FEED NOW</button><button class="btn" id="manualServo" onclick="act('manual_servo')">⚙ &nbsp; MANUAL SERVO</button><button class="btn" onclick="act('auto')">AUTO MODE</button><button class="btn warn" onclick="act('manual')">MANUAL MODE</button></div><div class="controlMeta"><div class="rangeLine"><span>Feeding portion setting</span><b id="portionLabel">100%</b></div><input id="portion" type="range" min="25" max="100" step="5" value="100" oninput="portionLabel.textContent=this.value+'%'" onchange="act('portion',this.value)"><div class="sub">Your existing sketch stores this slider value, but does not currently use it to change the servo dispensing amount.</div></div><div class="smsline"><input id="smsMessage" maxlength="150" placeholder="Type SMS message (optional)"><button class="btn" onclick="sendSms()">SEND SMS</button></div><div class="sub" style="margin-top:9px" id="queueInfo">SMS queue: —</div></div><div class="panel section"><div class="sectionHead"><h3>Connectivity & device</h3><span>Local network</span></div><div class="sensorRows"><div class="sensorRow"><div><div class="sensorName">ESP32 Wi-Fi</div><div class="sensorSub" id="ipAddress">Local IP —</div></div><b class="sensorVal" id="rssi">—</b><span class="tag NO" id="tagWifi">—</span></div><div class="sensorRow"><div><div class="sensorName">Blynk cloud</div><div class="sensorSub">Existing Blynk connection</div></div><b class="sensorVal" id="blynkValue">—</b><span class="tag NO" id="tagBlynk">—</span></div><div class="sensorRow"><div><div class="sensorName">OLED display</div><div class="sensorSub">Local display module</div></div><b class="sensorVal" id="oledValue">—</b><span class="tag NO" id="tagOled">—</span></div><div class="sensorRow"><div><div class="sensorName">History storage</div><div class="sensorSub">LittleFS flash memory</div></div><b class="sensorVal">ACTIVE</b><span class="tag">LOCAL</span></div></div></div></section>
<section class="panel section"><div class="sectionHead"><div><h3>Historical readings</h3><span>Latest 120 saved snapshots · one snapshot every 30 seconds</span></div><button class="smallBtn" onclick="loadHistory()">REFRESH HISTORY ↻</button></div><div class="tableWrap"><table><thead><tr><th>TIME</th><th>TEMP °C</th><th>TDS ppm</th><th>TURBIDITY %</th><th>O₂ EST. mg/L</th><th>HOPPER %</th><th>STATUS</th></tr></thead><tbody id="historyRows"><tr><td colspan="7" class="muted">Waiting for saved records…</td></tr></tbody></table></div></section>
<footer class="footer"><span class="watermark">AQUACORE · SMART FISH FEEDER & WATER QUALITY MONITOR</span><span>Live refresh <b style="color:var(--cyan)">2.5 sec</b> · History stored on ESP32 · <span id="footerTime">—</span></span></footer></div><div class="toast" id="toast"></div>
<script>
const $=id=>document.getElementById(id);let hist=[];function fmt(v,d=1){return v===null||v===undefined||Number.isNaN(Number(v))?'—':Number(v).toFixed(d)}function setTag(id,s){let e=$(id);e.textContent=s||'—';e.className='tag '+(s==='GOOD'?'':s==='WARNING'?'WARNING':s==='BAD'?'BAD':'NO')}function setStatus(s){let e=$('overall');e.textContent=s||'NO DATA';e.className='status '+(s==='GOOD'?'':s==='WARNING'?'WARNING':s==='BAD'?'BAD':'NO');let pct=s==='GOOD'?100:s==='WARNING'?58:s==='BAD'?22:0;$('qualityRing').style.background=`conic-gradient(${s==='GOOD'?'var(--green)':s==='WARNING'?'var(--amber)':s==='BAD'?'var(--red)':'#60758a'} 0 ${pct}%,#24394e ${pct}% 100%)`;$('healthText').textContent=s==='GOOD'?'GOOD':s==='WARNING'?'CHECK':s==='BAD'?'ALERT':'—';$('healthCaption').textContent=s==='GOOD'?'Current device status: good':s==='WARNING'?'One or more readings need attention':s==='BAD'?'Device reports poor water quality':'Awaiting sensor readings'}async function get(url){let r=await fetch(url,{cache:'no-store'});if(!r.ok)throw Error('HTTP '+r.status);return r.json()}async function refresh(){try{let d=await get('/api/live');$('temp').innerHTML=fmt(d.temp)+' <span class="unit">°C</span>';$('heroTemp').innerHTML=fmt(d.temp)+'<small>°C</small>';$('tds').innerHTML=fmt(d.tds,0)+' <span class="unit">ppm</span>';$('turbidity').innerHTML=fmt(d.turbidity)+' <span class="unit">%</span>';$('oxygen').innerHTML=fmt(d.oxygen,2)+' <span class="unit">mg/L</span>';$('hopper').innerHTML=fmt(d.hopper)+' <span class="unit">%</span>';$('distance').innerHTML=fmt(d.distance,1)+' <span class="unit">cm</span>';$('voltage').innerHTML=fmt(d.voltage,2)+' <span class="unit">V</span>';$('lastFeed').textContent=d.lastFeed||'None';$('tempState').textContent='Sensor status · '+d.tempState;$('tdsState').textContent='Sensor status · '+d.tdsState;$('turbState').textContent='Sensor status · '+d.turbState;$('oxygenState').textContent='Calculated estimate · '+d.oxygenState;$('diagTemp').textContent=fmt(d.temp)+' °C';$('diagTds').textContent=fmt(d.tds,0)+' ppm';$('diagTurb').textContent=fmt(d.turbidity)+' %';$('diagOxy').textContent=fmt(d.oxygen,2)+' mg/L';setTag('tagTemp',d.tempState);setTag('tagTds',d.tdsState);setTag('tagTurb',d.turbState);setTag('tagOxy',d.oxygenState);setStatus(d.status);$('heroMode').textContent=d.mode;$('modeBadge').textContent=d.mode;$('manualServo').disabled=d.mode!=='MANUAL';$('portion').value=d.portion;$('portionLabel').textContent=d.portion+'%';$('wifiDot').className='dot '+(d.wifi?'on':'');$('wifiText').textContent=d.wifi?'Wi-Fi connected':'Wi-Fi offline';$('blynkDot').className='dot '+(d.blynk?'on':'');$('blynkText').textContent=d.blynk?'Blynk online':'Blynk offline';$('ipAddress').textContent='http://'+(d.ip||'0.0.0.0');$('rssi').textContent=d.wifi?d.rssi+' dBm':'—';$('tagWifi').textContent=d.wifi?'ONLINE':'OFFLINE';$('tagWifi').className='tag '+(d.wifi?'':'BAD');$('blynkValue').textContent=d.blynk?'CONNECTED':'OFFLINE';$('tagBlynk').textContent=d.blynk?'ONLINE':'OFFLINE';$('tagBlynk').className='tag '+(d.blynk?'':'WARNING');$('oledValue').textContent=d.oled?'READY':'NOT FOUND';$('tagOled').textContent=d.oled?'ONLINE':'OFFLINE';$('tagOled').className='tag '+(d.oled?'':'WARNING');$('diagI2c').textContent=(d.oled?'OLED ':'')+(d.distanceSensor?'VL53L0X':'');$('tagI2c').textContent=d.oled&&d.distanceSensor?'READY':'CHECK';$('tagI2c').className='tag '+(d.oled&&d.distanceSensor?'':'WARNING');$('queueInfo').textContent='SMS queue: '+d.smsQueued+' pending';$('updated').textContent='Updated '+d.time;$('footerTime').textContent=d.time}catch(e){$('wifiText').textContent='Device not reachable';$('updated').textContent='Connection lost · '+e.message}}async function loadHistory(){try{let d=await get('/api/history');hist=d.records||[];let rows=hist.slice().reverse().slice(0,20);$('historyRows').innerHTML=rows.length?rows.map(x=>`<tr><td>${x.time}</td><td>${fmt(x.temp)}</td><td>${fmt(x.tds,0)}</td><td>${fmt(x.turbidity)}</td><td>${fmt(x.oxygen,2)}</td><td>${fmt(x.hopper)}</td><td><span class="tag ${x.status==='WARNING'?'WARNING':x.status==='BAD'?'BAD':x.status==='GOOD'?'':'NO'}">${x.status}</span></td></tr>`).join(''):'<tr><td colspan="7" class="muted">No saved readings yet. The first snapshot is written after the first sensor cycle.</td></tr>';drawChart()}catch(e){$('historyRows').innerHTML='<tr><td colspan="7">History unavailable</td></tr>'}}function drawChart(){let c=$('chart'),ctx=c.getContext('2d'),w=c.clientWidth,h=c.clientHeight,ratio=window.devicePixelRatio||1;c.width=w*ratio;c.height=h*ratio;ctx.scale(ratio,ratio);ctx.clearRect(0,0,w,h);let a=hist.filter(x=>x.temp!==null);if(a.length<2){ctx.fillStyle='#8ca2b9';ctx.font='12px system-ui';ctx.fillText('History chart will appear after more readings are saved.',10,30);return}let vals=a.map(x=>Number(x.temp)),min=Math.min(...vals)-1,max=Math.max(...vals)+1;if(max-min<2){min-=1;max+=1}ctx.strokeStyle='#29435a';ctx.lineWidth=1;for(let i=0;i<5;i++){let y=12+(h-32)*i/4;ctx.beginPath();ctx.moveTo(35,y);ctx.lineTo(w-8,y);ctx.stroke();ctx.fillStyle='#7890a7';ctx.font='10px system-ui';ctx.fillText((max-(max-min)*i/4).toFixed(1),2,y+3)}ctx.strokeStyle='#35d6e8';ctx.lineWidth=2.5;ctx.beginPath();vals.forEach((v,i)=>{let x=35+(w-48)*i/(vals.length-1),y=12+(h-32)*(max-v)/(max-min);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke();ctx.fillStyle='#35d6e8';vals.forEach((v,i)=>{let x=35+(w-48)*i/(vals.length-1),y=12+(h-32)*(max-v)/(max-min);ctx.beginPath();ctx.arc(x,y,2.5,0,Math.PI*2);ctx.fill()});ctx.fillStyle='#8ca2b9';ctx.font='10px system-ui';ctx.fillText('Temperature trend · °C',40,h-4)}async function act(cmd,value){try{let u='/api/action?cmd='+encodeURIComponent(cmd)+(value!==undefined?'&value='+encodeURIComponent(value):'');let r=await fetch(u);let d=await r.json();if(!r.ok||!d.ok)throw Error(d.message||'Action rejected');toast(d.message);refresh()}catch(e){toast(e.message)}}function sendSms(){let m=$('smsMessage').value;fetch('/api/action?cmd=sms&message='+encodeURIComponent(m)).then(r=>r.json()).then(d=>toast(d.message||'SMS queued')).catch(e=>toast(e.message));$('smsMessage').value=''}let toastTimer;function toast(t){let e=$('toast');e.textContent=t;e.classList.add('show');clearTimeout(toastTimer);toastTimer=setTimeout(()=>e.classList.remove('show'),3200)}refresh();loadHistory();setInterval(refresh,2500);setInterval(loadHistory,15000);window.addEventListener('resize',drawChart);
</script><script>
(()=>{
const T=$('tank'),add=(c,css,html)=>{const e=document.createElement('div');e.className=c;e.style.cssText=css;if(html)e.innerHTML=html;T.insertBefore(e,$('murk'));return e};
['🐠','🐟','🐡','🐟'].forEach((f,i)=>add('fish',`top:${30+i*45}px;animation-delay:-${i*5}s;animation-duration:${16+i*4}s`,`<span>${f}</span>`));
for(let i=0;i<14;i++){const s=4+i%4*3;add('bub',`left:${i*7+3}%;width:${s}px;height:${s}px;animation-duration:${4+i%5}s;animation-delay:-${i*.7}s`)}
const num=id=>parseFloat($(id).textContent),fill=(id,p)=>$(id).parentElement.style.setProperty('--p',isNaN(p)?0:Math.max(0,Math.min(100,p)));
const paint=()=>{const t=num('turbidity');fill('temp',num('temp')*2);fill('tds',num('tds')/10);fill('turbidity',t);fill('oxygen',num('oxygen')*10);fill('hopper',num('hopper'));fill('distance',0);fill('voltage',0);
$('murk').style.opacity=isNaN(t)?0:t*.008;$('tankText').textContent=isNaN(t)?'Waiting for water data…':`Water clarity ${Math.round(100-t)}%`};
setInterval(paint,800);
document.querySelector('.btn.primary').addEventListener('click',()=>{for(let i=0;i<18;i++){const p=add('pel',`left:${35+Math.random()*30}%;animation-delay:${Math.random()}s`);setTimeout(()=>p.remove(),4500)}});
const S={temp:['Temperature','°C'],turbidity:['Turbidity','%'],tds:['TDS','ppm'],oxygen:['Oxygen','mg/L'],hopper:['Feed','%']};let key='temp';
const tabs=document.createElement('div');tabs.className='tabs';const wrap=document.querySelector('.chartWrap');wrap.before(tabs);
drawChart=()=>{const c=$('chart'),x=c.getContext('2d'),w=c.clientWidth,h=c.clientHeight,r=devicePixelRatio||1;c.width=w*r;c.height=h*r;x.scale(r,r);x.font='11px system-ui';x.fillStyle='#8fb8c2';
const v=hist.filter(o=>o[key]!==null&&o[key]!==undefined).map(o=>Number(o[key]));if(v.length<2){x.fillText('The chart appears after a few readings are saved.',10,30);return}
const lo=Math.min(...v)-1,hi=Math.max(...v)+1,X=i=>42+(w-52)*i/(v.length-1),Y=n=>10+(h-32)*(hi-n)/(hi-lo);
for(let i=0;i<5;i++){const n=hi-(hi-lo)*i/4;x.fillText(n.toFixed(1),2,Y(n)+3);x.fillRect(42,Y(n),w-52,.3)}
x.beginPath();v.forEach((n,i)=>x.lineTo(X(i),Y(n)));x.strokeStyle='#4fe3d6';x.lineWidth=2.5;x.stroke();x.lineTo(X(v.length-1),h-22);x.lineTo(42,h-22);x.fillStyle='#4fe3d633';x.fill();x.fillStyle='#8fb8c2';x.fillText(S[key][0]+' · '+S[key][1],44,h-6)};
Object.keys(S).forEach(k=>{const b=document.createElement('button');b.className='smallBtn'+(k===key?' on':'');b.textContent=S[k][0];b.onclick=()=>{key=k;[...tabs.children].forEach(e=>e.classList.toggle('on',e===b));drawChart()};tabs.append(b)});
addEventListener('resize',()=>drawChart());drawChart();
})();
</script>
</body></html>
)PONDDASH";

void webStart() {
  webServer.on("/", HTTP_GET, []() { webServer.send_P(200, "text/html", WEB_DASHBOARD); });
  webServer.on("/api/live", HTTP_GET, webSendLive);
  webServer.on("/api/history", HTTP_GET, webSendHistory);
  webServer.on("/download", HTTP_GET, webSendCsv);
  webServer.on("/api/action", HTTP_GET, webHandleAction);
  webServer.onNotFound([]() { webServer.send(404, "text/plain", "Not found. Open the ESP32 root IP address."); });
  webServer.begin(); webServerStarted = true;
  DBG("[WEB] Dashboard server started on port 80\n");
}

// ===================== MAIN CYCLE =====================
void runCycle() {
  readSensors();
  if (feedNowReq) {
    feedNowReq = false;
    if (autoMode) attemptFeed("manual");
    else DBG("Feed Now ignored in MANUAL mode; use V11.\n");
    if (Blynk.connected()) Blynk.virtualWrite(V7, 0);
  } else if (feedDueNow()) attemptFeed("scheduled");
  checkAlerts();
  sendToBlynk();
  showOled();
  webRecordHistoryIfDue();                  // additive: save the existing readings, no new sensor read
}

void goToSleep(uint64_t minutes) {
  if (oledOk) oled.ssd1306_command(SSD1306_DISPLAYOFF);
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
  DBG("Sleeping %llu min\n", minutes);
  esp_sleep_enable_timer_wakeup(minutes * 60ULL * 1000000ULL);
  esp_deep_sleep_start();
}

bool connectNet() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) { smsTick(); delay(100); }   // SMS keeps working meanwhile
  if (WiFi.status() != WL_CONNECTED) return false;
  configTime(GMT_OFFSET_SEC, 0, "pool.ntp.org", "time.nist.gov");
  Blynk.config(BLYNK_AUTH_TOKEN);
  Blynk.connect(6000);
  struct tm ti; getLocalTime(&ti, 4000);               // wait briefly for NTP
  return true;
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);
  if (LittleFS.begin(true)) {
    webFsReady = true;
    webEnsureHistoryFile();
    DBG("[WEB] LittleFS ready; history storage available\n");
  } else DBG("[WEB] LittleFS mount failed; dashboard history unavailable\n");
  prefs.begin("pond", false);                          // saved calibration values
  hopperEmptyMm = prefs.getFloat("empty",  HOPPER_EMPTY_MM);
  hopperFullMm  = prefs.getFloat("full",   HOPPER_FULL_MM);
  tdsFactor     = prefs.getFloat("tdsf",   TDS_FACTOR);
  tdsZeroMv     = prefs.getInt("tzero",    TDS_ZERO_MV);

  analogSetPinAttenuation(PIN_TDS, ADC_11db);
  analogSetPinAttenuation(PIN_TURB, ADC_11db);
  analogSetPinAttenuation(PIN_VOLT, ADC_11db);
  ESP32PWM::allocateTimer(0);                          // timer for the servo

  i2cUnstick(LOX_SDA, LOX_SCL);                        // free a bus that a reset left stuck
  i2cUnstick(OLED_SDA, OLED_SCL);
  LOX_BUS.begin(LOX_SDA, LOX_SCL, 100000);             // VL53L0X: its own bus, GPIO 25 / 26
  OLED_BUS.begin(OLED_SDA, OLED_SCL, 100000);          // OLED:    the other bus, GPIO 21 / 22
  i2cScan(LOX_BUS,  "VL53L0X pins 25/26 (expect 0x29)");
  i2cScan(OLED_BUS, "OLED pins 21/22 (expect 0x3C)");

  ds.begin();
  ds.setResolution(10);                                // faster conversion (0.25 C steps)
  oledAddr = i2cPresent(OLED_BUS, 0x3C) ? 0x3C : (i2cPresent(OLED_BUS, 0x3D) ? 0x3D : 0);
  oledOk = (oledAddr != 0) && oled.begin(SSD1306_SWITCHCAPVCC, oledAddr, true, false);
  loxOk  = startLox();
  bool loxOnOled = (loxWire == &OLED_BUS);
  DBG("OLED:%d (pins %d/%d)   VL53L0X:%d (pins %d/%d)\n", oledOk, OLED_SDA, OLED_SCL, loxOk,
      loxOnOled ? OLED_SDA : LOX_SDA, loxOnOled ? OLED_SCL : LOX_SCL);
  if (loxOk && loxOnOled) DBG("VL53L0X answers on the OLED's pins %d/%d. That is fine (different address), it works there.\n", OLED_SDA, OLED_SCL);
  if (!loxOk) DBG("VL53L0X NOT found on pins %d/%d or %d/%d. Check VIN 3.3V, GND, SDA, SCL.\n", LOX_SDA, LOX_SCL, OLED_SDA, OLED_SCL);
  oledSplash("Smart Fish Feeder", "Starting...");

  initSIM();                                           // quick GSM set-up, about 1 second
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UNDEFINED)
    queueSMS(WELCOME_SMS);                             // welcome SMS after power-up (sent in the background)

  connectNet();
  webStart();
  if (WiFi.status() == WL_CONNECTED) {
    lastPrintedWebIP = WiFi.localIP().toString();
    DBG("[WEB] Open dashboard: http://%s/\n", lastPrintedWebIP.c_str());
  }
  runCycle();

  if (DEMO_MODE) {
    timer.setInterval(LIVE_MS, runCycle);
  } else {
    // stay awake ~20 s so the app's buttons and SMS commands can reach us
    unsigned long t0 = millis();
    while (millis() - t0 < 20000) {
      Blynk.run();
      smsTick();
      handleSmsRequests();
      checkSerialCommand();
      handleManualFeed();
      handleManualServoCycle();
      delay(20);
    }
    unsigned long t1 = millis();                       // let queued SMS go out before sleeping (max 90 s)
    while ((smsQCount > 0 || smsState != SMS_IDLE) && millis() - t1 < 90000) { smsTick(); delay(20); }
    goToSleep(15);
  }
}

void loop() {
  // runs only in DEMO_MODE
  smsTick();                       // sends queued SMS step by step, reads incoming SMS
  handleSmsRequests();
  checkSerialCommand();
  handleManualFeed();

  static unsigned long lastWifiTry = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastWifiTry > 15000) {   // auto reconnect Wi-Fi
    lastWifiTry = millis();
    WiFi.disconnect(); WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
  static unsigned long lastBlynkTry = 0;
  if (WiFi.status() == WL_CONNECTED && !Blynk.connected() && millis() - lastBlynkTry > 15000) {
    lastBlynkTry = millis();
    Blynk.connect(2000);                               // retry only every 15 s so the loop stays live
  }
  if (webServerStarted) webServer.handleClient();
  if (WiFi.status() == WL_CONNECTED) {
    String currentIP = WiFi.localIP().toString();
    if (currentIP != lastPrintedWebIP) {
      lastPrintedWebIP = currentIP;
      DBG("[WEB] Dashboard available: http://%s/\n", lastPrintedWebIP.c_str());
    }
  }
  Blynk.run();
  handleManualServoCycle();
  timer.run();
  distanceTick();
  i2cWatchdog();
}
