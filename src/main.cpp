/*
 * =====================================================================================
 *  AQUARIUM CONTROLLER  -  ESP32-C3 Super Mini
 * =====================================================================================
 *  Sensors
 *    - Water level      : 555-timer capacitive probe (frequency measured on GPIO20)
 *    - Water turbidity  : laser through water -> photodiode/LDR on ADC (GPIO4)
 *    - Water temperature: DS18B20 (GPIO21)
 *
 *  Actuators (PWM, 20 kHz hardware LEDC):  main pump, air pump
 *  Feeder: 360-degree continuous-rotation servo (50 Hz LEDC, own timer)
 *  Light : WS2812B RGB strip (Adafruit NeoPixel) - colour/animation follows the mode
 *            Standby      breathing green
 *            Manual       your colour + brightness (LED toggle/slider/picker); RED while UV is on
 *            Auto         steady teal
 *            Water change pulsing blue
 *            Self-clean   purple chase
 *  Actuators (PWM, 400 Hz timer soft-PWM): drain, fresh-water and filter-drain solenoids
 *                                          (100 % pull-in kick, then reduced hold duty)
 *  Actuators (digital):                    UV sterilizer relay, laser diode
 *
 *  Modes
 *    STANDBY       everything off (sensors keep running)
 *    MANUAL        you control every toggle and slider
 *    AUTO          keeps the water level, runs UV on cloudy water, scheduled feeding
 *                  and (optional) scheduled self-cleaning. Pump / LED / air follow you.
 *    WATER CHANGE  drains to a target level, then refills
 *    SELF CLEAN    flush filter to the outside -> refill -> UV polish (repeated cycles)
 *
 *  WiFi: the ESP32 creates an access point.  Connect, then open http://192.168.4.1
 * =====================================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_NeoPixel.h>
#include <math.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"
#include <ESP32Servo.h>

// =====================================================================================
//  1. PIN DEFINITIONS  (ESP32-C3 Super Mini)
// =====================================================================================
//  Avoid: GPIO18/19 (USB), GPIO9 (BOOT button).  GPIO20/21 are free because the
//  serial console runs over native USB CDC.
//
//  Inputs
#define PIN_TURBIDITY_ADC   4    // ADC1_CH4 - photodiode / LDR divider (0..3.3V). Must be GPIO0-4 (ADC1)
#define PIN_LEVEL_555       20   // 555 timer output (3.3V logic!) - frequency input
#define PIN_DS18B20         21   // DS18B20 data, 4.7k pull-up to 3.3V
//  PWM outputs
#define PIN_PUMP            1    // main circulation pump
#define PIN_AIR             0    // air pump
#define PIN_FEEDER          5    // food feeder: 360-degree servo signal
#define PIN_LED             8    // WS2812B data (330R in series; also the on-board LED pin)
#define PIN_SOL_DRAIN       7    // solenoid: drain
#define PIN_SOL_FRESH       3    // solenoid: fresh water input
#define PIN_SOL_FILTER      2    // solenoid: filter-cleaning drain to outside
//  Digital outputs
#define PIN_UV_RELAY        6    // UV sterilizer relay
#define PIN_LASER           10   // laser diode (via transistor)

// =====================================================================================
//  2. HARDWARE / BEHAVIOUR SETTINGS
// =====================================================================================
// ---- WiFi access point ----
static const char*    AP_SSID        = "AquaController";
static const char*    AP_PASSWORD    = "aquarium123";      // min. 8 characters
static const uint8_t  AP_CHANNEL     = 6;
static const uint8_t  AP_MAX_CLIENTS = 4;

// ---- Relay polarity (set LOW for active-low relay boards) ----
#define RELAY_ACTIVE_LEVEL  HIGH

// ---- PWM ----
static const uint32_t PWM_FREQ_HZ      = 20000;   // pump + air share this frequency
static const uint8_t  PWM_RES_BITS     = 8;       // 0..255
enum PwmChannel : uint8_t { CH_PUMP = 0, CH_AIR = 1 };     // CH_FEEDER removed
#define LEDC_CH_BASE  4

// ---- Feeder: 360-degree continuous-rotation servo ----
static const uint16_t SERVO_STOP_US  = 1500;   // trim until the servo stands still
static const uint16_t SERVO_RANGE_US = 500;    // 1500 -> 2000 us at 100 %
static const uint16_t SERVO_MIN_US   = 60;     // smallest offset that actually turns
static const int8_t   SERVO_DIR      = 1;      // -1 reverses rotation

// ---- WS2812B strip ----
#define LED_COUNT                30            // number of pixels on your strip
struct Rgb { uint8_t r, g, b; };
static const Rgb      COLOR_UV     = { 255,   0,   0 };   // Manual mode, UV on
static const Rgb      COLOR_AUTO   = {   0, 200, 170 };
static const Rgb      COLOR_WC     = {   0,  90, 255 };
static const Rgb      COLOR_CLEAN  = { 170,   0, 255 };
static const uint8_t  LED_INDICATOR_PCT   = 30;    // brightness when the LED toggle is off (indicator modes)
static const uint8_t  LED_STANDBY_MAX_PCT = 40;    // peak brightness of the standby breathing
static const uint32_t LED_BREATH_MS       = 4000;  // one standby fade in+out
static const uint32_t LED_FRAME_MS        = 30;    // animation frame time
static const uint8_t  LED_CHASE_TAIL      = 8;     // self-clean chase tail length (pixels)

// ---- Solenoid soft-PWM (timer ISR) ----
static const uint32_t SOFTPWM_TICK_US  = 50;      // ISR period
static const uint8_t  SOFTPWM_STEPS    = 50;      // 50 * 50us = 2.5 ms -> 400 Hz
static const uint8_t  SOL_HOLD_PCT     = 60;      // holding duty after pull-in
static const uint32_t SOL_KICK_MS      = 300;     // 100 % pull-in time
enum Solenoid : uint8_t { SOL_DRAIN = 0, SOL_FRESH = 1, SOL_FILTER = 2 };

// ---- Sensors ----
static const uint32_t LEVEL_WINDOW_MS   = 500;    // frequency measurement window
static const uint32_t TURB_PERIOD_MS    = 2000;   // turbidity sample period
static const uint32_t TEMP_PERIOD_MS    = 2000;   // temperature request period
static const float    TEMP_ALARM_HIGH_C = 30.0f;
static const float    TEMP_ALARM_LOW_C  = 18.0f;

// ---- Safety limits (can be disabled from the dashboard) ----
static const float    PUMP_DRY_PCT       = 15.0f;   // below -> main pump stopped
static const float    LEVEL_MAX_PCT      = 98.0f;   // above -> fresh valve closed
static const float    LEVEL_MIN_PCT      = 10.0f;   // below -> drain valves closed
static const float    UV_MIN_PCT         = 20.0f;   // below -> UV lamp off (keep it submerged)
static const uint32_t VALVE_MAX_OPEN_MS  = 10UL * 60UL * 1000UL; // watchdog per valve

// ---- Self-clean sequence ----
static const uint8_t  SC_CYCLES          = 2;
static const uint32_t SC_FLUSH_MS        = 30000;   // pump 100 % + filter drain open
static const float    SC_MIN_LEVEL_PCT   = 40.0f;   // stop flushing below this level
static const uint32_t SC_SETTLE_MS       = 5000;
static const uint32_t SC_REFILL_TIMEOUT  = 5UL * 60UL * 1000UL;
static const uint32_t SC_BLIND_REFILL_MS = 60000;   // refill time if level sensor unusable
static const uint32_t SC_POLISH_MS       = 120000;  // UV + pump polishing at the end
static const uint8_t  SC_POLISH_PUMP_PCT = 70;

// ---- Water change ----
static const uint32_t WC_TIMEOUT_MS      = 8UL * 60UL * 1000UL;
static const uint32_t WC_BLIND_MS        = 60000;   // each step if level sensor unusable

// =====================================================================================
//  3. DATA TYPES / GLOBAL VARIABLES
// =====================================================================================
enum Mode : uint8_t { MODE_STANDBY = 0, MODE_MANUAL, MODE_AUTO, MODE_WATER_CHANGE, MODE_SELF_CLEAN };
static const char* MODE_NAMES[] = { "Standby", "Manual", "Auto", "Water change", "Self-clean" };

enum ScPhase : uint8_t { SC_FLUSH = 0, SC_SETTLE, SC_REFILL, SC_POLISH };
enum WcPhase : uint8_t { WC_DRAIN = 0, WC_REFILL };

// Persistent settings (NVS)
struct Settings {
  float levelEmptyHz  = 0;
  float levelFullHz   = 0;
  bool  calEmpty      = false;
  bool  calFull       = false;
  float turbClearRaw  = 2500;
  bool  calTurb       = false;
  float autoFeedHours = 12;     // 0 = off
  float feedSeconds   = 3;
  float autoCleanHours= 0;      // 0 = off
  int   levelLow      = 85;     // AUTO: start refilling below
  int   levelTarget   = 95;     // AUTO / refill target
  int   turbUvOn      = 25;     // AUTO: UV on above this turbidity %
  int   wcDrainTo     = 50;     // water change: drain down to this %
  bool  safety        = true;
} cfg;

// User commands (what the dashboard asks for)
struct UserChannel { bool en; uint8_t val; };
UserChannel uPump  = { false, 60 };
UserChannel uLed   = { false, 50 };
UserChannel uAir   = { false, 50 };
UserChannel uFeed  = { false, 40 };
bool uDrain = false, uFresh = false, uFilter = false, uUv = false;

// Computed outputs (percent for PWM, bool for valves / relay)
struct Outputs { uint8_t pump, led, air, feed; bool drain, fresh, filter, uv; };
Outputs out = {};

// WS2812B
Adafruit_NeoPixel strip(LED_COUNT, PIN_LED, NEO_GRB + NEO_KHZ800);
uint8_t ledR = 255, ledG = 255, ledB = 255;     // colour picked in the dashboard (Manual mode)

Servo feederServo;

// Sensor values
volatile uint32_t levelPulses = 0;
float levelHz = 0, levelPct = 0;
bool  levelSignal = false;
float tempC = NAN;  bool tempOk = false;
float turbSig = 0, turbPct = 0;

// Mode state
Mode     mode = MODE_STANDBY, returnMode = MODE_MANUAL;
ScPhase  scPhase = SC_FLUSH;   uint8_t scCycle = 0;
WcPhase  wcPhase = WC_DRAIN;
uint32_t phaseStart = 0;
bool     autoFilling = false, uvLatch = false;
uint32_t lastFeedMs = 0, lastCleanMs = 0;
bool     feedActive = false;   uint32_t feedUntil = 0;

// Safety
struct OpenGuard { bool active = false, lock = false; uint32_t since = 0; };
OpenGuard gFresh, gDrain, gFilter;
String safetyNote = "";

// Solenoid soft-PWM
volatile uint8_t  solDutySteps[3] = { 0, 0, 0 };
volatile uint32_t solPinMask[3]   = { 0, 0, 0 };
bool     solOn[3]        = { false, false, false };
uint32_t solKickUntil[3] = { 0, 0, 0 };
hw_timer_t* softPwmTimer = nullptr;

// Objects
WebServer     server(80);
DNSServer     dns;
Preferences   prefs;
OneWire       oneWire(PIN_DS18B20);
DallasTemperature tempSensor(&oneWire);

// =====================================================================================
//  4. PWM / CORE COMPATIBILITY
// =====================================================================================
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch, freq, res) ledcAttachChannel(pin, freq, res, ch)
  #define PWM_WRITE(pin, ch, duty)       ledcWrite(pin, duty)
#else
  #define PWM_ATTACH(pin, ch, freq, res) do { ledcSetup(ch, freq, res); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, duty)       ledcWrite(ch, duty)
#endif

static const uint8_t PWM_PINS[2] = { PIN_PUMP, PIN_AIR };

static inline uint8_t clampPct(int v) { return v < 0 ? 0 : (v > 100 ? 100 : v); }

void writePwm(uint8_t ch, uint8_t percent) {
  PWM_WRITE(PWM_PINS[ch], LEDC_CH_BASE + ch, (uint32_t)percent * 255UL / 100UL);
}

// speed 0..100 % -> servo pulse. 0 % = no pulse at all (servo idle, no jitter)
void writeFeeder(uint8_t percent) {
  int us = SERVO_STOP_US;
  if (percent > 0) {
    int offset = SERVO_MIN_US + (int)(SERVO_RANGE_US - SERVO_MIN_US) * (percent - 1) / 99;
    us = SERVO_STOP_US + SERVO_DIR * offset;
  }
  feederServo.writeMicroseconds(us);
}

// ---- WS2812B engine: colour / animation depends on the mode ----
static inline uint8_t scaleC(uint8_t c, uint8_t pct) { return ((uint16_t)c * pct) / 100; }
static inline uint32_t rgbScaled(const Rgb &c, uint8_t pct) {
  return strip.Color(scaleC(c.r, pct), scaleC(c.g, pct), scaleC(c.b, pct));
}

void updateLed() {
  static uint32_t lastFrame = 0, lastColor = 0xFFFFFFFF;
  uint32_t now = millis();
  if (now - lastFrame < LED_FRAME_MS) return;
  lastFrame = now;

  uint8_t indP = uLed.en ? uLed.val : LED_INDICATOR_PCT;   // brightness for indicator modes
  uint32_t color = 0;

  switch (mode) {
    case MODE_STANDBY: {                       // breathing green
      float ph = (float)(now % LED_BREATH_MS) / (float)LED_BREATH_MS;
      float w  = (1.0f - cosf(ph * 2.0f * PI)) * 0.5f;
      w *= w;                                  // gamma-ish, looks smoother
      uint8_t v = (uint8_t)(255.0f * LED_STANDBY_MAX_PCT / 100.0f * w);
      color = strip.Color(0, v, 0);
      break; }
    case MODE_MANUAL:                          // your colour, red while UV is on
      if (out.uv)        color = rgbScaled(COLOR_UV, indP);
      else if (uLed.en)  color = strip.Color(scaleC(ledR, uLed.val), scaleC(ledG, uLed.val), scaleC(ledB, uLed.val));
      else               color = 0;
      break;
    case MODE_AUTO:
      color = rgbScaled(COLOR_AUTO, indP);
      break;
    case MODE_WATER_CHANGE: {                  // slow blue pulse
      float w = 0.4f + 0.6f * (0.5f + 0.5f * sinf(now / 400.0f));
      color = rgbScaled(COLOR_WC, (uint8_t)(indP * w));
      break; }
    case MODE_SELF_CLEAN: {                    // purple chase
      uint16_t pos = (now / 70) % LED_COUNT;
      for (uint16_t i = 0; i < LED_COUNT; i++) {
        uint16_t d = (pos + LED_COUNT - i) % LED_COUNT;
        float f = (d < LED_CHASE_TAIL) ? 1.0f - (float)d / LED_CHASE_TAIL : 0.08f;
        strip.setPixelColor(i, rgbScaled(COLOR_CLEAN, (uint8_t)(indP * f)));
      }
      strip.show();
      lastColor = 0xFFFFFFFF;
      return; }
  }
  if (color != lastColor) { lastColor = color; strip.fill(color); strip.show(); }
}

// ---- Soft PWM ISR (solenoids) ----
void IRAM_ATTR onSoftPwmTick() {
  static uint8_t phase = 0;
  uint32_t setMask = 0, clrMask = 0;
  for (uint8_t i = 0; i < 3; i++) {
    if (phase < solDutySteps[i]) setMask |= solPinMask[i];
    else                         clrMask |= solPinMask[i];
  }
  if (setMask) REG_WRITE(GPIO_OUT_W1TS_REG, setMask);
  if (clrMask) REG_WRITE(GPIO_OUT_W1TC_REG,  clrMask);
  if (++phase >= SOFTPWM_STEPS) phase = 0;
}

void startSoftPwm() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  softPwmTimer = timerBegin(1000000);
  timerAttachInterrupt(softPwmTimer, &onSoftPwmTick);
  timerAlarm(softPwmTimer, SOFTPWM_TICK_US, true, 0);
#else
  softPwmTimer = timerBegin(0, 80, true);                 // 80 MHz / 80 = 1 MHz
  timerAttachInterrupt(softPwmTimer, &onSoftPwmTick, true);
  timerAlarmWrite(softPwmTimer, SOFTPWM_TICK_US, true);
  timerAlarmEnable(softPwmTimer);
#endif
}

void setSolenoid(uint8_t i, bool on) {
  uint32_t now = millis();
  if (on && !solOn[i]) solKickUntil[i] = now + SOL_KICK_MS;
  solOn[i] = on;
  uint8_t duty = 0;
  if (on) duty = ((int32_t)(solKickUntil[i] - now) > 0) ? 100 : SOL_HOLD_PCT;
  solDutySteps[i] = (uint16_t)duty * SOFTPWM_STEPS / 100;
}

// =====================================================================================
//  5. SETTINGS (NVS)
// =====================================================================================
void loadSettings() {
  prefs.begin("aqua", false);
  cfg.levelEmptyHz   = prefs.getFloat("lvE", 0);
  cfg.levelFullHz    = prefs.getFloat("lvF", 0);
  cfg.calEmpty       = prefs.getBool("calE", false);
  cfg.calFull        = prefs.getBool("calF", false);
  cfg.turbClearRaw   = prefs.getFloat("tClr", 2500);
  cfg.calTurb        = prefs.getBool("calT", false);
  cfg.autoFeedHours  = prefs.getFloat("feedH", 12);
  cfg.feedSeconds    = prefs.getFloat("feedS", 3);
  cfg.autoCleanHours = prefs.getFloat("cleanH", 0);
  cfg.levelLow       = prefs.getInt("lvLow", 85);
  cfg.levelTarget    = prefs.getInt("lvTgt", 95);
  cfg.turbUvOn       = prefs.getInt("tUv", 25);
  cfg.wcDrainTo      = prefs.getInt("wcTo", 50);
  cfg.safety         = prefs.getBool("safe", true);
}

void saveSettings() {
  prefs.putFloat("lvE", cfg.levelEmptyHz);   prefs.putFloat("lvF", cfg.levelFullHz);
  prefs.putBool("calE", cfg.calEmpty);       prefs.putBool("calF", cfg.calFull);
  prefs.putFloat("tClr", cfg.turbClearRaw);  prefs.putBool("calT", cfg.calTurb);
  prefs.putFloat("feedH", cfg.autoFeedHours);prefs.putFloat("feedS", cfg.feedSeconds);
  prefs.putFloat("cleanH", cfg.autoCleanHours);
  prefs.putInt("lvLow", cfg.levelLow);       prefs.putInt("lvTgt", cfg.levelTarget);
  prefs.putInt("tUv", cfg.turbUvOn);         prefs.putInt("wcTo", cfg.wcDrainTo);
  prefs.putBool("safe", cfg.safety);
}

// =====================================================================================
//  6. SENSORS
// =====================================================================================
void IRAM_ATTR onLevelPulse() { levelPulses; }

bool levelUsable() {
  return levelSignal && cfg.calEmpty && cfg.calFull &&
         fabsf(cfg.levelFullHz - cfg.levelEmptyHz) > 50.0f;
}

void updateLevel() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < LEVEL_WINDOW_MS) return;
  noInterrupts(); uint32_t n = levelPulses; levelPulses = 0; interrupts();
  float hz = n * 1000.0f / (float)(now - last);
  last = now;
  levelSignal = (n > 5);
  levelHz = (!levelSignal) ? 0 : (levelHz == 0 ? hz : levelHz * 0.7f + hz * 0.3f);

  if (cfg.calEmpty && cfg.calFull && fabsf(cfg.levelFullHz - cfg.levelEmptyHz) > 50.0f) {
    float p = (levelHz - cfg.levelEmptyHz) / (cfg.levelFullHz - cfg.levelEmptyHz) * 100.0f;
    levelPct = constrain(p, 0.0f, 100.0f);
  } else {
    levelPct = 0;
  }
}

int readAdcAvg(uint8_t pin, uint8_t samples = 16) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < samples; i++) { sum += analogRead(pin); delayMicroseconds(150); }
  return sum / samples;
}

void updateTurbidity() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < TURB_PERIOD_MS) return;
  last = now;
  digitalWrite(PIN_LASER, HIGH); delay(5);
  int on = readAdcAvg(PIN_TURBIDITY_ADC);
  digitalWrite(PIN_LASER, LOW);  delay(5);
  int off = readAdcAvg(PIN_TURBIDITY_ADC);          // ambient light
  float sig = (float)max(0, on - off);
  turbSig = (turbSig == 0) ? sig : turbSig * 0.7f + sig * 0.3f;
  float p = 100.0f * (1.0f - turbSig / max(cfg.turbClearRaw, 1.0f));
  turbPct = constrain(p, 0.0f, 100.0f);
}

void updateTemperature() {
  static uint8_t state = 0;
  static uint32_t t0 = 0;
  uint32_t now = millis();
  if (state == 0 && now - t0 >= TEMP_PERIOD_MS) {
    tempSensor.requestTemperatures(); t0 = now; state = 1;
  } else if (state == 1 && now - t0 >= 800) {
    float t = tempSensor.getTempCByIndex(0);
    if (t == DEVICE_DISCONNECTED_C || t < -50 || t > 120) tempOk = false;
    else { tempOk = true; tempC = t; }
    state = 0;
  }
}

// =====================================================================================
//  7. MODE LOGIC
// =====================================================================================
void resetGuards() { gFresh = OpenGuard(); gDrain = OpenGuard(); gFilter = OpenGuard(); }

void setMode(Mode m) {
  if (m == mode) return;
  bool oldIsProcess = (mode == MODE_WATER_CHANGE || mode == MODE_SELF_CLEAN);
  if (!oldIsProcess) returnMode = mode;
  mode = m;
  resetGuards();
  autoFilling = false; uvLatch = false;
  phaseStart = millis();
  if (m == MODE_STANDBY) feedActive = false;
  if (m == MODE_SELF_CLEAN)  { scPhase = SC_FLUSH; scCycle = 0; }
  if (m == MODE_WATER_CHANGE) wcPhase = WC_DRAIN;
  if (m == MODE_AUTO) { lastFeedMs = lastCleanMs = millis(); }
  Serial.printf("Mode -> %s\n", MODE_NAMES[m]);
}

void startFeed() {
  feedUntil = millis() + (uint32_t)(cfg.feedSeconds * 1000.0f);
  feedActive = true;
}

const char* phaseText() {
  if (mode == MODE_SELF_CLEAN) {
    switch (scPhase) {
      case SC_FLUSH:  return "Flushing filter";
      case SC_SETTLE: return "Settling";
      case SC_REFILL: return "Refilling";
      case SC_POLISH: return "UV polishing";
    }
  }
  if (mode == MODE_WATER_CHANGE) return wcPhase == WC_DRAIN ? "Draining" : "Refilling";
  if (mode == MODE_AUTO && autoFilling) return "Topping up water";
  return "";
}

void schedulerTick() {
  uint32_t now = millis();
  if (feedActive && (int32_t)(now - feedUntil) >= 0) feedActive = false;
  if (mode != MODE_AUTO) return;
  if (cfg.autoFeedHours > 0 && now - lastFeedMs >= (uint32_t)(cfg.autoFeedHours * 3600000.0f)) {
    lastFeedMs = now; startFeed();
  }
  if (cfg.autoCleanHours > 0 && now - lastCleanMs >= (uint32_t)(cfg.autoCleanHours * 3600000.0f)) {
    lastCleanMs = now; setMode(MODE_SELF_CLEAN);
  }
}

void runSelfClean(Outputs &o) {
  uint32_t el = millis() - phaseStart;
  auto go = [](ScPhase p) { scPhase = p; phaseStart = millis(); };
  switch (scPhase) {
    case SC_FLUSH:
      o.pump = 100; o.filter = true;
      if (el >= SC_FLUSH_MS || (levelUsable() && levelPct <= SC_MIN_LEVEL_PCT)) go(SC_SETTLE);
      break;
    case SC_SETTLE:
      if (el >= SC_SETTLE_MS) go(SC_REFILL);
      break;
    case SC_REFILL: {
      o.fresh = true;
      bool done = levelUsable() ? (levelPct >= cfg.levelTarget) : (el >= SC_BLIND_REFILL_MS);
      if (done || el >= SC_REFILL_TIMEOUT) {
        if (++scCycle < SC_CYCLES) go(SC_FLUSH); else go(SC_POLISH);
      }
      break; }
    case SC_POLISH:
      o.pump = SC_POLISH_PUMP_PCT; o.uv = true;
      if (el >= SC_POLISH_MS) setMode(returnMode);
      break;
  }
}

void runWaterChange(Outputs &o) {
  uint32_t el = millis() - phaseStart;
  if (wcPhase == WC_DRAIN) {
    o.drain = true;
    bool done = levelUsable() ? (levelPct <= cfg.wcDrainTo) : (el >= WC_BLIND_MS);
    if (done || el >= WC_TIMEOUT_MS) { wcPhase = WC_REFILL; phaseStart = millis(); }
  } else {
    o.fresh = true;
    bool done = levelUsable() ? (levelPct >= cfg.levelTarget) : (el >= WC_BLIND_MS);
    if (done || el >= WC_TIMEOUT_MS) setMode(returnMode);
  }
}

void runAuto(Outputs &o) {
  // Level keeping with hysteresis
  if (levelUsable()) {
    if (!autoFilling && levelPct < cfg.levelLow)    autoFilling = true;
    if (autoFilling  && levelPct >= cfg.levelTarget) autoFilling = false;
  } else autoFilling = false;
  o.fresh = autoFilling;
  // UV on cloudy water (or forced on by the toggle)
  if (cfg.calTurb) {
    if (turbPct >= cfg.turbUvOn)           uvLatch = true;
    else if (turbPct <= cfg.turbUvOn - 5)  uvLatch = false;
  } else uvLatch = false;
  o.uv = uUv || uvLatch;
}

void computeOutputs(Outputs &o) {
  memset(&o, 0, sizeof(o));
  if (mode == MODE_STANDBY) return;

  // LED and air always follow the user in every active mode
  if (uLed.en) o.led = uLed.val;
  if (uAir.en) o.air = uAir.val;

  switch (mode) {
    case MODE_MANUAL:
      if (uPump.en) o.pump = uPump.val;
      if (uFeed.en) o.feed = uFeed.val;
      o.drain = uDrain; o.fresh = uFresh; o.filter = uFilter; o.uv = uUv;
      break;
    case MODE_AUTO:
      if (uPump.en) o.pump = uPump.val;
      runAuto(o);
      break;
    case MODE_WATER_CHANGE:
      if (uPump.en) o.pump = uPump.val;
      runWaterChange(o);
      break;
    case MODE_SELF_CLEAN:
      runSelfClean(o);
      break;
    default: break;
  }
  if (feedActive && (mode == MODE_MANUAL || mode == MODE_AUTO)) o.feed = max<uint8_t>(uFeed.val, 10);
}

// =====================================================================================
//  8. SAFETY
// =====================================================================================
void guardApply(OpenGuard &g, bool &want) {
  if (!want) { g.active = false; g.lock = false; return; }
  if (g.lock) { want = false; return; }
  if (!g.active) { g.active = true; g.since = millis(); }
  else if (millis() - g.since > VALVE_MAX_OPEN_MS) { g.lock = true; want = false; }
}

void applySafety(Outputs &o) {
  safetyNote = "";
  if (!cfg.safety) return;

  bool f = o.fresh, d = o.drain, c = o.filter;
  guardApply(gFresh, f); guardApply(gDrain, d); guardApply(gFilter, c);
  if (gFresh.lock)  safetyNote += "Fresh valve timeout (toggle off to reset). ";
  if (gDrain.lock)  safetyNote += "Drain valve timeout (toggle off to reset). ";
  if (gFilter.lock) safetyNote += "Filter drain timeout (toggle off to reset). ";
  o.fresh = f; o.drain = d; o.filter = c;

  if (o.drain && o.fresh) { o.fresh = false; safetyNote += "Fresh water blocked while draining. "; }

  if (levelUsable()) {
    if (levelPct < PUMP_DRY_PCT && o.pump)   { o.pump = 0;  safetyNote += "Low water: pump stopped. "; }
    if (levelPct >= LEVEL_MAX_PCT && o.fresh){ o.fresh = false; safetyNote += "Tank full: fresh valve closed. "; }
    if (levelPct <= LEVEL_MIN_PCT && (o.drain || o.filter)) {
      o.drain = false; o.filter = false; safetyNote += "Low water: drains closed. ";
    }
    if (levelPct < UV_MIN_PCT && o.uv)       { o.uv = false; safetyNote += "Low water: UV off. "; }
  }
}

// =====================================================================================
//  9. OUTPUT STAGE
// =====================================================================================
void writeOutputs(const Outputs &o) {
  writePwm(CH_PUMP, o.pump);
  writePwm(CH_AIR,  o.air);
  writeFeeder(o.feed);
  setSolenoid(SOL_DRAIN,  o.drain);
  setSolenoid(SOL_FRESH,  o.fresh);
  setSolenoid(SOL_FILTER, o.filter);
  digitalWrite(PIN_UV_RELAY, o.uv ? RELAY_ACTIVE_LEVEL : !RELAY_ACTIVE_LEVEL);
}

// =====================================================================================
//  10. WEB DASHBOARD  (single page, embedded)
// =====================================================================================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#04161c">
<title>Aquarium Controller</title>
<style>
:root{--bg:#04161c;--s1:#0a2631;--s2:#0f3341;--line:#16475a;--tx:#e6f6f8;--mut:#7fa7b3;--water:#2fb4d8;--water2:#0d7ea3;--on:#ff8a5c;--ok:#4ade80;--warn:#fbbf24;--bad:#f87171;--r:22px}
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
body{font-family:ui-rounded,"SF Pro Rounded","Segoe UI",system-ui,sans-serif;background:var(--bg);color:var(--tx);min-height:100vh;padding:max(16px,env(safe-area-inset-top)) 16px 56px;
background-image:radial-gradient(700px 380px at 15% -5%,#0b4a5f66,transparent),radial-gradient(600px 400px at 100% 10%,#0a2f6a40,transparent)}
.wrap{max-width:1000px;margin:0 auto}
header{display:flex;justify-content:space-between;align-items:center;padding:6px 2px 16px}
h1{font-size:21px;font-weight:700}
h1 small{display:block;font-size:13px;font-weight:500;color:var(--mut);margin-top:2px}
.link{display:flex;align-items:center;gap:8px;font-size:13px;color:var(--mut)}
.dot{width:9px;height:9px;border-radius:50%;background:var(--bad)}.dot.on{background:var(--ok);box-shadow:0 0 0 4px #4ade8026}
.alarm{display:none;background:#3a1519;border:1px solid #7f2a31;color:#ffc9cc;border-radius:16px;padding:12px 16px;margin-bottom:14px;font-size:14px;line-height:1.4}
.alarm.show{display:block}
.hero{display:grid;grid-template-columns:minmax(150px,230px) 1fr;gap:18px;background:linear-gradient(160deg,var(--s2),var(--s1));border:1px solid var(--line);border-radius:28px;padding:20px;margin-bottom:14px}
.tank{position:relative;border:2px solid #3b7d92;border-top-color:#2b5b6a;border-radius:10px 10px 22px 22px;overflow:hidden;min-height:250px;background:#06222c}
.fill{position:absolute;left:0;right:0;bottom:0;height:0%;background:linear-gradient(180deg,var(--water),var(--water2));transition:height .9s cubic-bezier(.3,.7,.2,1)}
.fill::before{content:"";position:absolute;left:-25%;top:-14px;width:150%;height:28px;background:var(--water);border-radius:45%;opacity:.8;animation:wave 5s linear infinite}
@keyframes wave{to{transform:translateX(16%)}}
@media (prefers-reduced-motion:reduce){.fill::before{animation:none}.fill{transition:none}}
.tank .big{position:absolute;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center;text-shadow:0 2px 12px #00000099}
.big b{font-size:46px;font-weight:800;line-height:1}.big span{font-size:13px;color:#d4f1f8;margin-top:6px}
.side{display:flex;flex-direction:column;justify-content:space-between;gap:14px}
.stat .lbl{font-size:13px;color:var(--mut)}
.stat .num{font-size:40px;font-weight:800;margin:2px 0 6px}
.stat .num u{font-size:18px;text-decoration:none;color:var(--mut);font-weight:600;margin-left:3px}
.bar{height:10px;border-radius:99px;background:#06222c;overflow:hidden;border:1px solid var(--line)}
.bar i{display:block;height:100%;width:0;border-radius:99px;background:linear-gradient(90deg,#5eead4,#facc15 60%,#f87171);transition:width .8s}
.tr{background:linear-gradient(90deg,#38bdf8,#4ade80 45%,#fbbf24 75%,#f87171)}
.pt{position:relative;height:10px;border-radius:99px;overflow:hidden}.pt i{position:absolute;top:-3px;width:4px;height:16px;background:#fff;border-radius:3px;left:0;transition:left .8s}
.hint{font-size:12px;color:var(--mut);margin-top:6px}
.modes{display:flex;gap:6px;background:var(--s1);border:1px solid var(--line);border-radius:20px;padding:6px;margin-bottom:6px;overflow-x:auto}
.modes button{flex:1;min-width:92px;border:0;background:transparent;color:var(--mut);font-weight:600;font-size:14px;font-family:inherit;padding:12px 8px;border-radius:14px;cursor:pointer}
.modes button.on{background:var(--water2);color:#fff}
.phase{height:22px;font-size:13px;color:var(--on);padding:4px 6px;margin-bottom:8px}
h2{font-size:15px;font-weight:700;margin:20px 4px 10px;color:var(--mut)}
.grid{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(230px,1fr))}
.card{background:var(--s1);border:1px solid var(--line);border-radius:var(--r);padding:16px;transition:border-color .3s,opacity .3s}
.card.run{border-color:var(--on)}
.card.lock{opacity:.5}
.row{display:flex;align-items:center;justify-content:space-between;gap:10px}
.ttl{font-weight:700;font-size:15px;display:flex;align-items:center;gap:10px}
.ic{width:34px;height:34px;display:grid;place-items:center;background:var(--s2);border-radius:11px;font-size:17px}
.run .ic{background:#ff8a5c2e}
.sub{margin:12px 0 4px;font-size:13px;color:var(--mut)}
.sub b{color:var(--on);font-weight:700}
.sw{position:relative;width:50px;height:30px;flex:none}
.sw input{opacity:0;position:absolute;inset:0;width:100%;height:100%;margin:0;cursor:pointer;z-index:2}
.sw i{position:absolute;inset:0;background:#0a3040;border:1px solid var(--line);border-radius:99px;transition:.25s}
.sw i::after{content:"";position:absolute;left:3px;top:3px;width:22px;height:22px;border-radius:50%;background:#9bc3cf;transition:.25s}
.sw input:checked+i{background:var(--on);border-color:var(--on)}
.sw input:checked+i::after{transform:translateX(20px);background:#fff}
.sw input:focus-visible+i{outline:2px solid #fff;outline-offset:2px}
input[type=range]{-webkit-appearance:none;appearance:none;width:100%;height:30px;background:transparent;margin-top:4px}
input[type=range]::-webkit-slider-runnable-track{height:8px;border-radius:99px;background:linear-gradient(90deg,var(--water) var(--p,0%),#0a3040 var(--p,0%))}
input[type=range]::-moz-range-track{height:8px;border-radius:99px;background:#0a3040}
input[type=range]::-moz-range-progress{height:8px;border-radius:99px;background:var(--water)}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:26px;height:26px;border-radius:50%;background:#fff;margin-top:-9px;border:3px solid var(--water2)}
input[type=range]::-moz-range-thumb{width:20px;height:20px;border-radius:50%;background:#fff;border:3px solid var(--water2)}
.btn{border:1px solid var(--line);background:var(--s2);color:var(--tx);font-weight:600;font-size:14px;font-family:inherit;padding:12px 16px;border-radius:14px;cursor:pointer;width:100%}
.btn:active{background:var(--water2)}.btn:disabled{opacity:.4}
details{background:var(--s1);border:1px solid var(--line);border-radius:var(--r);margin-top:18px;padding:4px 16px}
summary{padding:14px 0;font-weight:700;cursor:pointer;color:var(--mut)}
.set{display:grid;gap:10px;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));padding-bottom:16px}
.set label{display:flex;justify-content:space-between;align-items:center;gap:10px;font-size:14px}
.set input[type=number]{width:84px;background:#06222c;border:1px solid var(--line);color:var(--tx);border-radius:10px;padding:9px;font:inherit;text-align:right}
@media(max-width:560px){.hero{grid-template-columns:1fr}.tank{min-height:200px}}
</style></head><body><div class="wrap">
<header><h1>Aquarium<small id="sub">Connecting…</small></h1><div class="link"><span class="dot" id="dot"></span><span id="lk">offline</span></div></header>
<div class="alarm" id="alarm"></div>

<section class="hero">
 <div class="tank"><div class="fill" id="fill"></div><div class="big"><b id="lvl">--</b><span id="lvlS">Water level</span></div></div>
 <div class="side">
  <div class="stat"><div class="lbl">Water temperature</div><div class="num"><span id="temp">--</span><u>°C</u></div>
   <div class="pt tr"><i id="tpt"></i></div><div class="hint">Scale 15 – 35 °C</div></div>
  <div class="stat"><div class="lbl">Turbidity <span id="tLbl"></span></div><div class="num"><span id="turb">--</span><u>%</u></div>
   <div class="bar"><i id="tbar"></i></div><div class="hint" id="tHint"></div></div>
 </div>
</section>

<div class="modes" id="modes"></div><div class="phase" id="phase"></div>

<h2>Pumps, light and feeder</h2><div class="grid" id="gCh"></div>
<h2>Valves and sterilizer</h2><div class="grid" id="gSw"></div>
<h2>Actions</h2><div class="grid"><button class="btn" id="feedNow">Feed now</button></div>

<details><summary>Settings and calibration</summary>
 <div class="set" id="gCfg"></div>
 <div class="set">
  <button class="btn" onclick="cal('cal_empty','Set CURRENT water level as EMPTY (0%)?')">Calibrate: level empty</button>
  <button class="btn" onclick="cal('cal_full','Set CURRENT water level as FULL (100%)?')">Calibrate: level full</button>
  <button class="btn" onclick="cal('cal_turb','Set CURRENT water as CLEAR (0% turbidity)?')">Calibrate: clear water</button>
  <label style="padding:10px 4px">Safety interlocks <span class="sw"><input type="checkbox" id="safety"><i></i></span></label>
 </div>
 <div class="hint" style="padding-bottom:16px" id="cinfo"></div>
</details></div>

<script>
const $=s=>document.querySelector(s);
const MODES=['Standby','Manual','Auto','Water change','Self-clean'];
const CH=[{id:'pump',n:'Main pump',i:'🌀'},{id:'led',n:'LED light',i:'💡'},{id:'air',n:'Air pump',i:'🫧'},{id:'feed',n:'Food feeder',i:'🍤'}];
const SW=[{id:'uv',n:'UV sterilizer',i:'☀️'},{id:'drain',n:'Drain valve',i:'⬇️'},{id:'fresh',n:'Fresh water in',i:'🚰'},{id:'filter',n:'Filter clean drain',i:'🧽'}];
const CFG=[['feedh','Auto-feed every (h, 0 = off)'],['feeds','Feeder run time (s)'],['lvlow','Auto refill below (%)'],['lvtgt','Refill target (%)'],['turbuv','UV on above turbidity (%)'],['cleanh','Auto self-clean every (h, 0 = off)'],['wcto','Water change drains to (%)']];
const LOCK={1:[],2:['drain','fresh','filter'],3:['drain','fresh','filter','uv'],4:['pump','drain','fresh','filter','uv']};
let S=null;const drag={},tm={};
const lockedT=id=>{const m=S.mode;if(m===0)return true;if(id==='feed')return m!==1;return (LOCK[m]||[]).includes(id)};
async function api(k,v){try{const r=await fetch('/api/set?k='+k+'&v='+encodeURIComponent(v));S=await r.json();render()}catch(e){online(false)}}
function throttle(k,f){if(tm[k])return;tm[k]=setTimeout(()=>{tm[k]=0;f()},150)}
function online(o){$('#dot').classList.toggle('on',o);$('#lk').textContent=o?'connected':'offline'}
function cal(k,msg){if(confirm(msg))api(k,1)}
$('#modes').innerHTML=MODES.map((m,i)=>`<button data-m="${i}">${m}</button>`).join('');
document.querySelectorAll('#modes button').forEach(b=>b.onclick=()=>api('mode',b.dataset.m));
$('#gCh').innerHTML=CH.map(c=>`<div class="card" id="c_${c.id}"><div class="row"><div class="ttl"><span class="ic">${c.i}</span>${c.n}</div><label class="sw"><input type="checkbox" id="t_${c.id}" aria-label="${c.n}"><i></i></label></div><div class="sub"><span id="b_${c.id}">Off</span> · <span id="v_${c.id}">0%</span></div><input type="range" min="0" max="100" id="r_${c.id}" aria-label="${c.n} speed"></div>`).join('');
$('#gSw').innerHTML=SW.map(c=>`<div class="card" id="c_${c.id}"><div class="row"><div class="ttl"><span class="ic">${c.i}</span>${c.n}</div><label class="sw"><input type="checkbox" id="t_${c.id}" aria-label="${c.n}"><i></i></label></div><div class="sub" id="b_${c.id}">Closed</div></div>`).join('');
$('#gCfg').innerHTML=CFG.map(c=>`<label>${c[1]}<input type="number" step="any" id="f_${c[0]}"></label>`).join('');
CH.forEach(c=>{const r=$('#r_'+c.id);
 $('#t_'+c.id).onchange=e=>api(c.id+'_en',e.target.checked?1:0);
 r.oninput=()=>{drag[c.id]=Date.now();r.style.setProperty('--p',r.value+'%');$('#v_'+c.id).textContent=r.value+'%';throttle(c.id,()=>api(c.id+'_val',r.value))};
 r.onchange=()=>{drag[c.id]=Date.now();api(c.id+'_val',r.value)}});
SW.forEach(c=>$('#t_'+c.id).onchange=e=>api(c.id+'_en',e.target.checked?1:0));
(()=>{const c=document.createElement('input');c.type='color';c.id='led_col';c.value='#ffffff';c.setAttribute('aria-label','LED colour (Manual mode)');
 c.style.cssText='width:100%;height:38px;border:0;border-radius:12px;background:none;margin-top:6px;cursor:pointer';
 $('#c_led').appendChild(c);
 c.oninput=()=>{drag.col=Date.now();throttle('col',()=>api('led_rgb',c.value.slice(1)))};})();
CFG.forEach(c=>$('#f_'+c[0]).onchange=e=>api('cfg_'+c[0],e.target.value));
$('#safety').onchange=e=>api('safety',e.target.checked?1:0);
$('#feedNow').onclick=()=>api('feed_now',1);

function render(){
 if(!S)return;online(true);
 document.querySelectorAll('#modes button').forEach(b=>b.classList.toggle('on',+b.dataset.m===S.mode));
 $('#sub').textContent=MODES[S.mode]+' mode';
 $('#phase').textContent=S.phase?('● '+S.phase):'';
 const al=$('#alarm');al.textContent=S.alarm;al.classList.toggle('show',!!S.alarm);
 $('#fill').style.height=(S.levelOk?S.level:0)+'%';
 $('#lvl').textContent=S.levelOk?Math.round(S.level)+'%':'--';
 $('#lvlS').textContent=!S.sig?'No sensor signal':(!S.levelOk?'Needs calibration':'Water level');
 $('#temp').textContent=S.temp==null?'--':S.temp.toFixed(1);
 $('#tpt').style.left=S.temp==null?'0%':Math.max(0,Math.min(100,(S.temp-15)/20*100))+'%';
 $('#turb').textContent=S.turbCal?Math.round(S.turb):'--';
 $('#tbar').style.width=(S.turbCal?S.turb:0)+'%';
 const t=S.turb;$('#tHint').textContent=!S.turbCal?'Calibrate with clear water in the tank':(t<10?'Crystal clear':t<25?'Slightly hazy':t<50?'Cloudy':'Very dirty');
 if(!drag.col||Date.now()-drag.col>1500)$('#led_col').value=S.rgb;
 $('#led_col').disabled=S.mode!==1;
 CH.forEach(c=>{const u=S.u[c.id],o=S.o[c.id],card=$('#c_'+c.id),r=$('#r_'+c.id);
  $('#t_'+c.id).checked=!!u[0];$('#t_'+c.id).disabled=lockedT(c.id);
  r.disabled=S.mode===0;
  if(!drag[c.id]||Date.now()-drag[c.id]>1500){r.value=u[1];r.style.setProperty('--p',u[1]+'%');$('#v_'+c.id).textContent=u[1]+'%'}
  $('#b_'+c.id).innerHTML=o>0?'<b>Running '+o+'%</b>':'Off';
  card.classList.toggle('run',o>0);card.classList.toggle('lock',S.mode===0||(lockedT(c.id)&&c.id!=='feed'))});
 SW.forEach(c=>{const on=S.o[c.id],card=$('#c_'+c.id),L=lockedT(c.id);
  $('#t_'+c.id).checked=!!S.s[c.id];$('#t_'+c.id).disabled=L;
  $('#b_'+c.id).innerHTML=on?'<b>'+(c.id==='uv'?'On':'Open')+'</b>':(c.id==='uv'?'Off':'Closed');
  card.classList.toggle('run',!!on);card.classList.toggle('lock',L)});
 CFG.forEach(c=>{const e=$('#f_'+c[0]);if(document.activeElement!==e)e.value=S.c[c[0]]});
 $('#safety').checked=!!S.safety;
 $('#feedNow').disabled=!(S.mode===1||S.mode===2);
 $('#cinfo').textContent='Level sensor: '+Math.round(S.hz)+' Hz · turbidity signal: '+Math.round(S.turbRaw)+' / clear ref '+Math.round(S.turbRef);
}
async function poll(){try{const r=await fetch('/api/state',{cache:'no-store'});S=await r.json();render()}catch(e){online(false)}}
poll();setInterval(poll,1000);
</script></body></html>)rawliteral";

// =====================================================================================
//  11. WEB API
// =====================================================================================
String alarmText() {
  String a = "";
  if (!tempOk)                          a += "Temperature sensor not detected. ";
  else if (tempC > TEMP_ALARM_HIGH_C)   a += "Water too warm. ";
  else if (tempC < TEMP_ALARM_LOW_C)    a += "Water too cold. ";
  if (!levelSignal)                     a += "Level sensor: no signal from 555. ";
  else if (!levelUsable())              a += "Level sensor needs calibration (set empty and full). ";
  a += safetyNote;
  a.replace("\"", "'");
  return a;
}

String buildState() {
  String s; s.reserve(1100);
  s += "{\"mode\":";   s += (int)mode;
  s += ",\"phase\":\""; s += phaseText(); s += "\"";
  s += ",\"temp\":";   s += tempOk ? String(tempC, 1) : String("null");
  s += ",\"level\":";  s += String(levelPct, 1);
  s += ",\"levelOk\":"; s += levelUsable() ? "true" : "false";
  s += ",\"sig\":";    s += levelSignal ? "true" : "false";
  s += ",\"hz\":";     s += String(levelHz, 0);
  s += ",\"turb\":";   s += String(turbPct, 1);
  s += ",\"turbCal\":"; s += cfg.calTurb ? "true" : "false";
  s += ",\"turbRaw\":"; s += String(turbSig, 0);
  s += ",\"turbRef\":"; s += String(cfg.turbClearRaw, 0);
  s += ",\"safety\":"; s += cfg.safety ? 1 : 0;
  char rgb[8]; snprintf(rgb, sizeof(rgb), "#%02x%02x%02x", ledR, ledG, ledB);
  s += ",\"rgb\":\""; s += rgb; s += "\"";
  s += ",\"alarm\":\""; s += alarmText(); s += "\"";
  s += ",\"u\":{";
  s += "\"pump\":["; s += uPump.en; s += ","; s += uPump.val; s += "],";
  s += "\"led\":[";  s += uLed.en;  s += ","; s += uLed.val;  s += "],";
  s += "\"air\":[";  s += uAir.en;  s += ","; s += uAir.val;  s += "],";
  s += "\"feed\":["; s += uFeed.en; s += ","; s += uFeed.val; s += "]}";
  s += ",\"s\":{\"uv\":"; s += uUv; s += ",\"drain\":"; s += uDrain;
  s += ",\"fresh\":"; s += uFresh; s += ",\"filter\":"; s += uFilter; s += "}";
  s += ",\"o\":{\"pump\":"; s += out.pump; s += ",\"led\":"; s += out.led;
  s += ",\"air\":"; s += out.air; s += ",\"feed\":"; s += out.feed;
  s += ",\"uv\":"; s += out.uv; s += ",\"drain\":"; s += out.drain;
  s += ",\"fresh\":"; s += out.fresh; s += ",\"filter\":"; s += out.filter; s += "}";
  s += ",\"c\":{\"feedh\":"; s += String(cfg.autoFeedHours, 1);
  s += ",\"feeds\":";   s += String(cfg.feedSeconds, 1);
  s += ",\"lvlow\":";   s += cfg.levelLow;
  s += ",\"lvtgt\":";   s += cfg.levelTarget;
  s += ",\"turbuv\":";  s += cfg.turbUvOn;
  s += ",\"cleanh\":";  s += String(cfg.autoCleanHours, 1);
  s += ",\"wcto\":";    s += cfg.wcDrainTo;
  s += "}}";
  return s;
}

void sendState() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildState());
}

void handleSet() {
  String k = server.arg("k");
  String v = server.arg("v");
  int   iv = v.toInt();
  float fv = v.toFloat();
  bool  on = iv != 0;

  if      (k == "mode")      setMode((Mode)constrain(iv, 0, 4));
  else if (k == "pump_en")   uPump.en = on;
  else if (k == "pump_val")  uPump.val = clampPct(iv);
  else if (k == "led_en")    uLed.en = on;
  else if (k == "led_val")   uLed.val = clampPct(iv);
  else if (k == "led_rgb")   {                       // "rrggbb" hex (no #)
    uint32_t c = strtoul(v.c_str(), nullptr, 16);
    ledR = (c >> 16) & 0xFF; ledG = (c >> 8) & 0xFF; ledB = c & 0xFF;
  }
  else if (k == "air_en")    uAir.en = on;
  else if (k == "air_val")   uAir.val = clampPct(iv);
  else if (k == "feed_en")   uFeed.en = on;
  else if (k == "feed_val")  uFeed.val = clampPct(iv);
  else if (k == "uv_en")     uUv = on;
  else if (k == "drain_en")  uDrain = on;
  else if (k == "fresh_en")  uFresh = on;
  else if (k == "filter_en") uFilter = on;
  else if (k == "feed_now")  { if (mode == MODE_MANUAL || mode == MODE_AUTO) startFeed(); }
  else if (k == "safety")    { cfg.safety = on; saveSettings(); }
  else if (k == "cal_empty") { if (levelSignal) { cfg.levelEmptyHz = levelHz; cfg.calEmpty = true; saveSettings(); } }
  else if (k == "cal_full")  { if (levelSignal) { cfg.levelFullHz  = levelHz; cfg.calFull  = true; saveSettings(); } }
  else if (k == "cal_turb")  { if (turbSig > 20) { cfg.turbClearRaw = turbSig; cfg.calTurb = true; saveSettings(); } }
  else if (k == "cfg_feedh") { cfg.autoFeedHours  = constrain(fv, 0.0f, 168.0f); saveSettings(); }
  else if (k == "cfg_feeds") { cfg.feedSeconds    = constrain(fv, 0.5f, 60.0f);  saveSettings(); }
  else if (k == "cfg_cleanh"){ cfg.autoCleanHours = constrain(fv, 0.0f, 720.0f); saveSettings(); }
  else if (k == "cfg_lvlow") { cfg.levelLow    = constrain(iv, 20, 95);
                               if (cfg.levelLow >= cfg.levelTarget) cfg.levelTarget = min(97, cfg.levelLow + 2);
                               saveSettings(); }
  else if (k == "cfg_lvtgt") { cfg.levelTarget = constrain(iv, 30, 97);
                               if (cfg.levelLow >= cfg.levelTarget) cfg.levelLow = max(20, cfg.levelTarget - 2);
                               saveSettings(); }
  else if (k == "cfg_turbuv"){ cfg.turbUvOn    = constrain(iv, 6, 95);  saveSettings(); }
  else if (k == "cfg_wcto")  { cfg.wcDrainTo   = constrain(iv, 20, 90); saveSettings(); }

  sendState();
}

void handleNotFound() {   // captive-portal style redirect
  server.sendHeader("Location", "http://192.168.4.1/", true);
  server.send(302, "text/plain", "");
}

// =====================================================================================
//  12. SETUP / LOOP
// =====================================================================================
void setupPins() {

   ESP32PWM::allocateTimer(0);
  feederServo.setPeriodHertz(50);
  feederServo.attach(PIN_FEEDER, 500, 2500);
  writeFeeder(0);

  // Safe states first
  digitalWrite(PIN_UV_RELAY, !RELAY_ACTIVE_LEVEL); pinMode(PIN_UV_RELAY, OUTPUT);
  digitalWrite(PIN_LASER, LOW);                    pinMode(PIN_LASER, OUTPUT);

  const uint8_t solPins[3] = { PIN_SOL_DRAIN, PIN_SOL_FRESH, PIN_SOL_FILTER };
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(solPins[i], LOW);
    pinMode(solPins[i], OUTPUT);
    solPinMask[i] = 1UL << solPins[i];
  }
  
  for (uint8_t ch = CH_PUMP; ch <= CH_AIR; ch++) {          // pump + air: 20 kHz
    PWM_ATTACH(PWM_PINS[ch], LEDC_CH_BASE + ch, PWM_FREQ_HZ, PWM_RES_BITS);
    writePwm(ch, 0);
  }

  writeFeeder(0);
  strip.begin();
  strip.clear();
  strip.show();
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_TURBIDITY_ADC, ADC_11db);
  pinMode(PIN_LEVEL_555, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_LEVEL_555), onLevelPulse, RISING);
}

void setupWifi() {
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL, 0, AP_MAX_CLIENTS);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);      // fixes unstable WiFi on many C3 Super Mini boards
  dns.start(53, "*", WiFi.softAPIP());
  Serial.printf("AP \"%s\" ready -> http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

void setup() {
  Serial.begin(115200);
  setupPins();
  startSoftPwm();
  loadSettings();

  tempSensor.begin();
  tempSensor.setWaitForConversion(false);
  tempSensor.setResolution(12);

  setupWifi();
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/api/state", HTTP_GET, sendState);
  server.on("/api/set",   HTTP_GET, handleSet);
  server.onNotFound(handleNotFound);
  server.begin();

  mode = MODE_STANDBY;
  Serial.println("Aquarium controller started in STANDBY.");
}

void loop() {
  dns.processNextRequest();
  server.handleClient();

  updateLevel();
  updateTemperature();
  updateTurbidity();

  schedulerTick();
  Outputs o;
  computeOutputs(o);
  applySafety(o);
  out = o;
  writeOutputs(out);
  updateLed();

  static uint32_t lastLog = 0;
  if (millis() - lastLog > 5000) {
    lastLog = millis();
    Serial.printf("[%s] T=%.1fC level=%.0f%% (%.0fHz) turb=%.0f%% pump=%u led=%u air=%u feed=%u uv=%d D/F/C=%d%d%d\n",
      MODE_NAMES[mode], tempOk ? tempC : -99.0f, levelPct, levelHz, turbPct,
      out.pump, out.led, out.air, out.feed, out.uv, out.drain, out.fresh, out.filter);
  }
  delay(2);
}
