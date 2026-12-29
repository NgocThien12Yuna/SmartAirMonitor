#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_AHTX0.h>
#include <ScioSense_ENS160.h>
#include <Preferences.h>
#include <math.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>

// ESP32 DevKit V1; same PCB pins as the supplied Slave 1 sketch.
constexpr uint8_t PIN_SDA = 21, PIN_SCL = 22;
constexpr uint8_t PIN_DUST_LED = 25, PIN_DUST_ADC = 34;
constexpr uint8_t PIN_FAN = 26, PIN_BUZZER = 27;
constexpr bool BUZZER_ACTIVE_HIGH = true; // Set false only if the actual buzzer module is active-LOW.

// Local access point works even without a router. Change its password before public demos.
const char *AP_NAME = "SmartAirMonitor";
const char *AP_PASSWORD = "AirMonitor123";  // 8 characters or more
const char *WIFI_SSID = "";               // optional home/router Wi-Fi
const char *WIFI_PASSWORD = "";

constexpr unsigned long SAMPLE_INTERVAL_MS = 2000;
constexpr unsigned long SENSOR_RETRY_MS = 15000;
constexpr unsigned long ENS_GRACE_MS = 180000;
constexpr unsigned long AUTO_UP_MS = 4000, AUTO_DOWN_MS = 2000;
constexpr uint8_t AUTO_UP_SAMPLES = 3, AUTO_DOWN_SAMPLES = 2;
// A falling dust reading is also checked with two consecutive trimmed batches;
// this shortens the alarm release after a transient spike without removing hysteresis.
constexpr uint8_t DUST_RELEASE_BATCHES = 2;
constexpr int FAN_KICK_PERCENT = 100, FAN_MIN_SPIN_PERCENT = 30;
constexpr unsigned long FAN_KICK_MS = 800;

// Sharp GP2Y1010AU0F typical sensitivity: 0.5 V per 0.1 mg/m3 (100 ug/m3).
// Thus estimated concentration = max(0, Vo - clean baseline) * 200 ug/m3/V.
// INDICATIVE ONLY: sensor-to-sensor sensitivity varies; NOT calibrated PM2.5/PM10.
constexpr float DUST_UG_PER_V = 200.0f;
// Experimental thresholds in estimated ug/m3, not health guideline limits.
const float DEFAULT_DUST_UP[2] = {25.0f, 50.0f}, DEFAULT_DUST_DOWN[2] = {18.0f, 40.0f};
float DUST_UP[2] = {25.0f, 50.0f}, DUST_DOWN[2] = {18.0f, 40.0f};
constexpr float DUST_BASELINE_MAX_DRIFT_V = 2.0f;
const int DEFAULT_TVOC_UP[2] = {220, 660}, DEFAULT_TVOC_DOWN[2] = {190, 600};
const int DEFAULT_ECO2_UP[2] = {800, 1200}, DEFAULT_ECO2_DOWN[2] = {750, 1100};
int TVOC_UP[2] = {220, 660}, TVOC_DOWN[2] = {190, 600}; // ppb
int ECO2_UP[2] = {800, 1200}, ECO2_DOWN[2] = {750, 1100}; // ppm, estimated CO2
// Sensor-threshold test: real readings, temporary thresholds (never stored in flash).
// Auto restores defaults after 10 minutes, on restart, or when user taps restore.
constexpr unsigned long TEST_THRESH_DURATION_MS = 600000;
// Single user-defined limit for each live sensor in test mode (high alarm only).
float dustAlertLimit = 50.0f;
int tvocAlertLimit = 660, eco2AlertLimit = 1200;
// Small internal release margin for stability; these are NOT UI settings.
float testDustRelease() { return max(0.0f, dustAlertLimit - max(0.2f, dustAlertLimit * 0.10f)); }
int testTvocRelease() { return max(0, tvocAlertLimit - max(2, tvocAlertLimit / 10)); }
int testEco2Release() { return max(0, eco2AlertLimit - max(10, eco2AlertLimit / 10)); }
template<typename T> int testAlertLevel(T currentReading, int previousLevel, T alarmLimit, T releaseLimit) {
  if (previousLevel == 2) return currentReading < releaseLimit ? 0 : 2;
  return currentReading >= alarmLimit ? 2 : 0;
}
bool testThresholdMode = false;
unsigned long testThresholdStarted = 0;
const int AUTO_PWM[3] = {0, 40, 80};

// Demo inputs are separate from sensor data and expire even if Wi-Fi drops.
struct DemoInput { float dust; int tvoc; int eco2; };  // dust in estimated ug/m3
const DemoInput DEMO_INPUTS[] = {
  {0.0f, 40, 450},    // 1: normal
  {35.0f, 40, 450},   // 2: medium dust
  {75.0f, 40, 450},   // 3: high dust
  {0.0f, 800, 450},   // 4: high TVOC
  {0.0f, 40, 1500}    // 5: high eCO2
};
constexpr unsigned long DEMO_DURATION_MS = 20000;
uint8_t demoCase = 0;
unsigned long demoStarted = 0;

WebServer server(80);
Preferences preferences;
bool preferencesOK = false;
Adafruit_AHTX0 aht;
ScioSense_ENS160 ens160(ENS160_I2CADDR_0);
bool ahtOK = false, ensOK = false, fanOK = false;
bool ahtValid = false, gasValid = false, dustValid = false, dustControlOK = false;
bool fanAuto = true, buzzerOn = false, kickActive = false;
int fanPercent = 0, manualPercent = 40, actualPercent = 0;
int level = 0, dustLevel = 0, tvocLevel = 0, eco2Level = 0;
int pendingLevel = -1;
uint8_t pendingSamples = 0, dustBad = 0, ahtBad = 0, ensBad = 0, dustReleaseBatches = 0;
bool ensEverValid = false;
// ESP32 DevKit V1 (classic ESP32), GPIO34 = ADC1 channel 6.
// Fixed attenuation keeps all readings on the same calibration curve.
adc_oneshot_unit_handle_t dustAdc = nullptr;
adc_cali_handle_t dustCali = nullptr;
adc_channel_t dustChannel = ADC_CHANNEL_6;
bool dustAdcReady = false;
constexpr uint32_t DUST_SAMPLE_US = 280, DUST_LED_US = 320, DUST_PERIOD_US = 10000;
constexpr int DUST_BATCH_N = 30, DUST_TRIM = 5, DUST_MAX_ATTEMPTS = 45;
const char *DUST_BASE_KEY = "baseV6"; // new measurement method: do not reuse old baseline
float dustUnfiltered = NAN;
uint32_t dustPulseMinUs = 0, dustSampleMinUs = 0, dustSampleMaxUs = 0, dustReadMaxUs = 0;
int dustAccepted = 0, dustAttempts = 0;

float temperature = NAN, humidity = NAN, dustRaw = NAN, dustVoltage = NAN;
float dustAdcMv = NAN, dustBaseline = NAN, dustDelta = NAN, dustEstimateUg = NAN, dustTrimUg = NAN;
int aqi = 0, tvoc = 0, eco2 = 0;
float dustHistory[5] = {};
uint8_t dustCount = 0, dustNext = 0;
unsigned long bootAt = 0, lastSample = 0, lastWifiTry = 0, lastSensorRetry = 0;
unsigned long pendingAt = 0, kickAt = 0, alarmAt = 0;
unsigned long lastGoodDust = 0, lastGoodGas = 0;
unsigned long dustPulseMaxUs = 0;
uint32_t sampleSequence = 0;

int duty(int percent) { return (constrain(percent, 0, 100) * 255 + 50) / 100; }
void outputFan(int percent) {
  if (!fanOK) return;
  actualPercent = percent;
  ledcWrite(PIN_FAN, duty(percent));
}
void setFan(int percent) {
  percent = constrain(percent, 0, 100);
  if (!fanOK) return;
  if (percent == fanPercent) return; // Do not restart kick on every reading.
  const bool stopped = fanPercent < FAN_MIN_SPIN_PERCENT;
  fanPercent = percent;
  if (!percent) { kickActive = false; outputFan(0); return; }
  if (percent < FAN_MIN_SPIN_PERCENT) { kickActive = false; outputFan(percent); return; }
  if (stopped) {
    kickActive = true;
    kickAt = millis();
    outputFan(max(percent, FAN_KICK_PERCENT));
  } else if (!kickActive) outputFan(percent);
}
void tickFan() {
  if (kickActive && millis() - kickAt >= FAN_KICK_MS) {
    kickActive = false;
    outputFan(fanPercent);
  }
}

template <typename T> int hysteresis(T value, int current, const T up[2], const T down[2]) {
  while (current < 2 && value >= up[current]) ++current;
  while (current > 0 && value < down[current - 1]) --current;
  return current;
}

float dustUgFromDelta(float deltaV) {
  if (!isfinite(deltaV)) return NAN;
  return max(0.0f, deltaV * DUST_UG_PER_V);
}

unsigned long demoRemaining() {
  const unsigned long elapsed = millis() - demoStarted;
  return demoCase && elapsed < DEMO_DURATION_MS ? DEMO_DURATION_MS - elapsed : 0;
}
int demoLevel() {
  if (!demoRemaining()) return 0;
  const DemoInput &d = DEMO_INPUTS[demoCase - 1];
  // Demo stays independent of temporary threshold-test settings.
  return max(hysteresis(d.dust, 0, DEFAULT_DUST_UP, DEFAULT_DUST_DOWN),
             max(hysteresis(d.tvoc, 0, DEFAULT_TVOC_UP, DEFAULT_TVOC_DOWN), hysteresis(d.eco2, 0, DEFAULT_ECO2_UP, DEFAULT_ECO2_DOWN)));
}
int effectiveLevel() {
  // A clean demo must never silence a real high alarm.
  return max((dustControlOK || gasValid) ? level : 0, demoLevel());
}
void applyFanControl() {
  setFan(fanAuto ? AUTO_PWM[effectiveLevel()] : manualPercent);
}
void tickDemo() {
  if (demoCase && !demoRemaining()) {
    demoCase = 0;
    applyFanControl();
    Serial.println("DEMO ended; live control restored");
  }
}
void tickBuzzer();
void resetThresholdDecision() {
  // Re-evaluate using *fresh real sensor samples* at the next measuring cycle.
  dustLevel = tvocLevel = eco2Level = level = 0;
  dustReleaseBatches = 0;
  pendingLevel = -1; pendingSamples = 0;
  applyFanControl();
  tickBuzzer();
}
void restoreDefaultThresholds() {
  for (int i = 0; i < 2; ++i) {
    DUST_UP[i] = DEFAULT_DUST_UP[i]; DUST_DOWN[i] = DEFAULT_DUST_DOWN[i];
    TVOC_UP[i] = DEFAULT_TVOC_UP[i]; TVOC_DOWN[i] = DEFAULT_TVOC_DOWN[i];
    ECO2_UP[i] = DEFAULT_ECO2_UP[i]; ECO2_DOWN[i] = DEFAULT_ECO2_DOWN[i];
  }
  testThresholdMode = false;
  dustAlertLimit = DEFAULT_DUST_UP[1];
  tvocAlertLimit = DEFAULT_TVOC_UP[1];
  eco2AlertLimit = DEFAULT_ECO2_UP[1];
  resetThresholdDecision();
}
void tickThresholdTest() {
  if (testThresholdMode && millis() - testThresholdStarted >= TEST_THRESH_DURATION_MS) {
    restoreDefaultThresholds();
    Serial.println("Threshold test expired; default thresholds restored");
  }
}
// Strict parsing for non-negative finite web form values.
bool parseThresholdFloat(const String &input, float &out) {
  if (input.isEmpty() || input.length() > 12) return false;
  uint8_t dots = 0, digits = 0;
  for (unsigned i = 0; i < input.length(); ++i) {
    if (input[i] == '.') ++dots;
    else if (input[i] >= '0' && input[i] <= '9') ++digits;
    else return false;
  }
  if (!digits || dots > 1) return false;
  out = input.toFloat();
  return isfinite(out);
}
bool parseThresholdInt(const String &input, int &out) {
  if (input.isEmpty() || input.length() > 6) return false;
  for (unsigned i = 0; i < input.length(); ++i)
    if (input[i] < '0' || input[i] > '9') return false;
  out = input.toInt();
  return out >= 0;
}
void thresholdsAPI() {
  if (!server.hasArg("mode")) { server.send(400, "text/plain", "Missing mode"); return; }
  const String mode = server.arg("mode");
  if (mode == "normal") {
    restoreDefaultThresholds();
    server.send(200, "application/json", "{\"ok\":true}");
    return;
  }
  if (mode != "test") { server.send(400, "text/plain", "Invalid mode"); return; }
  if (demoRemaining()) { server.send(409, "text/plain", "Dung gia lap truoc khi bat thu nguong cam bien that"); return; }
  if (!server.hasArg("dust") || !server.hasArg("tvoc") || !server.hasArg("eco2")) {
    server.send(400, "text/plain", "Missing dust, tvoc or eco2 limit"); return;
  }
  float newDust = 0;
  int newTvoc = 0, newEco2 = 0;
  if (!parseThresholdFloat(server.arg("dust"), newDust) ||
      !parseThresholdInt(server.arg("tvoc"), newTvoc) ||
      !parseThresholdInt(server.arg("eco2"), newEco2) ||
      newDust < 0.1f || newDust > 1000.0f ||
      newTvoc < 1 || newTvoc > 65000 ||
      newEco2 < 1 || newEco2 > 65000) {
    server.send(400, "text/plain", "Invalid alarm limits"); return;
  }
  dustAlertLimit = newDust;
  tvocAlertLimit = newTvoc;
  eco2AlertLimit = newEco2;
  testThresholdMode = true;
  testThresholdStarted = millis();
  resetThresholdDecision();
  Serial.println("REAL sensor threshold test enabled for 10 minutes");
  server.send(200, "application/json", "{\"ok\":true}");
}

// Original PCB: GPIO25 HIGH drives the NPN, switching the GP2Y LED on.
// GPIO34 measures Vo/2 through the existing equal-resistor divider.
bool initDustADC() {
  adc_unit_t unit;
  if (adc_oneshot_io_to_channel(PIN_DUST_ADC, &unit, &dustChannel) != ESP_OK || unit != ADC_UNIT_1) return false;
  adc_oneshot_unit_init_cfg_t u = {};
  u.unit_id = ADC_UNIT_1;
  u.ulp_mode = ADC_ULP_MODE_DISABLE;
  if (adc_oneshot_new_unit(&u, &dustAdc) != ESP_OK) return false;
  adc_oneshot_chan_cfg_t c = {};
  c.atten = ADC_ATTEN_DB_12;
  c.bitwidth = ADC_BITWIDTH_12;
  if (adc_oneshot_config_channel(dustAdc, dustChannel, &c) != ESP_OK) return false;
  adc_cali_line_fitting_config_t cal = {};
  cal.unit_id = ADC_UNIT_1;
  cal.atten = ADC_ATTEN_DB_12;
  cal.bitwidth = ADC_BITWIDTH_12;
  cal.default_vref = 1100; // fallback only on boards without eFuse calibration
  if (adc_cali_create_scheme_line_fitting(&cal, &dustCali) != ESP_OK) return false;
  // Warm up the driver with LED off, before timed acquisitions.
  int dummy = 0;
  return adc_oneshot_read(dustAdc, dustChannel, &dummy) == ESP_OK;
}

void waitDustUntil(uint32_t start, uint32_t target) {
  const uint32_t elapsed = micros() - start;
  if (elapsed < target) delayMicroseconds(target - elapsed);
}

float readDustVoltage() {
  dustUnfiltered = dustAdcMv = NAN;
  dustAccepted = dustAttempts = 0;
  dustPulseMinUs = dustPulseMaxUs = dustSampleMinUs = dustSampleMaxUs = dustReadMaxUs = 0;
  if (!dustAdcReady) return NAN;
  int samples[DUST_BATCH_N];
  uint32_t sumAll = 0;
  // Raw conversion inside the LED pulse; voltage calibration happens after LED OFF.
  // Accept 30 usable samples, retry at most 15 rejected pulses. No invalid values are averaged.
  while (dustAccepted < DUST_BATCH_N && dustAttempts < DUST_MAX_ATTEMPTS) {
    ++dustAttempts;
    digitalWrite(PIN_DUST_LED, HIGH);
    const uint32_t start = micros();
    waitDustUntil(start, DUST_SAMPLE_US);
    const uint32_t sampleAt = micros() - start;
    int raw = 0;
    const esp_err_t result = adc_oneshot_read(dustAdc, dustChannel, &raw);
    const uint32_t readEnd = micros() - start;
    waitDustUntil(start, DUST_LED_US);
    digitalWrite(PIN_DUST_LED, LOW);
    const uint32_t pulse = micros() - start;
    if (dustAttempts == 1 || pulse < dustPulseMinUs) dustPulseMinUs = pulse;
    if (pulse > dustPulseMaxUs) dustPulseMaxUs = pulse;
    if (dustAttempts == 1 || sampleAt < dustSampleMinUs) dustSampleMinUs = sampleAt;
    if (sampleAt > dustSampleMaxUs) dustSampleMaxUs = sampleAt;
    if (readEnd - sampleAt > dustReadMaxUs) dustReadMaxUs = readEnd - sampleAt;
    // 300--340 us is Sharp's recommended pulse width range.
    // 270--290 us is a software acceptance window around the 280 us target,
    // NOT a datasheet tolerance or a measurement of the actual ADC aperture.
    int mv = 0;
    if (result == ESP_OK && raw > 0 && raw < 4095 &&
        sampleAt >= 270 && sampleAt <= 290 && pulse >= 300 && pulse <= 340 &&
        adc_cali_raw_to_voltage(dustCali, raw, &mv) == ESP_OK && mv > 15 && mv < 3000) {
      samples[dustAccepted++] = mv;
      sumAll += mv;
    }
    tickFan();
    tickBuzzer();
    waitDustUntil(start, DUST_PERIOD_US);
  }
  if (dustAccepted != DUST_BATCH_N) return NAN;
  dustUnfiltered = (sumAll / float(DUST_BATCH_N)) * 0.002f;
  for (int i = 1; i < DUST_BATCH_N; ++i) {
    int value = samples[i];
    int j = i;
    while (j && samples[j - 1] > value) { samples[j] = samples[j - 1]; --j; }
    samples[j] = value;
  }
  uint32_t sum = 0;
  for (int i = DUST_TRIM; i < DUST_BATCH_N - DUST_TRIM; ++i) sum += samples[i];
  dustAdcMv = sum / float(DUST_BATCH_N - 2 * DUST_TRIM);
  return dustAdcMv * 0.002f; // ADC mV -> GP2Y Vo (volts); existing divider 1:2.
}

float rollingDust(float voltage) {
  dustHistory[dustNext] = voltage;
  dustNext = (dustNext + 1) % 5;
  if (dustCount < 5) ++dustCount;
  float sum = 0;
  for (uint8_t i = 0; i < dustCount; ++i) sum += dustHistory[i];
  return sum / dustCount;
}

void sampleSensors() {
  const unsigned long now = millis();
  if (now - lastSensorRetry >= SENSOR_RETRY_MS) {
    lastSensorRetry = now;
    if (!ahtOK) ahtOK = aht.begin();
    if (!ensOK) ensOK = ens160.begin() && ens160.available() && ens160.setMode(ENS160_OPMODE_STD);
  }
  temperature = humidity = NAN;
  ahtValid = false;
  if (ahtOK) {
    sensors_event_t h, t;
    ahtValid = aht.getEvent(&h, &t) && isfinite(h.relative_humidity) &&
               isfinite(t.temperature) && h.relative_humidity >= 0 && h.relative_humidity <= 100;
    if (ahtValid) { temperature = t.temperature; humidity = h.relative_humidity; }
  }
  ahtBad = ahtValid ? 0 : (ahtBad < 3 ? ahtBad + 1 : 3);
  if (ahtBad >= 3) ahtOK = false; // Re-initialize on the next retry interval.

  aqi = tvoc = eco2 = 0;
  gasValid = false;
  if (ensOK && ens160.measure(true)) {
    const int q = ens160.getAQI();
    if (q >= 1 && q <= 5) {
      aqi = q;
      tvoc = max(0, (int)ens160.getTVOC());
      eco2 = max(0, (int)ens160.geteCO2());
      gasValid = true;
      ensEverValid = true;
      lastGoodGas = now;
    }
  }
  if (gasValid) ensBad = 0;
  else if (ensEverValid || now - bootAt >= ENS_GRACE_MS) ensBad = ensBad < 3 ? ensBad + 1 : 3;
  if (ensBad >= 3) ensOK = false;

  dustRaw = readDustVoltage();
  // Electrical signal validation uses ADC voltage; Vo > 3 V is NOT a no-signal fault.
  const bool rawOK = isfinite(dustAdcMv) && dustAdcMv > 15.0f && dustAdcMv < 3000.0f;
  dustBad = rawOK ? 0 : (dustBad < 3 ? dustBad + 1 : 3);
  dustValid = rawOK && dustBad == 0;
  if (dustValid) { dustVoltage = rollingDust(dustRaw); lastGoodDust = now; }
  else { dustVoltage = NAN; dustCount = dustNext = 0; dustLevel = 0; }
  dustDelta = dustValid && isfinite(dustBaseline) ? dustVoltage - dustBaseline : NAN;
  dustControlOK = dustValid && isfinite(dustDelta) && fabsf(dustDelta) <= DUST_BASELINE_MAX_DRIFT_V;
  dustEstimateUg = dustControlOK ? dustUgFromDelta(dustDelta) : NAN;
  dustTrimUg = dustControlOK ? dustUgFromDelta(dustRaw - dustBaseline) : NAN;

  if (dustControlOK) {
    if (testThresholdMode) {
      // Real GP2Y measurement; no synthetic value substituted.
      // The newest trimmed batch must corroborate an upward alert.
      const int filtered = testAlertLevel(dustEstimateUg, dustLevel, dustAlertLimit, testDustRelease());
      const int newest = testAlertLevel(dustTrimUg, dustLevel, dustAlertLimit, testDustRelease());
      if (filtered > dustLevel && newest > dustLevel) dustLevel = 2;
      else if (filtered < dustLevel && newest < dustLevel) dustLevel = 0;
      dustReleaseBatches = 0;
    } else {
    const int filteredLevel = hysteresis(dustEstimateUg, dustLevel, DUST_UP, DUST_DOWN);
    // Normal rising/falling decision uses the five-batch moving average.
    const int trimmedLevel = hysteresis(dustTrimUg, dustLevel, DUST_UP, DUST_DOWN);
    // An upward transition must also be present in the newest trimmed batch.
    // This prevents an old spike still present in the 5-batch average from
    // immediately re-triggering after the fast-release path.
    if (filteredLevel > dustLevel && trimmedLevel > dustLevel) {
      dustLevel = min(filteredLevel, trimmedLevel);
      dustReleaseBatches = 0;
    } else if (filteredLevel < dustLevel) {
      dustLevel = filteredLevel;
      dustReleaseBatches = 0;
    } else if (trimmedLevel < dustLevel) {
      // Two successive trimmed batches below the HYS release boundary.
      if (dustReleaseBatches < DUST_RELEASE_BATCHES) ++dustReleaseBatches;
      if (dustReleaseBatches >= DUST_RELEASE_BATCHES) {
        dustLevel = trimmedLevel;
        dustReleaseBatches = 0;
      }
    } else dustReleaseBatches = 0;
    }
  } else { dustLevel = 0; dustReleaseBatches = 0; }
  if (gasValid) {
    if (testThresholdMode) {
      tvocLevel = testAlertLevel(tvoc, tvocLevel, tvocAlertLimit, testTvocRelease());
      eco2Level = testAlertLevel(eco2, eco2Level, eco2AlertLimit, testEco2Release());
    } else {
      tvocLevel = hysteresis(tvoc, tvocLevel, TVOC_UP, TVOC_DOWN);
      eco2Level = hysteresis(eco2, eco2Level, ECO2_UP, ECO2_DOWN);
    }
  } else { tvocLevel = eco2Level = 0; }
  int target = max(dustLevel, max(tvocLevel, eco2Level));
  // AQI is displayed as provided by ENS160; the proposal classifies three measured variables.
  if (!dustControlOK && !gasValid) { level = 0; pendingLevel = -1; pendingSamples = 0; }
  else if (target == level) { pendingLevel = -1; pendingSamples = 0; }
  else if (pendingLevel != target) { pendingLevel = target; pendingAt = now; pendingSamples = 1; }
  else {
    if (pendingSamples < AUTO_UP_SAMPLES) ++pendingSamples;
    const bool increasing = target > level;
    const unsigned long waitMs = increasing ? AUTO_UP_MS : AUTO_DOWN_MS;
    const uint8_t needed = increasing ? AUTO_UP_SAMPLES : AUTO_DOWN_SAMPLES;
    if (pendingSamples >= needed && now - pendingAt >= waitMs) {
      level = target;
      pendingLevel = -1;
      pendingSamples = 0;
    }
  }
  applyFanControl();
  lastSample = millis();
  ++sampleSequence;
  Serial.printf("sample=%lu T=%.1f H=%.1f AQI=%d TVOC=%d eCO2=%d GP2Y=%.3f V base=%.3f V delta=%.3f V dust_est=%.1f ug/m3 raw=%.3f V ADC=%.1f mV pulse=%lu us control=%d level=%d PWM=%d%%\n",
                (unsigned long)sampleSequence,
                temperature, humidity, aqi, tvoc, eco2, dustVoltage,
                dustBaseline, dustDelta, dustEstimateUg, dustRaw, dustAdcMv, dustPulseMaxUs,
                dustControlOK ? 1 : 0, level, fanPercent);
  Serial.printf("GP2Y timing start=%lu..%lu us read_max=%lu us pulse=%lu..%lu us accepted=%d/%d unfiltered=%.3f V\n", (unsigned long)dustSampleMinUs, (unsigned long)dustSampleMaxUs, (unsigned long)dustReadMaxUs, (unsigned long)dustPulseMinUs, dustPulseMaxUs, dustAccepted, dustAttempts, dustUnfiltered);
}

bool sensorFault() {
  return !dustAdcReady || dustBad >= 3 || !ahtOK || ahtBad >= 3 || !ensOK || ensBad >= 3;
}
void tickBuzzer() {
  const unsigned long now = millis();
  // Sensor faults are shown on the dashboard; no recurring error beep.
  const int alarm = effectiveLevel() == 2 ? 2 : 0;
  static int oldAlarm = -1;
  if (alarm != oldAlarm) { oldAlarm = alarm; alarmAt = now; }
  const unsigned long elapsed = now - alarmAt;
  bool on = false;
  if (alarm == 2) on = elapsed % 1200 < 250;
  if (on != buzzerOn) { buzzerOn = on; digitalWrite(PIN_BUZZER, on == BUZZER_ACTIVE_HIGH ? HIGH : LOW); }
}

const char DASHBOARD[] PROGMEM = R"HTML(
<!doctype html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Smart Air Monitor</title>
<style>
:root{font-family:system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;color:#23312e;background:#f5f6f4;font-size:15px;line-height:1.5;--line:#dce2de;--muted:#64716a;--green:#24694e;--red:#a52b24;--amber:#936313}*{box-sizing:border-box}body{margin:0}main{max-width:1050px;margin:auto;padding:30px 22px 46px}header{display:flex;justify-content:space-between;align-items:center;gap:12px;padding-bottom:18px;border-bottom:1px solid var(--line);flex-wrap:wrap}h1{font-size:26px;letter-spacing:-.6px;margin:0;line-height:1.3}h2{font-size:17px;margin:0 0 14px}h3{font-size:15px;margin:0}p{margin:0}small,.muted{font-size:13px;color:var(--muted)}button,select,input{font:inherit}button,select{border:1px solid #cbd5ce;background:white;border-radius:5px;padding:8px 13px;color:#23312e}button{cursor:pointer;font-weight:600}button:hover:not(:disabled){background:#edf3ee}button:disabled,select:disabled,input:disabled{cursor:default;opacity:.65}button.primary,button.active{background:#24694e;border-color:#24694e;color:white}button.primary:hover:not(:disabled),button.active:hover:not(:disabled){background:#1e5841}button.stop{color:var(--red)}[hidden]{display:none!important}.connection{display:flex;gap:7px;align-items:center;font-size:13px;color:var(--green)}.connection.off{color:var(--red)}.dot{width:9px;height:9px;border-radius:50%;background:currentColor;display:inline-block;flex:none}.panel{background:white;border:1px solid var(--line);border-radius:8px;padding:20px;min-width:0}.overview{display:grid;grid-template-columns:1fr 1fr;gap:16px;margin-top:20px}.status{display:flex;align-items:flex-start;gap:14px}.signal{width:18px;height:18px;border-radius:50%;background:#9ca6a0;margin-top:9px;flex:none}.status.good .signal{background:#2f865d}.status.medium .signal{background:#d69b25}.status.high .signal{background:#c33f35}.status .big{font-size:29px;font-weight:650;letter-spacing:-.5px}.status.good .big{color:var(--green)}.status.medium .big{color:var(--amber)}.status.high .big{color:var(--red)}.alarmrow{border-top:1px solid var(--line);margin-top:17px;padding-top:13px;display:flex;justify-content:space-between;gap:10px}.alarm-high{color:var(--red)}.fan-head{display:flex;justify-content:space-between;align-items:center;gap:12px}.fan-number{font-size:30px;line-height:1.1;font-weight:650;font-variant-numeric:tabular-nums}.modes{display:flex;gap:6px;flex-wrap:wrap}.modes button{padding:6px 11px}.range-row{display:flex;align-items:center;gap:12px;margin-top:16px}.range-row input{margin:0;flex:1;min-width:0;accent-color:var(--green)}.range-row b{min-width:46px;text-align:right;font-variant-numeric:tabular-nums}.fan-note{font-size:12px;color:var(--muted);margin-top:6px}.section-title{margin:25px 0 11px;display:flex;align-items:baseline;justify-content:space-between;gap:8px;flex-wrap:wrap}.section-title h2{margin:0}.metrics{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));border:1px solid var(--line);border-radius:8px;background:white;overflow:hidden}.metric{padding:17px 19px;min-width:0;border-right:1px solid var(--line);border-bottom:1px solid var(--line)}.metric:nth-child(3n){border-right:0}.metric:nth-child(n+4){border-bottom:0}.metric-name{font-size:13px;color:var(--muted)}.reading{font-size:27px;font-weight:650;font-variant-numeric:tabular-nums;letter-spacing:-.5px;margin:4px 0 2px}.unit{font-size:13px;font-weight:400;letter-spacing:0;color:var(--muted)}.metric small{display:block;overflow-wrap:anywhere}.lower{display:grid;grid-template-columns:1fr 1fr;gap:16px;margin-top:18px}.controls{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin-top:12px}.controls select{flex:1;min-width:160px}.notice{font-size:13px;margin-top:9px;padding:10px 12px;border-left:3px solid #bd821d;background:#fff7e6;color:#76520c}.test-result{font-size:13px;margin-top:12px;padding:10px 12px;background:#eef4ef;border-radius:4px}.test-result.high{background:#fff0ee;color:var(--red)}.test-result.medium{background:#fff7e6;color:var(--amber)}.text-danger{color:var(--red)}details{margin-top:14px;padding-top:12px;border-top:1px solid var(--line)}summary{cursor:pointer;color:var(--muted);font-size:13px}dl{display:grid;grid-template-columns:1fr auto;gap:7px 10px;font-size:13px;margin:12px 0 0}dt{color:var(--muted)}dd{margin:0;text-align:right;font-variant-numeric:tabular-nums}.footer{margin-top:18px;font-size:12px;color:var(--muted)}
@media(max-width:700px){main{padding:20px 14px 36px}.overview,.lower{grid-template-columns:1fr}.metrics{grid-template-columns:repeat(2,minmax(0,1fr))}.metric:nth-child(n){border-right:1px solid var(--line);border-bottom:1px solid var(--line)}.metric:nth-child(2n){border-right:0}.metric:nth-child(n+5){border-bottom:0}.metric{padding:14px}.panel{padding:16px}h1{font-size:24px}.reading{font-size:25px}}
.dust-chart{margin-top:18px}.chart-head{display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap}.chart-head h2{margin:0}.chart-legend{display:flex;flex-wrap:wrap;gap:7px 16px;margin:12px 0;font-size:12px;color:var(--muted)}.chart-legend span{display:inline-flex;align-items:center;gap:6px}.chart-legend i{width:18px;height:3px;display:inline-block;background:var(--series)}.chart-canvas{display:block;width:100%;height:238px}.chart-foot{display:flex;justify-content:space-between;gap:10px;flex-wrap:wrap;margin-top:7px}.chart-head button{font-size:13px}.chart-canvas:focus{outline:1px solid var(--green)}
.threshold-config{margin-top:18px}.threshold-bar{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap}.threshold-grid{display:grid;grid-template-columns:1.3fr repeat(4,minmax(0,1fr));gap:8px;align-items:center;margin:14px 0}.threshold-grid label{font-size:12px;color:var(--muted)}.threshold-grid input{width:100%;padding:7px 6px;min-width:0;border:1px solid #cbd5ce;border-radius:4px}.threshold-grid .threshold-header{font-size:12px;font-weight:600;color:var(--muted)}.test-flag{font-size:12px;color:#935e10;background:#fff3d8;padding:3px 8px;border-radius:3px}.threshold-actions{display:flex;gap:8px;flex-wrap:wrap;align-items:center}.threshold-note{font-size:12px;color:var(--muted);margin-top:8px}@media(max-width:600px){.threshold-grid{grid-template-columns:1.1fr repeat(4,minmax(0,1fr));gap:4px}.threshold-grid input{padding:5px 2px;font-size:12px}.threshold-grid label{font-size:11px}}
.threshold-simple{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:16px;margin:14px 0}.threshold-simple label{display:block;color:var(--muted);font-size:13px}.threshold-simple input{width:100%;display:block;margin-top:6px;padding:9px 10px;border:1px solid #cbd5ce;border-radius:5px;color:#23312e}@media(max-width:700px){.threshold-simple{grid-template-columns:1fr}}
</style></head><body><main>
<header><div><h1>Smart Air Monitor</h1><p class="muted">Giám sát không khí trong phòng</p></div><div class="connection off" id="connection"><span class="dot"></span><span id="connectionText">Đang kết nối...</span></div></header>
<div class="overview">
<section class="panel"><div class="threshold-bar"><h2>Chất lượng không khí thực</h2><span id="thresholdFlag" class="test-flag" hidden>KIỂM THỬ NGƯỠNG</span></div><div id="status" class="status"><span class="signal"></span><div><div class="big" id="quality">—</div><p class="muted" id="reason">Đợi dữ liệu cảm biến</p></div></div><div class="alarmrow"><span>Còi cảnh báo</span><b id="alarm">—</b></div><div class="notice" id="sensorNotice" hidden></div></section>
<section class="panel"><h2>Quạt thông gió</h2><div class="fan-head"><div><div class="fan-number" id="fan">—</div><small>PWM đặt</small></div><div class="modes"><button id="auto" onclick="chooseMode('AUTO')" disabled>Tự động</button><button id="manual" onclick="chooseMode('MANUAL')" disabled>Thủ công</button></div></div><div class="range-row"><input id="speed" type="range" min="0" max="100" step="10" value="0" disabled aria-label="Mức PWM quạt"><b id="rangeValue">—</b></div><p class="fan-note" id="fanNote">Chờ kết nối ESP32</p></section>
</div>
<div class="section-title"><h2>Số đo cảm biến</h2><span class="muted" id="sample">—</span></div>
<section class="metrics" aria-label="Số đo thực tế">
<div class="metric"><div class="metric-name">Bụi GP2Y · ước tính</div><div class="reading"><span id="dustUg">—</span> <span class="unit">µg/m³</span></div><small id="dustHint" hidden> </small></div>
<div class="metric"><div class="metric-name">TVOC</div><div class="reading"><span id="tvoc">—</span> <span class="unit">ppb</span></div><small>ENS160</small></div>
<div class="metric"><div class="metric-name">eCO₂</div><div class="reading"><span id="eco2">—</span> <span class="unit">ppm</span></div><small>CO₂ tương đương</small></div>
<div class="metric"><div class="metric-name">AQI</div><div class="reading"><span id="aqi">—</span> <span class="unit">/ 5</span></div><small>ENS160 · tham khảo</small></div>
<div class="metric"><div class="metric-name">Nhiệt độ</div><div class="reading"><span id="temp">—</span> <span class="unit">°C</span></div><small>AHT21</small></div>
<div class="metric"><div class="metric-name">Độ ẩm</div><div class="reading"><span id="hum">—</span> <span class="unit">%</span></div><small>AHT21</small></div>
</section>
<section class="panel dust-chart"><div class="chart-head"><h2>Tín hiệu GP2Y trước và sau lọc</h2><button id="clearChart" type="button">Xóa biểu đồ</button></div><div class="chart-legend"><span><i style="--series:#9a6b32"></i>Trước lọc (30 mẫu)</span><span><i style="--series:#3774b8"></i>Sau cắt ngọn (20 mẫu)</span><span><i style="--series:#23825c"></i>Sau trung bình trượt (5 đợt)</span></div><canvas class="chart-canvas" id="dustChart" role="img" aria-label="Biểu đồ điện áp GP2Y theo thời gian"></canvas><div class="chart-foot"><small id="chartStatus">Chờ số đo thực từ ESP32</small><small>100 đợt gần nhất · điện áp Vo (V)</small></div></section>
<div class="lower">
<section class="panel"><h2>Giả lập cảnh báo</h2><div class="controls"><select id="scenario" aria-label="Tình huống giả lập" disabled><option value="1">Không khí bình thường</option><option value="2">Bụi trung bình</option><option value="3" selected>Bụi cao</option><option value="4">TVOC cao</option><option value="5">eCO₂ cao</option></select><button class="primary" id="startDemo" onclick="runDemo()" disabled>Chạy thử</button><button class="stop" id="stopDemo" onclick="stopDemo()" disabled>Dừng</button></div><div id="demoResult" class="test-result" hidden><b id="demoTitle"></b><p id="demoValues"></p><p id="demoTime"></p></div></section>
<section class="panel"><h2>Mốc cảm biến bụi</h2><div class="controls"><button id="setBase" onclick="setBaseline('set')" disabled>Lấy mốc sạch</button><button id="clearBase" onclick="setBaseline('clear')" disabled>Xóa mốc</button></div><details><summary>Thông số GP2Y và ngưỡng thử nghiệm</summary><dl><dt>Chênh lệch điện áp</dt><dd id="dustDelta">—</dd><dt>Bụi từ đợt đo đã cắt ngọn</dt><dd id="dustTrimUg">—</dd><dt>Điện áp đã lọc</dt><dd id="dustV">—</dd><dt>Trước lọc (30 mẫu)</dt><dd id="dustUnfiltered">—</dd><dt>Sau cắt ngọn (20 mẫu)</dt><dd id="dustRaw">—</dd><dt>Điện áp mốc</dt><dd id="dustBase">—</dd><dt>ADC GPIO34</dt><dd id="dustAdc">—</dd><dt>Độ rộng xung LED</dt><dd id="dustPulse">—</dd><dt>Bắt đầu đọc ADC</dt><dd id="dustSampleAt">—</dd><dt>Thời gian đọc ADC tối đa</dt><dd id="dustReadTime">—</dd><dt>Mẫu đạt / tổng xung</dt><dd id="dustAccepted">—</dd></dl><p class="muted" style="margin-top:12px">Bụi là giá trị ƯỚC TÍNH từ độ nhạy điển hình 0,5 V / 100 µg/m³ của GP2Y1010AU0F. Không phải số đo PM2.5/PM10 đã hiệu chuẩn. Điện áp mốc 0,35 V của mạch này thấp hơn điện áp không bụi điển hình 0,9 V trong datasheet; cần đối chiếu phần cứng để tăng độ tin cậy.</p><p class="muted" style="margin-top:10px">Các ngưỡng đang sử dụng được hiển thị trong mục Kiểm thử ngưỡng bên dưới.</p></details></section>
</div>
<section class="panel threshold-config"><div class="threshold-bar"><div><h2>Chỉnh ngưỡng cảnh báo</h2></div><span id="thresholdState" class="test-flag">Ngưỡng mặc định</span></div>
<div class="threshold-simple">
<label for="dustLimit">Bụi GP2Y ước tính (µg/m³)<input id="dustLimit" type="number" min="0.1" max="1000" step="0.1" value="50"></label>
<label for="tvocLimit">TVOC (ppb)<input id="tvocLimit" type="number" min="1" max="65000" step="1" value="660"></label>
<label for="eco2Limit">eCO₂ (ppm)<input id="eco2Limit" type="number" min="1" max="65000" step="1" value="1200"></label>
</div>
<div class="threshold-actions"><button id="applyThresholds" class="primary" onclick="applyThresholdTest()" disabled>Áp dụng ngưỡng</button><button id="restoreThresholds" onclick="restoreThresholds()" disabled>Khôi phục mặc định</button><small id="thresholdCountdown">Chưa bật kiểm thử</small></div>
</section>
<p class="footer">ESP32 · Điều khiển qua Wi-Fi nội bộ</p></main>
<script>
const el=id=>document.getElementById(id);
const scenarios=['','Không khí bình thường','Bụi trung bình','Bụi cao','TVOC cao','eCO₂ cao'];
let online=false,busy=false,polling=false,epoch=0,state=null,dragging=false,thresholdDirty=false;
const thresholdFields=['dustLimit','tvocLimit','eco2Limit'];
thresholdFields.forEach(k=>el(k).addEventListener('input',()=>{thresholdDirty=true}));
function applyThresholdTest(){
  const values={mode:'test'};
  for(const [key,api] of [['dustLimit','dust'],['tvocLimit','tvoc'],['eco2Limit','eco2']]){
    const field=el(key);if(!field.checkValidity()||field.value.trim()===''){alert('Kiểm tra ngưỡng: '+key);return}
    values[api]=field.value.trim();
  }
  action('/api/thresholds',values);
}
function restoreThresholds(){action('/api/thresholds',{mode:'normal'})}
function fmt(v,dec=0,unit=''){return v==null?'—':Number(v).toFixed(dec)+(unit?' '+unit:'')}
function put(id,v,dec=0,unit=''){el(id).textContent=fmt(v,dec,unit)}

// Browser-local rolling history: only unique real sensor batches, never demo input.
let chartPoints=[],chartLastSeq=null,chartLastMs=null,chartGap=false;
const chartSeries=[['before','#9a6b32'],['trimmed','#3774b8'],['filtered','#23825c']];
function drawDustChart(){
 const canvas=el('dustChart'),w=canvas.clientWidth,h=canvas.clientHeight;if(!w||!h)return;
 const dpr=window.devicePixelRatio||1;canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);
 const c=canvas.getContext('2d');if(!c)return;c.scale(dpr,dpr);c.font='11px system-ui';c.fillStyle='#64716a';
 const l=54,r=w-14,t=15,b=h-31,valid=chartPoints.flatMap(p=>chartSeries.map(([k])=>p[k])).filter(Number.isFinite);
 if(!valid.length){c.textAlign='center';c.fillText('Chưa có đủ mẫu GP2Y hợp lệ',w/2,h/2);return;}
 const min=Math.min(...valid),max=Math.max(...valid),pad=Math.max(.005,(max-min)*.12),lo=min-pad,hi=max+pad;
 const t0=chartPoints[0].ms,t1=Math.max(t0+1000,chartPoints[chartPoints.length-1].ms),x=p=>l+(p.ms-t0)/(t1-t0)*(r-l),y=v=>b-(v-lo)/(hi-lo)*(b-t);
 c.strokeStyle='#e4e9e5';c.lineWidth=1;c.textAlign='right';for(let i=0;i<=4;i++){const yy=t+(b-t)*i/4;c.beginPath();c.moveTo(l,yy);c.lineTo(r,yy);c.stroke();c.fillText((hi-(hi-lo)*i/4).toFixed(3),l-7,yy+4);}
 c.textAlign='center';for(let i=0;i<=4;i++){let xx=l+(r-l)*i/4;c.fillText(Math.round((t1-t0)*i/4000)+' s',xx,b+18);}
 for(const [k,color] of chartSeries){c.strokeStyle=color;c.fillStyle=color;c.lineWidth=k==='filtered'?2.3:1.5;c.beginPath();let prev=false;for(const p of chartPoints){if(!Number.isFinite(p[k])){prev=false;continue;}if(!prev||p.gap)c.moveTo(x(p),y(p[k]));else c.lineTo(x(p),y(p[k]));prev=true;}c.stroke();for(const p of chartPoints){if(Number.isFinite(p[k])){c.beginPath();c.arc(x(p),y(p[k]),1.8,0,Math.PI*2);c.fill();}}}
}
function updateDustChart(s){
 if(s.age_ms>=7000)return;
 if(chartLastSeq!==null&&(s.sample_seq<chartLastSeq||s.sample_ms<chartLastMs)){chartPoints=[];chartLastSeq=null;chartGap=false;}
 if(s.sample_seq===chartLastSeq)return;
 const gap=chartGap||(chartLastSeq!==null&&s.sample_seq!==chartLastSeq+1);chartLastSeq=s.sample_seq;chartLastMs=s.sample_ms;chartGap=false;
 const v=k=>s.dust_ok&&Number.isFinite(s[k])?s[k]:null;
 chartPoints.push({ms:s.sample_ms,before:v('dust_unfiltered_v'),trimmed:v('dust_raw_v'),filtered:v('dust_v'),gap});if(chartPoints.length>100)chartPoints.shift();
 el('chartStatus').textContent=chartPoints.length+' đợt · '+(s.dust_ok?'Số đo thực':'Đợt mới không hợp lệ');drawDustChart();
}
el('clearChart').addEventListener('click',()=>{chartPoints=[];el('chartStatus').textContent='Chờ đợt đo mới';drawDustChart();});
window.addEventListener('resize',drawDustChart);

function updateInputs(){const s=state,off=!online||busy;el('auto').disabled=off||!s?.fan_ok;el('manual').disabled=off||!s?.fan_ok;el('speed').disabled=off||!s?.fan_ok||s.fan_mode!=='MANUAL';el('scenario').disabled=off;el('startDemo').disabled=off;el('stopDemo').disabled=off||!s?.demo_case;el('setBase').disabled=off||!s?.dust_ok||!!s?.demo_case;el('clearBase').disabled=off||!s?.dust_calibrated||!!s?.demo_case;el('applyThresholds').disabled=off||!!s?.demo_case;el('restoreThresholds').disabled=off||!s?.threshold_test;el('startDemo').disabled=off||!!s?.threshold_test;el('scenario').disabled=off||!!s?.threshold_test;}
function render(s){state=s;online=true;
if(!thresholdDirty){el('dustLimit').value=s.dust_alert_limit;el('tvocLimit').value=s.tvoc_alert_limit;el('eco2Limit').value=s.eco2_alert_limit}

el('thresholdFlag').hidden=!s.threshold_test;
el('thresholdState').textContent=s.threshold_test?'NGƯỠNG KIỂM THỬ':'Ngưỡng bình thường';
el('thresholdCountdown').textContent=s.threshold_test?'Tự khôi phục sau '+Math.ceil(s.threshold_remaining_ms/1000)+' giây':'Ngưỡng chuẩn đang áp dụng';el('connection').classList.remove('off');el('connectionText').textContent='Đã kết nối';el('sample').textContent='Mẫu #'+s.sample_seq+' · '+Math.floor(s.age_ms/1000)+' giây trước';
const complete=s.dust_control_ok&&s.gas_ok, available=s.dust_control_ok||s.gas_ok;const cls=!available?'':s.level===2?'high':s.level===1?'medium':complete?'good':'';el('status').className='status '+cls;el('quality').textContent=!available?'Thiếu dữ liệu':s.level===2?'Ô nhiễm cao':s.level===1?'Trung bình':complete?'Tốt':'Chưa đủ dữ liệu';el('reason').textContent=!available?'Chờ GP2Y hoặc ENS160':!complete?'Đang đánh giá bằng cảm biến khả dụng':s.level===2?'Có chỉ số vượt ngưỡng cao':s.level===1?'Có chỉ số vượt ngưỡng trung bình':'Các chỉ số dưới ngưỡng cảnh báo';if(s.threshold_test)el('reason').textContent+=' · ĐANG KIỂM THỬ NGƯỠNG';
const warning=[];if(s.sensor_fault)warning.push('Kiểm tra '+s.faults.trim());if(s.dust_warning)warning.push(s.dust_calibrated?'Kiểm tra lại mốc GP2Y':'GP2Y chưa có mốc');el('sensorNotice').hidden=!warning.length;el('sensorNotice').textContent=warning.join(' · ');
const alarmOn=s.alarm==='HIGH';el('alarm').textContent=alarmOn?(s.demo_case&&s.level!==2?'Đang thử còi':'Đang cảnh báo'):'Tắt';el('alarm').className=alarmOn?'alarm-high':'';
const pwm=s.fan_ok?s.fan_percent+'%':'—';el('fan').textContent=pwm;el('rangeValue').textContent=pwm;const manual=s.fan_mode==='MANUAL';if(!dragging||!manual)el('speed').value=s.fan_percent;el('auto').classList.toggle('active',!manual);el('manual').classList.toggle('active',manual);el('fanNote').textContent=!s.fan_ok?'PWM chưa khởi tạo':s.kick?'Đang khởi động quạt':dragging?'Thả thanh trượt để áp dụng':s.demo_case&&!manual?'Tự động · đang thử nghiệm':manual?'Thả thanh trượt để áp dụng':'Tự động theo mức cảnh báo';
put('dustDelta',s.dust_delta_v,3,'V');put('dustUg',s.dust_ug_m3,1);put('dustTrimUg',s.dust_trim_ug_m3,1,'µg/m³');el('dustHint').textContent=!s.dust_ok?(!s.dust_adc_ready?'ADC chưa khởi tạo':'Mẫu không đạt điều kiện đo'):!s.dust_calibrated?'Chưa lấy mốc':!s.dust_control_ok?'Cần kiểm tra mốc':'Ước tính theo datasheet · chưa hiệu chuẩn';put('tvoc',s.tvoc);put('eco2',s.eco2);put('aqi',s.aqi);put('temp',s.temperature,1);put('hum',s.humidity,1);put('dustV',s.dust_v,3,'V');put('dustRaw',s.dust_raw_v,3,'V');put('dustBase',s.dust_base_v,3,'V');put('dustAdc',s.dust_adc_mv,1,'mV');put('dustUnfiltered',s.dust_unfiltered_v,4,'V');el('dustPulse').textContent=s.dust_attempts?s.dust_pulse_min_us+'–'+s.dust_pulse_us+' µs':'—';el('dustSampleAt').textContent=s.dust_attempts?s.dust_sample_min_us+'–'+s.dust_sample_max_us+' µs':'—';put('dustReadTime',s.dust_read_max_us,0,'µs');el('dustAccepted').textContent=s.dust_accepted+'/'+s.dust_attempts;updateDustChart(s);
el('demoResult').hidden=!s.demo_case;if(s.demo_case){el('demoResult').className='test-result '+(s.demo_level===2?'high':s.demo_level===1?'medium':'');el('demoTitle').textContent='Đang giả lập: '+scenarios[s.demo_case];el('demoValues').textContent='Bụi ước tính '+fmt(s.demo_dust,0,'µg/m³')+' · TVOC '+fmt(s.demo_tvoc,0,'ppb')+' · eCO₂ '+fmt(s.demo_eco2,0,'ppm');el('demoTime').textContent='Còn '+Math.ceil(s.demo_remaining_ms/1000)+' giây · Mức thử: '+['Tốt','Trung bình','Cao'][s.demo_level];}updateInputs();}
function disconnected(){chartGap=true;el('chartStatus').textContent='Mất kết nối · giữ các mẫu đã nhận';online=false;dragging=false;el('connection').classList.add('off');el('connectionText').textContent='Mất kết nối';el('status').className='status';el('quality').textContent='—';el('reason').textContent='Kiểm tra Wi-Fi ESP32';el('fan').textContent=el('rangeValue').textContent=el('alarm').textContent='—';el('fanNote').textContent='Chờ kết nối';el('sample').textContent='Dữ liệu chưa cập nhật';el('demoResult').hidden=true;['dustUg','dustTrimUg','dustDelta','tvoc','eco2','aqi','temp','hum','dustV','dustRaw','dustBase','dustAdc','dustPulse','dustUnfiltered','dustSampleAt','dustReadTime','dustAccepted'].forEach(id=>el(id).textContent='—');el('dustHint').textContent='Chưa có dữ liệu';updateInputs();}
async function request(path,options={}){const controller=new AbortController();const timeout=setTimeout(()=>controller.abort(),6000);try{const r=await fetch(path,{...options,signal:controller.signal,cache:'no-store'});if(!r.ok)throw Error(await r.text());return await r.json();}finally{clearTimeout(timeout)}}
async function refresh(){if(busy||polling)return;const token=epoch;polling=true;try{const s=await request('/api/status');if(token===epoch&&!busy)render(s)}catch(e){if(token===epoch&&!busy)disconnected()}finally{polling=false}}
async function action(path,body){if(!online||busy)return;busy=true;++epoch;dragging=false;updateInputs();try{await request(path,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(body)});if(path==='/api/thresholds')thresholdDirty=false;render(await request('/api/status'))}catch(e){alert('Không thực hiện được: '+e.message);try{render(await request('/api/status'))}catch(err){disconnected()}}finally{busy=false;updateInputs()}}
function chooseMode(mode){if(!state||state.fan_mode===mode)return;action('/api/fan',{mode,speed:state.fan_percent})}
el('speed').addEventListener('input',()=>{dragging=true;el('fanNote').textContent='Thả thanh trượt để áp dụng'});
el('speed').addEventListener('change',()=>{dragging=false;if(state?.fan_mode==='MANUAL')action('/api/fan',{mode:'MANUAL',speed:el('speed').value})});
el('speed').addEventListener('pointercancel',()=>{dragging=false;if(state)render(state)});
function runDemo(){action('/api/demo',{scenario:el('scenario').value})}function stopDemo(){action('/api/demo',{scenario:'0'})}function setBaseline(a){action('/api/dust-baseline',{action:a})}
refresh();setInterval(refresh,1000);
</script></body></html>
)HTML";

String num(float x, unsigned int digits) { return isfinite(x) ? String(x, digits) : String("null"); }
void statusAPI() {
  tickDemo();
  tickThresholdTest();
  const unsigned long age = millis() - lastSample;
  const bool dustFresh = dustValid && age < 7000, gasFresh = gasValid && age < 7000;
  const bool dustControlFresh = dustControlOK && age < 7000;
  const bool ahtFresh = ahtValid && age < 7000;
  String faults;
  if (dustBad >= 3 || !dustAdcReady) faults += "GP2Y ";
  if (!ahtOK || ahtBad >= 3) faults += "AHT21 ";
  if (!ensOK || ensBad >= 3) faults += "ENS160 ";
  const String alarm = effectiveLevel() == 2 ? "HIGH" : "OFF";
  String out = "{";
  out += "\"sample_ms\":" + String(lastSample) + ",\"age_ms\":" + String(age) + ",\"sample_seq\":" + String(sampleSequence) + ",\"level\":" + String(level);
  out += ",\"threshold_test\":" + String(testThresholdMode ? "true" : "false");
  out += ",\"threshold_remaining_ms\":" + String(testThresholdMode ? TEST_THRESH_DURATION_MS - (millis()-testThresholdStarted) : 0UL);
  out += ",\"dust_alert_limit\":" + num(dustAlertLimit,2) + ",\"tvoc_alert_limit\":" + String(tvocAlertLimit) + ",\"eco2_alert_limit\":" + String(eco2AlertLimit);
  out += ",\"du0\":" + num(DUST_UP[0],2) + ",\"du1\":" + num(DUST_UP[1],2);
  out += ",\"dd0\":" + num(DUST_DOWN[0],2) + ",\"dd1\":" + num(DUST_DOWN[1],2);
  out += ",\"tu0\":" + String(TVOC_UP[0]) + ",\"tu1\":" + String(TVOC_UP[1]);
  out += ",\"td0\":" + String(TVOC_DOWN[0]) + ",\"td1\":" + String(TVOC_DOWN[1]);
  out += ",\"eu0\":" + String(ECO2_UP[0]) + ",\"eu1\":" + String(ECO2_UP[1]);
  out += ",\"ed0\":" + String(ECO2_DOWN[0]) + ",\"ed1\":" + String(ECO2_DOWN[1]);
  out += ",\"dust_ok\":" + String(dustFresh ? "true" : "false") + ",\"gas_ok\":" + String(gasFresh ? "true" : "false");
  out += ",\"dust_control_ok\":" + String(dustControlFresh ? "true" : "false") + ",\"dust_warning\":" + String(dustFresh && !dustControlFresh ? "true" : "false");
  out += ",\"dust_v\":" + (dustFresh ? num(dustVoltage, 4) : "null") + ",\"dust_raw_v\":" + num(dustRaw, 4);
  out += ",\"dust_base_v\":" + num(dustBaseline, 3) + ",\"dust_delta_v\":" + (dustFresh ? num(dustDelta, 3) : "null");
  out += ",\"dust_ug_m3\":" + (dustControlFresh ? num(dustEstimateUg, 1) : "null");
  out += ",\"dust_trim_ug_m3\":" + (dustControlFresh ? num(dustTrimUg, 1) : "null");
  out += ",\"dust_calibrated\":" + String(isfinite(dustBaseline) ? "true" : "false");
  out += ",\"dust_adc_mv\":" + num(dustAdcMv, 1) + ",\"dust_pulse_us\":" + String(dustPulseMaxUs);
  out += ",\"dust_unfiltered_v\":" + (dustFresh ? num(dustUnfiltered, 4) : "null");
  out += ",\"dust_accepted\":" + String(dustAccepted) + ",\"dust_attempts\":" + String(dustAttempts);
  out += ",\"dust_sample_min_us\":" + String(dustSampleMinUs) + ",\"dust_sample_max_us\":" + String(dustSampleMaxUs);
  out += ",\"dust_pulse_min_us\":" + String(dustPulseMinUs) + ",\"dust_read_max_us\":" + String(dustReadMaxUs);
  out += ",\"dust_adc_ready\":" + String(dustAdcReady ? "true" : "false");
  out += ",\"aqi\":" + (gasFresh ? String(aqi) : "null") + ",\"tvoc\":" + (gasFresh ? String(tvoc) : "null") + ",\"eco2\":" + (gasFresh ? String(eco2) : "null");
  out += ",\"temperature\":" + (ahtFresh ? num(temperature, 1) : "null") + ",\"humidity\":" + (ahtFresh ? num(humidity, 1) : "null");
  out += ",\"fan_mode\":\"" + String(fanAuto ? "AUTO" : "MANUAL") + "\",\"fan_percent\":" + String(fanPercent);
  out += ",\"fan_ok\":" + String(fanOK ? "true" : "false");
  out += ",\"fan_output_percent\":" + String(actualPercent) + ",\"manual_percent\":" + String(manualPercent) + ",\"kick\":" + String(kickActive ? "true" : "false");
  const unsigned long remaining = demoRemaining();
  const int activeCase = remaining ? demoCase : 0;
  out += ",\"demo_case\":" + String(activeCase) + ",\"demo_remaining_ms\":" + String(remaining) + ",\"demo_level\":" + String(demoLevel());
  if (activeCase) {
    const DemoInput &d = DEMO_INPUTS[activeCase - 1];
    out += ",\"demo_dust\":" + num(d.dust, 2) + ",\"demo_tvoc\":" + String(d.tvoc) + ",\"demo_eco2\":" + String(d.eco2);
  }
  out += ",\"sensor_fault\":" + String(sensorFault() ? "true" : "false") + ",\"faults\":\"" + faults + "\",\"alarm\":\"" + alarm + "\"}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", out);
}

void dustBaselineAPI() {
  if (demoRemaining()) { server.send(409, "text/plain", "Dung thu nghiem truoc khi doi moc GP2Y"); return; }
  if (!server.hasArg("action") || (server.arg("action") != "set" && server.arg("action") != "clear")) {
    server.send(400, "text/plain", "Invalid baseline action"); return;
  }
  if (!preferencesOK) { server.send(503, "text/plain", "Khong luu duoc moc GP2Y"); return; }
  if (server.hasArg("action") && server.arg("action") == "clear") {
    if (isfinite(dustBaseline) && !preferences.remove(DUST_BASE_KEY)) {
      server.send(503, "text/plain", "Khong xoa duoc moc GP2Y"); return;
    }
    dustBaseline = dustDelta = NAN;
    dustControlOK = false;
    dustEstimateUg = dustTrimUg = NAN;
    dustReleaseBatches = 0;
    dustLevel = 0;
    level = gasValid ? max(tvocLevel, eco2Level) : 0;
    pendingLevel = -1; pendingSamples = 0;
    applyFanControl();
    server.send(200, "application/json", "{\"ok\":true}");
    return;
  }
  if (!dustValid || dustCount < 5 || millis() - lastSample > 7000) {
    server.send(409, "text/plain", "Cho 5 mau GP2Y hop le truoc khi lay moc"); return;
  }
  float low = dustHistory[0], high = dustHistory[0];
  for (uint8_t i = 1; i < 5; ++i) { low = min(low, dustHistory[i]); high = max(high, dustHistory[i]); }
  if (high - low > 0.12f) {
    server.send(409, "text/plain", "Dien ap dang dao dong, cho on dinh roi thu lai"); return;
  }
  if (preferences.putFloat(DUST_BASE_KEY, dustVoltage) != sizeof(float)) {
    server.send(503, "text/plain", "Luu moc GP2Y that bai"); return;
  }
  dustBaseline = dustVoltage;
  dustDelta = 0.0f;
  dustEstimateUg = dustTrimUg = 0.0f;
  dustControlOK = true;
  dustReleaseBatches = 0;
  dustLevel = 0;
  level = gasValid ? max(tvocLevel, eco2Level) : 0;
  pendingLevel = -1; pendingSamples = 0;
  applyFanControl();
  server.send(200, "application/json", "{\"ok\":true}");
}

void fanAPI() {
  if (!fanOK) { server.send(503, "text/plain", "PWM fan unavailable"); return; }
  if (!server.hasArg("mode") || !server.hasArg("speed")) { server.send(400, "text/plain", "Missing mode/speed"); return; }
  const String mode = server.arg("mode"), speed = server.arg("speed");
  if (mode != "AUTO" && mode != "MANUAL") { server.send(400, "text/plain", "Invalid mode"); return; }
  if (!speed.length() || speed.length() > 3) { server.send(400, "text/plain", "Invalid speed"); return; }
  for (unsigned int i = 0; i < speed.length(); ++i)
    if (!isDigit(speed[i])) { server.send(400, "text/plain", "Invalid speed"); return; }
  int pct = speed.toInt();
  if (pct > 100) { server.send(400, "text/plain", "Speed > 100"); return; }
  fanAuto = mode == "AUTO";
  if (!fanAuto) manualPercent = pct;
  applyFanControl();
  server.send(200, "application/json", "{\"ok\":true}");
}

void demoAPI() {
  if (testThresholdMode) { server.send(409,"text/plain","Khoi phuc nguong binh thuong truoc khi gia lap"); return; }
  if (!server.hasArg("scenario")) { server.send(400, "text/plain", "Missing scenario"); return; }
  const String choice = server.arg("scenario");
  if (choice.length() != 1 || choice[0] < '0' || choice[0] > '5') {
    server.send(400, "text/plain", "Invalid scenario"); return;
  }
  demoCase = choice[0] - '0';
  demoStarted = millis();
  // The demo tests threshold classification and real outputs immediately.
  // Live measurements keep their own filtering/confirmation state.
  applyFanControl();
  tickBuzzer();
  Serial.printf("DEMO case=%d level=%d duration=%lu ms\n", (int)demoCase, demoLevel(), demoCase ? DEMO_DURATION_MS : 0UL);
  server.send(200, "application/json", "{\"ok\":true}");
}

void setup() {
  Serial.begin(115200);
  digitalWrite(PIN_BUZZER, BUZZER_ACTIVE_HIGH ? LOW : HIGH);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_DUST_LED, OUTPUT); digitalWrite(PIN_DUST_LED, LOW);
  pinMode(PIN_FAN, OUTPUT); digitalWrite(PIN_FAN, LOW);
  fanOK = ledcAttach(PIN_FAN, 1000, 8); // Arduino-ESP32 core 3.x
  if (fanOK) outputFan(0);
  dustAdcReady = initDustADC();
  Serial.printf("GP2Y ADC: %s\n", dustAdcReady ? "OK" : "INIT ERROR");
  Wire.begin(PIN_SDA, PIN_SCL);
  delay(300);
  ahtOK = aht.begin();
  ensOK = ens160.begin() && ens160.available() && ens160.setMode(ENS160_OPMODE_STD);
  preferencesOK = preferences.begin("smartair", false);
  if (preferencesOK) {
    const float savedBaseline = preferences.getFloat(DUST_BASE_KEY, NAN);
    if (isfinite(savedBaseline) && savedBaseline > 0.03f && savedBaseline < 6.0f)
      dustBaseline = savedBaseline;
  }
  bootAt = millis();
  WiFi.mode(WIFI_AP_STA);
  if (!WiFi.softAP(AP_NAME, AP_PASSWORD)) Serial.println("AP could not start");
  if (strlen(WIFI_SSID)) { WiFi.begin(WIFI_SSID, WIFI_PASSWORD); lastWifiTry = millis(); }
  server.on("/", HTTP_GET, [] { server.sendHeader("Cache-Control", "no-store"); server.send_P(200, "text/html; charset=utf-8", DASHBOARD); });
  server.on("/api/status", HTTP_GET, statusAPI);
  server.on("/api/fan", HTTP_POST, fanAPI);
  server.on("/api/dust-baseline", HTTP_POST, dustBaselineAPI);
  server.on("/api/demo", HTTP_POST, demoAPI);
  server.on("/api/thresholds", HTTP_POST, thresholdsAPI);
  server.onNotFound([] { server.send(404, "text/plain", "Not found"); });
  server.begin();
  Serial.printf("Smart Air Monitor | AP: %s | IP: %s\n", AP_NAME, WiFi.softAPIP().toString().c_str());
  Serial.printf("AHT21=%s ENS160=%s FAN=%s\n", ahtOK ? "OK" : "ERROR", ensOK ? "OK" : "ERROR", fanOK ? "OK" : "ERROR");
  sampleSensors();
}

void loop() {
  static bool lastStaConnected = false;
  bool staConnected = WiFi.status() == WL_CONNECTED;
  if (staConnected && !lastStaConnected)
    Serial.printf("Router Wi-Fi IP: %s\n", WiFi.localIP().toString().c_str());
  lastStaConnected = staConnected;
  tickDemo();
  tickThresholdTest();
  server.handleClient();
  tickFan();
  tickBuzzer();
  if (millis() - lastSample >= SAMPLE_INTERVAL_MS) sampleSensors();
  if (strlen(WIFI_SSID) && WiFi.status() != WL_CONNECTED && millis() - lastWifiTry >= 15000) {
    lastWifiTry = millis(); WiFi.reconnect();
  }
  delay(2);
}
