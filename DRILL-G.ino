/*
  DrillGuard v3  -  GLYPH C3 (ESP32-C3), MPU-6050/6500, SSD1306 OLED, WS2812 ring

  Simple OLED: 3 pages, big text, 3 lines per page.
    Page 1 MAIN       L/R tilt, F/B tilt, bit health
    Page 2 BIT        state (GOOD/WORN/REPLACE), health %, holes drilled
    Page 3 VIBRATION  vibration vs normal (ratio + bar + status)
  The ring shows the live tilt (floater), so there is no level page on the OLED.

  BUTTONS (normally-open push buttons, one leg to the GPIO, the other to GND;
           internal pull-ups are used)
    CYCLE short press : next page
    CYCLE long press  : back to MAIN
    CAL   short press : set level reference (saved to flash)
    CAL   long  press : new bit (health 100 %, holes 0, saved to flash)
  A tilt alert overrides any page. After 15 s on another page the OLED returns to MAIN.
*/

#include <Wire.h>
#include <math.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_NeoPixel.h>

// ---------- Pins (MATCH THESE TO YOUR PCB) ----------
const int PIN_SDA        = 4;
const int PIN_SCL        = 5;
const int PIN_RING_DIN   = 1;
const int PIN_CAL_BTN    = 9;    // GPIO9 is the BOOT pin on most C3 boards: do not hold it while powering up
const int PIN_CYCLE_BTN  = 3;    // set to the GPIO your SW2_CYCLE net uses

// ---------- Buttons ----------
const uint32_t DEBOUNCE_MS      = 30;
const uint32_t LONG_PRESS_MS    = 1500;    // CAL long press = new bit
const uint32_t CYC_LONG_MS      = 1000;    // CYCLE long press = MAIN
const uint32_t PAGE_TIMEOUT_MS  = 15000;   // auto-return to MAIN

// ---------- Ring layout (measured) ----------
const int     LED_COUNT       = 16;
const int     ANCHOR_IDX      = 16;      // physical top on your ring (shifted 180 deg from 4)
const int     RING_OFFSET_IDX = 0;       // extra fine-tune shift if needed
const int     RING_CCW        = 1;       // 1 = mirror step around ANCHOR_IDX, 0 = clockwise
const uint8_t RING_BRIGHTNESS = 40;

// ---------- Tilt ----------
const float TILT_ALARM_DEG = 25.0f;   // alarm only while motor is ON
const float TILT_SCALE_DEG = 25.0f;   // floater sweep sensitivity (smaller = more sensitive)
const int   SIDE_SIGN  = 1;           // flip to -1 if floater moves the wrong way left/right
const int   FRONT_SIGN = 1;           // flip to -1 if floater moves the wrong way up/down

// ---------- Motor / vibration ----------
const float    MOTOR_ON_RMS      = 0.50f;   // m/s^2, TUNE from serial output
const uint32_t MOTOR_OFF_HOLD_MS = 1000;
const uint32_t BASELINE_MS       = 2000;    // first 2 s of each run sets the baseline
const float    WORN_RATIO        = 1.3f;    // vib above 1.3x baseline starts costing health
const float    FAULT_RATIO       = 3.0f;    // 3x baseline = max health drain
const uint32_t MIN_HOLE_MS       = 2000;    // a run shorter than this is not counted as a hole

// ---------- MPU ----------
const uint8_t OLED_ADDR = 0x3C;
const float LSB_PER_G   = 8192.0f;   // +/-4 g
const float G_MS2       = 9.80665f;

// Default neutral (raw), used until you press CAL for the first time
const float NEUTRAL_AX = 474.0f;
const float NEUTRAL_AY = 16298.0f;
const float NEUTRAL_AZ = 1211.0f;

const float TILT_WARN_DEG = 20.0f;    // floater goes red above this (any time)
const float TILT_HYST_DEG = 2.0f;     // stops flicker right at the threshold
bool tiltWarn = false;

// ---------- Types (declared before functions for Arduino prototypes) ----------
enum Page : uint8_t { PAGE_MAIN, PAGE_BIT, PAGE_VIB, PAGE_COUNT };
enum BtnEvent : uint8_t { BTN_NONE, BTN_SHORT, BTN_LONG };

struct Button {
  int pin;
  bool stable;
  bool lastRead;
  uint32_t changedMs;
  uint32_t downMs;
  bool longFired;
};

int      currentPage = PAGE_MAIN;
uint32_t pageActivityMs = 0;

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
Adafruit_NeoPixel ring(LED_COUNT, PIN_RING_DIN, NEO_GRB + NEO_KHZ800);
Preferences prefs;

uint8_t mpuAddr = 0x68;
bool oledOk = false, mpuOk = false;

float sideZeroDeg = 0, frontZeroDeg = 0;
float sideDeg = 0, frontDeg = 0;          // + right, + front
float axf = 0, ayf = 0, azf = 0;          // filtered accel for angles
bool  filtInit = false;

float    gravityEst = G_MS2;
float    vibSqSum = 0;
uint32_t vibSamples = 0;
float    vibRms = 0;

bool     motorOn = false;
uint32_t lastAboveMs = 0, runStartMs = 0;
float    baseSum = 0;
int      baseCount = 0;
float    baseline = 0;
float    wearRatio = 0;                   // vibration now / baseline (0 = not measured yet)

float    bitHealth = 100.0f;
uint32_t runCount = 0;                    // holes drilled with this bit (saved)
bool     tiltAlert = false;
int      failCount = 0;

// ---------- Toast (short pop-up message) ----------
char     toastMsg[24] = "";
uint32_t toastUntil = 0;
void showToast(const char *msg) {
  strncpy(toastMsg, msg, sizeof(toastMsg) - 1);
  toastMsg[sizeof(toastMsg) - 1] = 0;
  toastUntil = millis() + 1500;
}

uint32_t lastSampleMs = 0, lastUiMs = 0, lastSerialMs = 0;

// ---------- Buttons ----------
Button calBtn   = {PIN_CAL_BTN,   HIGH, HIGH, 0, 0, false};
Button cycleBtn = {PIN_CYCLE_BTN, HIGH, HIGH, 0, 0, false};

BtnEvent pollButton(Button &b, uint32_t now, uint32_t longMs);

BtnEvent pollButton(Button &b, uint32_t now, uint32_t longMs) {
  bool r = digitalRead(b.pin);
  if (r != b.lastRead) { b.lastRead = r; b.changedMs = now; }
  if ((now - b.changedMs) > DEBOUNCE_MS && r != b.stable) {
    b.stable = r;
    if (r == LOW) {
      b.downMs = now;
      b.longFired = false;
    } else if (!b.longFired) {
      return BTN_SHORT;                    // released before the long-press time
    }
  }
  if (b.stable == LOW && !b.longFired && (now - b.downMs) >= longMs) {
    b.longFired = true;
    return BTN_LONG;
  }
  return BTN_NONE;
}

// ---------- MPU access ----------
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool initMpu() {
  const uint8_t addrs[] = {0x68, 0x69};
  for (uint8_t i = 0; i < 2; i++) {
    mpuAddr = addrs[i];
    uint8_t id = 0;
    if (!readRegs(0x75, &id, 1)) continue;
    if (id != 0x70 && id != 0x68 && id != 0x71) continue;

    writeReg(0x6B, 0x80);  delay(100);
    bool ok = writeReg(0x6B, 0x01);  delay(50);
    ok &= writeReg(0x1C, 0x08);   // +/-4 g
    ok &= writeReg(0x1A, 0x01);   // DLPF ~184 Hz
    ok &= writeReg(0x1D, 0x01);   // accel DLPF ~184 Hz (MPU-6500)
    delay(100);
    return ok;
  }
  return false;
}

bool readAccelRaw(float &ax, float &ay, float &az) {
  uint8_t b[6];
  if (!readRegs(0x3B, b, 6)) return false;
  ax = (int16_t)((b[0] << 8) | b[1]);
  ay = (int16_t)((b[2] << 8) | b[3]);
  az = (int16_t)((b[4] << 8) | b[5]);
  return true;
}

float sideFrom(float ax, float ay, float az) {
  return atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI;
}
float frontFrom(float ax, float ay, float az) {
  return atan2(az, sqrt(ax * ax + ay * ay)) * 180.0f / PI;
}

// ---------- Calibration and new bit ----------
void calibrateLevel() {
  if (!mpuOk || !filtInit) { showToast("NO SENSOR"); return; }
  sideZeroDeg  = sideFrom(axf, ayf, azf);
  frontZeroDeg = frontFrom(axf, ayf, azf);
  prefs.putFloat("sideZero", sideZeroDeg);
  prefs.putFloat("frontZero", frontZeroDeg);
  showToast("REFERENCE SET");
}

void newBit() {
  bitHealth = 100.0f;
  runCount = 0;
  prefs.putFloat("health", bitHealth);
  prefs.putUInt("runs", runCount);
  showToast("NEW BIT");
}

// ---------- Health / motor logic ----------
void onVibWindow(uint32_t now) {
  // Motor ON/OFF with hold time
  if (vibRms > MOTOR_ON_RMS) {
    lastAboveMs = now;
    if (!motorOn) {
      motorOn = true;
      runStartMs = now;
      baseSum = 0; baseCount = 0; baseline = 0;
      wearRatio = 0;
    }
  } else if (motorOn && (now - lastAboveMs > MOTOR_OFF_HOLD_MS)) {
    motorOn = false;
    wearRatio = 0;
    if ((lastAboveMs - runStartMs) > MIN_HOLE_MS) {
      runCount++;
      prefs.putUInt("runs", runCount);
    }
    prefs.putFloat("health", bitHealth);   // save when drilling stops (not continuously)
  }

  if (!motorOn) return;               // health holds its last value when not drilling

  if (now - runStartMs < BASELINE_MS) {
    if (now - runStartMs > 500) {     // skip spin-up
      baseSum += vibRms; baseCount++;
      if (baseCount > 0) baseline = baseSum / baseCount;
    }
    return;
  }
  if (baseline <= 0.01f) return;

  float ratio = vibRms / baseline;
  wearRatio = ratio;
  if (ratio > WORN_RATIO) {
    float excess = (ratio - WORN_RATIO) / (FAULT_RATIO - WORN_RATIO);
    excess = constrain(excess, 0.0f, 1.0f);
    bitHealth -= 0.2f + excess * 2.0f;   // per 0.5 s window
    if (bitHealth < 0) bitHealth = 0;
  }
}

void sampleMpu(uint32_t now) {
  if (!mpuOk) return;
  float rx, ry, rz;
  if (!readAccelRaw(rx, ry, rz)) {
    if (++failCount >= 100) mpuOk = false;
    return;
  }
  failCount = 0;

  // Smoothed accel for angles
  if (!filtInit) { axf = rx; ayf = ry; azf = rz; filtInit = true; }
  axf += 0.1f * (rx - axf);
  ayf += 0.1f * (ry - ayf);
  azf += 0.1f * (rz - azf);
  sideDeg  = sideFrom(axf, ayf, azf)  - sideZeroDeg;
  frontDeg = frontFrom(axf, ayf, azf) - frontZeroDeg;
  tiltAlert = motorOn && (fabs(sideDeg) > TILT_ALARM_DEG || fabs(frontDeg) > TILT_ALARM_DEG);

  float worst = max(fabs(sideDeg), fabs(frontDeg));
  if (worst > TILT_WARN_DEG) tiltWarn = true;
  else if (worst < TILT_WARN_DEG - TILT_HYST_DEG) tiltWarn = false;

  // Vibration from raw magnitude
  float k = G_MS2 / LSB_PER_G;
  float mag = sqrt(rx * rx + ry * ry + rz * rz) * k;
  gravityEst = 0.98f * gravityEst + 0.02f * mag;
  float dyn = mag - gravityEst;
  vibSqSum += dyn * dyn;
  if (++vibSamples >= 100) {          // 100 samples at 200 Hz = 0.5 s
    vibRms = sqrt(vibSqSum / vibSamples);
    vibSqSum = 0; vibSamples = 0;
    onVibWindow(now);
  }
}

// ---------- Ring ----------
int ringIdx(int idx) {
  return ((idx + RING_OFFSET_IDX) % LED_COUNT + LED_COUNT) % LED_COUNT;
}

int floaterIndex() {
  float sx = SIDE_SIGN * sideDeg;
  float sy = -TILT_SCALE_DEG + FRONT_SIGN * frontDeg;
  float angDeg = atan2(sx, sy) * 180.0f / PI;    // 0 = top, level = 180 (opposite ANCHOR_IDX)
  int step = (int)lroundf(angDeg / 22.5f);
  if (RING_CCW) step = -step;
  return ((ANCHOR_IDX + step) % LED_COUNT + LED_COUNT) % LED_COUNT;
}

void healthColor(uint8_t &r, uint8_t &g, uint8_t &b) {
  if (bitHealth > 60)      { r = 0;   g = 255; b = 0; }
  else if (bitHealth > 25) { r = 255; g = 160; b = 0; }
  else                     { r = 255; g = 0;   b = 0; }
}

void updateRing() {
  int anchorPx = ringIdx(ANCHOR_IDX);
  if (!mpuOk) {                       // sensor fault: dim blue anchor only
    ring.clear();
    ring.setPixelColor(anchorPx, ring.Color(0, 0, 80));
    ring.show();
    return;
  }
  if (tiltAlert) {                    // magenta flash on all LEDs, distinct from any health colour
    bool on = (millis() / 125) % 2;
    ring.fill(on ? ring.Color(255, 0, 255) : 0);
    ring.show();
    return;
  }
  uint8_t r, g, b;
  healthColor(r, g, b);
  int floatPx = ringIdx(floaterIndex());
  ring.clear();
  ring.setPixelColor(anchorPx, ring.Color(r / 5, g / 5, b / 5));   // dim anchor, health colour
  if (tiltWarn) ring.setPixelColor(floatPx, ring.Color(255, 0, 0));   // floater red
  else          ring.setPixelColor(floatPx, ring.Color(r, g, b));
  ring.show();
}

// ---------- OLED helpers ----------
const char *healthText() {
  if (bitHealth > 60) return "GOOD";
  if (bitHealth > 25) return "WORN";
  return "REPLACE";
}

// small page dots at the bottom: current page = bigger dot
void drawDots() {
  const int spacing = 10;
  int x0 = (128 - (PAGE_COUNT - 1) * spacing) / 2;
  for (int i = 0; i < PAGE_COUNT; i++) {
    oled.fillCircle(x0 + i * spacing, 61, (i == currentPage) ? 2 : 1, SSD1306_WHITE);
  }
}

// ---------- OLED pages (text size 2: about 10 characters per line) ----------
void pageMain() {
  oled.setTextSize(2);
  if (!mpuOk) {
    oled.setCursor(0, 8);  oled.print("SENSOR");
    oled.setCursor(0, 28); oled.print("ERROR");
    return;
  }
  char s = sideDeg > 3 ? 'R' : sideDeg < -3 ? 'L' : '-';
  char f = frontDeg > 3 ? 'F' : frontDeg < -3 ? 'B' : '-';
  oled.setCursor(0, 0);  oled.printf("L/R %c%4.1f", s, fabs(sideDeg));
  oled.setCursor(0, 20); oled.printf("F/B %c%4.1f", f, fabs(frontDeg));
  oled.setCursor(0, 40); oled.printf("Bit %3d%%", (int)bitHealth);
}

void pageBit() {
  oled.setTextSize(2);
  oled.setCursor(0, 0);  oled.print(healthText());
  oled.setCursor(0, 20); oled.printf("%d%%", (int)bitHealth);
  oled.setCursor(0, 40); oled.printf("Holes %lu", (unsigned long)min(runCount, (uint32_t)9999));
}

void pageVib() {
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  if (!motorOn)            oled.print("Vib  --");
  else if (wearRatio <= 0) oled.print("Vib  ...");
  else                     oled.printf("Vib x%.1f", wearRatio);

  // bar: full width = FAULT_RATIO, tick marks at normal (x1.0) and worn limit
  const int bx = 0, by = 20, bw = 127, bh = 12;
  oled.drawRect(bx, by, bw, bh, SSD1306_WHITE);
  if (motorOn && wearRatio > 0) {
    int w = (int)(constrain(wearRatio / FAULT_RATIO, 0.0f, 1.0f) * (bw - 2));
    if (w > 0) oled.fillRect(bx + 1, by + 1, w, bh - 2, SSD1306_WHITE);
  }
  int tickWorn = bx + (int)(WORN_RATIO / FAULT_RATIO * bw);
  oled.drawFastVLine(tickWorn, by + bh, 3, SSD1306_WHITE);

  oled.setCursor(0, 38);
  if (!motorOn)                     oled.print("IDLE");
  else if (wearRatio <= 0)          oled.print("LEARNING");
  else if (wearRatio <= WORN_RATIO) oled.print("NORMAL");
  else if (wearRatio < FAULT_RATIO) oled.print("ELEVATED");
  else                              oled.print("HIGH");
}

void drawAlertScreen() {
  bool on = (millis() / 250) % 2;
  if (on) oled.drawRect(0, 0, 128, 64, SSD1306_WHITE);
  oled.setTextSize(2);
  oled.setCursor(26, 8);  oled.print("TILT");
  oled.setCursor(16, 28); oled.print("ALERT!");
  oled.setTextSize(1);
  oled.setCursor(6, 52);
  oled.printf("L/R %+.0f  F/B %+.0f", sideDeg, frontDeg);
}

void drawToast() {
  if ((int32_t)(toastUntil - millis()) <= 0) return;
  int w = strlen(toastMsg) * 6;
  int x = (128 - w) / 2;
  oled.fillRect(x - 6, 22, w + 12, 20, SSD1306_BLACK);
  oled.drawRect(x - 6, 22, w + 12, 20, SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(x, 28);
  oled.print(toastMsg);
}

void updateOled() {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);

  if (tiltAlert) {
    drawAlertScreen();
  } else {
    switch (currentPage) {
      case PAGE_MAIN: pageMain(); break;
      case PAGE_BIT:  pageBit();  break;
      case PAGE_VIB:  pageVib();  break;
    }
    drawDots();
  }
  drawToast();
  oled.display();
}

// ---------- Buttons ----------
void handleButtons(uint32_t now) {
  BtnEvent c = pollButton(calBtn, now, LONG_PRESS_MS);
  if (c == BTN_SHORT)     calibrateLevel();
  else if (c == BTN_LONG) newBit();

  BtnEvent y = pollButton(cycleBtn, now, CYC_LONG_MS);
  if (y == BTN_SHORT) { currentPage = (currentPage + 1) % PAGE_COUNT; pageActivityMs = now; }
  else if (y == BTN_LONG) { currentPage = PAGE_MAIN; pageActivityMs = now; }

  // auto-return to MAIN after a while
  if (currentPage != PAGE_MAIN && (now - pageActivityMs) > PAGE_TIMEOUT_MS) currentPage = PAGE_MAIN;
}

void setup() {
  Serial.begin(115200);
  delay(1200);
  pinMode(PIN_CAL_BTN, INPUT_PULLUP);
  pinMode(PIN_CYCLE_BTN, INPUT_PULLUP);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  // Load saved values (fall back to defaults the first time)
  prefs.begin("drillguard", false);
  sideZeroDeg  = prefs.getFloat("sideZero",  sideFrom(NEUTRAL_AX, NEUTRAL_AY, NEUTRAL_AZ));
  frontZeroDeg = prefs.getFloat("frontZero", frontFrom(NEUTRAL_AX, NEUTRAL_AY, NEUTRAL_AZ));
  bitHealth    = prefs.getFloat("health", 100.0f);
  runCount     = prefs.getUInt("runs", 0);

  ring.begin();
  ring.setBrightness(RING_BRIGHTNESS);
  ring.clear();
  ring.show();

  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (!oledOk) Serial.println("WARN: OLED not found");

  mpuOk = initMpu();
  if (!mpuOk) Serial.println("WARN: MPU not found");

  Serial.println("DrillGuard started");
}

void loop() {
  uint32_t now = millis();

  if (now - lastSampleMs >= 5) {      // 200 Hz
    lastSampleMs = now;
    sampleMpu(now);
  }
  if (now - lastUiMs >= 50) {         // 20 Hz
    lastUiMs = now;
    handleButtons(now);
    updateRing();
    static uint8_t oledDiv = 0;
    if (++oledDiv >= 2) { oledDiv = 0; updateOled(); }
  }
  if (now - lastSerialMs >= 500) {
    lastSerialMs = now;
    Serial.printf("LR:%.1f FB:%.1f Float:%d Motor:%d Vib:%.2f Base:%.2f Ratio:%.2f Health:%.0f Holes:%lu Page:%d\n",
                  sideDeg, frontDeg, floaterIndex(), motorOn, vibRms, baseline, wearRatio, bitHealth,
                  (unsigned long)runCount, currentPage);
  }
}