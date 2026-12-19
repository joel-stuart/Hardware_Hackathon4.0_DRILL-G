/*
  DrillGuard v4 - v3 (fixed) + current sensor, relay interlock, buzzer
  Board: Tools -> USB CDC On Boot -> Enabled

  BUTTONS
    CYCLE short = next page | CYCLE long = MAIN
    CAL short   = set level  (or clear a JAM/TILT fault once motor is stopped)
    CAL long    = new bit (also clears REPLACE fault)
    BOTH held 1 s = ARM / DISARM (relay ON/OFF)
  Faults (latched, relay opens): JAM, TILT, REPLACE
  Set TEST_MODE 0 when done. Serial test: b = buzzer 1 s, r = toggle relay, z = raw ADC + zero
*/

#include <Wire.h>
#include <math.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_NeoPixel.h>

#define TEST_MODE 1

// ---------- Types (keep above all functions) ----------
enum Page { PAGE_MAIN, PAGE_BIT, PAGE_VIB, PAGE_CURR, PAGE_COUNT };
enum BtnEvent : uint8_t { BTN_NONE, BTN_SHORT, BTN_LONG };
enum Fault : uint8_t { F_NONE, F_JAM, F_TILT, F_REPLACE };

struct Button {
  int pin;
  bool stable;
  bool lastRead;
  uint32_t changedMs;
  uint32_t downMs;
  bool longFired;
};

// ---------- Pins (verify against your PCB schematic) ----------
const int PIN_SDA       = 4;
const int PIN_SCL       = 5;
const int PIN_RING_DIN  = 1;    // change to 10 if your PCB ring net is GPIO10
const int PIN_CAL_BTN   = 9;    // BOOT pin: do not hold at power-up
const int PIN_CYCLE_BTN = 3;
const int PIN_CURR_ADC  = 0;    // CURR_ADC (verify on your PCB)
const int PIN_RELAY     = 6;    // active-high relay control
const int PIN_BUZZ      = 7;    // active-high buzzer control

// ---------- Buttons ----------
const uint32_t DEBOUNCE_MS     = 30;
const uint32_t LONG_PRESS_MS   = 1500;
const uint32_t CYC_LONG_MS     = 1000;
const uint32_t COMBO_MS        = 1000;
const uint32_t PAGE_TIMEOUT_MS = 15000;

// ---------- Ring ----------
const int LED_COUNT       = 16;
const int ANCHOR_IDX      = 12;   // physical top on your ring
const int RING_OFFSET_IDX = 0;
const int RING_CCW        = 1;
const int ARMED_IDX       = 0;
const uint8_t RING_BRIGHTNESS = 40;

// ---------- Tilt ----------
const float TILT_ALARM_DEG = 25.0f;   // all LEDs blink RED + buzzer above this
const float TILT_SCALE_DEG = 25.0f;
const int   SIDE_SIGN  = 1;
const int   FRONT_SIGN = 1;
const float TILT_WARN_DEG = 20.0f;    // floater RED + buzzer above this
const float TILT_HYST_DEG = 2.0f;
bool tiltWarn = false;
bool tiltOverAlarm = false;
bool ringHasRed = false;

// ---------- Current (TUNE) ----------
const float AMPS_PER_MV   = 0.0108f;
const float I_ON          = 0.15f;
const float I_MAX         = 1.50f;
const uint32_t JAM_HOLD_MS  = 300;
const uint32_t JAM_GRACE_MS = 600;

// ---------- Motor / vibration ----------
const uint32_t MOTOR_OFF_HOLD_MS = 1000;
const uint32_t BASELINE_MS       = 2000;
const float    WORN_RATIO        = 1.3f;
const float    FAULT_RATIO       = 3.0f;
const uint32_t MIN_HOLE_MS       = 2000;

// ---------- MPU ----------
const uint8_t OLED_ADDR = 0x3C;
const float LSB_PER_G   = 8192.0f;
const float G_MS2       = 9.80665f;
const float NEUTRAL_AX = 474.0f;
const float NEUTRAL_AY = 16298.0f;
const float NEUTRAL_AZ = 1211.0f;

// ---------- State ----------
int      currentPage = PAGE_MAIN;
uint32_t pageActivityMs = 0;

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
Adafruit_NeoPixel ring(LED_COUNT, PIN_RING_DIN, NEO_GRB + NEO_KHZ800);
Preferences prefs;

uint8_t mpuAddr = 0x68;
bool oledOk = false, mpuOk = false;

float sideZeroDeg = 0, frontZeroDeg = 0;
float sideDeg = 0, frontDeg = 0;
float axf = 0, ayf = 0, azf = 0;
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
float    wearRatio = 0;

float    bitHealth = 100.0f;
uint32_t runCount = 0;
bool     tiltAlert = false;
int      failCount = 0;

// current
float    zeroMv = 0;
float    currAccMv = 0;
int      currSamples = 0;
float    currAmps = 0;
float    currFast = 0;
float    currBase = 0, cBaseSum = 0;
int      cBaseCount = 0;
uint32_t jamSince = 0;

// relay / fault / buzzer
bool     relayOn = false, armed = false;
uint32_t armedMs = 0;
Fault    fault = F_NONE;
uint32_t faultBuzzUntil = 0, testBuzzUntil = 0;
int      beepsLeft = 0;
bool     beepOn = false;
uint32_t beepNextMs = 0;

bool     comboActive = false, comboFired = false;
uint32_t comboStartMs = 0;

char     toastMsg[24] = "";
uint32_t toastUntil = 0;
uint32_t lastSampleMs = 0, lastUiMs = 0, lastSerialMs = 0;

Button calBtn   = {PIN_CAL_BTN,   HIGH, HIGH, 0, 0, false};
Button cycleBtn = {PIN_CYCLE_BTN, HIGH, HIGH, 0, 0, false};

// ---------- Helpers ----------
void showToast(const char *msg) {
  strncpy(toastMsg, msg, sizeof(toastMsg) - 1);
  toastMsg[sizeof(toastMsg) - 1] = 0;
  toastUntil = millis() + 1500;
}

void setRelay(bool on) {
  relayOn = on;
  digitalWrite(PIN_RELAY, on ? HIGH : LOW);
  if (on) armedMs = millis();
}

void startBeeps(int n) {
  beepsLeft = n;
  beepOn = false;
  beepNextMs = millis();
}

void triggerFault(Fault f) {
  if (fault != F_NONE) return;
  fault = f;
  setRelay(false);
  armed = false;
  faultBuzzUntil = millis() + 5000;
  Serial.printf("FAULT %d\n", (int)f);
}

void updateBuzzer(uint32_t now) {
  bool want = false;
  bool anyRedAlert = (fault != F_NONE) || tiltOverAlarm || tiltWarn || ringHasRed;

  if (testBuzzUntil && (int32_t)(testBuzzUntil - now) > 0) {
    want = true;
  } else if (fault != F_NONE && (int32_t)(faultBuzzUntil - now) > 0) {
    want = (now / 100) % 2;
  } else if (tiltOverAlarm) {
    want = (now / 140) % 2;
  } else if (anyRedAlert) {
    want = (now % 600) < 180;
  } else if (beepsLeft > 0) {
    if (now >= beepNextMs) {
      if (!beepOn) { beepOn = true;  beepNextMs = now + 80; }
      else         { beepOn = false; beepsLeft--; beepNextMs = now + 120; }
    }
    want = beepOn;
  }
  digitalWrite(PIN_BUZZ, want ? HIGH : LOW);
}

// ---------- Buttons ----------
BtnEvent pollButton(Button &b, uint32_t now, uint32_t longMs) {
  bool r = digitalRead(b.pin);
  if (r != b.lastRead) { b.lastRead = r; b.changedMs = now; }
  if ((now - b.changedMs) > DEBOUNCE_MS && r != b.stable) {
    b.stable = r;
    if (r == LOW) { b.downMs = now; b.longFired = false; }
    else if (!b.longFired) return BTN_SHORT;
  }
  if (b.stable == LOW && !b.longFired && (now - b.downMs) >= longMs) {
    b.longFired = true;
    return BTN_LONG;
  }
  return BTN_NONE;
}

// ---------- MPU ----------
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
    ok &= writeReg(0x1C, 0x08);
    ok &= writeReg(0x1A, 0x01);
    ok &= writeReg(0x1D, 0x01);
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

// ---------- Calibration / new bit / arm ----------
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
  if (fault == F_REPLACE) fault = F_NONE;
  showToast("NEW BIT");
}

void toggleArm() {
  if (armed) {
    armed = false;
    setRelay(false);
    startBeeps(2);
    showToast("SAFE");
  } else {
    if (fault != F_NONE || bitHealth <= 0) { showToast("BLOCKED"); return; }
    armed = true;
    setRelay(true);
    startBeeps(1);
    showToast("ARMED");
  }
}

void tryClearFault() {
  if (fault == F_REPLACE) { showToast("HOLD CAL=NEW BIT"); return; }
  if (currFast > I_ON)    { showToast("STOP MOTOR"); return; }
  fault = F_NONE;
  jamSince = 0;
  showToast("CLEARED");
}

// ---------- Window logic (every 0.5 s) ----------
void onWindow(uint32_t now) {
  if (currAmps > I_ON) {
    lastAboveMs = now;
    if (!motorOn) {
      motorOn = true;
      runStartMs = now;
      baseSum = 0; baseCount = 0; baseline = 0; wearRatio = 0;
      cBaseSum = 0; cBaseCount = 0; currBase = 0;
    }
  } else if (motorOn && (now - lastAboveMs > MOTOR_OFF_HOLD_MS)) {
    motorOn = false;
    wearRatio = 0;
    if ((lastAboveMs - runStartMs) > MIN_HOLE_MS) {
      runCount++;
      prefs.putUInt("runs", runCount);
      if (bitHealth > 0 && bitHealth <= 60) startBeeps(2);
    }
    prefs.putFloat("health", bitHealth);
    if (bitHealth <= 0) triggerFault(F_REPLACE);
  }

  if (!motorOn) return;

  if (now - runStartMs < BASELINE_MS) {
    if (now - runStartMs > 500) {
      baseSum += vibRms; baseCount++;
      if (baseCount > 0) baseline = baseSum / baseCount;
      cBaseSum += currAmps; cBaseCount++;
      if (cBaseCount > 0) currBase = cBaseSum / cBaseCount;
    }
    return;
  }
  if (baseline <= 0.01f) return;

  float ratio = vibRms / baseline;
  wearRatio = ratio;
  if (ratio > WORN_RATIO) {
    float excess = (ratio - WORN_RATIO) / (FAULT_RATIO - WORN_RATIO);
    excess = constrain(excess, 0.0f, 1.0f);
    bitHealth -= 0.2f + excess * 2.0f;
    if (bitHealth < 0) bitHealth = 0;
  }
}

void sampleCurrent(uint32_t now) {
  float mv = analogReadMilliVolts(PIN_CURR_ADC);
  float inst = fabs(mv - zeroMv) * AMPS_PER_MV;
  currFast += 0.05f * (inst - currFast);
  currAccMv += fabs(mv - zeroMv);

  bool over = (currFast > I_MAX) || (currBase > 0.05f && currFast > 2.0f * currBase);
  if (relayOn && (now - armedMs) > JAM_GRACE_MS && over) {
    if (!jamSince) jamSince = now;
    else if (now - jamSince >= JAM_HOLD_MS) triggerFault(F_JAM);
  } else {
    jamSince = 0;
  }

  if (++currSamples >= 100) {
    currAmps = (currAccMv / currSamples) * AMPS_PER_MV;
    currAccMv = 0; currSamples = 0;
    onWindow(now);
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

  if (!filtInit) { axf = rx; ayf = ry; azf = rz; filtInit = true; }
  axf += 0.1f * (rx - axf);
  ayf += 0.1f * (ry - ayf);
  azf += 0.1f * (rz - azf);
  sideDeg  = sideFrom(axf, ayf, azf)  - sideZeroDeg;
  frontDeg = frontFrom(axf, ayf, azf) - frontZeroDeg;

  float worst = max(fabs(sideDeg), fabs(frontDeg));
  tiltOverAlarm = (worst > TILT_ALARM_DEG);
  tiltAlert = motorOn && tiltOverAlarm;
  if (tiltAlert) triggerFault(F_TILT);

  if (worst > TILT_WARN_DEG) tiltWarn = true;
  else if (worst < TILT_WARN_DEG - TILT_HYST_DEG) tiltWarn = false;

  float k = G_MS2 / LSB_PER_G;
  float mag = sqrt(rx * rx + ry * ry + rz * rz) * k;
  gravityEst = 0.98f * gravityEst + 0.02f * mag;
  float dyn = mag - gravityEst;
  vibSqSum += dyn * dyn;
  if (++vibSamples >= 100) {
    vibRms = sqrt(vibSqSum / vibSamples);
    vibSqSum = 0; vibSamples = 0;
  }
}

// ---------- Ring ----------
int ringIdx(int idx) {
  return ((idx + RING_OFFSET_IDX) % LED_COUNT + LED_COUNT) % LED_COUNT;
}

int floaterIndex() {
  float sx = SIDE_SIGN * sideDeg;
  float sy = -TILT_SCALE_DEG + FRONT_SIGN * frontDeg;
  float angDeg = atan2(sx, sy) * 180.0f / PI;
  int step = (int)lroundf(angDeg / 22.5f);
  if (RING_CCW) step = -step;
  return ringIdx(ANCHOR_IDX + step);
}

void healthColor(uint8_t &r, uint8_t &g, uint8_t &b) {
  if (bitHealth > 60)      { r = 0;   g = 255; b = 0; }
  else if (bitHealth > 25) { r = 255; g = 160; b = 0; }
  else                     { r = 255; g = 0;   b = 0; }
}

void updateRing() {
  uint32_t now = millis();
  ringHasRed = false;

  if (fault != F_NONE || tiltOverAlarm) {
    bool on = (now / 140) % 2;
    ring.fill(on ? ring.Color(255, 0, 0) : 0);
    ring.show();
    ringHasRed = true;
    return;
  }
  if (!mpuOk) {
    ring.clear();
    ring.setPixelColor(ringIdx(ANCHOR_IDX), ring.Color(0, 0, 80));
    ring.show();
    return;
  }
  uint8_t r, g, b;
  healthColor(r, g, b);
  ring.clear();
  if (armed) ring.setPixelColor(ringIdx(ARMED_IDX), ring.Color(0, 40, 40));
  ring.setPixelColor(ringIdx(ANCHOR_IDX), ring.Color(r / 5, g / 5, b / 5));

  int floatPx = floaterIndex();
  if (tiltWarn) {
    ring.setPixelColor(floatPx, ring.Color(255, 0, 0));
    ringHasRed = true;
  } else {
    ring.setPixelColor(floatPx, ring.Color(r, g, b));
    if (r > 0 && g == 0 && b == 0) ringHasRed = true;
  }
  ring.show();
}

// ---------- OLED ----------
const char *healthText() {
  if (bitHealth > 60) return "GOOD";
  if (bitHealth > 25) return "WORN";
  return "REPLACE";
}

void drawDots() {
  const int spacing = 10;
  int x0 = (128 - (PAGE_COUNT - 1) * spacing) / 2;
  for (int i = 0; i < PAGE_COUNT; i++)
    oled.fillCircle(x0 + i * spacing, 61, (i == currentPage) ? 2 : 1, SSD1306_WHITE);
}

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
  uint32_t h = runCount > 9999 ? 9999 : runCount;
  oled.setCursor(0, 40); oled.printf("Holes %lu", (unsigned long)h);
}

void pageVib() {
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  if (!motorOn)            oled.print("Vib  --");
  else if (wearRatio <= 0) oled.print("Vib  ...");
  else                     oled.printf("Vib x%.1f", wearRatio);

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

void pageCurr() {
  oled.setTextSize(2);
  oled.setCursor(0, 0);  oled.printf("I %.2fA", currAmps);
  oled.setCursor(0, 20); oled.printf("Base %.2f", currBase);
  oled.setCursor(0, 40); oled.print(armed ? "ARMED" : "SAFE");
}

void drawFaultScreen() {
  bool on = (millis() / 250) % 2;
  if (on) oled.drawRect(0, 0, 128, 64, SSD1306_WHITE);
  oled.setTextSize(2);
  const char *n = fault == F_JAM ? "JAM" : fault == F_TILT ? "TILT" : "REPLACE";
  oled.setCursor(20, 8);  oled.print(n);
  oled.setCursor(20, 28); oled.print("STOPPED");
  oled.setTextSize(1);
  oled.setCursor(6, 52);
  oled.print(fault == F_REPLACE ? "HOLD CAL = NEW BIT" : "CAL = CLEAR");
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
  if (fault != F_NONE) {
    drawFaultScreen();
  } else {
    switch (currentPage) {
      case PAGE_MAIN: pageMain(); break;
      case PAGE_BIT:  pageBit();  break;
      case PAGE_VIB:  pageVib();  break;
      case PAGE_CURR: pageCurr(); break;
    }
    drawDots();
  }
  drawToast();
  oled.display();
}

// ---------- Buttons handler ----------
void handleButtons(uint32_t now) {
  BtnEvent c = pollButton(calBtn, now, LONG_PRESS_MS);
  BtnEvent y = pollButton(cycleBtn, now, CYC_LONG_MS);

  bool calDown = (calBtn.stable == LOW), cycDown = (cycleBtn.stable == LOW);
  if (calDown || cycDown) faultBuzzUntil = 0;

  if (calDown && cycDown) {
    if (!comboActive) { comboActive = true; comboFired = false; comboStartMs = now; }
    if (!comboFired && (now - comboStartMs) >= COMBO_MS) { comboFired = true; toggleArm(); }
  }

  if (!comboActive) {
    if (c == BTN_SHORT) {
      if (fault != F_NONE) tryClearFault(); else calibrateLevel();
    } else if (c == BTN_LONG) {
      newBit();
    }
    if (y == BTN_SHORT)     { currentPage = (currentPage + 1) % PAGE_COUNT; pageActivityMs = now; }
    else if (y == BTN_LONG) { currentPage = PAGE_MAIN; pageActivityMs = now; }
  }
  if (!calDown && !cycDown) comboActive = false;

  if (currentPage != PAGE_MAIN && (now - pageActivityMs) > PAGE_TIMEOUT_MS) currentPage = PAGE_MAIN;
}

#if TEST_MODE
void handleSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'b') { testBuzzUntil = millis() + 1000; Serial.println("buzzer 1s"); }
    else if (ch == 'r') { setRelay(!relayOn); armed = relayOn; Serial.printf("relay %d\n", relayOn); }
    else if (ch == 'z') {
      Serial.printf("raw mV %d  zero mV %.1f  amps %.3f\n",
                    (int)analogReadMilliVolts(PIN_CURR_ADC), zeroMv, currFast);
    }
  }
}
#endif

void setup() {
  pinMode(PIN_RELAY, OUTPUT); digitalWrite(PIN_RELAY, LOW);
  pinMode(PIN_BUZZ, OUTPUT);  digitalWrite(PIN_BUZZ, LOW);

  Serial.begin(115200);
  delay(1200);
  pinMode(PIN_CAL_BTN, INPUT_PULLUP);
  pinMode(PIN_CYCLE_BTN, INPUT_PULLUP);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  analogSetAttenuation(ADC_11db);
  pinMode(PIN_CURR_ADC, INPUT);
  float acc = 0;
  for (int i = 0; i < 200; i++) { acc += analogReadMilliVolts(PIN_CURR_ADC); delay(2); }
  zeroMv = acc / 200.0f;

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

  Serial.printf("DrillGuard v4 | zero %.1f mV\n", zeroMv);
}

void loop() {
  uint32_t now = millis();

  handleButtons(now);
#if TEST_MODE
  handleSerial();
#endif

  if (now - lastSampleMs >= 5) {
    lastSampleMs = now;
    sampleCurrent(now);
    sampleMpu(now);
  }

  if (now - lastUiMs >= 50) {
    lastUiMs = now;
    updateRing();
    static uint8_t oledDiv = 0;
    if (++oledDiv >= 2) { oledDiv = 0; updateOled(); }
  }
  updateBuzzer(now);
  if (now - lastSerialMs >= 500) {
    lastSerialMs = now;
    Serial.printf("I:%.2f Base:%.2f Armed:%d Fault:%d Motor:%d Vib:%.2f Ratio:%.2f Health:%.0f Holes:%lu LR:%.1f FB:%.1f\n",
                  currAmps, currBase, armed, (int)fault, motorOn, vibRms, wearRatio, bitHealth,
                  (unsigned long)runCount, sideDeg, frontDeg);
  }
}