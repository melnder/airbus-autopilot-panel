#include <Arduino.h>
#include <LiquidCrystal.h>

/*
  Airbus A330-style FCU encoder + LCD firmware (Arduino UNO).

  Serial protocol (115200):
  - Outgoing events:
      EVT,ENC,<KNOB>,INC
      EVT,ENC,<KNOB>,DEC
      EVT,ENC,<KNOB>,PUSH   (single short press)
      EVT,ENC,<KNOB>,PULL   (double press or long press)
      HELLO,ENCODER_PANEL,1
  - Incoming display commands:
      LCD1|<line1>|<line2>
      LCD2|<line1>|<line2>
      PING

  KNOB names are SPD, HDG, ALT, VS by default.
*/

static const unsigned long SERIAL_BAUD = 115200;
static const uint8_t ENCODER_COUNT = 4;
static const uint8_t LCD_COLUMNS = 16;

static const unsigned long DEBOUNCE_MS = 25;
static const unsigned long LONG_PRESS_MS = 500;
static const unsigned long DOUBLE_PRESS_MS = 300;

// ------------------------------
// Pin placeholders (edit these)
// ------------------------------
struct EncoderConfig {
  const char* name;
  uint8_t pinA;
  uint8_t pinB;
  uint8_t pinBtn;
};

EncoderConfig ENCODERS[ENCODER_COUNT] = {
  {"SPD", 2, 3, 4},
  {"HDG", 5, 6, 7},
  {"ALT", 8, 9, 10},
  {"VS", 11, 12, 13},
};

// LCD1 pins (RS, EN, D4, D5, D6, D7)
static const uint8_t LCD1_RS = A0;
static const uint8_t LCD1_EN = A1;
static const uint8_t LCD1_D4 = A2;
static const uint8_t LCD1_D5 = A3;
static const uint8_t LCD1_D6 = A4;
static const uint8_t LCD1_D7 = A5;

// LCD2 pins (RS, EN, D4, D5, D6, D7)
static const uint8_t LCD2_RS = 22;  // Placeholder for non-UNO boards; update to valid UNO pins.
static const uint8_t LCD2_EN = 23;  // Placeholder for non-UNO boards; update to valid UNO pins.
static const uint8_t LCD2_D4 = 24;  // Placeholder for non-UNO boards; update to valid UNO pins.
static const uint8_t LCD2_D5 = 25;  // Placeholder for non-UNO boards; update to valid UNO pins.
static const uint8_t LCD2_D6 = 26;  // Placeholder for non-UNO boards; update to valid UNO pins.
static const uint8_t LCD2_D7 = 27;  // Placeholder for non-UNO boards; update to valid UNO pins.

LiquidCrystal lcd1(LCD1_RS, LCD1_EN, LCD1_D4, LCD1_D5, LCD1_D6, LCD1_D7);
LiquidCrystal lcd2(LCD2_RS, LCD2_EN, LCD2_D4, LCD2_D5, LCD2_D6, LCD2_D7);

struct EncoderRuntime {
  uint8_t lastAB;
  int8_t quarterStepAccumulator;

  bool rawPressed;
  bool stablePressed;
  unsigned long lastDebounceMs;
  unsigned long pressedAtMs;
  unsigned long firstTapReleaseMs;
  bool longPullSent;
  bool pendingSingleTap;
};

EncoderRuntime RUNTIME[ENCODER_COUNT];

char serialLineBuffer[96];
uint8_t serialLineLength = 0;

char lcd1CacheLine1[17] = "                ";
char lcd1CacheLine2[17] = "                ";
char lcd2CacheLine1[17] = "                ";
char lcd2CacheLine2[17] = "                ";

bool startsWith(const char* value, const char* prefix) {
  while (*prefix != '\0') {
    if (*value == '\0' || *value != *prefix) {
      return false;
    }
    value++;
    prefix++;
  }
  return true;
}

void safeCopy16(char out[17], const char* src) {
  uint8_t i = 0;
  for (; i < 16 && src[i] != '\0'; i++) {
    out[i] = src[i];
  }
  for (; i < 16; i++) {
    out[i] = ' ';
  }
  out[16] = '\0';
}

void renderIfChanged(LiquidCrystal& lcd, char cacheLine1[17], char cacheLine2[17], const char* line1, const char* line2) {
  char normalized1[17];
  char normalized2[17];
  safeCopy16(normalized1, line1);
  safeCopy16(normalized2, line2);

  if (strncmp(cacheLine1, normalized1, 16) != 0) {
    memcpy(cacheLine1, normalized1, 17);
    lcd.setCursor(0, 0);
    lcd.print(cacheLine1);
  }
  if (strncmp(cacheLine2, normalized2, 16) != 0) {
    memcpy(cacheLine2, normalized2, 17);
    lcd.setCursor(0, 1);
    lcd.print(cacheLine2);
  }
}

void sendEncoderEvent(const char* knobName, const char* action) {
  Serial.print(F("EVT,ENC,"));
  Serial.print(knobName);
  Serial.print(',');
  Serial.println(action);
}

int8_t decodeQuadratureStep(uint8_t prevAB, uint8_t currAB) {
  static const int8_t TABLE[16] = {
    0, -1,  1,  0,
    1,  0,  0, -1,
   -1,  0,  0,  1,
    0,  1, -1,  0
  };
  return TABLE[(prevAB << 2) | currAB];
}

void processRotation(uint8_t idx) {
  const EncoderConfig& cfg = ENCODERS[idx];
  EncoderRuntime& rt = RUNTIME[idx];

  uint8_t a = (uint8_t)digitalRead(cfg.pinA);
  uint8_t b = (uint8_t)digitalRead(cfg.pinB);
  uint8_t currAB = (uint8_t)((a << 1) | b);

  int8_t quarter = decodeQuadratureStep(rt.lastAB, currAB);
  rt.lastAB = currAB;
  if (quarter == 0) {
    return;
  }

  rt.quarterStepAccumulator += quarter;
  while (rt.quarterStepAccumulator >= 4) {
    rt.quarterStepAccumulator -= 4;
    sendEncoderEvent(cfg.name, "INC");
  }
  while (rt.quarterStepAccumulator <= -4) {
    rt.quarterStepAccumulator += 4;
    sendEncoderEvent(cfg.name, "DEC");
  }
}

void handleButtonPressed(uint8_t idx, unsigned long nowMs) {
  EncoderRuntime& rt = RUNTIME[idx];
  rt.pressedAtMs = nowMs;
  rt.longPullSent = false;
}

void handleButtonReleased(uint8_t idx, unsigned long nowMs) {
  const EncoderConfig& cfg = ENCODERS[idx];
  EncoderRuntime& rt = RUNTIME[idx];

  if (rt.longPullSent) {
    rt.pendingSingleTap = false;
    return;
  }

  if (rt.pendingSingleTap && (nowMs - rt.firstTapReleaseMs) <= DOUBLE_PRESS_MS) {
    rt.pendingSingleTap = false;
    sendEncoderEvent(cfg.name, "PULL");
    return;
  }

  rt.pendingSingleTap = true;
  rt.firstTapReleaseMs = nowMs;
}

void processButton(uint8_t idx, unsigned long nowMs) {
  const EncoderConfig& cfg = ENCODERS[idx];
  EncoderRuntime& rt = RUNTIME[idx];

  bool rawPressedNow = (digitalRead(cfg.pinBtn) == LOW);
  if (rawPressedNow != rt.rawPressed) {
    rt.rawPressed = rawPressedNow;
    rt.lastDebounceMs = nowMs;
  }

  if ((nowMs - rt.lastDebounceMs) >= DEBOUNCE_MS && rt.stablePressed != rt.rawPressed) {
    rt.stablePressed = rt.rawPressed;
    if (rt.stablePressed) {
      handleButtonPressed(idx, nowMs);
    } else {
      handleButtonReleased(idx, nowMs);
    }
  }

  if (rt.stablePressed && !rt.longPullSent && (nowMs - rt.pressedAtMs) >= LONG_PRESS_MS) {
    rt.longPullSent = true;
    rt.pendingSingleTap = false;
    sendEncoderEvent(cfg.name, "PULL");
  }

  if (rt.pendingSingleTap && (nowMs - rt.firstTapReleaseMs) > DOUBLE_PRESS_MS) {
    rt.pendingSingleTap = false;
    sendEncoderEvent(cfg.name, "PUSH");
  }
}

void applyLcdCommand(uint8_t lcdNumber, char* payload) {
  char* separator = strchr(payload, '|');
  if (separator == nullptr) {
    return;
  }
  *separator = '\0';
  const char* line1 = payload;
  const char* line2 = separator + 1;

  if (lcdNumber == 1) {
    renderIfChanged(lcd1, lcd1CacheLine1, lcd1CacheLine2, line1, line2);
  } else {
    renderIfChanged(lcd2, lcd2CacheLine1, lcd2CacheLine2, line1, line2);
  }
}

void processCommand(char* line) {
  if (strcmp(line, "PING") == 0) {
    Serial.println(F("HELLO,ENCODER_PANEL,1"));
    return;
  }
  if (startsWith(line, "LCD1|")) {
    applyLcdCommand(1, line + 5);
    return;
  }
  if (startsWith(line, "LCD2|")) {
    applyLcdCommand(2, line + 5);
    return;
  }
}

void processSerialInput() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      serialLineBuffer[serialLineLength] = '\0';
      processCommand(serialLineBuffer);
      serialLineLength = 0;
      continue;
    }
    if (serialLineLength < sizeof(serialLineBuffer) - 1) {
      serialLineBuffer[serialLineLength++] = c;
    }
  }
}

void initEncoders() {
  for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
    pinMode(ENCODERS[i].pinA, INPUT_PULLUP);
    pinMode(ENCODERS[i].pinB, INPUT_PULLUP);
    pinMode(ENCODERS[i].pinBtn, INPUT_PULLUP);

    uint8_t a = (uint8_t)digitalRead(ENCODERS[i].pinA);
    uint8_t b = (uint8_t)digitalRead(ENCODERS[i].pinB);
    RUNTIME[i].lastAB = (uint8_t)((a << 1) | b);
    RUNTIME[i].quarterStepAccumulator = 0;

    RUNTIME[i].rawPressed = false;
    RUNTIME[i].stablePressed = false;
    RUNTIME[i].lastDebounceMs = 0;
    RUNTIME[i].pressedAtMs = 0;
    RUNTIME[i].firstTapReleaseMs = 0;
    RUNTIME[i].longPullSent = false;
    RUNTIME[i].pendingSingleTap = false;
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  initEncoders();

  lcd1.begin(16, 2);
  lcd2.begin(16, 2);

  renderIfChanged(lcd1, lcd1CacheLine1, lcd1CacheLine2, "FCU ENC READY", "WAITING BRIDGE");
  renderIfChanged(lcd2, lcd2CacheLine1, lcd2CacheLine2, "A330 PANEL", "SYNC OFFLINE");

  delay(250);
  Serial.println(F("HELLO,ENCODER_PANEL,1"));
}

void loop() {
  unsigned long nowMs = millis();
  processSerialInput();

  for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
    processRotation(i);
    processButton(i, nowMs);
  }
}
