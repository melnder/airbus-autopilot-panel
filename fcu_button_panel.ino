#include <Arduino.h>

/*
  Airbus A330-style FCU pushbutton firmware (Arduino UNO).

  Serial protocol (115200):
  - Outgoing events:
      EVT,BTN,<BUTTON>,PRESS
      EVT,BTN,<BUTTON>,RELEASE
      HELLO,BUTTON_PANEL,1
  - Incoming:
      PING

  Update pins and/or button names to match your hardware panel.
*/

static const unsigned long SERIAL_BAUD = 115200;
static const uint8_t BUTTON_COUNT = 9;
static const unsigned long DEBOUNCE_MS = 25;

struct ButtonConfig {
  const char* name;
  uint8_t pin;
  bool activeLow;
};

// ------------------------------
// Pin placeholders (edit these)
// ------------------------------
ButtonConfig BUTTONS[BUTTON_COUNT] = {
  {"AP1", 2, true},
  {"AP2", 3, true},
  {"ATHR", 4, true},
  {"LOC", 5, true},
  {"APPR", 6, true},
  {"EXPED", 7, true},
  {"SPD_MACH", 8, true},
  {"HDG_TRK", 9, true},
  {"METRIC_ALT", 10, true},
};

struct ButtonRuntime {
  bool rawPressed;
  bool stablePressed;
  unsigned long lastDebounceMs;
};

ButtonRuntime RUNTIME[BUTTON_COUNT];

void sendButtonEvent(const char* name, const char* action) {
  Serial.print(F("EVT,BTN,"));
  Serial.print(name);
  Serial.print(',');
  Serial.println(action);
}

bool readButtonPressed(const ButtonConfig& cfg) {
  int raw = digitalRead(cfg.pin);
  if (cfg.activeLow) {
    return (raw == LOW);
  }
  return (raw == HIGH);
}

void initButtons() {
  for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
    if (BUTTONS[i].activeLow) {
      pinMode(BUTTONS[i].pin, INPUT_PULLUP);
    } else {
      pinMode(BUTTONS[i].pin, INPUT);
    }

    bool pressed = readButtonPressed(BUTTONS[i]);
    RUNTIME[i].rawPressed = pressed;
    RUNTIME[i].stablePressed = pressed;
    RUNTIME[i].lastDebounceMs = 0;
  }
}

void processButton(uint8_t idx, unsigned long nowMs) {
  const ButtonConfig& cfg = BUTTONS[idx];
  ButtonRuntime& rt = RUNTIME[idx];

  bool rawPressedNow = readButtonPressed(cfg);
  if (rawPressedNow != rt.rawPressed) {
    rt.rawPressed = rawPressedNow;
    rt.lastDebounceMs = nowMs;
  }

  if ((nowMs - rt.lastDebounceMs) < DEBOUNCE_MS) {
    return;
  }

  if (rt.stablePressed != rt.rawPressed) {
    rt.stablePressed = rt.rawPressed;
    if (rt.stablePressed) {
      sendButtonEvent(cfg.name, "PRESS");
    } else {
      sendButtonEvent(cfg.name, "RELEASE");
    }
  }
}

void processSerialInput() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      Serial.println(F("HELLO,BUTTON_PANEL,1"));
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  initButtons();
  delay(250);
  Serial.println(F("HELLO,BUTTON_PANEL,1"));
}

void loop() {
  unsigned long nowMs = millis();
  processSerialInput();
  for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
    processButton(i, nowMs);
  }
}
