#include <Arduino.h>
#include <string.h>

static constexpr uint8_t SENSOR_COUNT = 14;
static constexpr int SENSOR_PINS[SENSOR_COUNT] = {
    36, 39, 32, 25, 21, 13, 14, 27, 26, 23, 22, 19, 18, 4};

static constexpr bool TOUCH_ACTIVE_LEVEL = HIGH;
static constexpr uint32_t DEBOUNCE_MS = 50;
static constexpr uint32_t STATUS_INTERVAL_MS = 2000;
static constexpr uint32_t PRESS_TIMEOUT_MS = 5000;
static constexpr uint32_t RELEASE_TIMEOUT_MS = 2000;

enum class GuidedState : uint8_t { Idle, WaitPress, WaitRelease };

static bool lastRaw[SENSOR_COUNT];
static bool stableTouch[SENSOR_COUNT];
static uint32_t lastChangeMs[SENSOR_COUNT];
static uint32_t pressCount[SENSOR_COUNT];

static GuidedState guidedState = GuidedState::Idle;
static uint8_t guidedIndex = 0;
static uint32_t guidedStepStart = 0;
static bool guidedResult[SENSOR_COUNT];
static uint32_t lastStatusMs = 0;

static char commandBuffer[32];
static uint8_t commandLength = 0;

void printHelp() {
  Serial.println("TP223 test - 14 sensors");
  Serial.println("Commands: test | status | reset | help");
  Serial.println("test = guided PASS/FAIL check from S01 to S14");
  Serial.println("status = current pressed/released state");
  Serial.println("reset = clear press counters and guided results");
}

void printStatus() {
  Serial.println("--- Sensor status ---");
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    Serial.printf("S%02u GPIO%2d: %-7s presses=%lu\n",
                  (unsigned)i + 1,
                  SENSOR_PINS[i],
                  stableTouch[i] ? "PRESSED" : "-",
                  (unsigned long)pressCount[i]);
  }
}

void printGuidedPrompt() {
  Serial.printf("Press S%02u (GPIO%d) within %u ms...\n",
                (unsigned)guidedIndex + 1,
                SENSOR_PINS[guidedIndex],
                (unsigned)PRESS_TIMEOUT_MS);
}

void printGuidedSummary() {
  uint8_t passed = 0;

  Serial.println("=== Guided test result ===");
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    if (guidedResult[i]) {
      passed++;
    }
    Serial.printf("S%02u GPIO%2d: %s\n",
                  (unsigned)i + 1,
                  SENSOR_PINS[i],
                  guidedResult[i] ? "PASS" : "FAIL");
  }
  Serial.printf("Total: %u/%u PASS\n", (unsigned)passed, (unsigned)SENSOR_COUNT);
}

void startGuided() {
  guidedIndex = 0;
  guidedStepStart = millis();
  guidedState = GuidedState::WaitPress;

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    guidedResult[i] = false;
  }

  Serial.println("=== Guided sensor test started ===");
  printGuidedPrompt();
}

void advanceGuided(uint32_t now) {
  guidedIndex++;

  if (guidedIndex >= SENSOR_COUNT) {
    guidedState = GuidedState::Idle;
    printGuidedSummary();
    return;
  }

  guidedState = GuidedState::WaitPress;
  guidedStepStart = now;
  printGuidedPrompt();
}

void updateGuided(uint32_t now) {
  if (guidedState == GuidedState::Idle) {
    return;
  }

  if (guidedState == GuidedState::WaitPress) {
    if (stableTouch[guidedIndex]) {
      guidedResult[guidedIndex] = true;
      guidedState = GuidedState::WaitRelease;
      guidedStepStart = now;
      Serial.printf("S%02u pressed: PASS\n", (unsigned)guidedIndex + 1);
      return;
    }

    if (now - guidedStepStart >= PRESS_TIMEOUT_MS) {
      Serial.printf("S%02u not detected: FAIL\n", (unsigned)guidedIndex + 1);
      advanceGuided(now);
    }
    return;
  }

  if (!stableTouch[guidedIndex]) {
    advanceGuided(now);
    return;
  }

  if (now - guidedStepStart >= RELEASE_TIMEOUT_MS) {
    Serial.printf("S%02u release not detected\n", (unsigned)guidedIndex + 1);
    advanceGuided(now);
  }
}

void resetCounters() {
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    pressCount[i] = 0;
    guidedResult[i] = false;
  }
  guidedState = GuidedState::Idle;
  Serial.println("Counters and guided results cleared");
}

void handleCommand(const char* command) {
  while (*command == ' ' || *command == '\t') {
    command++;
  }

  if (strcmp(command, "test") == 0) {
    startGuided();
  } else if (strcmp(command, "status") == 0) {
    printStatus();
  } else if (strcmp(command, "reset") == 0) {
    resetCounters();
  } else if (strcmp(command, "help") == 0 || command[0] == '?') {
    printHelp();
  } else if (command[0] != '\0') {
    Serial.println("Unknown command. Type 'help'.");
  }
}

void handleSerial() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      commandBuffer[commandLength] = '\0';
      handleCommand(commandBuffer);
      commandLength = 0;
    } else if (commandLength < sizeof(commandBuffer) - 1) {
      commandBuffer[commandLength++] = c;
    }
  }
}

void updateSensors(uint32_t now) {
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    bool raw = digitalRead(SENSOR_PINS[i]) == TOUCH_ACTIVE_LEVEL;

    if (raw != lastRaw[i]) {
      lastRaw[i] = raw;
      lastChangeMs[i] = now;
    }

    if (now - lastChangeMs[i] < DEBOUNCE_MS || raw == stableTouch[i]) {
      continue;
    }

    stableTouch[i] = raw;

    if (raw) {
      pressCount[i]++;
    }

    if (guidedState == GuidedState::Idle) {
      Serial.printf("[%lu ms] S%02u GPIO%d: %s\n",
                    now,
                    (unsigned)i + 1,
                    SENSOR_PINS[i],
                    raw ? "PRESSED" : "RELEASED");
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
    lastRaw[i] = digitalRead(SENSOR_PINS[i]) == TOUCH_ACTIVE_LEVEL;
    stableTouch[i] = lastRaw[i];
    lastChangeMs[i] = 0;
    pressCount[i] = 0;
    guidedResult[i] = false;
  }

  printHelp();
  printStatus();
  lastStatusMs = millis();
}

void loop() {
  uint32_t now = millis();

  handleSerial();
  updateSensors(now);
  updateGuided(now);

  if (guidedState == GuidedState::Idle && now - lastStatusMs >= STATUS_INTERVAL_MS) {
    printStatus();
    lastStatusMs = now;
  }

  delay(5);
}
