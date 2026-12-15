#include <Arduino.h>
#include <FastLED.h>

static constexpr uint8_t DATA_PIN = 33;
static constexpr uint16_t NUM_LEDS = 86;
static constexpr uint8_t BRIGHTNESS = 48;

static CRGB leds[NUM_LEDS];
static bool ledState[NUM_LEDS] = {false};  // melacak status ON/OFF tiap LED
static String serialBuffer;

void setLedState(uint16_t ledNumber, bool isOn, CRGB onColor = CRGB::Red) {
  if (ledNumber < 1 || ledNumber > NUM_LEDS) {
    Serial.printf("Error: nomor LED harus 1..%u (diterima: %u)\n",
                  (unsigned)NUM_LEDS,
                  (unsigned)ledNumber);
    return;
  }

  uint16_t idx = ledNumber - 1;  // led1 -> index 0, led81 -> index 80
  ledState[idx] = isOn;
  leds[idx] = isOn ? onColor : CRGB::Black;
  FastLED.show();

  Serial.printf("OK: led%u -> %s\n",
                (unsigned)ledNumber,
                isOn ? "ON (Red)" : "OFF");
}

void clearAll() {
  for (uint16_t i = 0; i < NUM_LEDS; i++) {
    ledState[i] = false;
  }
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  FastLED.show();
  Serial.println("OK: semua LED (led1..led81) OFF");
}

void setAllRed() {
  for (uint16_t i = 0; i < NUM_LEDS; i++) {
    ledState[i] = true;
  }
  fill_solid(leds, NUM_LEDS, CRGB::Red);
  FastLED.show();
  Serial.println("OK: semua LED (led1..led81) ON (Red)");
}

void printStatus() {
  uint16_t onCount = 0;
  for (uint16_t i = 0; i < NUM_LEDS; i++) {
    if (ledState[i]) {
      onCount++;
    }
  }
  uint16_t offCount = NUM_LEDS - onCount;

  Serial.printf("=== Status LED: %u ON | %u OFF (Total: %u) ===\n",
                (unsigned)onCount,
                (unsigned)offCount,
                (unsigned)NUM_LEDS);

  if (onCount == 0) {
    Serial.println("LED ON saat ini: tidak ada (semua OFF)");
    return;
  }

  Serial.print("LED ON saat ini: ");
  bool first = true;
  for (uint16_t i = 0; i < NUM_LEDS; i++) {
    if (ledState[i]) {
      if (!first) {
        Serial.print(", ");
      }
      Serial.printf("led%u", (unsigned)(i + 1));
      first = false;
    }
  }
  Serial.println();
}

void handleCommand(String rawCmd) {
  rawCmd.trim();
  rawCmd.toLowerCase();

  if (rawCmd.length() == 0) {
    return;
  }

  if (rawCmd == "status" || rawCmd == "state" || rawCmd == "info") {
    printStatus();
    return;
  }

  if (rawCmd == "all off" || rawCmd == "clear") {
    clearAll();
    return;
  }

  if (rawCmd == "all on") {
    setAllRed();
    return;
  }

  if (!rawCmd.startsWith("led")) {
    Serial.printf("Perintah tidak dikenali: '%s'\n", rawCmd.c_str());
    Serial.println("Perintah: led1 on | led1 off | status | all on | all off");
    return;
  }

  String rest = rawCmd.substring(3);
  rest.trim();

  uint16_t idxSplit = 0;
  while (idxSplit < rest.length() && isDigit(rest.charAt(idxSplit))) {
    idxSplit++;
  }

  if (idxSplit == 0) {
    Serial.println("Format salah. Gunakan: led<1..81> on atau led<1..81> off");
    return;
  }

  uint16_t ledNumber = (uint16_t)rest.substring(0, idxSplit).toInt();
  String action = rest.substring(idxSplit);
  action.trim();

  if (action == "on") {
    setLedState(ledNumber, true, CRGB::Red);
  } else if (action == "off") {
    setLedState(ledNumber, false);
  } else {
    Serial.printf("Aksi tidak valid untuk led%u: '%s' (pakai 'on' atau 'off')\n",
                  (unsigned)ledNumber,
                  action.c_str());
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      handleCommand(serialBuffer);
      serialBuffer = "";
    } else {
      serialBuffer += c;
      if (serialBuffer.length() > 64) {
        serialBuffer = "";
        Serial.println("Error: input terlalu panjang");
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);

  FastLED.addLeds<WS2811, DATA_PIN, RGB>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.clear();
  FastLED.show();

  Serial.println("=== Kontrol WS2811 Per-LED via Serial ===");
  Serial.printf("DATA PIN: GPIO%u | Total LED: %u (led1..led%u)\n",
                (unsigned)DATA_PIN,
                (unsigned)NUM_LEDS,
                (unsigned)NUM_LEDS);
  Serial.println("Perintah: led1 on | led1 off | status | all on | all off");
  Serial.println("Pastikan Line ending di Serial Monitor diset ke 'Newline' atau 'Both NL & CR'");
}

void loop() {
  pollSerial();
}