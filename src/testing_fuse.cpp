#include <Arduino.h>
#include <DFRobotDFPlayerMini.h>

static constexpr uint32_t SERIAL_BAUD = 115200;
static constexpr uint32_t DFPLAYER_BAUD = 9600;
static constexpr int DFPLAYER_RX_PIN = 16;
static constexpr int DFPLAYER_TX_PIN = 17;
static constexpr uint8_t DEFAULT_VOLUME = 30;

static constexpr uint8_t SENSOR_COUNT = 14;
static constexpr int SENSOR_PINS[SENSOR_COUNT] = {
    36, 39, 32, 25, 21, 13, 14, 27, 26, 23, 22, 19, 18, 4};

static constexpr bool TOUCH_ACTIVE_LEVEL = HIGH;
static constexpr uint32_t DEBOUNCE_MS = 50;

static DFRobotDFPlayerMini dfPlayer;
static bool playerEnabled = false;
static uint8_t currentFolder = 1;

static bool lastRaw[SENSOR_COUNT];
static bool stableTouch[SENSOR_COUNT];
static uint32_t lastChangeMs[SENSOR_COUNT];

const char* folderName(uint8_t folder) {
  return folder == 1 ? "English (01)" : "Indonesian (02)";
}

void printDfMessages() {
  while (dfPlayer.available()) {
    uint8_t type = dfPlayer.readType();
    uint16_t value = dfPlayer.read();

    switch (type) {
      case DFPlayerPlayFinished:
        Serial.printf("[DFP] Finished: %u\n", (unsigned)value);
        break;
      case DFPlayerError:
        Serial.printf("[DFP] Error: %u\n", (unsigned)value);
        break;
      case DFPlayerCardOnline:
        Serial.println("[DFP] SD card online");
        break;
      case DFPlayerCardInserted:
        Serial.println("[DFP] SD card inserted");
        break;
      case DFPlayerCardRemoved:
        Serial.println("[DFP] SD card removed");
        break;
      default:
        Serial.printf("[DFP] Event %u: %u\n", (unsigned)type, (unsigned)value);
        break;
    }
  }
}

bool isSensorDefined(uint8_t index) {
  return SENSOR_PINS[index] >= 0;
}

int mappedTrackForSensor(uint8_t sensorNumber) {
  switch (sensorNumber) {
    case 2:
      return 1;
    case 4:
      return 2;
    case 5:
      return 12;
    case 6:
      return 3;
    case 7:
      return 5;
    case 8:
      return 4;
    case 9:
      return 7;
    case 10:
      return 8;
    case 11:
      return 10;
    case 12:
      return 11;
    case 13:
      return 9;
    case 14:
      return 6;
    default:
      return -1;
  }
}

void playMappedTrack(uint8_t sensorNumber) {
  int track = mappedTrackForSensor(sensorNumber);
  if (track < 0) {
    Serial.printf("S%u: no audio mapping\n", (unsigned)sensorNumber);
    return;
  }

  if (!playerEnabled) {
    Serial.printf("S%u ignored: DFPlayer is OFF (toggle S1 first)\n", (unsigned)sensorNumber);
    return;
  }

  dfPlayer.playFolder(currentFolder, static_cast<uint8_t>(track));
  Serial.printf("S%u -> play %02u/%03u.mp3 [%s]\n",
                (unsigned)sensorNumber,
                (unsigned)currentFolder,
                (unsigned)track,
                folderName(currentFolder));
}

void handleTouch(uint8_t index) {
  uint8_t sensorNumber = index + 1;

  if (sensorNumber == 1) {
    playerEnabled = !playerEnabled;
    Serial.printf("S1 -> DFPlayer %s\n", playerEnabled ? "ON" : "OFF");
    if (!playerEnabled) {
      dfPlayer.stop();
    }
    return;
  }

  if (sensorNumber == 3) {
    currentFolder = (currentFolder == 1) ? 2 : 1;
    Serial.printf("S3 -> language/folder: %s\n", folderName(currentFolder));
    return;
  }

  playMappedTrack(sensorNumber);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(100);

  Serial2.begin(DFPLAYER_BAUD, SERIAL_8N1, DFPLAYER_RX_PIN, DFPLAYER_TX_PIN);
  dfPlayer.setTimeOut(1000);

  Serial.println("=== Testing Fuse: TP223 + DFPlayer Mini ===");
  Serial.printf("DFPlayer UART: RX=GPIO%u TX=GPIO%u baud=%u\n",
                (unsigned)DFPLAYER_RX_PIN,
                (unsigned)DFPLAYER_TX_PIN,
                (unsigned)DFPLAYER_BAUD);

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    lastRaw[i] = false;
    stableTouch[i] = false;
    lastChangeMs[i] = 0;

    if (!isSensorDefined(i)) {
      Serial.printf("S%u -> undefined\n", (unsigned)(i + 1));
      continue;
    }

    pinMode(SENSOR_PINS[i], INPUT);
    lastRaw[i] = digitalRead(SENSOR_PINS[i]) == TOUCH_ACTIVE_LEVEL;
    stableTouch[i] = lastRaw[i];
    lastChangeMs[i] = millis();
    Serial.printf("S%u -> GPIO%d\n", (unsigned)(i + 1), SENSOR_PINS[i]);
  }

  if (dfPlayer.begin(Serial2)) {
    Serial.println("[DFP] Detected");
  } else {
    Serial.println("[DFP] Not detected - check wiring, 5V, GND, SD card");
  }

  dfPlayer.outputDevice(DFPLAYER_DEVICE_SD);
  dfPlayer.EQ(DFPLAYER_EQ_NORMAL);
  dfPlayer.volume(DEFAULT_VOLUME);

  Serial.printf("State: DFPlayer %s, folder %s\n",
                playerEnabled ? "ON" : "OFF",
                folderName(currentFolder));
  Serial.println("S1=toggle power, S3=toggle language, others play mapped audio when ON");
}

void loop() {
  uint32_t now = millis();

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    if (!isSensorDefined(i)) {
      continue;
    }

    bool raw = digitalRead(SENSOR_PINS[i]) == TOUCH_ACTIVE_LEVEL;
    if (raw != lastRaw[i]) {
      lastRaw[i] = raw;
      lastChangeMs[i] = now;
    }

    if ((now - lastChangeMs[i]) >= DEBOUNCE_MS && raw != stableTouch[i]) {
      stableTouch[i] = raw;
      if (stableTouch[i]) {
        handleTouch(i);
      }
    }
  }

  printDfMessages();
  delay(5);
}
