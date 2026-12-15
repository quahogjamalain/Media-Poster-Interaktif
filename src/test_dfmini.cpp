#include <Arduino.h>
#include <DFRobotDFPlayerMini.h>
#include <stdlib.h>
#include <string.h>

static constexpr uint32_t SERIAL_BAUD = 115200;
static constexpr uint32_t DFPLAYER_BAUD = 9600;
static constexpr int DFPLAYER_RX_PIN = 16;
static constexpr int DFPLAYER_TX_PIN = 17;
static constexpr uint8_t DEFAULT_VOLUME = 20;
static constexpr int MAX_VOLUME = 30;

static DFRobotDFPlayerMini dfPlayer;
static char inputBuffer[80];
static uint8_t inputLength = 0;

void printHelp() {
  Serial.println("DFPlayer Mini test");
  Serial.println("Play: 01/001 until 01/012 = Indonesian folder");
  Serial.println("Play: 02/001 until 02/012 = English folder");
  Serial.println("Also accepted: play 01/001 or 01/001.mp3");
  Serial.println("Other: large 02/011 | counts | current");
  Serial.println("Other: stop | pause | resume | next | prev");
  Serial.println("Other: vol 0..30 | status | help");
}

bool startsWith(const char* text, const char* prefix) {
  return strncmp(text, prefix, strlen(prefix)) == 0;
}

void printDfMessage() {
  while (dfPlayer.available()) {
    uint8_t type = dfPlayer.readType();
    uint16_t value = dfPlayer.read();

    switch (type) {
      case DFPlayerPlayFinished:
        Serial.printf("Playback finished: %u\n", (unsigned)value);
        break;
      case DFPlayerError:
        Serial.printf("DFPlayer error code: %u\n", (unsigned)value);
        break;
      case DFPlayerCardInserted:
        Serial.println("SD card inserted");
        break;
      case DFPlayerCardRemoved:
        Serial.println("SD card removed");
        break;
      case DFPlayerCardOnline:
        Serial.println("SD card online");
        break;
      default:
        Serial.printf("DFPlayer event %u: %u\n", (unsigned)type, (unsigned)value);
        break;
    }
  }
}

bool parseFolderTrack(const char* text, uint8_t& folder, uint8_t& file) {
  const char* p = text;
  while (*p != '\0' && (*p < '0' || *p > '9')) {
    p++;
  }

  if (*p == '\0') {
    return false;
  }

  const char* slash = strchr(p, '/');
  if (slash == nullptr || slash == p) {
    return false;
  }

  int parsedFolder = atoi(p);
  int parsedFile = atoi(slash + 1);

  if (parsedFolder < 1 || parsedFolder > 99 || parsedFile < 1 || parsedFile > 255) {
    return false;
  }

  folder = static_cast<uint8_t>(parsedFolder);
  file = static_cast<uint8_t>(parsedFile);
  return true;
}

void handleCommand(const char* command) {
  while (*command == ' ' || *command == '\t') {
    command++;
  }

  if (*command == '\0') {
    return;
  }

  if (startsWith(command, "help") || command[0] == '?') {
    printHelp();
    return;
  }

  if (startsWith(command, "stop")) {
    dfPlayer.stop();
    Serial.println("Stop");
    return;
  }

  if (startsWith(command, "pause")) {
    dfPlayer.pause();
    Serial.println("Pause");
    return;
  }

  if (startsWith(command, "resume") || startsWith(command, "start")) {
    dfPlayer.start();
    Serial.println("Resume");
    return;
  }

  if (startsWith(command, "next")) {
    dfPlayer.next();
    Serial.println("Next");
    return;
  }

  if (startsWith(command, "prev") || startsWith(command, "previous")) {
    dfPlayer.previous();
    Serial.println("Previous");
    return;
  }

  if (startsWith(command, "volume") || startsWith(command, "vol")) {
    const char* valueText = command + (startsWith(command, "volume") ? strlen("volume") : strlen("vol"));
    int level = atoi(valueText);

    if (level < 0) {
      level = 0;
    } else if (level > MAX_VOLUME) {
      level = MAX_VOLUME;
    }

    dfPlayer.volume(static_cast<uint8_t>(level));
    Serial.printf("Volume: %d\n", level);
    return;
  }

  if (startsWith(command, "status") || startsWith(command, "state")) {
    Serial.printf("State: %d\n", dfPlayer.readState());
    Serial.printf("Volume: %d\n", dfPlayer.readVolume());
    return;
  }

  if (startsWith(command, "counts")) {
    Serial.printf("Folder 01: %d file\n", dfPlayer.readFileCountsInFolder(1));
    Serial.printf("Folder 02: %d file\n", dfPlayer.readFileCountsInFolder(2));
    return;
  }

  if (startsWith(command, "current")) {
    Serial.printf("Current file: %d\n", dfPlayer.readCurrentFileNumber());
    return;
  }

  if (startsWith(command, "large")) {
    uint8_t folder = 0;
    uint8_t file = 0;
    if (parseFolderTrack(command + strlen("large"), folder, file)) {
      dfPlayer.playLargeFolder(folder, file);
      Serial.printf("Playing large %02u/%03u.mp3\n", (unsigned)folder, (unsigned)file);
    } else {
      Serial.println("Format: large 02/011");
    }
    return;
  }

  uint8_t folder = 0;
  uint8_t file = 0;
  if (parseFolderTrack(command, folder, file)) {
    dfPlayer.playFolder(folder, file);
    Serial.printf("Playing %02u/%03u.mp3\n", (unsigned)folder, (unsigned)file);
    return;
  }

  Serial.println("Unknown command. Type 'help'.");
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(100);

  Serial2.begin(DFPLAYER_BAUD, SERIAL_8N1, DFPLAYER_RX_PIN, DFPLAYER_TX_PIN);
  dfPlayer.setTimeOut(1000);

  Serial.printf("DFPlayer UART: ESP RX=GPIO%u, ESP TX=GPIO%u, %u baud\n",
                (unsigned)DFPLAYER_RX_PIN,
                (unsigned)DFPLAYER_TX_PIN,
                (unsigned)DFPLAYER_BAUD);

  if (dfPlayer.begin(Serial2)) {
    Serial.println("DFPlayer detected");
  } else {
    Serial.println("DFPlayer not detected: check 5V power, GND, TX/RX and SD card");
  }

  dfPlayer.outputDevice(DFPLAYER_DEVICE_SD);
  dfPlayer.EQ(DFPLAYER_EQ_NORMAL);
  dfPlayer.volume(DEFAULT_VOLUME);
  printDfMessage();
  printHelp();
}

void loop() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      inputBuffer[inputLength] = '\0';
      handleCommand(inputBuffer);
      inputLength = 0;
    } else if (inputLength < sizeof(inputBuffer) - 1) {
      inputBuffer[inputLength++] = c;
    }
  }

  printDfMessage();
  delay(5);
}
