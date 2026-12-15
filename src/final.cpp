#include <Arduino.h>
#include <DFRobotDFPlayerMini.h>
#include <FastLED.h>

static constexpr uint32_t SERIAL_BAUD = 115200;
static constexpr uint32_t DFPLAYER_BAUD = 9600;
static constexpr int DFPLAYER_RX_PIN = 16;
static constexpr int DFPLAYER_TX_PIN = 17;
static constexpr uint8_t DEFAULT_VOLUME = 30;

static constexpr uint8_t DATA_PIN = 33;
static constexpr uint16_t NUM_LEDS = 86;
static constexpr uint8_t LED_BRIGHTNESS = 64;
static constexpr uint16_t BLINK_INTERVAL_MS = 250;
static constexpr uint16_t SIM_STEP_MS = 120;  // hanya dipakai simulasi lama (bahasa tanpa timeline)

// --- Simulasi mengikuti narasi (timeline) ---
// Timeline dibuat dari audio simulasi: Indonesia (63 detik) dan English (66,9 detik).
// Nomor folder SD card tiap bahasa. Cocok dengan tabel durasi: folder 1 = 63 detik (audio Indonesia),
// folder 2 = 66 detik (audio English). Jika saat tes suaranya terbalik, tukar kedua angka ini.
static constexpr uint8_t FOLDER_INDONESIA = 1;
static constexpr uint8_t FOLDER_ENGLISH = 2;
static constexpr uint16_t SIM_FRAME_MS = 20;           // interval render LED timeline (50 fps)
// Latensi DFPlayer dari perintah play sampai suara keluar. Naikkan jika LED terlalu CEPAT
// dibanding suara, turunkan jika LED terlalu LAMBAT. Mulai dari 200, geser per 50-100 ms.
static constexpr uint16_t SIM_SYNC_OFFSET_MS = 200;

static constexpr uint8_t SENSOR_COUNT = 14;
static constexpr int SENSOR_PINS[SENSOR_COUNT] = {
    36, 39, 32, 25, 21, 13, 14, 27, 26, 23, 22, 19, 18, 4};

static constexpr const char* SENSOR_NAMES[SENSOR_COUNT] = {
    "power", "petunjuk", "bahasa", "materi", "simulasi",
    "hidung", "faring", "laring", "bronkus", "bronkiolus",
    "alveolus", "lagu", "paruparu", "trakea"};

static constexpr bool TOUCH_ACTIVE_LEVEL = HIGH;
static constexpr uint32_t DEBOUNCE_MS = 50;

// Durasi audio (detik) per sensor, diisi manual karena DFPlayer tidak memberi feedback.
// Dipakai untuk lama efek LED menyala. Audio TIDAK dikunci: semua tombol bisa menginterupsi.
// Urutan indeks = urutan SENSOR_NAMES. Nama tabel mengikuti BAHASA-nya (bukan nomor folder).
//                                                              power pet bhs mat sim hid far lar bron bkls alv lagu paru trak
static constexpr uint16_t AUDIO_SEC_INDONESIA[SENSOR_COUNT] = {0, 13, 0, 8, 63, 26, 28, 36, 31, 33, 43, 122, 34, 45};  // folder 1
static constexpr uint16_t AUDIO_SEC_ENGLISH[SENSOR_COUNT]   = {0, 13, 0, 8, 66, 22, 28, 31, 31, 33, 43, 123, 32, 41};  // folder 2

// Tambahan detik LED menyala SETELAH durasi audio.
// Durasi LED = durasi audio + nilai di sini, dipisah per bahasa untuk fine tuning.
//                                                                  power pet bhs mat sim hid far lar bron bkls alv lagu paru trak
static constexpr uint16_t LED_EXTRA_SEC_INDONESIA[SENSOR_COUNT] = {0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0};  // folder 1
static constexpr uint16_t LED_EXTRA_SEC_ENGLISH[SENSOR_COUNT]   = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};  // folder 2

struct LedPart {
  const uint8_t* leds;
  uint8_t count;
  CRGB color;
};

static const uint8_t LED_HIDUNG[] = {1, 2};
static const uint8_t LED_FARING[] = {16, 17};
static const uint8_t LED_LARING[] = {20, 21, 22};
static const uint8_t LED_TRAKEA[] = {29, 30, 31};
static const uint8_t LED_BRONKUS[] = {40, 41, 46};
static const uint8_t LED_BRONKIOLUS[] = {85, 86};
static const uint8_t LED_PARUPARU[] = {83, 84};
static const uint8_t LED_ALVEOLUS[] = {0};

static const LedPart PART_HIDUNG = {LED_HIDUNG, 2, CRGB::Cyan};
static const LedPart PART_FARING = {LED_FARING, 2, CRGB(0, 255, 0)};
static const LedPart PART_LARING = {LED_LARING, 3, CRGB::Yellow};
static const LedPart PART_TRAKEA = {LED_TRAKEA, 3, CRGB::OrangeRed};
static const LedPart PART_BRONKUS = {LED_BRONKUS, 3, CRGB::Blue};
static const LedPart PART_BRONKIOLUS = {LED_BRONKIOLUS, 2, CRGB::Magenta};
static const LedPart PART_PARUPARU = {LED_PARUPARU, 2, CRGB(128, 0, 255)};
static const LedPart PART_ALVEOLUS = {LED_ALVEOLUS, 0, CRGB::White};

static DFRobotDFPlayerMini dfPlayer;
static CRGB leds[NUM_LEDS];

static bool powerOn = false;
static bool materiMode = false;  // true = tombol organ boleh dipakai (syarat: S4 materi ditekan)
static uint8_t currentFolder = FOLDER_INDONESIA;

static bool lastRaw[SENSOR_COUNT];
static bool stableTouch[SENSOR_COUNT];
static uint32_t lastChangeMs[SENSOR_COUNT];

enum class LedMode : uint8_t { Off, OrganBlink, Simulation };
static LedMode ledMode = LedMode::Off;
static const LedPart* activePart = nullptr;
static bool blinkOn = false;
static uint32_t lastBlinkMs = 0;
static uint32_t ledStartMs = 0;
static uint32_t ledDurationMs = 0;

static bool simInhale = true;
static int16_t simStep = 0;
static uint32_t lastSimMs = 0;
struct SimSeg;
struct SimTimeline;
static const SimTimeline* simActive = nullptr;  // timeline yang sedang dipakai (nullptr = sapuan berulang)
static int8_t simSegLast = -1;     // segmen timeline terakhir (untuk log Serial)

static constexpr uint8_t TRUNK_START = 1;
static constexpr uint8_t TRUNK_END = 35;
static constexpr uint8_t RIGHT_START = 37;
static constexpr uint8_t RIGHT_END = 58;
static constexpr uint8_t LEFT_START = 59;
static constexpr uint8_t LEFT_END = 84;
static constexpr uint8_t LEFT_TAIL_START = 85;
static constexpr uint8_t LEFT_TAIL_END = 86;

const char* folderName(uint8_t folder) {
  return folder == FOLDER_INDONESIA ? "Indonesia (01)" : "English (02)";
}

// Kode error DFPlayer (lihat DFRobotDFPlayerMini.h)
const char* dfErrorName(uint16_t code) {
  switch (code) {
    case 1: return "Busy / SD card tidak terdeteksi";
    case 2: return "Sleeping";
    case 3: return "Serial salah format";
    case 4: return "Checksum tidak cocok";
    case 5: return "Index file di luar jangkauan";
    case 6: return "File tidak ditemukan (FileMismatch)";
    case 7: return "Advertise";
    default: return "Unknown";
  }
}

uint16_t ledIdx(uint8_t oneBased) {
  if (oneBased < 1 || oneBased > NUM_LEDS) {
    return 0;
  }
  return static_cast<uint16_t>(oneBased - 1);
}

void clearLeds() {
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  FastLED.show();
}

void showPart(const LedPart& part, bool on) {
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  if (on) {
    for (uint8_t i = 0; i < part.count; i++) {
      leds[ledIdx(part.leds[i])] = part.color;
    }
  }
  FastLED.show();
}

void stopLedEffect(const char* reason = "perintah lain");

void startOrganBlink(const LedPart& part, uint32_t durationMs) {
  if (part.count == 0) {
    stopLedEffect("part tanpa mapping");
    Serial.println("[LED] Part ini belum punya mapping LED");
    return;
  }
  ledMode = LedMode::OrganBlink;
  activePart = &part;
  blinkOn = true;
  ledStartMs = millis();
  lastBlinkMs = ledStartMs;  // fase ON pertama harus tampil penuh BLINK_INTERVAL_MS
  ledDurationMs = durationMs;
  Serial.printf("[LED] Blink organ, nyala %lu detik\n", (unsigned long)(durationMs / 1000));
  showPart(part, true);
}

void stopLedEffect(const char* reason) {
  if (ledMode != LedMode::Off) {
    Serial.printf("[LED] OFF (%s) setelah %lu ms dari %lu ms\n",
                  reason, (unsigned long)(millis() - ledStartMs), (unsigned long)ledDurationMs);
  }
  ledMode = LedMode::Off;
  activePart = nullptr;
  blinkOn = false;
  clearLeds();
}

uint16_t simMaxStep() {
  uint16_t trunkSteps = TRUNK_END - TRUNK_START + 1;
  uint16_t rightSteps = RIGHT_END - RIGHT_START + 1;
  uint16_t leftSteps = (LEFT_END - LEFT_START + 1) + (LEFT_TAIL_END - LEFT_TAIL_START + 1);
  uint16_t branchSteps = rightSteps > leftSteps ? rightSteps : leftSteps;
  return static_cast<uint16_t>(trunkSteps + branchSteps);
}

// Gambar satu titik cahaya di posisi jalur 'pos' (0 .. simMaxStep()-1):
//   pos 0..34  = trunk (LED 1..35), pos 35..62 = dua cabang (kanan & kiri jalan bersamaan).
// Cabang kanan lebih pendek (22 LED) dari kiri (28 LED), jadi posisinya diskalakan agar
// kedua cabang sampai di ujung pada saat yang sama.
void renderSimPos(uint16_t pos, const CRGB& color) {
  fill_solid(leds, NUM_LEDS, CRGB::Black);

  uint16_t trunkSteps = TRUNK_END - TRUNK_START + 1;
  uint16_t maxStep = simMaxStep();
  if (pos >= maxStep) {
    pos = maxStep - 1;
  }

  if (pos < trunkSteps) {
    uint8_t led = static_cast<uint8_t>(TRUNK_START + pos);
    leds[ledIdx(led)] = color;
  } else {
    uint16_t branchPos = static_cast<uint16_t>(pos - trunkSteps);
    uint16_t rightCount = RIGHT_END - RIGHT_START + 1;
    uint16_t leftMainCount = LEFT_END - LEFT_START + 1;
    uint16_t leftCount = leftMainCount + (LEFT_TAIL_END - LEFT_TAIL_START + 1);

    uint16_t rightPos = (leftCount > 1) ? (branchPos * (rightCount - 1)) / (leftCount - 1) : 0;
    leds[ledIdx(static_cast<uint8_t>(RIGHT_START + rightPos))] = color;

    if (branchPos < leftMainCount) {
      leds[ledIdx(static_cast<uint8_t>(LEFT_START + branchPos))] = color;
    } else {
      uint16_t tailPos = static_cast<uint16_t>(branchPos - leftMainCount);
      uint8_t tailLed = static_cast<uint8_t>(LEFT_TAIL_START + tailPos);
      if (tailLed <= LEFT_TAIL_END) {
        leds[ledIdx(tailLed)] = color;
      }
    }
  }

  FastLED.show();
}

// Simulasi lama: menyapu bolak-balik terus (dipakai bahasa yang belum punya timeline)
void renderSimulationFrame() {
  uint16_t maxStep = simMaxStep();
  uint16_t pos = simInhale
                     ? static_cast<uint16_t>(simStep)
                     : static_cast<uint16_t>(maxStep - 1 - simStep);
  CRGB color = simInhale ? CRGB(0, 180, 255) : CRGB(255, 80, 0);
  renderSimPos(pos, color);
}

// ===================== Timeline simulasi (narasi Indonesia) =====================
// Waktu 'ms' dihitung dari awal file audio (detik ke-0 di file = 0).
// Posisi 'pos' = indeks jalur (lihat renderSimPos). Titik cahaya bergerak linier antar keyframe,
// jadi tepat berada di organ saat organnya disebut. Waktu diambil dari subtitle karaoke
// video (akurasi sekitar +-0,2 detik); fine-tune lewat angka di sini atau SIM_SYNC_OFFSET_MS.
struct SimKey {
  uint32_t ms;
  int16_t pos;
};

enum class SimKind : uint8_t { Dot, TipBlink };

struct SimSeg {
  uint32_t startMs;
  uint32_t endMs;
  SimKind kind;
  CRGB color;
  const SimKey* keys;
  uint8_t keyCount;
};

// ----- INDONESIA (folder 1, audio 63,1 detik) -----
// Udara MASUK (biru)
static const SimKey SIM_KEYS_IN_IND[] = {
    {8000, 0},    // mulai, "udara masuk melalui ..."
    {8600, 1},    // 8,5  hidung  (LED 1-2)
    {10300, 15},  // 10,3 faring  (LED 16-17)
    {11700, 20},  // 11,7 laring  (LED 20-22)
    {16500, 29},  // 16,5 trachea (LED 29-31); 13-16 "udara bergerak turun"
    {19000, 31},  // 17,8-19 "perhatikan jalurnya" (pelan)
    {22000, 35},  // 22,0 bronchus, titik terbelah kanan & kiri
    {23200, 40},  // 22,6 kanan, 23,2 kiri
    {24500, 42},  // 24,5 "kemudian, menuju ..."
    {28000, 56},  // 26-28 bronchiolus "yang lebih kecil"
    {30400, 62},  // 30,4 sampai di alveolus (ujung cabang)
};

// Udara KELUAR (oranye): alveolus -> bronchiolus -> bronchus -> trachea -> laring -> faring -> hidung
static const SimKey SIM_KEYS_OUT_IND[] = {
    {52900, 62},  // 52,9 "dari alveolus"
    {54100, 48},  // 54,1 bronchiolus
    {55200, 38},  // 55,2 bronchus
    {56600, 29},  // 56,6 trachea
    {57800, 20},  // 57,8 laring
    {58900, 15},  // 58,9 faring
    {60400, 8},   // 60,4 "kemudian keluar"
    {61900, 1},   // 61,9 "melalui hidung"
    {62400, 0},
};

static const CRGB SIM_COLOR_IN = CRGB(0, 180, 255);
static const CRGB SIM_COLOR_OUT = CRGB(255, 80, 0);

static const SimSeg SIM_SEGS_IND[] = {
    {8000, 30400, SimKind::Dot, SIM_COLOR_IN, SIM_KEYS_IN_IND, sizeof(SIM_KEYS_IN_IND) / sizeof(SimKey)},
    {30400, 40800, SimKind::TipBlink, SIM_COLOR_IN, nullptr, 0},   // alveolus: pertukaran gas, O2 masuk darah
    {40800, 52900, SimKind::TipBlink, SIM_COLOR_OUT, nullptr, 0},  // CO2 masuk alveolus, "hembuskan nafas perlahan"
    {52900, 62400, SimKind::Dot, SIM_COLOR_OUT, SIM_KEYS_OUT_IND, sizeof(SIM_KEYS_OUT_IND) / sizeof(SimKey)},
};

// ----- ENGLISH (folder 2, audio 66,9 detik) -----
// Udara MASUK (biru)
static const SimKey SIM_KEYS_IN_ENG[] = {
    {7700, 0},     // "First, air enters through the nose,"
    {8400, 1},     // 8,4  nose     (LED 1-2)
    {10500, 15},   // 10,5 pharynx  (LED 16-17)
    {11500, 20},   // 11,4 larynx   (LED 20-22)
    {16300, 29},   // 16,2 trachea  (LED 29-31); 12,6-16 "after that, down through the"
    {20500, 31},   // 17-21 jeda pelan: "from the trachea,"
    {22400, 35},   // 22,2 "the air enters" -> titik terbelah kanan & kiri
    {23400, 40},   // 23,4 right, 24,2 left
    {25000, 42},   // 24,6 bronchi
    {26800, 44},   // 26,8 "it travels through"
    {28800, 52},   // 28,8 bronchioles
    {31500, 59},   // 30,4 "until it finally"
    {32400, 62},   // 32,4 alveoli (ujung cabang)
};

// Udara KELUAR (oranye)
static const SimKey SIM_KEYS_OUT_ENG[] = {
    {55600, 62},   // 55,6 "from the alveoli"
    {57200, 48},   // 57,2 bronchioles
    {58800, 38},   // 58,8 bronchi
    {60400, 29},   // 60,4 trachea
    {61300, 20},   // 61,2 larynx
    {62400, 15},   // 62,4 pharynx
    {66000, 1},    // 66,0 "...through the nose" (63,6-66 "and finally leave the body")
    {66700, 0},
};

static const SimSeg SIM_SEGS_ENG[] = {
    {7700, 32400, SimKind::Dot, SIM_COLOR_IN, SIM_KEYS_IN_ENG, sizeof(SIM_KEYS_IN_ENG) / sizeof(SimKey)},
    {32400, 44000, SimKind::TipBlink, SIM_COLOR_IN, nullptr, 0},   // alveoli: gas exchange, oxygen ke darah
    {44000, 55600, SimKind::TipBlink, SIM_COLOR_OUT, nullptr, 0},  // CO2 masuk alveoli, "breathe out slowly"
    {55600, 66700, SimKind::Dot, SIM_COLOR_OUT, SIM_KEYS_OUT_ENG, sizeof(SIM_KEYS_OUT_ENG) / sizeof(SimKey)},
};

struct SimTimeline {
  const SimSeg* segs;
  uint8_t count;
  uint32_t endMs;
};

static const SimTimeline SIM_TIMELINE_IND = {SIM_SEGS_IND, sizeof(SIM_SEGS_IND) / sizeof(SimSeg), 62500};
static const SimTimeline SIM_TIMELINE_ENG = {SIM_SEGS_ENG, sizeof(SIM_SEGS_ENG) / sizeof(SimSeg), 66800};

// nullptr = folder ini belum punya timeline (pakai sapuan berulang)
const SimTimeline* simTimelineForFolder(uint8_t folder) {
  if (folder == FOLDER_INDONESIA) return &SIM_TIMELINE_IND;
  if (folder == FOLDER_ENGLISH) return &SIM_TIMELINE_ENG;
  return nullptr;
}

const char* simSegName(uint8_t idx) {
  switch (idx) {
    case 0: return "Oksigen masuk: hidung -> alveolus";
    case 1: return "Alveolus: pertukaran gas (O2 masuk darah)";
    case 2: return "Alveolus: CO2 masuk, hembuskan nafas";
    case 3: return "CO2 keluar: alveolus -> hidung";
    default: return "?";
  }
}

// Gambar frame untuk waktu audio 'tMs' (ms sejak detik ke-0 file audio)
void renderSimTimeline(const SimTimeline& tl, uint32_t tMs) {
  for (uint8_t s = 0; s < tl.count; s++) {
    const SimSeg& seg = tl.segs[s];
    if (tMs < seg.startMs || tMs >= seg.endMs) {
      continue;
    }

    if (static_cast<int8_t>(s) != simSegLast) {
      simSegLast = static_cast<int8_t>(s);
      Serial.printf("[SIM] t=%lu ms: %s\n", (unsigned long)tMs, simSegName(s));
    }

    if (seg.kind == SimKind::Dot) {
      int32_t pos = seg.keys[seg.keyCount - 1].pos;
      for (uint8_t i = 0; i + 1 < seg.keyCount; i++) {
        if (tMs < seg.keys[i + 1].ms) {
          int32_t span = static_cast<int32_t>(seg.keys[i + 1].ms - seg.keys[i].ms);
          int32_t into = static_cast<int32_t>(tMs - seg.keys[i].ms);
          pos = seg.keys[i].pos + (static_cast<int32_t>(seg.keys[i + 1].pos) - seg.keys[i].pos) * into / span;
          break;
        }
      }
      if (pos < 0) {
        pos = 0;
      }
      renderSimPos(static_cast<uint16_t>(pos), seg.color);
    } else {
      // Ujung cabang (alveolus) berkedip
      bool on = (((tMs - seg.startMs) / BLINK_INTERVAL_MS) % 2) == 0;
      fill_solid(leds, NUM_LEDS, CRGB::Black);
      if (on) {
        leds[ledIdx(RIGHT_END)] = seg.color;
        for (uint8_t l = LEFT_TAIL_START; l <= LEFT_TAIL_END; l++) {
          leds[ledIdx(l)] = seg.color;
        }
      }
      FastLED.show();
    }
    return;
  }

  // Di luar semua segmen (sebelum mulai bicara): LED mati
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  FastLED.show();
}

void startSimulation(uint32_t durationMs) {
  ledMode = LedMode::Simulation;
  activePart = nullptr;
  simInhale = true;
  simStep = 0;
  simSegLast = -1;
  simActive = simTimelineForFolder(currentFolder);
  ledStartMs = millis();
  lastSimMs = ledStartMs;  // frame pertama tampil penuh SIM_STEP_MS
  ledDurationMs = durationMs;
  if (simActive != nullptr) {
    // Timeline mengatur sendiri kapan selesai; jangan dipotong oleh tabel durasi audio
    uint32_t needMs = simActive->endMs + SIM_SYNC_OFFSET_MS + 100;
    if (ledDurationMs < needMs) {
      ledDurationMs = needMs;
    }
  }
  Serial.printf("[LED] Simulasi, nyala %lu detik (%s)\n", (unsigned long)(ledDurationMs / 1000),
                simActive != nullptr ? "timeline narasi" : "sapuan berulang");
  if (simActive != nullptr) {
    clearLeds();  // LED mulai menyala sesuai timeline
    return;
  }
  renderSimulationFrame();
  Serial.println("[SIM] Oksigen masuk (turun)");
}

void updateLeds(uint32_t now) {
  // LED menyala selama durasi audio-nya, lalu mati
  if (ledMode != LedMode::Off && (now - ledStartMs) >= ledDurationMs) {
    stopLedEffect("durasi habis");
    return;
  }

  if (ledMode == LedMode::OrganBlink && activePart != nullptr) {
    if (lastBlinkMs != 0 && (now - lastBlinkMs) < BLINK_INTERVAL_MS) {
      return;
    }
    blinkOn = !blinkOn;
    showPart(*activePart, blinkOn);
    lastBlinkMs = now;
    return;
  }

  if (ledMode != LedMode::Simulation) {
    return;
  }

  if (simActive != nullptr) {
    // Waktu audio = waktu sejak perintah play dikurangi latensi DFPlayer
    int32_t tAudio = static_cast<int32_t>(now - ledStartMs) - static_cast<int32_t>(SIM_SYNC_OFFSET_MS);
    if (tAudio < 0) {
      return;
    }
    if (static_cast<uint32_t>(tAudio) >= simActive->endMs) {
      stopLedEffect("timeline selesai");
      return;
    }
    if ((now - lastSimMs) < SIM_FRAME_MS) {
      return;
    }
    lastSimMs = now;
    renderSimTimeline(*simActive, static_cast<uint32_t>(tAudio));
    return;
  }

  if (lastSimMs != 0 && (now - lastSimMs) < SIM_STEP_MS) {
    return;
  }

  lastSimMs = now;
  simStep++;

  if (simStep >= static_cast<int16_t>(simMaxStep())) {
    simStep = 0;
    simInhale = !simInhale;
    Serial.printf("[SIM] %s\n", simInhale ? "Oksigen masuk (turun)" : "CO2 keluar (naik)");
  }

  renderSimulationFrame();
}

bool isOrganSensor(uint8_t sensorNumber) {
  switch (sensorNumber) {
    case 6: case 7: case 8: case 9: case 10: case 11: case 13: case 14:
      return true;
    default:
      return false;
  }
}

const LedPart* partForSensor(uint8_t sensorNumber) {
  switch (sensorNumber) {
    case 6: return &PART_HIDUNG;
    case 7: return &PART_FARING;
    case 8: return &PART_LARING;
    case 9: return &PART_BRONKUS;
    case 10: return &PART_BRONKIOLUS;
    case 11: return &PART_ALVEOLUS;
    case 13: return &PART_PARUPARU;
    case 14: return &PART_TRAKEA;
    default: return nullptr;
  }
}

int mappedTrackForSensor(uint8_t sensorNumber) {
  switch (sensorNumber) {
    case 2: return 1;
    case 4: return 2;
    case 5: return 12;
    case 6: return 3;
    case 7: return 5;
    case 8: return 4;
    case 9: return 7;
    case 10: return 8;
    case 11: return 10;
    case 12: return 11;
    case 13: return 9;
    case 14: return 6;
    default: return -1;
  }
}

// Pesan dari DFPlayer hanya dicatat; tidak mengubah LED maupun state tombol.
void printDfMessages() {
  while (dfPlayer.available()) {
    uint8_t type = dfPlayer.readType();
    uint16_t value = dfPlayer.read();
    switch (type) {
      case DFPlayerPlayFinished:
        Serial.printf("[DFP] Finished: %u\n", (unsigned)value);
        break;
      case DFPlayerError:
        Serial.printf("[DFP] Error %u: %s\n", (unsigned)value, dfErrorName(value));
        break;
      case DFPlayerCardOnline:
        Serial.println("[DFP] SD card online");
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

// Durasi audio (ms) untuk sensor ini pada bahasa yang sedang aktif
uint32_t audioDurationMs(uint8_t sensorNumber) {
  uint16_t sec = (currentFolder == FOLDER_INDONESIA) ? AUDIO_SEC_INDONESIA[sensorNumber - 1]
                                                     : AUDIO_SEC_ENGLISH[sensorNumber - 1];
  return static_cast<uint32_t>(sec) * 1000UL;
}

// Durasi LED (ms) = durasi audio + tambahan khusus LED (sesuai bahasa aktif)
uint32_t ledDurationMsFor(uint8_t sensorNumber) {
  uint16_t extraSec = (currentFolder == FOLDER_INDONESIA) ? LED_EXTRA_SEC_INDONESIA[sensorNumber - 1]
                                                          : LED_EXTRA_SEC_ENGLISH[sensorNumber - 1];
  return audioDurationMs(sensorNumber) + static_cast<uint32_t>(extraSec) * 1000UL;
}

// Perintah play ke DFPlayer langsung mengganti track yang sedang berjalan (tanpa stop dulu),
// jadi menekan tombol lain otomatis menginterupsi audio sebelumnya.
void playTrack(uint8_t sensorNumber) {
  int track = mappedTrackForSensor(sensorNumber);
  if (track < 0) {
    return;
  }
  dfPlayer.playFolder(currentFolder, static_cast<uint8_t>(track));
  Serial.printf("[AUDIO] %s -> %02u/%03u.mp3 (%s)\n",
                SENSOR_NAMES[sensorNumber - 1],
                (unsigned)currentFolder,
                (unsigned)track,
                folderName(currentFolder));
}

void stopAudio() {
  dfPlayer.stop();
}

// Mode materi = syarat tombol organ bisa dipakai. Hanya S4 (materi) yang menyalakan;
// tombol kontrol lain (power, bahasa, petunjuk, simulasi, lagu) mematikannya.
void setMateriMode(bool on) {
  if (materiMode == on) {
    return;
  }
  materiMode = on;
  Serial.println(on ? "[STATE] Mode materi ON: tombol organ aktif"
                    : "[STATE] Mode materi OFF: tekan S4 (materi) lagi untuk mengaktifkan tombol organ");
}

void handleTouch(uint8_t sensorIndex) {
  uint8_t sensorNumber = sensorIndex + 1;
  const char* name = SENSOR_NAMES[sensorIndex];

  Serial.printf("[TOUCH] S%02u %-10s GPIO%d\n", (unsigned)sensorNumber, name, SENSOR_PINS[sensorIndex]);

  // ======================= KONTROL: POWER =======================
  if (sensorNumber == 1) {
    powerOn = !powerOn;
    setMateriMode(false);
    stopAudio();
    stopLedEffect(name);
    Serial.println(powerOn ? "[STATE] Power ON" : "[STATE] Power OFF");
    return;
  }

  if (!powerOn) {
    Serial.println("[BLOCK] Power OFF, tekan S1 dulu");
    return;
  }

  // ======================= TOMBOL ORGAN =======================
  // Hanya bisa dipakai saat mode materi ON. Boleh menginterupsi organ lain maupun audio materi.
  if (isOrganSensor(sensorNumber)) {
    if (!materiMode) {
      Serial.printf("[BLOCK] %s butuh mode materi (tekan S4 dulu)\n", name);
      return;
    }
    const LedPart* part = partForSensor(sensorNumber);
    if (part != nullptr) {
      startOrganBlink(*part, ledDurationMsFor(sensorNumber));
    }
    playTrack(sensorNumber);
    return;
  }

  // ======================= TOMBOL KONTROL =======================
  // Materi: menyalakan mode materi (syarat tombol organ)
  if (sensorNumber == 4) {
    setMateriMode(true);
    stopLedEffect(name);
    playTrack(sensorNumber);
    return;
  }

  // Kontrol lain (bahasa, petunjuk, simulasi, lagu): mematikan mode materi,
  // tombol organ baru aktif lagi setelah S4 ditekan.
  setMateriMode(false);

  if (sensorNumber == 3) {
    currentFolder = (currentFolder == FOLDER_INDONESIA) ? FOLDER_ENGLISH : FOLDER_INDONESIA;
    stopAudio();
    stopLedEffect(name);
    Serial.printf("[STATE] Bahasa -> %s\n", folderName(currentFolder));
    return;
  }

  if (sensorNumber == 2 || sensorNumber == 12) {  // petunjuk, lagu
    stopLedEffect(name);
    playTrack(sensorNumber);
    return;
  }

  if (sensorNumber == 5) {  // simulasi
    playTrack(sensorNumber);  // audio dulu, lalu jam LED dimulai tepat setelah perintah play
    startSimulation(ledDurationMsFor(sensorNumber));
    Serial.println("[STATE] Simulasi pernapasan aktif");
    return;
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(100);

  FastLED.addLeds<WS2811, DATA_PIN, RGB>(leds, NUM_LEDS);
  FastLED.setBrightness(LED_BRIGHTNESS);
  clearLeds();

  Serial2.begin(DFPLAYER_BAUD, SERIAL_8N1, DFPLAYER_RX_PIN, DFPLAYER_TX_PIN);
  dfPlayer.setTimeOut(1000);

  Serial.println("=== Poster Interaktif Final ===");
  Serial.printf("DFPlayer RX=GPIO%d TX=GPIO%d baud=%lu\n", DFPLAYER_RX_PIN, DFPLAYER_TX_PIN, (unsigned long)DFPLAYER_BAUD);
  Serial.printf("WS2811 DATA=GPIO%u LEDs=%u\n", (unsigned)DATA_PIN, (unsigned)NUM_LEDS);

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
    lastRaw[i] = digitalRead(SENSOR_PINS[i]) == TOUCH_ACTIVE_LEVEL;
    stableTouch[i] = lastRaw[i];
    lastChangeMs[i] = 0;
    Serial.printf("S%02u %-10s GPIO%d\n", (unsigned)i + 1, SENSOR_NAMES[i], SENSOR_PINS[i]);
  }

  if (dfPlayer.begin(Serial2)) {
    Serial.println("[DFP] Detected");
    dfPlayer.outputDevice(DFPLAYER_DEVICE_SD);
    dfPlayer.EQ(DFPLAYER_EQ_NORMAL);
    dfPlayer.volume(DEFAULT_VOLUME);
  } else {
    Serial.println("[DFP] Not detected - cek wiring/SD");
  }

  Serial.printf("[STATE] Power OFF, folder %s\n", folderName(currentFolder));
}

void loop() {
  uint32_t now = millis();

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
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

  updateLeds(millis());  // jangan pakai 'now' awal loop: handleTouch() bisa menyetel ledStartMs lebih baru
  printDfMessages();
  delay(5);
}