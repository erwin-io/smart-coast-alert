// receiver main.cpp
// LoRa + USB-Serial AI receiver
// Emergency packets are ACKed immediately and override/cancel all current work.

#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <LittleFS.h>
#include <FS.h>
#include <ArduinoJson.h>

// =========================
// Debug + AI serial (same USB serial)
// =========================
static const long SERIAL_BAUD = 115200;
#define AI_SERIAL Serial
static const long AI_SERIAL_BAUD = 115200;

static const char* AI_REQ_PREFIX = "@@AI_REQ@@";
static const char* AI_RES_PREFIX = "@@AI_RES@@";
static const uint32_t AI_SERIAL_TIMEOUT_MS = 15000UL;

// =========================
// LoRa pins
// =========================
static const int LORA_SCK  = 18;
static const int LORA_MISO = 19;
static const int LORA_MOSI = 23;
static const int LORA_SS   = 5;
static const int LORA_RST  = 27;
static const int LORA_DIO0 = 26;

// =========================
// Alarm output pins
// =========================
static const int RED_ALARM_PIN  = 25;
static const int BLUE_ALARM_PIN = 33;

// =========================
// Buzzer pin
// =========================
static const int BUZZER_PIN = 13;
static const int BUZZER_CHANNEL = 0;
static const int BUZZER_RESOLUTION = 8;

#define NOTE_E5  659
#define NOTE_B5  988
#define NOTE_C6  1047
#define NOTE_D6  1175
#define NOTE_E6  1319

// =========================
// Alarm timing
// =========================
static const uint32_t ALARM_DURATION_MS = 10000UL;
static const uint32_t ALARM_BLINK_MS = 350UL;
static const uint32_t ALARM_DEADTIME_MS = 25UL;

static const uint32_t EMERGENCY_BUTTON_ALARM_DURATION_MS = 10000UL;
static const uint32_t EMERGENCY_BUTTON_BLINK_MS = 250UL;

// =========================
// LoRa config
// =========================
static const long    LORA_FREQ = 433E6;
static const uint8_t LORA_SYNC_WORD = 0x34;
static const int     LORA_SPREADING_FACTOR = 7;
static const long    LORA_SIGNAL_BW = 250E3;
static const int     LORA_CODING_RATE = 5;
static const int     LORA_TX_POWER = 17;

static const uint16_t THIS_RECEIVER_ID  = 0x2001;
static const uint16_t ALLOWED_SENDER_ID = 0x1001;

static const uint32_t XTEA_KEY[4] = {
  0xA56BABCD,
  0x0000FACE,
  0x11223344,
  0x55667788
};

static const uint16_t PKT_MAGIC = 0x5343;
static const uint8_t  MSG_META = 1;
static const uint8_t  MSG_DATA = 2;
static const uint8_t  MSG_DONE = 3;
static const uint8_t  MSG_ACK  = 4;
static const uint8_t  MSG_EMERGENCY = 5;

static const size_t PAYLOAD_CHUNK = 220;
static const uint32_t RX_STALE_TIMEOUT_MS = 5000UL;
static const uint32_t RX_MAX_TRANSFER_MS  = 0UL;

static const int UPLOAD_SLOTS = 2;
static const char* RX_INCOMING_FILE = "/incoming.feat";
static const char* RX_QUEUE_FILES[UPLOAD_SLOTS] = {
  "/queue0.feat",
  "/queue1.feat"
};

static const uint32_t UPLOAD_RETRY_DELAY_MS = 1200;

#pragma pack(push, 1)
struct PacketHeader {
  uint16_t magic;
  uint8_t  msgType;
  uint16_t srcId;
  uint16_t dstId;
  uint32_t sessionId;
  uint16_t seq;
  uint16_t total;
  uint16_t payloadLen;
};

struct MetaPayload {
  uint32_t featureBytes;
  uint32_t nonce;
  uint16_t sampleRate;
  uint16_t fftSize;
  uint16_t hopSize;
  uint16_t timeFrames;
  uint16_t melBins;
  uint8_t  featureType;
  uint8_t  reserved;
};

struct AckPayload {
  uint16_t ackSeq;
  uint8_t  ackType;
};

struct EmergencyPayload {
  uint8_t emergencyType;
  uint8_t reserved;
  uint16_t buttonPin;
  uint32_t pressedMs;
};
#pragma pack(pop)

static_assert(sizeof(PacketHeader) == 17, "Unexpected PacketHeader size");

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
String g_logs[100];
volatile int g_logCount = 0;

SemaphoreHandle_t g_fsMutex = nullptr;
unsigned long g_lastStatusPrintMs = 0;

// =========================
// Alarm runtime state
// =========================
volatile bool g_alarmActive = false;
volatile uint32_t g_alarmStartMs = 0;
volatile uint32_t g_alarmEndMs = 0;
volatile uint32_t g_lastAlarmTriggerMs = 0;
volatile bool g_lastAlarmExplosion = false;
volatile uint32_t g_lastAlarmIgnoreLogMs = 0;

volatile bool g_emergencyButtonAlarmActive = false;
volatile uint32_t g_emergencyButtonAlarmStartMs = 0;
volatile uint32_t g_emergencyButtonAlarmEndMs = 0;

volatile bool g_cancelCurrentAiWork = false;
volatile bool g_emergencyOverrideActive = false;

volatile uint32_t g_lastEmergencyRxMs = 0;
volatile uint32_t g_emergencyRxCount = 0;
String g_lastEmergencyText = "";

bool g_uploadInProgress = false;
bool g_lastUploadOk = false;
bool g_lastExplosion = false;
String g_lastLabel = "";
float g_lastConfidence = 0.0f;
String g_lastAiResponse = "";
int g_lastAiCode = 0;

// =========================
// AI detail state
// =========================
String g_lastPredictedClass = "";
float g_lastPredictedClassConfidence = 0.0f;
float g_lastExplosionScore = 0.0f;
String g_lastDecisionReason = "";
String g_lastSerialMonitor = "";
float g_lastDbgMean = 0.0f;
float g_lastDbgStd = 0.0f;
float g_lastDbgLowMean = 0.0f;
float g_lastDbgHighFreqRatio = 0.0f;
float g_lastDbgLowFreqRatio = 0.0f;
float g_lastDbgTemporalChange = 0.0f;
float g_lastDbgBurstiness = 0.0f;

// =========================
// Serial AI runtime state
// =========================
String g_serialRxLine = "";
bool g_aiWaitingResponse = false;
int g_aiPendingSlot = -1;
uint32_t g_aiRequestSessionId = 0;
uint32_t g_aiRequestStartMs = 0;

struct QueueSlotMeta {
  bool used = false;
  bool uploadFailed = false;
  uint32_t sessionId = 0;
  uint32_t featureBytes = 0;
  uint16_t sampleRate = 16000;
  uint16_t fftSize = 512;
  uint16_t hopSize = 512;
  uint16_t timeFrames = 32;
  uint16_t melBins = 20;
  uint8_t  featureType = 1;
  uint32_t lastAttemptMs = 0;
  uint32_t failCount = 0;
};

QueueSlotMeta g_queueMeta[UPLOAD_SLOTS];

struct RxState {
  bool active = false;
  bool fileReady = false;
  bool lastReceiveOk = false;

  uint32_t sessionId = 0;
  uint32_t nonce = 0;
  uint32_t expectedSize = 0;
  uint16_t expectedSeq = 0;
  uint16_t totalChunks = 0;
  uint32_t bytesReceived = 0;

  uint16_t sampleRate = 16000;
  uint16_t fftSize = 512;
  uint16_t hopSize = 512;
  uint16_t timeFrames = 32;
  uint16_t melBins = 20;
  uint8_t  featureType = 1;

  int lastRssi = 0;
  float lastSnr = 0.0f;

  uint32_t receiveStartMs = 0;
  uint32_t lastPacketMs = 0;
  uint32_t lastFinishMs = 0;
  uint32_t totalCompleted = 0;

  File tempFile;
};

RxState g_rx;

void addLog(const String& s) {
  Serial.println(s);
  portENTER_CRITICAL(&g_mux);
  if (g_logCount < 100) g_logs[g_logCount++] = s;
  else {
    for (int i = 1; i < 100; i++) g_logs[i - 1] = g_logs[i];
    g_logs[99] = s;
  }
  portEXIT_CRITICAL(&g_mux);
}

// =========================
// Buzzer helpers
// =========================
void buzzerTone(int freq) {
  if (freq <= 0) ledcWriteTone(BUZZER_CHANNEL, 0);
  else ledcWriteTone(BUZZER_CHANNEL, freq);
}

void buzzerStop() {
  ledcWriteTone(BUZZER_CHANNEL, 0);
}

void sirenExplosionStep(uint32_t now) {
  static int freq = 600;
  static bool rising = true;
  static uint32_t lastStep = 0;

  if (now - lastStep < 5) return;
  lastStep = now;

  buzzerTone(freq);

  if (rising) {
    freq += 4;
    if (freq >= 1300) rising = false;
  } else {
    freq -= 4;
    if (freq <= 600) rising = true;
  }
}

void sirenEmergencyStep(uint32_t now) {
  static int mode = 0;
  static int freq = 600;
  static bool rising = true;
  static uint32_t lastStep = 0;
  static uint32_t modeStart = 0;

  if (modeStart == 0) modeStart = now;

  if (now - modeStart > 2000) {
    mode = (mode + 1) % 3;
    modeStart = now;
  }

  if (mode == 0) {
    if (now - lastStep < 2) return;
    lastStep = now;
    buzzerTone(freq);

    if (rising) {
      freq += 20;
      if (freq >= 1300) rising = false;
    } else {
      freq -= 20;
      if (freq <= 600) rising = true;
    }
  }
  else if (mode == 1) {
    if (now - lastStep < 300) return;
    lastStep = now;
    static bool hi = false;
    hi = !hi;
    buzzerTone(hi ? NOTE_B5 : NOTE_E5);
  }
  else {
    if (now - lastStep < 3) return;
    lastStep = now;
    freq += 60;
    if (freq > 1300) freq = 600;
    buzzerTone(freq);
  }
}

// =========================
// Alarm helpers
// =========================
void setAlarmOutputs(bool redOn, bool blueOn) {
  digitalWrite(RED_ALARM_PIN, LOW);
  digitalWrite(BLUE_ALARM_PIN, LOW);
  delay(ALARM_DEADTIME_MS);

  digitalWrite(RED_ALARM_PIN,  redOn  ? HIGH : LOW);
  digitalWrite(BLUE_ALARM_PIN, blueOn ? HIGH : LOW);
}

void stopAlarmOutputs() {
  setAlarmOutputs(false, false);
}

uint32_t alarmRemainingMs() {
  if (!g_alarmActive) return 0;
  uint32_t now = millis();
  if ((int32_t)(g_alarmEndMs - now) <= 0) return 0;
  return g_alarmEndMs - now;
}

uint32_t emergencyButtonAlarmRemainingMs() {
  if (!g_emergencyButtonAlarmActive) return 0;
  uint32_t now = millis();
  if ((int32_t)(g_emergencyButtonAlarmEndMs - now) <= 0) return 0;
  return g_emergencyButtonAlarmEndMs - now;
}

void resetRxState(bool keepLastReceiveOk = true) {
  if (g_rx.tempFile) {
    g_rx.tempFile.flush();
    g_rx.tempFile.close();
  }

  bool prevOk = g_rx.lastReceiveOk;

  g_rx.active = false;
  g_rx.fileReady = false;
  g_rx.lastReceiveOk = keepLastReceiveOk ? prevOk : false;
  g_rx.sessionId = 0;
  g_rx.nonce = 0;
  g_rx.expectedSize = 0;
  g_rx.expectedSeq = 0;
  g_rx.totalChunks = 0;
  g_rx.bytesReceived = 0;
  g_rx.sampleRate = 16000;
  g_rx.fftSize = 512;
  g_rx.hopSize = 512;
  g_rx.timeFrames = 32;
  g_rx.melBins = 20;
  g_rx.featureType = 1;
  g_rx.receiveStartMs = 0;
  g_rx.lastPacketMs = 0;
}

void clearQueueSlot(int slot);
bool fsRemoveIfExists(const char* path);

void clearAllQueuesAndAiForEmergency() {
  // Cancel current AI request immediately
  g_cancelCurrentAiWork = true;
  g_aiWaitingResponse = false;
  g_uploadInProgress = false;
  g_aiPendingSlot = -1;
  g_aiRequestSessionId = 0;
  g_aiRequestStartMs = 0;
  g_serialRxLine = "";

  // Abort active receive and remove incoming partial file
  if (xSemaphoreTake(g_fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
    if (g_rx.tempFile) {
      g_rx.tempFile.flush();
      g_rx.tempFile.close();
    }
    xSemaphoreGive(g_fsMutex);
  }
  fsRemoveIfExists(RX_INCOMING_FILE);
  resetRxState(false);

  // Clear all queued feature uploads
  for (int i = 0; i < UPLOAD_SLOTS; i++) {
    clearQueueSlot(i);
  }

  addLog("[EMG] cleared all queued/current audio feature slots");
  addLog("[EMG] cancelled current AI wait/upload");
}

void forceAbortActiveReceiveForAlarm() {
  if (!g_rx.active) return;

  addLog("[ALARM] aborting active receive due to explosion alarm");

  if (xSemaphoreTake(g_fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
    if (g_rx.tempFile) {
      g_rx.tempFile.flush();
      g_rx.tempFile.close();
    }
    xSemaphoreGive(g_fsMutex);
  }

  fsRemoveIfExists(RX_INCOMING_FILE);

  g_rx.lastReceiveOk = false;
  g_rx.active = false;
  g_rx.fileReady = false;
  g_rx.sessionId = 0;
  g_rx.nonce = 0;
  g_rx.expectedSize = 0;
  g_rx.expectedSeq = 0;
  g_rx.totalChunks = 0;
  g_rx.bytesReceived = 0;
  g_rx.receiveStartMs = 0;
  g_rx.lastPacketMs = 0;
}

void triggerExplosionAlarm() {
  uint32_t now = millis();

  if (g_emergencyButtonAlarmActive || g_emergencyOverrideActive) {
    addLog("[ALARM] explosion alarm request ignored because emergency override is active");
    return;
  }

  if (g_alarmActive) {
    g_alarmStartMs = now;
    g_alarmEndMs = now + ALARM_DURATION_MS;
    g_lastAlarmTriggerMs = now;
    g_lastAlarmExplosion = true;
    addLog("[ALARM] explosion detected again -> alarm extended");
    return;
  }

  g_alarmActive = true;
  g_alarmStartMs = now;
  g_alarmEndMs = now + ALARM_DURATION_MS;
  g_lastAlarmTriggerMs = now;
  g_lastAlarmExplosion = true;
  g_lastAlarmIgnoreLogMs = 0;

  addLog("[ALARM] EXPLOSION DETECTED -> emergency alarm started");
  forceAbortActiveReceiveForAlarm();
}

void triggerEmergencyButtonAlarm() {
  uint32_t now = millis();

  // Emergency always overrides explosion
  g_alarmActive = false;
  g_alarmStartMs = 0;
  g_alarmEndMs = 0;

  g_emergencyOverrideActive = true;
  g_emergencyButtonAlarmActive = true;
  g_emergencyButtonAlarmStartMs = now;
  g_emergencyButtonAlarmEndMs = now + EMERGENCY_BUTTON_ALARM_DURATION_MS;

  buzzerStop();
  stopAlarmOutputs();
  digitalWrite(BLUE_ALARM_PIN, LOW);
  digitalWrite(RED_ALARM_PIN, LOW);

  addLog("[EMG] emergency button alarm started -> RED blink 20 seconds");
  addLog("[EMG] explosion alarm cancelled and emergency override active");
}

void alarmTask(void* param) {
  (void)param;

  bool explosionState = false;
  uint32_t lastExplosionToggle = 0;

  bool emergencyRedState = false;
  uint32_t lastEmergencyToggle = 0;

  stopAlarmOutputs();
  buzzerStop();

  for (;;) {
    uint32_t now = millis();

    if (g_emergencyButtonAlarmActive) {
      if ((int32_t)(now - g_emergencyButtonAlarmEndMs) >= 0) {
        g_emergencyButtonAlarmActive = false;
        g_emergencyOverrideActive = false;
        buzzerStop();
        stopAlarmOutputs();
        addLog("[EMG] emergency button alarm ended");
        lastEmergencyToggle = 0;
        emergencyRedState = false;
        delay(20);
        continue;
      }

      if (lastEmergencyToggle == 0 || (now - lastEmergencyToggle) >= EMERGENCY_BUTTON_BLINK_MS) {
        emergencyRedState = !emergencyRedState;
        lastEmergencyToggle = now;
        digitalWrite(BLUE_ALARM_PIN, LOW);
        digitalWrite(RED_ALARM_PIN, emergencyRedState ? HIGH : LOW);
      }

      sirenEmergencyStep(now);
      delay(10);
      continue;
    }

    if (g_alarmActive) {
      if ((int32_t)(now - g_alarmEndMs) >= 0) {
        g_alarmActive = false;
        buzzerStop();
        stopAlarmOutputs();
        addLog("[ALARM] emergency alarm ended -> receiver back to normal");
        lastExplosionToggle = 0;
        explosionState = false;
        delay(20);
        continue;
      }

      if (lastExplosionToggle == 0 || (now - lastExplosionToggle) >= ALARM_BLINK_MS) {
        explosionState = !explosionState;
        lastExplosionToggle = now;

        digitalWrite(RED_ALARM_PIN, LOW);
        digitalWrite(BLUE_ALARM_PIN, LOW);
        delay(ALARM_DEADTIME_MS);

        if (explosionState) {
          digitalWrite(RED_ALARM_PIN, HIGH);
          digitalWrite(BLUE_ALARM_PIN, LOW);
        } else {
          digitalWrite(RED_ALARM_PIN, LOW);
          digitalWrite(BLUE_ALARM_PIN, HIGH);
        }
      }

      sirenExplosionStep(now);
      delay(10);
      continue;
    }

    buzzerStop();
    stopAlarmOutputs();
    delay(10);
  }
}

// =========================
// Crypto / FS helpers
// =========================
void xtea_encipher(uint32_t v[2], const uint32_t key[4]) {
  uint32_t v0 = v[0], v1 = v[1], sum = 0, delta = 0x9E3779B9;
  for (uint32_t i = 0; i < 32; i++) {
    v0 += ((((v1 << 4) ^ (v1 >> 5)) + v1) ^ (sum + key[sum & 3]));
    sum += delta;
    v1 += ((((v0 << 4) ^ (v0 >> 5)) + v0) ^ (sum + key[(sum >> 11) & 3]));
  }
  v[0] = v0;
  v[1] = v1;
}

void xteaCtrCrypt(uint8_t* data, size_t len, uint32_t nonce, uint32_t counterBase) {
  uint32_t ctr = counterBase;
  size_t offset = 0;
  while (offset < len) {
    uint32_t block[2];
    block[0] = nonce;
    block[1] = ctr++;
    xtea_encipher(block, XTEA_KEY);
    uint8_t stream[8];
    memcpy(stream, block, 8);
    for (int i = 0; i < 8 && offset < len; i++, offset++) {
      data[offset] ^= stream[i];
    }
  }
}

void sendAck(uint32_t sessionId, uint16_t seq, uint8_t ackType) {
  PacketHeader hdr{};
  hdr.magic = PKT_MAGIC;
  hdr.msgType = MSG_ACK;
  hdr.srcId = THIS_RECEIVER_ID;
  hdr.dstId = ALLOWED_SENDER_ID;
  hdr.sessionId = sessionId;
  hdr.seq = seq;
  hdr.total = 0;
  hdr.payloadLen = sizeof(AckPayload);

  AckPayload ack{};
  ack.ackSeq = seq;
  ack.ackType = ackType;

  LoRa.beginPacket();
  LoRa.write((uint8_t*)&hdr, sizeof(hdr));
  LoRa.write((uint8_t*)&ack, sizeof(ack));
  LoRa.endPacket();

  addLog("[ACK] sent session=" + String(sessionId) +
         " seq=" + String(seq) +
         " ackType=" + String(ackType));
}

bool fsRemoveIfExists(const char* path) {
  if (!path) return false;
  if (xSemaphoreTake(g_fsMutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;

  bool removed = false;
  File f = LittleFS.open(path, "r");
  if (f) {
    f.close();
    removed = LittleFS.remove(path);
  }

  xSemaphoreGive(g_fsMutex);
  return removed;
}

bool fsCopyFile(const char* srcPath, const char* dstPath) {
  if (xSemaphoreTake(g_fsMutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;

  File src = LittleFS.open(srcPath, "r");
  if (!src) {
    xSemaphoreGive(g_fsMutex);
    return false;
  }

  File dst = LittleFS.open(dstPath, "w");
  if (!dst) {
    src.close();
    xSemaphoreGive(g_fsMutex);
    return false;
  }

  uint8_t buf[256];
  bool ok = true;

  while (src.available()) {
    size_t n = src.read(buf, sizeof(buf));
    if (n == 0) break;
    if (dst.write(buf, n) != n) {
      ok = false;
      break;
    }
  }

  dst.flush();
  dst.close();
  src.close();

  if (ok) {
    File verify = LittleFS.open(dstPath, "r");
    if (!verify) ok = false;
    else verify.close();
  }

  xSemaphoreGive(g_fsMutex);
  return ok;
}

bool fsOpenIncomingWrite() {
  if (xSemaphoreTake(g_fsMutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;

  File existing = LittleFS.open(RX_INCOMING_FILE, "r");
  if (existing) {
    existing.close();
    LittleFS.remove(RX_INCOMING_FILE);
  }

  g_rx.tempFile = LittleFS.open(RX_INCOMING_FILE, "w");
  bool ok = (bool)g_rx.tempFile;

  xSemaphoreGive(g_fsMutex);
  return ok;
}

int findFreeQueueSlot() {
  for (int i = 0; i < UPLOAD_SLOTS; i++) {
    if (!g_queueMeta[i].used) return i;
  }
  return -1;
}

int findUsedQueueSlotReadyForUpload() {
  if (g_alarmActive || g_emergencyButtonAlarmActive) return -1;
  if (g_aiWaitingResponse) return -1;

  uint32_t now = millis();
  for (int i = 0; i < UPLOAD_SLOTS; i++) {
    if (!g_queueMeta[i].used) continue;
    if (g_uploadInProgress) return -1;
    if (g_queueMeta[i].lastAttemptMs != 0 &&
        (now - g_queueMeta[i].lastAttemptMs) < UPLOAD_RETRY_DELAY_MS) {
      continue;
    }
    return i;
  }
  return -1;
}

int queueCount() {
  int c = 0;
  for (int i = 0; i < UPLOAD_SLOTS; i++) {
    if (g_queueMeta[i].used) c++;
  }
  return c;
}

void clearQueueSlot(int slot) {
  if (slot < 0 || slot >= UPLOAD_SLOTS) return;
  fsRemoveIfExists(RX_QUEUE_FILES[slot]);
  g_queueMeta[slot] = QueueSlotMeta{};
}

bool beginIncomingFile(const PacketHeader& h, const MetaPayload& meta) {
  if (g_alarmActive || g_emergencyButtonAlarmActive) {
    addLog("[RX] META ignored: alarm active");
    return false;
  }

  if (g_rx.active) {
    addLog("[RX] META ignored: active transfer in progress");
    return false;
  }

  if (findFreeQueueSlot() < 0) {
    addLog("[RX] META ignored: upload queue full");
    return false;
  }

  if (!fsOpenIncomingWrite()) {
    addLog("[RX] ERROR: cannot create incoming file");
    return false;
  }

  g_rx.active = true;
  g_rx.fileReady = false;
  g_rx.lastReceiveOk = false;
  g_rx.sessionId = h.sessionId;
  g_rx.nonce = meta.nonce;
  g_rx.expectedSize = meta.featureBytes;
  g_rx.expectedSeq = 0;
  g_rx.totalChunks = h.total;
  g_rx.bytesReceived = 0;

  g_rx.sampleRate = meta.sampleRate;
  g_rx.fftSize = meta.fftSize;
  g_rx.hopSize = meta.hopSize;
  g_rx.timeFrames = meta.timeFrames;
  g_rx.melBins = meta.melBins;
  g_rx.featureType = meta.featureType;

  g_rx.receiveStartMs = millis();
  g_rx.lastPacketMs = g_rx.receiveStartMs;

  addLog("[RX] META accepted");
  addLog("[RX] sessionId=" + String(h.sessionId));
  addLog("[RX] featureBytes=" + String(meta.featureBytes));
  addLog("[RX] timeFrames=" + String(meta.timeFrames));
  addLog("[RX] melBins=" + String(meta.melBins));

  sendAck(h.sessionId, h.seq, MSG_META);
  return true;
}

bool processDataPacket(const PacketHeader& h, uint8_t* payload) {
  if (g_alarmActive || g_emergencyButtonAlarmActive) {
    addLog("[RX] DATA ignored: alarm active");
    return false;
  }

  if (!g_rx.active) {
    addLog("[RX] DATA rejected: no active transfer");
    return false;
  }

  if (h.sessionId != g_rx.sessionId) {
    addLog("[RX] DATA rejected: wrong session");
    return false;
  }

  if (h.payloadLen == 0 || h.payloadLen > PAYLOAD_CHUNK) {
    addLog("[RX] DATA rejected: bad payload length");
    return false;
  }

  if (g_rx.expectedSeq > 0 && h.seq == (uint16_t)(g_rx.expectedSeq - 1)) {
    addLog("[RX] duplicate DATA seq=" + String(h.seq) + " -> re-ACK");
    g_rx.lastPacketMs = millis();
    sendAck(h.sessionId, h.seq, MSG_DATA);
    return true;
  }

  if (h.seq != g_rx.expectedSeq) {
    addLog("[RX] DATA rejected: bad seq expected=" + String(g_rx.expectedSeq) +
           " got=" + String(h.seq));
    return false;
  }

  xteaCtrCrypt(payload, h.payloadLen, g_rx.nonce, (uint32_t)h.seq + 1);

  if (xSemaphoreTake(g_fsMutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
    addLog("[RX] DATA rejected: fs mutex timeout");
    return false;
  }

  size_t wrote = g_rx.tempFile.write(payload, h.payloadLen);
  g_rx.tempFile.flush();

  xSemaphoreGive(g_fsMutex);

  if (wrote != h.payloadLen) {
    addLog("[RX] DATA rejected: write failed");
    return false;
  }

  g_rx.bytesReceived += h.payloadLen;
  g_rx.expectedSeq++;
  g_rx.lastPacketMs = millis();

  Serial.printf("[DATA] seq=%u len=%u total=%lu/%lu RSSI=%d SNR=%.1f\n",
                h.seq,
                h.payloadLen,
                (unsigned long)g_rx.bytesReceived,
                (unsigned long)g_rx.expectedSize,
                g_rx.lastRssi,
                g_rx.lastSnr);

  sendAck(h.sessionId, h.seq, MSG_DATA);
  return true;
}

char nibbleToHex(uint8_t v) {
  return (v < 10) ? ('0' + v) : ('A' + (v - 10));
}

String fileToHexStringFromSlot(int slot) {
  if (slot < 0 || slot >= UPLOAD_SLOTS) return "";
  if (!g_queueMeta[slot].used) return "";

  if (xSemaphoreTake(g_fsMutex, pdMS_TO_TICKS(1000)) != pdTRUE) return "";

  File f = LittleFS.open(RX_QUEUE_FILES[slot], "r");
  if (!f) {
    xSemaphoreGive(g_fsMutex);
    return "";
  }

  size_t size = f.size();
  String out;
  out.reserve(size * 2);

  while (f.available()) {
    uint8_t b = (uint8_t)f.read();
    out += nibbleToHex((b >> 4) & 0x0F);
    out += nibbleToHex(b & 0x0F);
  }

  f.close();
  xSemaphoreGive(g_fsMutex);
  return out;
}

String buildAiRequestLineFromSlot(int slot) {
  if (slot < 0 || slot >= UPLOAD_SLOTS) return "";
  if (!g_queueMeta[slot].used) return "";

  String featuresHex = fileToHexStringFromSlot(slot);
  if (featuresHex.length() == 0) return "";

  String json;
  json.reserve(2600);

  json += "{";
  json += "\"session_id\":" + String(g_queueMeta[slot].sessionId) + ",";
  json += "\"sample_rate\":" + String(g_queueMeta[slot].sampleRate) + ",";
  json += "\"fft_size\":" + String(g_queueMeta[slot].fftSize) + ",";
  json += "\"hop_size\":" + String(g_queueMeta[slot].hopSize) + ",";
  json += "\"time_frames\":" + String(g_queueMeta[slot].timeFrames) + ",";
  json += "\"mel_bins\":" + String(g_queueMeta[slot].melBins) + ",";
  json += "\"feature_type\":" + String(g_queueMeta[slot].featureType) + ",";
  json += "\"feature_bytes\":" + String(g_queueMeta[slot].featureBytes) + ",";
  json += "\"features_hex\":\"" + featuresHex + "\"";
  json += "}";

  return String(AI_REQ_PREFIX) + json;
}

bool finishIncomingFile(const PacketHeader& h) {
  if (g_alarmActive || g_emergencyButtonAlarmActive) {
    addLog("[RX] DONE ignored: alarm active");
    return false;
  }

  if (!g_rx.active) {
    if (g_rx.lastReceiveOk) {
      addLog("[RX] duplicate DONE -> re-ACK");
      sendAck(h.sessionId, h.seq, MSG_DONE);
      return true;
    }
    addLog("[RX] DONE rejected: no active transfer");
    return false;
  }

  if (h.sessionId != g_rx.sessionId) {
    addLog("[RX] DONE rejected: wrong session");
    return false;
  }

  g_rx.lastPacketMs = millis();

  if (xSemaphoreTake(g_fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
    if (g_rx.tempFile) {
      g_rx.tempFile.flush();
      g_rx.tempFile.close();
    }
    xSemaphoreGive(g_fsMutex);
  }

  bool sizeOk = (g_rx.bytesReceived == g_rx.expectedSize);

  addLog("[RX] DONE received");
  addLog("[RX] verify sizeOk=" + String(sizeOk ? "true" : "false"));
  addLog("[RX] final feature bytes=" + String(g_rx.bytesReceived));

  if (!sizeOk) {
    addLog("[RX] ERROR: file size verification failed");
    fsRemoveIfExists(RX_INCOMING_FILE);
    g_rx.lastReceiveOk = false;
    resetRxState(false);
    return false;
  }

  int slot = findFreeQueueSlot();
  if (slot < 0) {
    addLog("[RX] ERROR: no free upload slot after receive");
    fsRemoveIfExists(RX_INCOMING_FILE);
    g_rx.lastReceiveOk = false;
    resetRxState(false);
    return false;
  }

  fsRemoveIfExists(RX_QUEUE_FILES[slot]);

  bool copied = fsCopyFile(RX_INCOMING_FILE, RX_QUEUE_FILES[slot]);
  fsRemoveIfExists(RX_INCOMING_FILE);

  if (!copied) {
    addLog("[RX] ERROR: copy incoming -> queue failed");
    g_rx.lastReceiveOk = false;
    resetRxState(false);
    return false;
  }

  g_queueMeta[slot].used = true;
  g_queueMeta[slot].uploadFailed = false;
  g_queueMeta[slot].sessionId = h.sessionId;
  g_queueMeta[slot].featureBytes = g_rx.bytesReceived;
  g_queueMeta[slot].sampleRate = g_rx.sampleRate;
  g_queueMeta[slot].fftSize = g_rx.fftSize;
  g_queueMeta[slot].hopSize = g_rx.hopSize;
  g_queueMeta[slot].timeFrames = g_rx.timeFrames;
  g_queueMeta[slot].melBins = g_rx.melBins;
  g_queueMeta[slot].featureType = g_rx.featureType;
  g_queueMeta[slot].lastAttemptMs = 0;
  g_queueMeta[slot].failCount = 0;

  g_rx.lastReceiveOk = true;
  g_rx.fileReady = true;
  g_rx.lastFinishMs = millis();
  g_rx.totalCompleted++;

  addLog(String("[RX] SUCCESS session=") + h.sessionId +
         " bytes=" + g_rx.bytesReceived +
         " totalCompleted=" + g_rx.totalCompleted +
         " queueSlot=" + slot);

  sendAck(h.sessionId, h.seq, MSG_DONE);
  resetRxState(true);
  return true;
}

// =========================
// Emergency packet handling - PRIORITY PATH
// =========================
bool handleEmergencyPacket(const PacketHeader& h, const uint8_t* payload, uint16_t payloadLen) {
  if (payloadLen != sizeof(EmergencyPayload)) {
    addLog("[EMG] rejected: bad payload size");
    return false;
  }

  EmergencyPayload emg{};
  memcpy(&emg, payload, sizeof(emg));

  g_lastEmergencyRxMs = millis();
  g_emergencyRxCount++;

  g_lastEmergencyText =
    String("HELP type=") + emg.emergencyType +
    " buttonPin=" + emg.buttonPin +
    " senderPressedMs=" + emg.pressedMs;

  addLog(String("[EMG] HELP RECEIVED session=") + h.sessionId +
         " count=" + g_emergencyRxCount +
         " type=" + emg.emergencyType +
         " buttonPin=" + emg.buttonPin);

  // CRITICAL: ACK FIRST so sender gets immediate confirmation
  sendAck(h.sessionId, h.seq, MSG_EMERGENCY);

  // Then cancel everything else and force emergency override
  clearAllQueuesAndAiForEmergency();
  triggerEmergencyButtonAlarm();

  return true;
}

void failPendingAiRequest(const String& reason) {
  if (g_aiPendingSlot >= 0 && g_aiPendingSlot < UPLOAD_SLOTS && g_queueMeta[g_aiPendingSlot].used) {
    g_queueMeta[g_aiPendingSlot].uploadFailed = true;
    g_queueMeta[g_aiPendingSlot].failCount++;
  }

  g_lastUploadOk = false;
  g_lastAiCode = -1;
  g_lastAiResponse = reason;
  addLog("[AI] failed: " + reason);

  g_aiWaitingResponse = false;
  g_uploadInProgress = false;
  g_aiPendingSlot = -1;
  g_aiRequestSessionId = 0;
  g_aiRequestStartMs = 0;
}

void completePendingAiSuccess(bool explosion, const String& label, float confidence, const String& rawBody) {
  g_lastExplosion = explosion;
  g_lastLabel = label;
  g_lastConfidence = confidence;
  g_lastUploadOk = true;
  g_lastAiCode = 200;
  g_lastAiResponse = rawBody;

  addLog(String("[AI] explosion=") + (explosion ? "true" : "false"));
  addLog(String("[AI] label=") + label);
  addLog(String("[AI] confidence=") + String(confidence, 4));
  addLog(String("[AI] predicted_class=") + g_lastPredictedClass);
  addLog(String("[AI] predicted_class_confidence=") + String(g_lastPredictedClassConfidence, 4));
  addLog(String("[AI] explosion_score=") + String(g_lastExplosionScore, 4));
  addLog(String("[AI] final_reason=") + g_lastDecisionReason);
  addLog(String("[AI] serial_monitor=") + g_lastSerialMonitor);

  addLog(String("[AI-DBG] mean=") + String(g_lastDbgMean, 4) +
         " std=" + String(g_lastDbgStd, 4) +
         " low_mean=" + String(g_lastDbgLowMean, 4) +
         " high_freq_ratio=" + String(g_lastDbgHighFreqRatio, 4) +
         " low_freq_ratio=" + String(g_lastDbgLowFreqRatio, 4) +
         " temporal_change=" + String(g_lastDbgTemporalChange, 4) +
         " burstiness=" + String(g_lastDbgBurstiness, 4));

  int doneSlot = g_aiPendingSlot;

  g_aiWaitingResponse = false;
  g_uploadInProgress = false;
  g_aiPendingSlot = -1;
  g_aiRequestSessionId = 0;
  g_aiRequestStartMs = 0;

  if (explosion && !g_emergencyButtonAlarmActive && !g_emergencyOverrideActive) {
    triggerExplosionAlarm();
  } else if (explosion) {
    addLog("[AI] explosion result suppressed because emergency override is active");
  }

  clearQueueSlot(doneSlot);
}

void handleAiResponseJson(const String& body) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, body);
  if (err) {
    failPendingAiRequest(String("JSON parse failed: ") + err.c_str());
    return;
  }

  if (!doc["session_id"].is<uint32_t>()) {
    failPendingAiRequest("session_id missing or invalid type");
    return;
  }

  uint32_t sessionId = doc["session_id"].as<uint32_t>();

  if (!g_aiWaitingResponse) return;
  if (sessionId != g_aiRequestSessionId) return;

  if (g_cancelCurrentAiWork || g_emergencyButtonAlarmActive || g_emergencyOverrideActive) {
    addLog("[AI] response ignored because emergency override took priority");
    g_aiWaitingResponse = false;
    g_uploadInProgress = false;
    g_aiPendingSlot = -1;
    g_aiRequestSessionId = 0;
    g_aiRequestStartMs = 0;
    return;
  }

  bool ok = doc["ok"] | false;
  if (!ok) {
    const char* errorText = doc["error"] | "unknown error";
    failPendingAiRequest(String("python error: ") + errorText);
    return;
  }

  bool explosion = doc["explosion"] | false;
  const char* label = doc["label"] | "";
  float confidence = 0.0f;

  if (doc["raw_model_prediction"]["explosion_score"].is<float>()) {
    confidence = doc["raw_model_prediction"]["explosion_score"].as<float>();
  }

  g_lastPredictedClass = String((const char*)(doc["raw_model_prediction"]["predicted_class"] | ""));
  g_lastPredictedClassConfidence = doc["raw_model_prediction"]["predicted_class_confidence"] | 0.0f;
  g_lastExplosionScore = doc["raw_model_prediction"]["explosion_score"] | 0.0f;
  g_lastDecisionReason = String((const char*)(doc["final_decision"]["reason"] | ""));
  g_lastSerialMonitor = String((const char*)(doc["serial_monitor"] | ""));

  g_lastDbgMean = doc["feature_debug"]["mean"] | 0.0f;
  g_lastDbgStd = doc["feature_debug"]["std"] | 0.0f;
  g_lastDbgLowMean = doc["feature_debug"]["low_mean"] | 0.0f;
  g_lastDbgHighFreqRatio = doc["feature_debug"]["high_freq_ratio"] | 0.0f;
  g_lastDbgLowFreqRatio = doc["feature_debug"]["low_freq_ratio"] | 0.0f;
  g_lastDbgTemporalChange = doc["feature_debug"]["temporal_change"] | 0.0f;
  g_lastDbgBurstiness = doc["feature_debug"]["burstiness"] | 0.0f;

  completePendingAiSuccess(explosion, String(label), confidence, body);
}

void processSerialAiInput() {
  while (AI_SERIAL.available() > 0) {
    char c = (char)AI_SERIAL.read();

    if (c == '\r') continue;

    if (c == '\n') {
      String line = g_serialRxLine;
      g_serialRxLine = "";
      line.trim();

      if (line.length() == 0) continue;

      if (line.startsWith(AI_RES_PREFIX)) {
        String body = line.substring(strlen(AI_RES_PREFIX));
        handleAiResponseJson(body);
      }
      continue;
    }

    if (g_serialRxLine.length() < 9000) {
      g_serialRxLine += c;
    } else {
      g_serialRxLine = "";
    }
  }
}

void checkAiSerialTimeout() {
  if (!g_aiWaitingResponse) return;
  if (millis() - g_aiRequestStartMs < AI_SERIAL_TIMEOUT_MS) return;
  failPendingAiRequest("timeout waiting for python response");
}

bool uploadFeaturesFromSlot(int slot) {
  if (slot < 0 || slot >= UPLOAD_SLOTS) return false;
  if (!g_queueMeta[slot].used) return false;
  if (g_alarmActive || g_emergencyButtonAlarmActive) return false;
  if (g_aiWaitingResponse) return false;

  g_uploadInProgress = true;
  g_queueMeta[slot].lastAttemptMs = millis();
  g_cancelCurrentAiWork = false;

  String line = buildAiRequestLineFromSlot(slot);
  if (line.length() == 0) {
    addLog("[AI] failed building request line");
    g_lastUploadOk = false;
    g_uploadInProgress = false;
    g_queueMeta[slot].uploadFailed = true;
    g_queueMeta[slot].failCount++;
    return false;
  }

  g_aiWaitingResponse = true;
  g_aiPendingSlot = slot;
  g_aiRequestSessionId = g_queueMeta[slot].sessionId;
  g_aiRequestStartMs = millis();

  AI_SERIAL.println(line);
  addLog(String("[AI] request sent session=") + g_aiRequestSessionId + " slot=" + slot);

  return true;
}

void uploadTask(void* param) {
  (void)param;

  for (;;) {
    if (g_alarmActive || g_emergencyButtonAlarmActive) {
      delay(100);
      continue;
    }

    if (g_aiWaitingResponse) {
      delay(50);
      continue;
    }

    int slot = findUsedQueueSlotReadyForUpload();
    if (slot >= 0 && !g_uploadInProgress) {
      uploadFeaturesFromSlot(slot);
      delay(200);
    } else {
      delay(100);
    }
  }
}

// =========================
// LoRa processing
// =========================
void processLoRaPacket() {
  int packetSize = LoRa.parsePacket();
  if (!packetSize) return;

  Serial.printf("[LORA] packet received, size=%d\n", packetSize);

  if (packetSize < (int)sizeof(PacketHeader)) {
    while (LoRa.available()) LoRa.read();
    addLog("[LORA] packet too small");
    return;
  }

  uint8_t raw[sizeof(PacketHeader) + sizeof(MetaPayload) + PAYLOAD_CHUNK + sizeof(AckPayload) + sizeof(EmergencyPayload)];
  size_t readLen = 0;

  while (LoRa.available() && readLen < sizeof(raw)) {
    raw[readLen++] = (uint8_t)LoRa.read();
  }

  if (readLen < sizeof(PacketHeader)) {
    addLog("[LORA] short read");
    return;
  }

  g_rx.lastRssi = LoRa.packetRssi();
  g_rx.lastSnr  = LoRa.packetSnr();

  PacketHeader h{};
  memcpy(&h, raw, sizeof(PacketHeader));

  Serial.printf("[LORA] type=%u src=0x%04X dst=0x%04X session=%lu seq=%u payloadLen=%u\n",
                h.msgType, h.srcId, h.dstId,
                (unsigned long)h.sessionId, h.seq, h.payloadLen);

  if (h.magic != PKT_MAGIC) {
    addLog("[LORA] bad magic");
    return;
  }

  if (h.dstId != THIS_RECEIVER_ID) {
    addLog("[LORA] packet ignored: not for this receiver");
    return;
  }

  if (h.srcId != ALLOWED_SENDER_ID) {
    addLog("[LORA] packet rejected: unauthorized sender");
    return;
  }

  if (h.msgType == MSG_ACK) {
    addLog("[LORA] ACK ignored on receiver");
    return;
  }

  if (readLen < sizeof(PacketHeader) + h.payloadLen) {
    addLog("[LORA] payload incomplete");
    return;
  }

  // CRITICAL: emergency always takes priority over everything else
  if (h.msgType == MSG_EMERGENCY) {
    handleEmergencyPacket(h, raw + sizeof(PacketHeader), h.payloadLen);
    return;
  }

  // While emergency override alarm is active, ignore all non-emergency packets
  if (g_emergencyButtonAlarmActive || g_emergencyOverrideActive) {
    uint32_t now = millis();
    if (now - g_lastAlarmIgnoreLogMs > 1000) {
      g_lastAlarmIgnoreLogMs = now;
      addLog("[EMG] non-emergency LoRa ignored while emergency override is active");
    }
    return;
  }

  // During explosion alarm, ignore non-emergency packets too
  if (g_alarmActive) {
    uint32_t now = millis();
    if (now - g_lastAlarmIgnoreLogMs > 1000) {
      g_lastAlarmIgnoreLogMs = now;
      addLog("[ALARM] non-emergency LoRa ignored while alarm is active");
    }
    return;
  }

  switch (h.msgType) {
    case MSG_META: {
      if (h.payloadLen != sizeof(MetaPayload)) {
        addLog("[RX] META rejected: bad payload size");
        return;
      }

      MetaPayload meta{};
      memcpy(&meta, raw + sizeof(PacketHeader), sizeof(meta));
      beginIncomingFile(h, meta);
      break;
    }

    case MSG_DATA: {
      if (h.payloadLen > PAYLOAD_CHUNK) {
        addLog("[RX] DATA rejected: bad payload size");
        return;
      }

      uint8_t payload[PAYLOAD_CHUNK];
      memcpy(payload, raw + sizeof(PacketHeader), h.payloadLen);
      processDataPacket(h, payload);
      break;
    }

    case MSG_DONE:
      finishIncomingFile(h);
      break;

    default:
      addLog("[LORA] unknown packet type");
      break;
  }
}

bool initLoRa() {
  addLog("[LORA] Initializing SPI...");
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  addLog("[LORA] Starting radio...");
  if (!LoRa.begin(LORA_FREQ)) {
    addLog("[LORA] begin failed");
    return false;
  }

  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
  LoRa.setSignalBandwidth(LORA_SIGNAL_BW);
  LoRa.setCodingRate4(LORA_CODING_RATE);
  LoRa.setTxPower(LORA_TX_POWER);
  LoRa.enableCrc();

  addLog("[LORA] ready");
  addLog("[LORA] freq=433MHz syncWord=0x34");
  addLog("[LORA] allowed sender=0x1001");
  addLog("[LORA] receiver id=0x2001");
  addLog(String("[LORA] BW=") + LORA_SIGNAL_BW);
  return true;
}

void printPeriodicStatus() {
  unsigned long now = millis();
  if (now - g_lastStatusPrintMs < 3000) return;
  g_lastStatusPrintMs = now;

  uint32_t sinceStart = (g_rx.active && g_rx.receiveStartMs > 0) ? (now - g_rx.receiveStartMs) : 0;
  uint32_t sinceLast  = (g_rx.active && g_rx.lastPacketMs > 0) ? (now - g_rx.lastPacketMs) : 0;
  uint32_t aiAge = (g_aiWaitingResponse && g_aiRequestStartMs > 0) ? (now - g_aiRequestStartMs) : 0;

  Serial.printf("[STATUS] active=%s fileReady=%s bytes=%lu/%lu seq=%u/%u uploadBusy=%s aiWait=%s queue=%d uploadOk=%s explosion=%s alarm=%s remain=%lu emgAlarm=%s emgRemain=%lu emgCount=%lu cancelAi=%s override=%s code=%d RSSI=%d SNR=%.1f age=%lu idle=%lu\n",
                g_rx.active ? "YES" : "NO",
                g_rx.fileReady ? "YES" : "NO",
                (unsigned long)g_rx.bytesReceived,
                (unsigned long)g_rx.expectedSize,
                g_rx.expectedSeq,
                g_rx.totalChunks,
                g_uploadInProgress ? "YES" : "NO",
                g_aiWaitingResponse ? "YES" : "NO",
                queueCount(),
                g_lastUploadOk ? "YES" : "NO",
                g_lastExplosion ? "TRUE" : "FALSE",
                g_alarmActive ? "YES" : "NO",
                (unsigned long)alarmRemainingMs(),
                g_emergencyButtonAlarmActive ? "YES" : "NO",
                (unsigned long)emergencyButtonAlarmRemainingMs(),
                (unsigned long)g_emergencyRxCount,
                g_cancelCurrentAiWork ? "YES" : "NO",
                g_emergencyOverrideActive ? "YES" : "NO",
                g_lastAiCode,
                g_rx.lastRssi,
                g_rx.lastSnr,
                (unsigned long)aiAge,
                (unsigned long)sinceLast);
}

void cleanupBootFiles() {
  if (!LittleFS.begin(true)) {
    Serial.println("[FS] LittleFS mount failed");
    while (true) delay(1000);
  }

  fsRemoveIfExists(RX_INCOMING_FILE);
  for (int i = 0; i < UPLOAD_SLOTS; i++) {
    fsRemoveIfExists(RX_QUEUE_FILES[i]);
    g_queueMeta[i] = QueueSlotMeta{};
  }
}

void setupAlarmPins() {
  pinMode(RED_ALARM_PIN, OUTPUT);
  pinMode(BLUE_ALARM_PIN, OUTPUT);
  stopAlarmOutputs();
  addLog("[ALARM] output pins ready");
}

void setupBuzzer() {
  pinMode(BUZZER_PIN, OUTPUT);
  ledcSetup(BUZZER_CHANNEL, 2000, BUZZER_RESOLUTION);
  ledcAttachPin(BUZZER_PIN, BUZZER_CHANNEL);
  buzzerStop();
  addLog(String("[BUZZER] ready pin=") + BUZZER_PIN);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1500);

  Serial.println("\nBooting receiver...");

  g_fsMutex = xSemaphoreCreateMutex();
  if (!g_fsMutex) {
    Serial.println("[FS] mutex create failed");
    while (true) delay(1000);
  }

  cleanupBootFiles();
  resetRxState(false);

  setupAlarmPins();
  setupBuzzer();

  if (!initLoRa()) {
    Serial.println("[SYS] receiver halt: LoRa init failed");
    while (true) delay(1000);
  }

  xTaskCreatePinnedToCore(uploadTask, "uploadTask", 8192, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(alarmTask,  "alarmTask",  4096, nullptr, 1, nullptr, 1);

  addLog("[SYS] receiver ready");
  addLog(String("[AI] serial baud=") + AI_SERIAL_BAUD);
  addLog("[AI] using USB serial bridge");
  addLog(String("[AI] timeout ms=") + AI_SERIAL_TIMEOUT_MS);
  addLog(String("[RX] stale timeout ms=") + String(RX_STALE_TIMEOUT_MS));
  addLog(String("[RX] max transfer ms=") + String(RX_MAX_TRANSFER_MS));
  addLog(String("[CFG] PAYLOAD_CHUNK=") + String(PAYLOAD_CHUNK));
  addLog(String("[ALARM] RED pin=") + RED_ALARM_PIN + " BLUE pin=" + BLUE_ALARM_PIN);
}

void loop() {
  processLoRaPacket();
  processSerialAiInput();
  checkAiSerialTimeout();
  printPeriodicStatus();

  if (!g_alarmActive && !g_emergencyButtonAlarmActive && g_rx.active) {
    uint32_t now = millis();

    bool stale = (g_rx.lastPacketMs > 0 && (now - g_rx.lastPacketMs > RX_STALE_TIMEOUT_MS));
    bool tooLong = false;

    if (RX_MAX_TRANSFER_MS > 0 && g_rx.receiveStartMs > 0) {
      tooLong = (now - g_rx.receiveStartMs > RX_MAX_TRANSFER_MS);
    }

    if (stale || tooLong) {
      addLog(String("[RX] transfer timeout -> resetting state stale=") +
             (stale ? "YES" : "NO") +
             " tooLong=" + (tooLong ? "YES" : "NO"));

      if (xSemaphoreTake(g_fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        if (g_rx.tempFile) {
          g_rx.tempFile.flush();
          g_rx.tempFile.close();
        }
        xSemaphoreGive(g_fsMutex);
      }

      fsRemoveIfExists(RX_INCOMING_FILE);
      resetRxState(false);
    }
  }

  delay(5);
}