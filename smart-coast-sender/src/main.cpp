//SENDER


#include <Arduino.h>
#include <LittleFS.h>
#include <FS.h>
#include <SPI.h>
#include <LoRa.h>
#include <driver/i2s.h>
#include <ArduinoFFT.h>
#include "esp_heap_caps.h"

// =========================
// I2S mic pins
// =========================
static const int I2S_SCK = 14;
static const int I2S_WS  = 15;
static const int I2S_SD  = 32;
#define I2S_PORT I2S_NUM_0

// =========================
// Emergency button
// =========================
static const int EMERGENCY_BUTTON_PIN = 33;   // connect button to GND
static const uint32_t BUTTON_DEBOUNCE_MS = 40;
static const uint32_t EMERGENCY_HOLD_MS = 1000UL;   // must hold button for 1 second

// Spam prevention
static const uint32_t EMERGENCY_MIN_GAP_MS = 5000UL;
static const uint8_t  EMERGENCY_MAX_STREAK = 3;
static const uint32_t EMERGENCY_COOLDOWN_MS = 20000UL;

// =========================
// LoRa SX1278 pins
// =========================
static const int LORA_SCK  = 18;
static const int LORA_MISO = 19;
static const int LORA_MOSI = 23;
static const int LORA_SS   = 5;
static const int LORA_RST  = 27;
static const int LORA_DIO0 = 26;

// =========================
// LoRa config
// =========================
static const long LORA_FREQ = 433E6;
static const int  LORA_SF = 7;
static const long LORA_BW = 250E3;
static const int  LORA_CR = 5;
static const int  LORA_TX_POWER = 17;
static const uint8_t LORA_SYNC_WORD = 0x34;

// =========================
// IDs + key
// =========================
static const uint16_t DEVICE_ID_SENDER   = 0x1001;
static const uint16_t DEVICE_ID_RECEIVER = 0x2001;

static const uint32_t XTEA_KEY[4] = {
  0xA56BABCD, 0x0000FACE, 0x11223344, 0x55667788
};

// =========================
// Feature extraction config
// =========================
static const uint32_t SAMPLE_RATE = 16000;
static const uint16_t FFT_SIZE = 512;
static const uint16_t TIME_FRAMES = 32;
static const uint16_t MEL_BINS = 20;

static const uint32_t RECORD_SECONDS = 3;
static const uint32_t TOTAL_SAMPLES = SAMPLE_RATE * RECORD_SECONDS;
static const uint16_t FRAME_STRIDE = (TOTAL_SAMPLES - FFT_SIZE) / (TIME_FRAMES - 1);
static const size_t FEATURE_BYTES = TIME_FRAMES * MEL_BINS;

static const int SAMPLE_SHIFT = 15;
static const size_t READ_BYTES = 2048;
static const uint8_t FEATURE_TYPE_LOGMEL_U8 = 1;

// =========================
// Recording config
// =========================
static const uint32_t BOOT_DELAY_MS = 3000;
static const uint32_t INTERVAL_SECONDS = 5;
static const int MAX_SLOTS = 2;
static const uint32_t I2S_SETTLE_MS = 150;

static const char* SLOT_FEATURE_PATHS[MAX_SLOTS] = {
  "/feat0.bin",
  "/feat1.bin"
};

enum SlotState : uint8_t {
  SLOT_EMPTY = 0,
  SLOT_READY = 1,
  SLOT_SENDING = 2
};

struct SlotInfo {
  SlotState state = SLOT_EMPTY;
  uint32_t featureSize = 0;
  uint32_t peak = 0;
  float rms = 0.0f;
  uint16_t featMin = 0;
  uint16_t featMax = 0;
  uint16_t featNonZero = 0;
};

SlotInfo g_slots[MAX_SLOTS];

// =========================
// Packet config
// =========================
static const uint16_t PKT_MAGIC = 0x5343;
static const uint8_t  MSG_META = 1;
static const uint8_t  MSG_DATA = 2;
static const uint8_t  MSG_DONE = 3;
static const uint8_t  MSG_ACK  = 4;
static const uint8_t  MSG_EMERGENCY = 5;

static const size_t PAYLOAD_CHUNK = 220;
static const uint8_t MAX_RETRIES = 5;
static const uint32_t ACK_TIMEOUT_MS = 1800;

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

// =========================
// Runtime
// =========================
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

String g_logs[100];
volatile int g_logCount = 0;

volatile bool g_isRecording = false;
volatile bool g_isSending = false;
volatile bool g_isPausedRecording = false;
volatile bool g_abortRecording = false;
volatile bool g_abortAudioSend = false;

volatile bool g_emergencyPending = false;
volatile bool g_emergencySending = false;
volatile bool g_waitButtonRelease = false;

volatile uint32_t g_lastEmergencySentMs = 0;
volatile uint32_t g_emergencySentCount = 0;

volatile uint32_t g_lastAcceptedEmergencyPressMs = 0;
volatile uint8_t  g_emergencyPressStreak = 0;
volatile uint32_t g_emergencyCooldownEndMs = 0;

volatile uint32_t g_cycleCount = 0;
volatile uint32_t g_lastPeak = 0;
volatile float g_lastRms = 0.0f;
volatile bool g_lastSendOk = false;
volatile uint32_t g_lastSentBytes = 0;
volatile int g_lastRssi = 0;
volatile int g_nextRecordSlot = 0;

// =========================
// FFT + mel globals
// =========================
double g_vReal[FFT_SIZE];
double g_vImag[FFT_SIZE];
double g_power[FFT_SIZE / 2 + 1];
ArduinoFFT<double> FFT = ArduinoFFT<double>(g_vReal, g_vImag, FFT_SIZE, SAMPLE_RATE);

uint16_t g_melEdges[MEL_BINS + 2];

// =========================
// Global buffers
// =========================
static uint8_t g_rawReadBuf[READ_BYTES];
static float g_melEnergy[TIME_FRAMES][MEL_BINS];
static uint8_t g_featureBuf[FEATURE_BYTES];

static float g_normMel[TIME_FRAMES][MEL_BINS];
static float g_cleanMel[TIME_FRAMES][MEL_BINS];
static float g_tmpMel[TIME_FRAMES][MEL_BINS];

static int16_t* g_pcmBuffer = nullptr;

// =========================
// Helpers
// =========================
void addLog(const String& s) {
  Serial.println(s);

  portENTER_CRITICAL(&mux);
  if (g_logCount < 100) {
    g_logs[g_logCount++] = s;
  } else {
    for (int i = 1; i < 100; i++) g_logs[i - 1] = g_logs[i];
    g_logs[99] = s;
  }
  portEXIT_CRITICAL(&mux);
}

void logHeap(const char* tag) {
  uint32_t freeHeap = ESP.getFreeHeap();
  uint32_t minFreeHeap = ESP.getMinFreeHeap();
  uint32_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);

  addLog(String("[HEAP] ") + tag +
         " free=" + freeHeap +
         " largest=" + largest +
         " min=" + minFreeHeap);
}

static inline int16_t clamp16(int32_t v) {
  if (v > 32767) return 32767;
  if (v < -32768) return -32768;
  return (int16_t)v;
}

struct DcBlockState {
  int32_t prevX = 0;
  int32_t prevY = 0;
};

static inline int16_t dcBlockSample(int16_t x, DcBlockState& st) {
  int32_t y = (int32_t)x - st.prevX + ((st.prevY * 995) / 1000);
  st.prevX = x;
  st.prevY = y;
  return clamp16(y);
}

static inline int16_t sample32ToPcm16(int32_t s32) {
  return clamp16(s32 >> SAMPLE_SHIFT);
}

double hzToMel(double hz) {
  return 2595.0 * log10(1.0 + hz / 700.0);
}

double melToHz(double mel) {
  return 700.0 * (pow(10.0, mel / 2595.0) - 1.0);
}

bool isEmergencyInterruptRequested() {
  return g_emergencyPending && !g_emergencySending;
}

// =========================
// XTEA CTR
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

void xteaCtrCrypt(uint8_t* data, size_t len, uint32_t nonce, uint32_t counter) {
  uint8_t stream[8];
  size_t offset = 0;

  while (offset < len) {
    uint32_t block[2];
    block[0] = nonce;
    block[1] = counter++;
    xtea_encipher(block, XTEA_KEY);
    memcpy(stream, block, 8);

    size_t n = min((size_t)8, len - offset);
    for (size_t i = 0; i < n; i++) {
      data[offset + i] ^= stream[i];
    }
    offset += n;
  }
}

void initMelFilterbank() {
  double melMin = hzToMel(0.0);
  double melMax = hzToMel((double)SAMPLE_RATE / 2.0);

  for (int i = 0; i < MEL_BINS + 2; i++) {
    double mel = melMin + (melMax - melMin) * ((double)i / (MEL_BINS + 1));
    double hz = melToHz(mel);
    int bin = (int)floor(((FFT_SIZE + 1) * hz) / SAMPLE_RATE);
    if (bin < 0) bin = 0;
    if (bin > FFT_SIZE / 2) bin = FFT_SIZE / 2;
    g_melEdges[i] = (uint16_t)bin;
  }
}

void sortFloatArray(float* arr, int n) {
  for (int i = 1; i < n; i++) {
    float key = arr[i];
    int j = i - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      j--;
    }
    arr[j + 1] = key;
  }
}

void cleanMelFeatureMap(float src[TIME_FRAMES][MEL_BINS], uint16_t& featMin, uint16_t& featMax, uint16_t& featNonZero) {
  float globalMax = 1e-12f;
  for (int t = 0; t < TIME_FRAMES; t++) {
    if ((t & 3) == 0) delay(1);
    for (int m = 0; m < MEL_BINS; m++) {
      if (src[t][m] > globalMax) globalMax = src[t][m];
    }
  }

  // Original-style normalization
  for (int t = 0; t < TIME_FRAMES; t++) {
    if ((t & 3) == 0) delay(1);
    for (int m = 0; m < MEL_BINS; m++) {
      g_normMel[t][m] = src[t][m] / globalMax;
    }
  }

  // Very light temporal smoothing only
  // Keep feature shape close to original
  for (int t = 0; t < TIME_FRAMES; t++) {
    if ((t & 3) == 0) delay(1);
    for (int m = 0; m < MEL_BINS; m++) {
      float acc = g_normMel[t][m] * 0.92f;
      float w = 0.92f;

      if (t > 0) {
        acc += g_normMel[t - 1][m] * 0.04f;
        w += 0.04f;
      }
      if (t < TIME_FRAMES - 1) {
        acc += g_normMel[t + 1][m] * 0.04f;
        w += 0.04f;
      }

      g_cleanMel[t][m] = acc / w;
    }
  }

  float cleanMax = 1e-12f;
  for (int t = 0; t < TIME_FRAMES; t++) {
    if ((t & 3) == 0) delay(1);
    for (int m = 0; m < MEL_BINS; m++) {
      if (g_cleanMel[t][m] > cleanMax) cleanMax = g_cleanMel[t][m];
    }
  }

  if (cleanMax < 1e-9f) {
    addLog("[FEATCLEAN-REVERSE] cleanMax too small, fallback to raw normalized map");
    cleanMax = 1e-9f;
    for (int t = 0; t < TIME_FRAMES; t++) {
      for (int m = 0; m < MEL_BINS; m++) {
        g_cleanMel[t][m] = g_normMel[t][m];
      }
    }
  }

  featMin = 255;
  featMax = 0;
  featNonZero = 0;

  int idx = 0;
  for (int t = 0; t < TIME_FRAMES; t++) {
    if ((t & 3) == 0) delay(1);
    for (int m = 0; m < MEL_BINS; m++) {
      float rel = g_cleanMel[t][m] / cleanMax;
      float db = 10.0f * log10f(rel + 1e-12f);
      if (db < -80.0f) db = -80.0f;
      if (db > 0.0f) db = 0.0f;

      int q = (int)lroundf(((db + 80.0f) / 80.0f) * 255.0f);
      if (q < 0) q = 0;
      if (q > 255) q = 255;

      g_featureBuf[idx++] = (uint8_t)q;

      if ((uint16_t)q < featMin) featMin = (uint16_t)q;
      if ((uint16_t)q > featMax) featMax = (uint16_t)q;
      if (q != 0) featNonZero++;
    }
  }

  addLog(String("[FEATCLEAN-REVERSE] rawMax=") + String(globalMax, 6) +
         " cleanMax=" + String(cleanMax, 6) +
         " featMin=" + String(featMin) +
         " featMax=" + String(featMax) +
         " nonZero=" + String(featNonZero) + "/" + String(FEATURE_BYTES));
}


// =========================
// I2S / LoRa init
// =========================
bool initI2S() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 10;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = false;
  cfg.fixed_mclk = 0;

  i2s_pin_config_t pins = {};
  pins.bck_io_num = I2S_SCK;
  pins.ws_io_num = I2S_WS;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = I2S_SD;

  esp_err_t err = i2s_driver_install(I2S_PORT, &cfg, 0, nullptr);
  if (err != ESP_OK) {
    addLog(String("[I2S] driver install failed: ") + err);
    return false;
  }

  err = i2s_set_pin(I2S_PORT, &pins);
  if (err != ESP_OK) {
    addLog(String("[I2S] set pin failed: ") + err);
    return false;
  }

  err = i2s_zero_dma_buffer(I2S_PORT);
  if (err != ESP_OK) {
    addLog(String("[I2S] zero dma failed: ") + err);
    return false;
  }

  addLog("[I2S] ready");
  return true;
}

bool initLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    addLog("[LORA] begin failed");
    return false;
  }

  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.setTxPower(LORA_TX_POWER);
  LoRa.enableCrc();

  addLog("[LORA] ready");
  addLog(String("[LORA] BW=") + LORA_BW);
  return true;
}

void setupButton() {
  pinMode(EMERGENCY_BUTTON_PIN, INPUT_PULLUP);
  addLog(String("[BTN] emergency button ready pin=") + EMERGENCY_BUTTON_PIN);
}

void discardI2S(uint32_t ms) {
  uint32_t start = millis();
  size_t bytesRead = 0;
  while (millis() - start < ms) {
    i2s_read(I2S_PORT, g_rawReadBuf, READ_BYTES, &bytesRead, pdMS_TO_TICKS(50));
    delay(1);
  }
}

float computeRms(const int16_t* pcm, uint32_t n) {
  if (n == 0) return 0.0f;
  double acc = 0.0;
  for (uint32_t i = 0; i < n; i++) {
    float x = (float)pcm[i];
    acc += x * x;
  }
  return sqrt(acc / (double)n);
}

void preprocessPcmSafe(int16_t* pcm, uint32_t n, uint32_t& peakOut, float& rmsOut) {
  if (!pcm || n == 0) {
    peakOut = 0;
    rmsOut = 0.0f;
    return;
  }

  float preRms = computeRms(pcm, n);

  uint32_t peak = 1;
  for (uint32_t i = 0; i < n; i++) {
    uint32_t a = abs((int)pcm[i]);
    if (a > peak) peak = a;
  }

  float gain = 1.0f;
  if (peak > 0) {
    const float targetPeak = 14000.0f;
    gain = targetPeak / (float)peak;
    if (gain < 1.0f) gain = 1.0f;
    if (gain > 3.0f) gain = 3.0f;
  }

  for (uint32_t i = 0; i < n; i++) {
    float v = (float)pcm[i] * gain;
    pcm[i] = clamp16((int32_t)lroundf(v));
  }

  peak = 0;
  for (uint32_t i = 0; i < n; i++) {
    uint32_t a = abs((int)pcm[i]);
    if (a > peak) peak = a;
  }

  float postRms = computeRms(pcm, n);

  peakOut = peak;
  rmsOut = postRms;

  addLog(String("[AUDIO] preRms=") + String(preRms, 1) +
         " postRms=" + String(postRms, 1) +
         " peak=" + String(peak) +
         " gain=" + String(gain, 2));
}

// =========================
// Feature extraction
// =========================
bool recordAndExtractFeaturesToSlot(int slot) {
  if (slot < 0 || slot >= MAX_SLOTS) return false;

  const char* featPath = SLOT_FEATURE_PATHS[slot];
  if (LittleFS.exists(featPath)) LittleFS.remove(featPath);

  int16_t* pcm = g_pcmBuffer;
  if (!pcm) {
    addLog("[REC] PCM buffer not initialized");
    return false;
  }

  logHeap("before record");

  memset(g_melEnergy, 0, sizeof(g_melEnergy));
  memset(g_normMel, 0, sizeof(g_normMel));
  memset(g_cleanMel, 0, sizeof(g_cleanMel));
  memset(g_tmpMel, 0, sizeof(g_tmpMel));
  memset(g_featureBuf, 0, sizeof(g_featureBuf));

  discardI2S(I2S_SETTLE_MS);

  uint32_t peak = 0;
  float rms = 0.0f;
  uint32_t writtenSamples = 0;
  DcBlockState dc;

  addLog(String("[REC] recording slot ") + slot + " samples=" + TOTAL_SAMPLES + " (3.0 sec exact)");

  uint32_t startMs = millis();
  uint32_t lastProgressMs = millis();

  while (writtenSamples < TOTAL_SAMPLES) {
    if (g_abortRecording || isEmergencyInterruptRequested() || g_emergencySending) {
      addLog("[REC] aborted due to emergency priority");
      return false;
    }

    size_t bytesRead = 0;
    esp_err_t err = i2s_read(I2S_PORT, g_rawReadBuf, READ_BYTES, &bytesRead, pdMS_TO_TICKS(200));

    if (err != ESP_OK) {
      addLog(String("[REC] i2s_read err=") + err);
      return false;
    }

    if (bytesRead == 0) {
      if (millis() - startMs > 8000) {
        addLog("[REC] timeout: no I2S data");
        return false;
      }
      delay(1);
      continue;
    }

    size_t samples32 = bytesRead / 4;
    int32_t* in32 = (int32_t*)g_rawReadBuf;

    for (size_t i = 0; i < samples32 && writtenSamples < TOTAL_SAMPLES; i++) {
      int16_t s = sample32ToPcm16(in32[i]);
      s = dcBlockSample(s, dc);
      pcm[writtenSamples++] = s;
    }

    if (millis() - lastProgressMs >= 1000) {
      addLog(String("[REC] progress samples=") + writtenSamples + "/" + TOTAL_SAMPLES);
      lastProgressMs = millis();
    }

    delay(1);
  }

  preprocessPcmSafe(pcm, TOTAL_SAMPLES, peak, rms);

  for (int t = 0; t < TIME_FRAMES; t++) {
    if ((t & 3) == 0) delay(1);

    uint32_t start = (uint32_t)t * FRAME_STRIDE;
    if (start + FFT_SIZE > TOTAL_SAMPLES) {
      start = TOTAL_SAMPLES - FFT_SIZE;
    }

    for (int i = 0; i < FFT_SIZE; i++) {
      g_vReal[i] = (double)pcm[start + i];
      g_vImag[i] = 0.0;
    }

    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();

    for (int k = 0; k <= FFT_SIZE / 2; k++) {
      double mag = g_vReal[k];
      g_power[k] = mag * mag;
    }

    for (int m = 0; m < MEL_BINS; m++) {
      int left = g_melEdges[m];
      int center = g_melEdges[m + 1];
      int right = g_melEdges[m + 2];

      if (center <= left) center = left + 1;
      if (right <= center) right = center + 1;
      if (right > FFT_SIZE / 2) right = FFT_SIZE / 2;

      double e = 0.0;

      for (int k = left; k < center; k++) {
        double w = (double)(k - left) / (double)(center - left);
        e += g_power[k] * w;
      }
      for (int k = center; k < right; k++) {
        double w = (double)(right - k) / (double)(right - center);
        e += g_power[k] * w;
      }

      g_melEnergy[t][m] = (float)e;
    }
  }

  addLog("[FEAT] starting cleanMelFeatureMap");

  uint16_t featMin = 255;
  uint16_t featMax = 0;
  uint16_t featNonZero = 0;

  cleanMelFeatureMap(g_melEnergy, featMin, featMax, featNonZero);

  addLog("[FEAT] cleanMelFeatureMap finished");
  addLog(String("[FEAT] writing feature file slot=") + slot);

  File ff = LittleFS.open(featPath, FILE_WRITE);
  if (!ff) {
    addLog("[FEAT] failed open feature file");
    return false;
  }

  if (ff.write(g_featureBuf, FEATURE_BYTES) != FEATURE_BYTES) {
    ff.close();
    LittleFS.remove(featPath);
    addLog("[FEAT] failed writing feature file");
    return false;
  }

  ff.close();
  addLog(String("[FEAT] file write done slot=") + slot);

  g_slots[slot].state = SLOT_READY;
  g_slots[slot].featureSize = FEATURE_BYTES;
  g_slots[slot].peak = peak;
  g_slots[slot].rms = rms;
  g_slots[slot].featMin = featMin;
  g_slots[slot].featMax = featMax;
  g_slots[slot].featNonZero = featNonZero;

  portENTER_CRITICAL(&mux);
  g_lastPeak = peak;
  g_lastRms = rms;
  g_cycleCount++;
  portEXIT_CRITICAL(&mux);

  addLog(String("[FEAT] slot ") + slot +
         " ready bytes=" + FEATURE_BYTES +
         " peak=" + peak +
         " rms=" + String(rms, 1));

  logHeap("after feature build");
  return true;
}

// =========================
// Queue helpers
// =========================
int queueCount() {
  int c = 0;
  for (int i = 0; i < MAX_SLOTS; i++) {
    if (g_slots[i].state == SLOT_READY && LittleFS.exists(SLOT_FEATURE_PATHS[i])) c++;
  }
  return c;
}

int oldestReadySlot() {
  for (int i = 0; i < MAX_SLOTS; i++) {
    if (g_slots[i].state == SLOT_READY && LittleFS.exists(SLOT_FEATURE_PATHS[i])) return i;
  }
  return -1;
}

void clearAllAudioSlots() {
  for (int i = 0; i < MAX_SLOTS; i++) {
    if (LittleFS.exists(SLOT_FEATURE_PATHS[i])) {
      LittleFS.remove(SLOT_FEATURE_PATHS[i]);
    }
    g_slots[i] = SlotInfo{};
  }
  addLog("[EMG] cleared all queued/current audio feature slots");
  logHeap("after clear audio slots");
}

// =========================
// ACK wait
// =========================
bool waitForAck(uint32_t sessionId, uint16_t seq, uint8_t expectedType, bool interruptible) {
  uint32_t start = millis();

  while (millis() - start < ACK_TIMEOUT_MS) {
    if (interruptible && isEmergencyInterruptRequested()) {
      addLog(String("[ACK] interrupted by emergency priority seq=") + seq + " type=" + expectedType);
      return false;
    }

    int packetSize = LoRa.parsePacket();
    if (!packetSize) {
      delay(10);
      continue;
    }

    PacketHeader hdr;
    if (packetSize < (int)sizeof(hdr)) {
      while (LoRa.available()) LoRa.read();
      continue;
    }

    LoRa.readBytes((uint8_t*)&hdr, sizeof(hdr));

    if (hdr.magic != PKT_MAGIC || hdr.msgType != MSG_ACK) {
      while (LoRa.available()) LoRa.read();
      continue;
    }

    if (hdr.srcId != DEVICE_ID_RECEIVER || hdr.dstId != DEVICE_ID_SENDER || hdr.sessionId != sessionId) {
      while (LoRa.available()) LoRa.read();
      continue;
    }

    AckPayload ack{};
    if (hdr.payloadLen == sizeof(ack) && LoRa.available() >= (int)sizeof(ack)) {
      LoRa.readBytes((uint8_t*)&ack, sizeof(ack));
      if (ack.ackSeq == seq && ack.ackType == expectedType) {
        portENTER_CRITICAL(&mux);
        g_lastRssi = LoRa.packetRssi();
        portEXIT_CRITICAL(&mux);
        addLog(String("[ACK] OK seq=") + seq + " type=" + expectedType + " rssi=" + g_lastRssi);
        return true;
      }
    }

    while (LoRa.available()) LoRa.read();
  }

  addLog(String("[ACK] timeout seq=") + seq + " type=" + expectedType);
  return false;
}

bool sendPacket(uint8_t msgType, uint32_t sessionId, uint16_t seq, uint16_t total, const uint8_t* payload, uint16_t payloadLen) {
  PacketHeader hdr{};
  hdr.magic = PKT_MAGIC;
  hdr.msgType = msgType;
  hdr.srcId = DEVICE_ID_SENDER;
  hdr.dstId = DEVICE_ID_RECEIVER;
  hdr.sessionId = sessionId;
  hdr.seq = seq;
  hdr.total = total;
  hdr.payloadLen = payloadLen;

  LoRa.beginPacket();
  LoRa.write((uint8_t*)&hdr, sizeof(hdr));
  if (payloadLen && payload) {
    LoRa.write(payload, payloadLen);
  }
  LoRa.endPacket();

  return true;
}

bool sendEmergencySignal() {
  uint32_t sessionId = ((uint32_t)millis() << 8) ^ (uint32_t)esp_random();

  EmergencyPayload payload{};
  payload.emergencyType = 1;
  payload.reserved = 0;
  payload.buttonPin = (uint16_t)EMERGENCY_BUTTON_PIN;
  payload.pressedMs = millis();

  addLog(String("[EMG] sending emergency help session=") + sessionId);

  bool ok = false;
  for (int retry = 0; retry < MAX_RETRIES; retry++) {
    addLog(String("[EMG] try ") + (retry + 1));
    sendPacket(MSG_EMERGENCY, sessionId, 0, 1, (const uint8_t*)&payload, sizeof(payload));
    if (waitForAck(sessionId, 0, MSG_EMERGENCY, false)) {
      ok = true;
      break;
    }
  }

  if (ok) {
    g_lastEmergencySentMs = millis();
    g_emergencySentCount++;
    addLog(String("[EMG] SUCCESS emergency help sent count=") + g_emergencySentCount);

    Serial.println("======================================");
    Serial.println("[EMG] EMERGENCY HELP SIGNAL SENT");
    Serial.print("[EMG] count: ");
    Serial.println((uint32_t)g_emergencySentCount);
    Serial.println("======================================");
  } else {
    addLog("[EMG] FAILED emergency help send");
  }

  return ok;
}

// =========================
// Send one feature file
// =========================
bool sendFeatureSlot(int slot) {
  const char* path = SLOT_FEATURE_PATHS[slot];
  if (!LittleFS.exists(path)) return false;

  if (isEmergencyInterruptRequested()) {
    addLog("[SEND] audio send cancelled before start due to emergency priority");
    return false;
  }

  File f = LittleFS.open(path, FILE_READ);
  if (!f) return false;

  uint32_t fileSize = f.size();
  uint16_t totalChunks = (fileSize + PAYLOAD_CHUNK - 1) / PAYLOAD_CHUNK;
  uint32_t sessionId = ((uint32_t)millis() << 8) ^ (uint32_t)esp_random();
  uint32_t nonce = (uint32_t)esp_random();

  addLog(String("[SEND] slot ") + slot +
         " featureBytes=" + fileSize +
         " chunks=" + totalChunks +
         " session=" + sessionId);

  g_slots[slot].state = SLOT_SENDING;

  MetaPayload meta{};
  meta.featureBytes = fileSize;
  meta.nonce = nonce;
  meta.sampleRate = SAMPLE_RATE;
  meta.fftSize = FFT_SIZE;
  meta.hopSize = FRAME_STRIDE;
  meta.timeFrames = TIME_FRAMES;
  meta.melBins = MEL_BINS;
  meta.featureType = FEATURE_TYPE_LOGMEL_U8;
  meta.reserved = 0;

  bool ok = false;

  {
    uint8_t metaBuf[sizeof(MetaPayload)];
    memcpy(metaBuf, &meta, sizeof(metaBuf));

    for (int retry = 0; retry < MAX_RETRIES; retry++) {
      if (isEmergencyInterruptRequested()) {
        addLog("[SEND] META interrupted by emergency priority");
        f.close();
        g_slots[slot].state = SLOT_READY;
        return false;
      }

      addLog(String("[SEND] META try ") + (retry + 1));
      sendPacket(MSG_META, sessionId, 0, totalChunks, metaBuf, sizeof(metaBuf));
      if (waitForAck(sessionId, 0, MSG_META, true)) {
        ok = true;
        delay(10);
        break;
      }
    }

    if (!ok) {
      addLog("[SEND] META failed");
      f.close();
      g_slots[slot].state = SLOT_READY;
      return false;
    }
  }

  uint8_t chunk[PAYLOAD_CHUNK];
  for (uint16_t seq = 0; seq < totalChunks; seq++) {
    if (isEmergencyInterruptRequested() || g_abortAudioSend) {
      addLog("[SEND] audio send paused/cancelled by emergency priority");
      f.close();
      g_slots[slot].state = SLOT_READY;
      return false;
    }

    size_t n = f.read(chunk, PAYLOAD_CHUNK);
    if (n == 0) {
      addLog("[SEND] file read failed");
      f.close();
      g_slots[slot].state = SLOT_READY;
      return false;
    }

    uint8_t encBuf[PAYLOAD_CHUNK];
    memcpy(encBuf, chunk, n);
    xteaCtrCrypt(encBuf, n, nonce, seq + 1);

    ok = false;
    for (int retry = 0; retry < MAX_RETRIES; retry++) {
      if (isEmergencyInterruptRequested() || g_abortAudioSend) {
        addLog(String("[SEND] DATA seq=") + seq + " interrupted by emergency priority");
        f.close();
        g_slots[slot].state = SLOT_READY;
        return false;
      }

      addLog(String("[SEND] DATA seq=") + seq + " try=" + (retry + 1) + " len=" + n);
      sendPacket(MSG_DATA, sessionId, seq, totalChunks, encBuf, (uint16_t)n);
      if (waitForAck(sessionId, seq, MSG_DATA, true)) {
        ok = true;
        delay(10);
        break;
      }
    }

    if (!ok) {
      addLog(String("[SEND] DATA failed seq=") + seq);
      f.close();
      g_slots[slot].state = SLOT_READY;
      return false;
    }
  }

  ok = false;
  for (int retry = 0; retry < MAX_RETRIES; retry++) {
    if (isEmergencyInterruptRequested() || g_abortAudioSend) {
      addLog("[SEND] DONE interrupted by emergency priority");
      f.close();
      g_slots[slot].state = SLOT_READY;
      return false;
    }

    addLog(String("[SEND] DONE try ") + (retry + 1));
    sendPacket(MSG_DONE, sessionId, totalChunks, totalChunks, nullptr, 0);
    if (waitForAck(sessionId, totalChunks, MSG_DONE, true)) {
      ok = true;
      delay(10);
      break;
    }
  }

  f.close();

  if (!ok) {
    addLog("[SEND] DONE failed");
    g_slots[slot].state = SLOT_READY;
    return false;
  }

  uint32_t sentBytes = fileSize;

  LittleFS.remove(path);
  g_slots[slot] = SlotInfo{};

  portENTER_CRITICAL(&mux);
  g_lastSendOk = true;
  g_lastSentBytes = sentBytes;
  portEXIT_CRITICAL(&mux);

  Serial.println("======================================");
  Serial.println("[SEND] FEATURE FILE SENT SUCCESSFULLY");
  Serial.print("[SEND] slot: ");
  Serial.println(slot);
  Serial.print("[SEND] bytes: ");
  Serial.println(sentBytes);
  Serial.print("[SEND] session: ");
  Serial.println(sessionId);
  Serial.println("======================================");

  addLog(String("[SEND] SUCCESS slot=") + slot +
         " bytes=" + sentBytes +
         " session=" + sessionId);

  addLog(String("[SEND] slot ") + slot + " success deleted");
  logHeap("after send success");
  return true;
}

// =========================
// Tasks
// =========================
void buttonTask(void* param) {
  (void)param;

  bool lastStable = digitalRead(EMERGENCY_BUTTON_PIN);
  bool lastRead = lastStable;
  uint32_t lastChangeMs = millis();

  bool pressInProgress = false;
  bool holdAcceptedForThisPress = false;
  uint32_t pressStartMs = 0;
  uint32_t lastHoldLogMs = 0;

  for (;;) {
    bool nowRead = digitalRead(EMERGENCY_BUTTON_PIN);

    if (nowRead != lastRead) {
      lastRead = nowRead;
      lastChangeMs = millis();
    }

    // Debounce handling
    if ((millis() - lastChangeMs) >= BUTTON_DEBOUNCE_MS && lastStable != lastRead) {
      lastStable = lastRead;

      // Button pressed (active LOW)
      if (lastStable == LOW) {
        pressInProgress = true;
        holdAcceptedForThisPress = false;
        pressStartMs = millis();
        lastHoldLogMs = 0;

        addLog(String("[BTN] press detected, hold required ms=") + EMERGENCY_HOLD_MS);
      }
      // Button released
      else {
        if (pressInProgress && !holdAcceptedForThisPress) {
          uint32_t heldMs = millis() - pressStartMs;
          addLog(String("[BTN] released too early, heldMs=") + heldMs +
                 " requiredMs=" + EMERGENCY_HOLD_MS);
        }

        pressInProgress = false;
        holdAcceptedForThisPress = false;
        pressStartMs = 0;
        lastHoldLogMs = 0;

        if (g_waitButtonRelease) {
          g_waitButtonRelease = false;
          addLog("[BTN] emergency button released");
        }
      }
    }

    // Hold-to-trigger logic
    if (pressInProgress && !holdAcceptedForThisPress && lastStable == LOW) {
      uint32_t now = millis();
      uint32_t heldMs = now - pressStartMs;

      if (lastHoldLogMs == 0 || (now - lastHoldLogMs) >= 250) {
        lastHoldLogMs = now;
        addLog(String("[BTN] holding... heldMs=") + heldMs + "/" + EMERGENCY_HOLD_MS);
      }

      if (heldMs >= EMERGENCY_HOLD_MS) {
        holdAcceptedForThisPress = true;

        if (g_emergencySending || g_emergencyPending) {
          addLog("[BTN] emergency button ignored: emergency already pending/sending");
          g_waitButtonRelease = true;
        }
        else if (g_waitButtonRelease) {
          addLog("[BTN] emergency button ignored: wait button release");
        }
        else if (g_emergencyCooldownEndMs != 0 && now < g_emergencyCooldownEndMs) {
          addLog(String("[BTN] emergency button ignored: cooldown active remainMs=") +
                 (g_emergencyCooldownEndMs - now));
          g_waitButtonRelease = true;
        }
        else if (g_lastAcceptedEmergencyPressMs != 0 &&
                 (now - g_lastAcceptedEmergencyPressMs) < EMERGENCY_MIN_GAP_MS) {
          addLog(String("[BTN] emergency button ignored: 5-second gap not met remainMs=") +
                 (EMERGENCY_MIN_GAP_MS - (now - g_lastAcceptedEmergencyPressMs)));
          g_waitButtonRelease = true;
        }
        else {
          g_lastAcceptedEmergencyPressMs = now;
          g_emergencyPressStreak++;

          if (g_emergencyPressStreak >= EMERGENCY_MAX_STREAK) {
            g_emergencyCooldownEndMs = now + EMERGENCY_COOLDOWN_MS;
            g_emergencyPressStreak = 0;
            addLog(String("[BTN] accepted hold reached max streak -> cooldown 20s until ms=") +
                   g_emergencyCooldownEndMs);
          } else {
            addLog(String("[BTN] accepted emergency hold streak=") +
                   g_emergencyPressStreak + "/" + EMERGENCY_MAX_STREAK);
          }

          g_emergencyPending = true;
          g_abortRecording = true;
          g_abortAudioSend = true;
          g_waitButtonRelease = true;

          addLog(String("[BTN] emergency HOLD accepted -> PRIORITY emergency pending heldMs=") + heldMs);
        }
      }
    }

    delay(10);
  }
}

void recordingTask(void* param) {
  (void)param;

  delay(BOOT_DELAY_MS);

  for (;;) {
    if (g_emergencyPending || g_emergencySending) {
      g_isPausedRecording = true;
      delay(100);
      continue;
    }

    if (g_isSending || queueCount() >= MAX_SLOTS) {
      g_isPausedRecording = true;
      delay(250);
      continue;
    }

    g_isPausedRecording = false;
    g_abortRecording = false;
    g_isRecording = true;

    int slot = g_nextRecordSlot;
    g_nextRecordSlot = (g_nextRecordSlot + 1) % MAX_SLOTS;

    addLog(String("[REC] start slot ") + slot);
    bool ok = recordAndExtractFeaturesToSlot(slot);
    g_isRecording = false;
    g_abortRecording = false;

    if (!ok) {
      addLog("[REC] failed");
      logHeap("record failed");
    }

    for (uint32_t i = 0; i < INTERVAL_SECONDS * 10; i++) {
      if (g_emergencyPending || g_emergencySending) break;
      if (g_isSending || queueCount() >= MAX_SLOTS) break;
      delay(100);
    }
  }
}

void sendTask(void* param) {
  (void)param;

  for (;;) {
    if (g_emergencyPending && !g_emergencySending) {
      g_isPausedRecording = true;
      g_abortRecording = true;
      g_abortAudioSend = true;

      if (g_isSending) {
        delay(20);
        continue;
      }

      g_isSending = true;
      g_emergencySending = true;

      clearAllAudioSlots();

      portENTER_CRITICAL(&mux);
      g_lastSendOk = false;
      g_lastSentBytes = 0;
      portEXIT_CRITICAL(&mux);

      bool ok = sendEmergencySignal();

      portENTER_CRITICAL(&mux);
      g_lastSendOk = ok;
      g_lastSentBytes = 0;
      portEXIT_CRITICAL(&mux);

      g_emergencyPending = false;
      g_emergencySending = false;
      g_isSending = false;
      g_isPausedRecording = false;
      g_abortRecording = false;
      g_abortAudioSend = false;

      logHeap("after emergency send");
      delay(100);
      continue;
    }

    if (g_emergencySending || g_emergencyPending) {
      delay(50);
      continue;
    }

    int slot = oldestReadySlot();
    if (slot < 0) {
      delay(100);
      continue;
    }

    g_isSending = true;
    g_abortAudioSend = false;

    portENTER_CRITICAL(&mux);
    g_lastSendOk = false;
    g_lastSentBytes = 0;
    portEXIT_CRITICAL(&mux);

    bool ok = sendFeatureSlot(slot);
    if (!ok) {
      portENTER_CRITICAL(&mux);
      g_lastSendOk = false;
      portEXIT_CRITICAL(&mux);
      addLog("[SEND] failed");
      logHeap("send failed");
      delay(100);
    }

    g_isSending = false;
    g_abortAudioSend = false;
    delay(30);
  }
}

// =========================
// Setup / Loop
// =========================
void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\nBooting sender...");

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount failed");
    while (true) delay(1000);
  }

  g_pcmBuffer = (int16_t*)heap_caps_malloc(TOTAL_SAMPLES * sizeof(int16_t), MALLOC_CAP_8BIT);
  if (!g_pcmBuffer) {
    Serial.println("[REC] failed to allocate persistent PCM buffer");
    while (true) delay(1000);
  }

  for (int i = 0; i < MAX_SLOTS; i++) {
    if (LittleFS.exists(SLOT_FEATURE_PATHS[i])) LittleFS.remove(SLOT_FEATURE_PATHS[i]);
    g_slots[i] = SlotInfo{};
  }

  initMelFilterbank();
  setupButton();

  if (!initI2S()) {
    Serial.println("I2S init failed");
    while (true) delay(1000);
  }

  if (!initLoRa()) {
    Serial.println("LoRa init failed");
    while (true) delay(1000);
  }

  xTaskCreatePinnedToCore(buttonTask,    "buttonTask",    4096,  nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(recordingTask, "recordingTask", 16384, nullptr, 1, nullptr, 1);
  xTaskCreatePinnedToCore(sendTask,      "sendTask",      8192,  nullptr, 1, nullptr, 1);

  addLog("[SYS] sender ready");
  addLog(String("[CFG] SAMPLE_RATE=") + SAMPLE_RATE);
  addLog(String("[CFG] RECORD_SECONDS=") + RECORD_SECONDS);
  addLog(String("[CFG] FFT_SIZE=") + FFT_SIZE);
  addLog(String("[CFG] FRAME_STRIDE=") + FRAME_STRIDE);
  addLog(String("[CFG] TIME_FRAMES=") + TIME_FRAMES);
  addLog(String("[CFG] MEL_BINS=") + MEL_BINS);
  addLog(String("[CFG] FEATURE_BYTES=") + FEATURE_BYTES);
  addLog(String("[CFG] EMERGENCY_MIN_GAP_MS=") + EMERGENCY_MIN_GAP_MS);
  addLog(String("[CFG] EMERGENCY_MAX_STREAK=") + EMERGENCY_MAX_STREAK);
  addLog(String("[CFG] EMERGENCY_COOLDOWN_MS=") + EMERGENCY_COOLDOWN_MS);
  logHeap("boot");
}

void loop() {
  delay(100);
}