// src/main.cpp
#include <M5Atom.h>
#include "driver/i2s.h"
#include "driver/adc.h"

// --- Audio / I2S-Konfiguration ---
const int SAMPLE_RATE     = 11025;
const int DMA_BUF_LEN     = 256;
const int DMA_BUF_COUNT   = 4;

const i2s_port_t I2S_PORT = I2S_NUM_0;
const adc1_channel_t AUDIO_ADC_CHANNEL = ADC1_CHANNEL_5;  // GPIO33

// --- Envelope / Onset-Detection ---
float env        = 0.0f;
float prevEnv    = 0.0f;
float avgOnset   = 0.0f;

const float envDecay   = 0.9f;
const float onsetAlpha = 0.99f;

// --- Beat-Tracking / BPM ---
const int MAX_BEATS = 16;
uint32_t beatTimes[MAX_BEATS] = {0};
int beatIndex = 0;

bool haveFirstBeat = false;
uint32_t lastBeatTime = 0;
const uint32_t minBeatIntervalMs = 400;    // ~150 BPM max
const uint32_t maxBeatIntervalMs = 1500;   // ~40 BPM min

float currentBPM = 0.0f;

// ----------------------------------------------------------
// 5x5 Font + Laufschrift für "B123"
// ----------------------------------------------------------
struct Glyph {
  char c;
  uint8_t cols[5];
};

const Glyph glyphs[] = {
  {'0', {0b11111, 0b10001, 0b10001, 0b10001, 0b11111}},
  {'1', {0b00100, 0b01100, 0b00100, 0b00100, 0b01110}},
  {'2', {0b11111, 0b00001, 0b11111, 0b10000, 0b11111}},
  {'3', {0b11111, 0b00001, 0b11111, 0b00001, 0b11111}},
  {'4', {0b10001, 0b10001, 0b11111, 0b00001, 0b00001}},
  {'5', {0b11111, 0b10000, 0b11111, 0b00001, 0b11111}},
  {'6', {0b11111, 0b10000, 0b11111, 0b10001, 0b11111}},
  {'7', {0b11111, 0b00001, 0b00010, 0b00100, 0b00100}},
  {'8', {0b11111, 0b10001, 0b11111, 0b10001, 0b11111}},
  {'9', {0b11111, 0b10001, 0b11111, 0b00001, 0b11111}},
  {'B', {0b11110, 0b10001, 0b11110, 0b10001, 0b11110}},
};

const Glyph* findGlyph(char c) {
  for (auto &g : glyphs) {
    if (g.c == c) return &g;
  }
  return nullptr;
}

// Scroll-Status
String scrollText = "B000";
int scrollPos = 0;           // Pixel-Offset von rechts nach links
uint32_t lastScrollMs = 0;
const uint32_t scrollIntervalMs = 80;  // Scrollgeschwindigkeit

void setScrollBPM(float bpm) {
  if (bpm <= 0.0f) {
    scrollText = "B---";
  } else {
    int bpmInt = (int)(bpm + 0.5f);
    scrollText = "B" + String(bpmInt);
  }
  scrollPos = 5;
}

void updateScroll(uint32_t nowMs, uint32_t color) {
  if (nowMs - lastScrollMs < scrollIntervalMs) return;
  lastScrollMs = nowMs;

  // Gesamtbreite berechnen
  int totalWidth = 0;
  for (int i = 0; i < scrollText.length(); i++) {
    const Glyph* g = findGlyph(scrollText[i]);
    if (!g) continue;
    totalWidth += 6; // 5 Pixel + 1 Spalte Abstand
  }
  if (totalWidth == 0) return;

  M5.dis.fillpix(0x000000);

  int xOffset = scrollPos;
  for (int i = 0; i < scrollText.length(); i++) {
    const Glyph* g = findGlyph(scrollText[i]);
    if (!g) continue;

    for (int x = 0; x < 5; x++) {
      int xx = xOffset + x;
      if (xx >= 0 && xx < 5) {
        uint8_t colBits = g->cols[x];
        for (int y = 0; y < 5; y++) {
          if (colBits & (1 << y)) {
            int idx = y * 5 + xx;
            M5.dis.drawpix(idx, color);
          }
        }
      }
    }
    xOffset += 6;
  }

  scrollPos--;
  if (scrollPos < -totalWidth) {
    scrollPos = 5; // kontinuierlich wiederholen
  }
}

// ----------------------------------------------------------
void i2s_adc_init() {
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT,
    .communication_format = I2S_COMM_FORMAT_I2S_MSB,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = DMA_BUF_COUNT,
    .dma_buf_len = DMA_BUF_LEN,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_clk(I2S_PORT, SAMPLE_RATE, I2S_BITS_PER_SAMPLE_16BIT, I2S_CHANNEL_MONO);

  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(AUDIO_ADC_CHANNEL, ADC_ATTEN_DB_11);

  i2s_set_adc_mode(ADC_UNIT_1, AUDIO_ADC_CHANNEL);
  i2s_adc_enable(I2S_PORT);
}

void setup() {
  M5.begin(true, false, true);
  Serial.begin(115200);
  delay(500);

  M5.dis.fillpix(0x000000);

  i2s_adc_init();
  Serial.println("I2S ADC init done");

  setScrollBPM(0.0f);
}

// ----------------------------------------------------------
void loop() {
  static int16_t buffer[DMA_BUF_LEN];

  size_t bytes_read = 0;
  esp_err_t err = i2s_read(I2S_PORT, (void*)buffer, sizeof(buffer), &bytes_read, portMAX_DELAY);
  if (err != ESP_OK || bytes_read == 0) {
    Serial.printf("i2s_read error: %d, bytes=%u\n", (int)err, (unsigned)bytes_read);
    return;
  }

  int sample_count = bytes_read / sizeof(int16_t);

  uint64_t sumSq = 0;
  float onsetSum = 0.0f;

  for (int i = 0; i < sample_count; i++) {
    int16_t raw = buffer[i] & 0x0FFF;
    float x = (float)raw - 2048.0f;
    float y = x;  // Highpass aktuell aus

    float absx = fabsf(y);
    env = (1.0f - envDecay) * absx + envDecay * env;

    float diff = env - prevEnv;
    if (diff < 0.0f) diff = 0.0f;
    onsetSum += diff;
    prevEnv = env;

    int centered = (int)y;
    sumSq += (uint64_t)(centered * centered);
  }

  float onsetVal = onsetSum / sample_count;
  avgOnset = onsetAlpha * avgOnset + (1.0f - onsetAlpha) * onsetVal;

  float threshold = avgOnset * 1.1f;
  if (threshold < 0.5f) threshold = 0.5f;

  bool onsetDetected = (onsetVal > threshold);

  uint32_t nowMs = millis();

  float rms = sqrtf((float)sumSq / sample_count);
  float norm = rms / 1500.0f;
  if (norm > 1.0f) norm = 1.0f;
  uint8_t rmsBright = (uint8_t)(norm * 255.0f);

  // Scroll-Text in Grundfarbe (grün)
  uint32_t textColor = (uint32_t(0) << 16) | (uint32_t(180) << 8) | 0;
  updateScroll(nowMs, textColor);

  // Beat-Detection / BPM
  if (onsetDetected) {
    uint32_t dt = nowMs - lastBeatTime;

    if (!haveFirstBeat) {
      haveFirstBeat = true;
      lastBeatTime = nowMs;
      beatTimes[0] = nowMs;
      beatIndex = 1;
    } else {
      if (dt > minBeatIntervalMs && dt < maxBeatIntervalMs) {
        lastBeatTime = nowMs;
        beatTimes[beatIndex] = nowMs;
        beatIndex = (beatIndex + 1) % MAX_BEATS;

        int valid = 0;
        uint32_t sumDt = 0;
        for (int k = 0; k < MAX_BEATS; k++) {
          int prev = (k - 1 + MAX_BEATS) % MAX_BEATS;
          if (beatTimes[k] != 0 && beatTimes[prev] != 0) {
            uint32_t dtk = beatTimes[k] - beatTimes[prev];
            if (dtk > minBeatIntervalMs && dtk < maxBeatIntervalMs) {
              sumDt += dtk;
              valid++;
            }
          }
        }

        if (valid >= 2) {
          float avgDt = (float)sumDt / valid;
          float bpm = 60000.0f / avgDt;   // ms -> BPM

          // nur sanft begrenzen, kein aggressives Falten
          if (bpm < 40.0f || bpm > 220.0f) {
            // ignorieren
          } else {
            const float bpmAlpha = 0.8f;
            if (currentBPM <= 0.0f) currentBPM = bpm;
            else currentBPM = bpmAlpha * currentBPM + (1.0f - bpmAlpha) * bpm;

            setScrollBPM(currentBPM);
          }
        }
      }
    }

    // Beat-Flash: Matrix kurz rot überblenden
    M5.dis.fillpix(0xFF0000);
  }

  static uint32_t lastPrint = 0;
  if (nowMs - lastPrint > 500) {
    lastPrint = nowMs;
    Serial.printf("onset=%.3f avgOnset=%.3f thr=%.3f BPM=%.1f RMS=%.1f\n",
                  onsetVal, avgOnset, threshold, currentBPM, rms);
  }
}