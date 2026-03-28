// src/main.cpp
#include <M5Atom.h>
#include "driver/i2s.h"
#include "driver/adc.h"

// --- Audio / I2S-Konfiguration ---
const int SAMPLE_RATE     = 11025;        // reicht für BPM locker [web:46]
const int DMA_BUF_LEN     = 256;          // Samples pro Buffer
const int DMA_BUF_COUNT   = 4;

const i2s_port_t I2S_PORT = I2S_NUM_0;
const adc1_channel_t AUDIO_ADC_CHANNEL = ADC1_CHANNEL_5;  // GPIO33 [web:44]

// --- Envelope / Onset-Detection ---
float env        = 0.0f;
float prevEnv    = 0.0f;
float avgOnset   = 0.0f;

const float envDecay   = 0.9f;    // 0..1, Envelope-Decay [web:100]
const float onsetAlpha = 0.99f;   // Mittelwert-Glättung für Onset [web:95]

// Einfacher Highpass (1st order) vor der Envelope [web:100]
float hp_y    = 0.0f;
float hp_prev = 0.0f;
const float hp_alpha = 0.995f;    // nahe 1 -> tiefe Eckfrequenz bei 11kHz

// --- Beat-Tracking / BPM ---
const int MAX_BEATS = 16;
uint32_t beatTimes[MAX_BEATS] = {0};
int beatIndex = 0;

bool haveFirstBeat = false;
uint32_t lastBeatTime = 0;
const uint32_t minBeatIntervalMs = 400;    // ~240 BPM max [web:104]
const uint32_t maxBeatIntervalMs = 1500;   // ~40 BPM min

float currentBPM = 0.0f;

// ----------------------------------------------------------
// Hilfsfunktion: BPM auf 5x5-LED-Matrix als Balken darstellen
// ----------------------------------------------------------

// 3x5 Font für Ziffern 0-9, je Zeile 3 Bits (LSB = linkes Pixel)
const uint8_t digitFont[10][5] = {
  {0b111, 0b101, 0b101, 0b101, 0b111}, // 0
  {0b010, 0b110, 0b010, 0b010, 0b111}, // 1
  {0b111, 0b001, 0b111, 0b100, 0b111}, // 2
  {0b111, 0b001, 0b111, 0b001, 0b111}, // 3
  {0b101, 0b101, 0b111, 0b001, 0b001}, // 4
  {0b111, 0b100, 0b111, 0b001, 0b111}, // 5
  {0b111, 0b100, 0b111, 0b101, 0b111}, // 6
  {0b111, 0b001, 0b001, 0b001, 0b001}, // 7
  {0b111, 0b101, 0b111, 0b101, 0b111}, // 8
  {0b111, 0b101, 0b111, 0b001, 0b111}  // 9
};

// Hilfsfunktion: eine Ziffer an x-Offset zeichnen (3 Spalten breit)
void drawDigit(uint8_t digit, int xOffset, uint32_t color) {
  if (digit > 9) return;
  for (int y = 0; y < 5; y++) {
    uint8_t row = digitFont[digit][y];
    for (int x = 0; x < 3; x++) {
      if (row & (1 << (2 - x))) { // Bit 2..0
        int xx = x + xOffset;
        if (xx < 0 || xx >= 5) continue;
        int idx = y * 5 + xx;    // Zeile*5 + Spalte [web:53]
        M5.dis.drawpix(idx, color);
      }
    }
  }
}

void displayBPM(float bpm) {
  if (bpm < 40.0f || bpm > 199.0f) {
    M5.dis.fillpix(0x000000);
    return;
  }

  int bpmInt = (int)(bpm + 0.5f);
  if (bpmInt > 199) bpmInt = 199;

  int tens = (bpmInt / 10) % 10;   // Zehner
  int ones = bpmInt % 10;          // Einer

  // Helligkeit aus BPM (optional leicht variieren)
  int brightness = 180;
  uint32_t color = ((uint32_t)brightness << 8); // grün [web:53]

  M5.dis.fillpix(0x000000);

  // Layout: Zehner links (Spalten 0-2), Einer rechts (Spalten 2-4, überlappen eine Spalte)
  drawDigit(tens, 0, color);  // xOffset=0
  drawDigit(ones, 2, color);  // xOffset=2
}
// ----------------------------------------------------------
// I2S + interner ADC initialisieren
// ----------------------------------------------------------
void i2s_adc_init() {
  // I2S-Konfiguration [web:87]
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,   // ADC in 16bit-Paketen [web:87]
    .channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT,   // Mono
    .communication_format = I2S_COMM_FORMAT_I2S_MSB,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = DMA_BUF_COUNT,
    .dma_buf_len = DMA_BUF_LEN,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  // I2S-Treiber installieren
  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);

  // Takt und Monomodus setzen [web:57][web:87]
  i2s_set_clk(I2S_PORT, SAMPLE_RATE, I2S_BITS_PER_SAMPLE_16BIT, I2S_CHANNEL_MONO);

  // ADC konfigurieren [web:44]
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(AUDIO_ADC_CHANNEL, ADC_ATTEN_DB_11);

  // ADC an I2S binden
  i2s_set_adc_mode(ADC_UNIT_1, AUDIO_ADC_CHANNEL);
  i2s_adc_enable(I2S_PORT);  // RX aktivieren [web:86]
}

// ----------------------------------------------------------
// Setup
// ----------------------------------------------------------
void setup() {
  M5.begin(true, false, true);
  Serial.begin(115200);
  delay(500);

  M5.dis.fillpix(0x000000);

  i2s_adc_init();
  Serial.println("I2S ADC init done");
}

// ----------------------------------------------------------
// Loop: Audio blockweise lesen, Onsets & BPM bestimmen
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

    // Highpass testweise AUS -> direkt x verwenden
    float y = x;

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

  // Start: einfachen globalen Mittelwert aufbauen
  avgOnset = onsetAlpha * avgOnset + (1.0f - onsetAlpha) * onsetVal;

  // Sehr niedrige Schwelle
  float threshold = avgOnset * 1.1f;   // vorher 1.2 oder 2.0
  if (threshold < 0.5f) threshold = 0.5f; // Mindestschwelle

  bool onsetDetected = (onsetVal > threshold);

  uint32_t nowMs = millis();

  // RMS für Fallback-Anzeige
  float rms = sqrtf((float)sumSq / sample_count);
  float norm = rms / 1500.0f;
  if (norm > 1.0f) norm = 1.0f;
  uint8_t rmsBright = (uint8_t)(norm * 255.0f);
  uint32_t rmsColor = ((uint32_t)rmsBright << 8);

  if (onsetDetected) {
    uint32_t dt = nowMs - lastBeatTime;

    // ERSTEN Beat immer akzeptieren
    if (!haveFirstBeat) {
      haveFirstBeat = true;
      lastBeatTime = nowMs;
      beatTimes[0] = nowMs;
      beatIndex = 1;

      // Beat-Flash rot
      M5.dis.fillpix(0xFF0000);
    }
    else {
      // Folgende Beats nur auf Min-/Max-Intervall prüfen
      if (dt > minBeatIntervalMs && dt < maxBeatIntervalMs) {
        lastBeatTime = nowMs;
        beatTimes[beatIndex] = nowMs;
        beatIndex = (beatIndex + 1) % MAX_BEATS;

        // BPM berechnen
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

          while (bpm < 60.0f)  bpm *= 2.0f;
          while (bpm > 180.0f) bpm *= 0.5f;

          const float bpmAlpha = 0.8f;
          if (currentBPM <= 0.0f) currentBPM = bpm;
          else currentBPM = bpmAlpha * currentBPM + (1.0f - bpmAlpha) * bpm;
        }

        // Beat-Flash rot
        M5.dis.fillpix(0xFF0000);
      }
      else {
        // Intervall unplausibel -> nur RMS anzeigen
        M5.dis.fillpix(rmsColor);
      }
    }
  } else {
    // Kein Onset: wenn BPM > 0, BPM-Balken, sonst RMS
    if (currentBPM > 0.0f) {
      displayBPM(currentBPM);
    } else {
      M5.dis.fillpix(rmsColor);
    }
  }

  static uint32_t lastPrint = 0;
  uint32_t now = millis();
  if (now - lastPrint > 500) {
    lastPrint = now;
    Serial.printf("onset=%.3f avgOnset=%.3f thr=%.3f BPM=%.1f RMS=%.1f\n",
                  onsetVal, avgOnset, threshold, currentBPM, rms);
  }
}