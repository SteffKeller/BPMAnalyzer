// src/main.cpp
#include <M5Atom.h>
#include "driver/i2s.h"
#include "driver/adc.h"

const int AUDIO_ADC_CHANNEL = ADC1_CHANNEL_5;   // GPIO33 [web:44]
const i2s_port_t I2S_PORT = I2S_NUM_0;

const int SAMPLE_RATE = 11025;   // reicht für BPM locker [web:46]
const int DMA_BUF_LEN = 256;     // Samples pro Buffer
const int DMA_BUF_COUNT = 4;

// Onset Detection Parameter
float env = 0.0f;              // aktuelle Envelope
float prevEnv = 0.0f;
float avgOnset = 0.0f;         // gleitender Mittelwert der Onset-Funktion
const float envDecay = 0.9f;   // 0..1, höher = langsameres Decay [web:100]
const float onsetAlpha = 0.99f; // Mittelung der Onset-Energie

// Beat-Tracking
const int MAX_BEATS = 16;
uint32_t beatTimes[MAX_BEATS];
int beatIndex = 0;
bool haveFirstBeat = false;
uint32_t lastBeatTime = 0;
const uint32_t minBeatIntervalMs = 250;   // ~240 BPM max [web:104]
const uint32_t maxBeatIntervalMs = 1500;  // ~40 BPM min

float currentBPM = 0.0f;

void i2s_adc_init() {
  // I2S-Konfiguration
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,   // interne ADC 12bit, aber in 16bit-Pakete verpackt [web:87]
    .channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT,   // "Mono"
    .communication_format = I2S_COMM_FORMAT_I2S_MSB,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = DMA_BUF_COUNT,
    .dma_buf_len = DMA_BUF_LEN,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  // I2S Treiber installieren
  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);

  // Takt setzen (kann nötig sein, um Monomodus richtig zu bekommen) [web:87]
  i2s_set_clk(I2S_PORT, SAMPLE_RATE, I2S_BITS_PER_SAMPLE_16BIT, I2S_CHANNEL_MONO);

  // ADC konfigurieren
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten((adc1_channel_t)AUDIO_ADC_CHANNEL, ADC_ATTEN_DB_11); // ~0..3.3V [web:44]

  // ADC an I2S binden
  i2s_set_adc_mode(ADC_UNIT_1, (adc1_channel_t)AUDIO_ADC_CHANNEL);
  i2s_adc_enable(I2S_PORT);  // wichtig: RX aktivieren [web:87][web:86]
}

void setup() {
  M5.begin(true, false, true);
  Serial.begin(115200);
  delay(500);

  M5.dis.fillpix(0x000000);

  i2s_adc_init();
  Serial.println("I2S ADC init done");
}

void loop() {
  static int16_t buffer[DMA_BUF_LEN];
  size_t bytes_read = 0;
  esp_err_t err = i2s_read(I2S_PORT, (void*)buffer, sizeof(buffer), &bytes_read, portMAX_DELAY);
  if (err != ESP_OK || bytes_read == 0) {
    Serial.printf("i2s_read error: %d, bytes=%u\n", (int)err, (unsigned)bytes_read);
    return;
  }

  int sample_count = bytes_read / sizeof(int16_t);

  // RMS nur noch optional für LED-Helligkeit
  uint64_t sumSq = 0;
  float onsetSum = 0.0f;

  for (int i = 0; i < sample_count; i++) {
    int16_t s16 = buffer[i] & 0x0FFF;   // 12 Bit
    int centered = s16 - 2048;

    // Envelope-Follower (Betrag + 1st-order IIR) [web:100]
    float x = (float)abs(centered);
    env = (1.0f - envDecay) * x + envDecay * env;

    // Onset-Funktion = positive Differenz der Envelope [web:98]
    float diff = env - prevEnv;
    if (diff < 0.0f) diff = 0.0f;
    onsetSum += diff;
    prevEnv = env;

    sumSq += (uint64_t)(centered * centered);
  }

  // gemittelte Onset-Energie im Block
  float onsetVal = onsetSum / sample_count;
  // adaptiver Mittelwert als Referenz
  avgOnset = onsetAlpha * avgOnset + (1.0f - onsetAlpha) * onsetVal;

  // Threshold z.B. 2x über Mittelwert
  float threshold = avgOnset * 2.0f;

  bool onsetDetected = (onsetVal > threshold && onsetVal > 5.0f); // kleine Grundschwelle

  uint32_t nowMs = millis();
  if (onsetDetected) {
    uint32_t dt = nowMs - lastBeatTime;
    if (!haveFirstBeat || (dt > minBeatIntervalMs && dt < maxBeatIntervalMs)) {
      // Beat akzeptieren
      lastBeatTime = nowMs;
      beatTimes[beatIndex] = nowMs;
      beatIndex = (beatIndex + 1) % MAX_BEATS;
      haveFirstBeat = true;

      // Falls genug Beats, BPM berechnen
      int valid = 0;
      uint32_t sumDt = 0;
      int count = 0;
      // Wir gehen durch alle gespeicherten Beatzeiten
      for (int k = 0; k < MAX_BEATS; k++) {
        int prev = (k - 1 + MAX_BEATS) % MAX_BEATS;
        if (beatTimes[k] != 0 && beatTimes[prev] != 0) {
          uint32_t dtk = beatTimes[k] - beatTimes[prev];
          if (dtk > minBeatIntervalMs && dtk < maxBeatIntervalMs) {
            sumDt += dtk;
            valid++;
          }
          count++;
        }
      }
      if (valid >= 3) { // mindestens 3 gültige Intervalle
        float avgDt = (float)sumDt / valid;
        float bpm = 60000.0f / avgDt;   // [web:104]
        // auf plausiblen Bereich mappen (z.B. 60–180 BPM)
        while (bpm < 60.0f) bpm *= 2.0f;
        while (bpm > 180.0f) bpm *= 0.5f;
        currentBPM = bpm;
      }

      // kurzer Beat-Flash (z.B. rot) beim erkannten Beat
      M5.dis.fillpix(0xFF0000);
    }
  } else {
    // Grundhelligkeit aus RMS-Amplitude
    float rms = sqrtf((float)sumSq / sample_count);
    float norm = rms / 1500.0f;
    if (norm > 1.0f) norm = 1.0f;
    uint8_t brightness = (uint8_t)(norm * 255.0f);
    uint32_t color = ((uint32_t)brightness << 8); // grün
    M5.dis.fillpix(color);
  }

  static uint32_t lastPrint = 0;
  uint32_t now = millis();
  if (now - lastPrint > 500) {
    lastPrint = now;
    Serial.printf("onset=%.3f avgOnset=%.3f thr=%.3f BPM=%.1f\n",
                  onsetVal, avgOnset, threshold, currentBPM);
  }
}