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

const float onsetAlpha = 0.99f;   // Glättung der Onset-Energie

// --- einfacher Bandpass (IIR 1. Ordnung Hoch + Tiefpass) ---
float hp_y = 0.0f;
float hp_prev_x = 0.0f;
const float hp_alpha = 0.95f;     // Hochpass: y = a*(y + x - x_prev)  (~80-100Hz bei 11kHz grob)

// Tiefpass als einfacher 1st-order Filter
float lp_y = 0.0f;
const float lp_alpha = 0.1f;      // kleiner => niedrigere Grenzfrequenz (~200-300Hz grob)

// --- Beat-Tracking / BPM ---
uint32_t lastBeatTime = 0;
// Intervalle in ms
const int MAX_INTERVALS = 6;
uint32_t intervals[MAX_INTERVALS] = {0};
int intervalIndex = 0;
int intervalCount = 0;

float currentBPM   = 0.0f;
float pendingBPM   = 0.0f;   // wird beim Scroll-Durchlauf-Ende übernommen

// Zielbereich 60–200 BPM -> 300..1000 ms
const uint32_t MIN_INTERVAL_MS = 300;
const uint32_t MAX_INTERVAL_MS = 1000;

// Refraktärzeit (keine neuen Beats akzeptieren)
const uint32_t REFRACTORY_MS = 250;

// --- Textfarben / Beat-Flash ---
uint32_t textColorBase = (uint32_t(0)   << 16) | (uint32_t(180) << 8) | 0;   // grün
uint32_t textColorBeat = (uint32_t(180) << 16) | (uint32_t(0)   << 8) | 0;   // rot
uint32_t currentTextColor = textColorBase;
uint32_t lastBeatFlashMs  = 0;
const uint32_t beatFlashDurationMs = 80;

// ----------------------------------------------------------
// 5x5 Font + Laufschrift für "B123"
// ----------------------------------------------------------
struct Glyph {
  char c;
  uint8_t cols[5];
};

const Glyph glyphs[] = {
  {'0', {0b01110,
         0b10001,
         0b10001,
         0b10001,
         0b01110}},
  {'1', {0b00100,
         0b01100,
         0b00100,
         0b00100,
         0b01110}},
  {'2', {0b01110,
         0b00001,
         0b00110,
         0b01000,
         0b11111}},
  {'3', {0b01110,
         0b00001,
         0b00110,
         0b00001,
         0b01110}},
  {'4', {0b00010,
         0b00110,
         0b01010,
         0b11111,
         0b00010}},
  {'5', {0b11111,
         0b10000,
         0b11110,
         0b00001,
         0b11110}},
  {'6', {0b01110,
         0b10000,
         0b11110,
         0b10001,
         0b01110}},
  {'7', {0b11111,
         0b00001,
         0b00010,
         0b00100,
         0b00100}},
  {'8', {0b01110,
         0b10001,
         0b01110,
         0b10001,
         0b01110}},
  {'9', {0b01110,
         0b10001,
         0b01111,
         0b00001,
         0b01110}},
  {'B', {0b11100,
         0b10010,
         0b11100,
         0b10010,
         0b11100}},
};

const Glyph* findGlyph(char c) {
  for (auto &g : glyphs) {
    if (g.c == c) return &g;
  }
  return nullptr;
}

// Scroll-Status
String scrollText = "B---";
int scrollPos = 5;                // Pixel-Offset von rechts nach links
uint32_t lastScrollMs = 0;
const uint32_t scrollIntervalMs = 150;  // Scrollgeschwindigkeit

void setScrollBPM(float bpm) {
  if (bpm <= 0.0f) {
    scrollText = "B---";
  } else {
    int bpmInt = (int)(bpm + 0.5f);
    scrollText = "B" + String(bpmInt);
  }
  // scrollPos NICHT zurücksetzen -> kein Neustart der Laufschrift
}

void updateScroll(uint32_t nowMs, uint32_t color) {
  if (nowMs - lastScrollMs < scrollIntervalMs) return;
  lastScrollMs = nowMs;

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
    // ein kompletter Durchlauf ist fertig
    scrollPos = 5;
    if (pendingBPM > 0.0f) {
      setScrollBPM(pendingBPM);
      pendingBPM = 0.0f;
    }
  }
}

// ----------------------------------------------------------
// Median-Funktion für kleine Arrays
// ----------------------------------------------------------
float medianIntervalMs() {
  if (intervalCount == 0) return 0.0f;
  int n = intervalCount;
  uint32_t tmp[MAX_INTERVALS];
  for (int i = 0; i < n; i++) tmp[i] = intervals[i];

  // einfache Bubble-Sort, n<=6
  for (int i = 0; i < n - 1; i++) {
    for (int j = 0; j < n - 1 - i; j++) {
      if (tmp[j] > tmp[j + 1]) {
        uint32_t t = tmp[j];
        tmp[j] = tmp[j + 1];
        tmp[j + 1] = t;
      }
    }
  }

  if (n % 2 == 1) {
    return (float)tmp[n / 2];
  } else {
    return 0.5f * ((float)tmp[n / 2 - 1] + (float)tmp[n / 2]);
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

// ----------------------------------------------------------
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

  float onsetSum = 0.0f;

  for (int i = 0; i < sample_count; i++) {
    int16_t raw = buffer[i] & 0x0FFF;
    float x = (float)raw - 2048.0f;

    // Hochpass 1. Ordnung
    float hp = hp_alpha * (hp_y + x - hp_prev_x);
    hp_prev_x = x;
    hp_y = hp;

    // Tiefpass 1. Ordnung
    lp_y = lp_y + lp_alpha * (hp - lp_y);
    float y = lp_y;

    // Envelope-Follower (Attack kurz, Release länger)
    float absx = fabsf(y);
    float attack = 0.3f;
    float release = 0.99f;
    if (absx > env) env = attack * absx + (1.0f - attack) * env;
    else            env = release * env + (1.0f - release) * absx;

    float diff = env - prevEnv;
    if (diff < 0.0f) diff = 0.0f;
    onsetSum += diff;
    prevEnv = env;
  }

  float onsetVal = onsetSum / sample_count;
  avgOnset = onsetAlpha * avgOnset + (1.0f - onsetAlpha) * onsetVal;

  float threshold = avgOnset * 1.3f;
  if (threshold < 0.5f) threshold = 0.5f;

  uint32_t nowMs = millis();

  bool onsetDetected = (onsetVal > threshold);

  // Beat-Flash-Farbe ggf. zurück auf grün
  if (currentTextColor == textColorBeat &&
      (nowMs - lastBeatFlashMs) > beatFlashDurationMs) {
    currentTextColor = textColorBase;
  }

  // Laufschrift mit aktueller Textfarbe
  updateScroll(nowMs, currentTextColor);

  // Beat-Detection / BPM mit Refraktärzeit + Median-Intervallen
  if (onsetDetected) {
    bool refractory = (lastBeatTime != 0 && (nowMs - lastBeatTime) < REFRACTORY_MS);

    if (!refractory) {
      if (lastBeatTime != 0) {
        uint32_t dt = nowMs - lastBeatTime;
        if (dt >= MIN_INTERVAL_MS && dt <= MAX_INTERVAL_MS) {
          // Intervall in Ringpuffer
          intervals[intervalIndex] = dt;
          intervalIndex = (intervalIndex + 1) % MAX_INTERVALS;
          if (intervalCount < MAX_INTERVALS) intervalCount++;

          if (intervalCount >= 3) {
            float medDt = medianIntervalMs();   // robust gegen Ausreißer
            float bpm = 60000.0f / medDt;

            // grob auf 60..200 bringen (Verdopplung/Halbierung)
            while (bpm < 60.0f)  bpm *= 2.0f;
            while (bpm > 200.0f) bpm *= 0.5f;

            const float bpmAlpha = 0.4f;
            if (currentBPM <= 0.0f) currentBPM = bpm;
            else currentBPM = bpmAlpha * currentBPM + (1.0f - bpmAlpha) * bpm;

            pendingBPM = currentBPM;
          }
        }
      }
      lastBeatTime = nowMs;

      // Beat-Flash: Schriftfarbe kurz auf rot
      currentTextColor = textColorBeat;
      lastBeatFlashMs = nowMs;
    }
  }

  static uint32_t lastPrint = 0;
  if (nowMs - lastPrint > 500) {
    lastPrint = nowMs;
    Serial.printf("onset=%.3f avgOnset=%.3f thr=%.3f BPM=%.1f\n",
                  onsetVal, avgOnset, threshold, currentBPM);
  }
}