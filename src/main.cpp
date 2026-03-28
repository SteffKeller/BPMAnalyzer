// src/main.cpp
#include <M5Atom.h>
#include "driver/i2s.h"
#include "driver/adc.h"

const int AUDIO_ADC_CHANNEL = ADC1_CHANNEL_5;   // GPIO33 [web:44]
const i2s_port_t I2S_PORT = I2S_NUM_0;

const int SAMPLE_RATE = 11025;   // reicht für BPM locker [web:46]
const int DMA_BUF_LEN = 256;     // Samples pro Buffer
const int DMA_BUF_COUNT = 4;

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

  // Offset & RMS berechnen
  uint64_t sumSq = 0;
  for (int i = 0; i < sample_count; i++) {
    // I2S-ADC liefert invertierte Daten mit Offset, je nach Modus
    // viele Beispiele benutzen einen "offset" Trick, wir machen hier eine einfache Zentrierung um Mittelwert [web:87]
    int16_t s = buffer[i] & 0x0FFF; // 12bit nutzen
    int centered = s - 2048;        // grob DC abziehen
    sumSq += (uint32_t)(centered * centered);
  }

  float rms = sqrtf((float)sumSq / sample_count);
  float norm = rms / 1500.0f;
  if (norm > 1.0f) norm = 1.0f;

  uint8_t brightness = (uint8_t)(norm * 255.0f);
  uint32_t color = ((uint32_t)brightness << 8); // grün [web:53]

  for (int i = 0; i < 25; i++) {
    M5.dis.drawpix(i, color);
  }

  static uint32_t lastPrint = 0;
  uint32_t now = millis();
  if (now - lastPrint > 200) {
    lastPrint = now;
    Serial.printf("samples=%d RMS=%.1f norm=%.2f bright=%u\n",
                  sample_count, rms, norm, brightness);
  }
}