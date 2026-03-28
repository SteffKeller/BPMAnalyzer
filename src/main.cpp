// src/main.cpp
#include <M5Atom.h>

const int AUDIO_PIN = 33;       // ADC1_CH5 (prüfen, ob verfügbar)
const int NUM_SAMPLES = 256;    // Blockgröße für RMS
const int LED_COUNT = 25;       // 5x5 Matrix

void setup() {
  M5.begin(true, false, true);  // Serial, I2C, Neopixel init [web:53]
  Serial.begin(115200);

  // ADC konfigurieren
  analogReadResolution(12);     // 0..4095 [web:63]
  analogSetAttenuation(ADC_11db); // Range ~0..3.3V [web:44]

  // Matrix schwarz
  M5.dis.fillpix(0x000000);
}

void loop() {
  // Blockweise Samples einlesen und RMS bestimmen
  uint32_t sumSq = 0;
  for (int i = 0; i < NUM_SAMPLES; i++) {
    int raw = analogRead(AUDIO_PIN);  // 0..4095 [web:63]
    int centered = raw - 2048;        // DC-Offset grob abziehen (1/2 Vref) [web:46]
    sumSq += (uint32_t)(centered * centered);
  }

  float rms = sqrtf((float)sumSq / NUM_SAMPLES);

  // RMS grob in 0..1 normieren (rein empirischer Faktor)
  float norm = rms / 1500.0f;
  if (norm > 1.0f) norm = 1.0f;

  // Helligkeit 0..255
  uint8_t brightness = (uint8_t)(norm * 255.0f);

  // Farbe z.B. grün, Helligkeit über alle 25 Pixel
  uint32_t color = ((uint32_t)brightness << 8); // 0x00GG0000 -> GRB bei M5 [web:53]

  for (int i = 0; i < LED_COUNT; i++) {
    M5.dis.drawpix(i, color);
  }

  // Debug-Ausgabe
  static uint32_t lastPrint = 0;
  uint32_t now = millis();
  if (now - lastPrint > 200) {
    lastPrint = now;
    Serial.printf("RMS=%.1f norm=%.2f bright=%u\n", rms, norm, brightness);
  }

  // kurzer Delay, damit wir CPU nicht völlig blockieren
  delay(1);
}