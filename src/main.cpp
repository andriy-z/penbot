// penbot: заготовка прошивки.
// Поки що лише безпечний старт (мотори вимкнені) і перевірка, що плата
// прошивається й пише в Serial. Етап 1 (швидкість мотора від нахилу)
// пишемо далі крок за кроком за docs/SPEC.md.

#include <Arduino.h>
#include "config.h"

void setup() {
  // Найперше: драйвер спить, усі входи в нулі. Так мотори не смикнуться,
  // поки решта прошивки ще стартує.
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  pinMode(PIN_AIN1, OUTPUT); digitalWrite(PIN_AIN1, LOW);
  pinMode(PIN_AIN2, OUTPUT); digitalWrite(PIN_AIN2, LOW);
  pinMode(PIN_BIN1, OUTPUT); digitalWrite(PIN_BIN1, LOW);
  pinMode(PIN_BIN2, OUTPUT); digitalWrite(PIN_BIN2, LOW);

  // Не чекаємо while (!Serial): без USB прошивка інакше зависла б тут.
  Serial.begin(SERIAL_BAUD);
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    Serial.println("penbot: alive, motors off");
  }
}
