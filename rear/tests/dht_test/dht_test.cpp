// Тест датчика DHT22 на задней Nano.
//
// Как запустить:
//   1. Снять разъём X1 (Nano не подключена к VESC).
//   2. Подключить Nano по USB.
//   3. pio run -e dht_test -t upload
//   4. pio device monitor -e dht_test
//
// Раз в 2 секунды печатает температуру и влажность или причину ошибки.
// После проверки залить обратно боевую прошивку: pio run -e nano -t upload

#include <Arduino.h>
#include <DHT.h>

#ifndef PIN_DHT
#define PIN_DHT 4
#endif
#ifndef DHT_MODEL
#define DHT_MODEL DHT22
#endif

DHT dht(PIN_DHT, DHT_MODEL);

void setup() {
  Serial.begin(115200);
  dht.begin();
  Serial.println();
  Serial.print(F("DHT test: pin D"));
  Serial.println(PIN_DHT);
  delay(2000);   // пауза после включения датчика перед первым чтением
}

void loop() {
  float t = dht.readTemperature(false, true);   // принудительное чтение
  float h = dht.readHumidity();

  // уровень на линии DATA в покое: должна быть 1 (подтяжка к 5 В)
  pinMode(PIN_DHT, INPUT_PULLUP);
  int idle = digitalRead(PIN_DHT);

  if (isnan(t) || isnan(h)) {
    Serial.print(F("ОШИБКА чтения. Линия DATA в покое = "));
    Serial.print(idle);
    if (idle == 0) Serial.println(F("  -> DATA прижата к GND: проверь провод/датчик"));
    else           Serial.println(F("  -> датчик не отвечает: проверь пин, питание 5V, GND"));
  } else {
    Serial.print(F("OK  t = "));
    Serial.print(t, 0);
    Serial.print(F(" C   h = "));
    Serial.print(h, 0);
    Serial.println(F(" %"));
  }
  delay(2000);
}
