# ebike2-rear — Задний блок: Arduino Nano

Модуль заднего блока электробайка (часть единого проекта `ebike2`, см. корневой
[`README.md`](../../README.md) и [`AGENTS.md`](../../AGENTS.md)).
Опрашивает контроллер Flipsky 75100 (VESC) по UART, читает тормоз и DHT22, управляет
стоп-лентой, считает пробег (хранится в EEPROM) и 5 раз в секунду отправляет
телеметрию на передний блок через HC-12.

Схема подключения всех проводов — в начале `platformio.ini` и в корневом `PINOUT.md`.
**Прошивать только при снятом разъёме X1** (иначе VESC мешает загрузке, а USB питает контроллер).

## Где что лежит

| Файл | Что это |
|---|---|
| `platformio.ini` | схема подключения, пины и все настройки (окружения `nano`, `dht_test`) |
| `src/main.cpp` | прошивка |
| `tests/dht_test/dht_test.cpp` | тест датчика DHT22 |
| `../../shared/proto.h` | формат радиопакетов — общий с передним блоком (единый источник) |
| `../../shared/version.py` | перед сборкой пишет `include/build_info.h` (в git не попадает) |
| `VERSION` | версия, меняется руками при релизе |
| `version_state.json` | счётчик сборок, растёт сам — коммитить |

## Сборка и прошивка

Выполнять из папки `modules/rear` (X1 снят!):

```bash
pio run                 # собрать боевую прошивку (nano)
pio run -t upload       # прошить
pio device monitor
```

Тест DHT22:

```bash
pio run -e dht_test -t upload
pio device monitor -e dht_test
# после проверки вернуть боевую прошивку:
pio run -e nano -t upload
```

Пин D10 занят `AltSoftSerial` — не использовать. Версии и правила работы — в корневом
`README.md` и `AGENTS.md`.
