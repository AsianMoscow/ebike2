# ebike2 — телеметрия электробайка

Единый проект электробайка из двух модулей на разных контроллерах. Модули связаны
по радио HC-12: задний блок читает контроллер VESC и датчики, передний показывает
телеметрию на дисплее.

| Модуль | Контроллер | Что делает | Документация |
|---|---|---|---|
| `modules/front` | Wemos D1 mini (ESP8266) | Дисплей ST7789 240x320, кнопка, светодиод состояния; приём телеметрии и отправка команд по HC-12 | [`modules/front/README.md`](modules/front/README.md) |
| `modules/rear` | Arduino Nano | Опрос VESC по UART, тормоз, DHT22, стоп-лента WS2811, пробег в EEPROM; передача телеметрии по HC-12 | [`modules/rear/README.md`](modules/rear/README.md) |

Схема подключения всех проводов — в [`PINOUT.md`](PINOUT.md), а также в комментариях
в начале `platformio.ini` каждого модуля.

## Структура репозитория

```
ebike2/
├── README.md              # этот файл
├── AGENTS.md              # правила работы для агентов и разработчиков
├── CHANGELOG.md           # история изменений по версиям
├── PINOUT.md              # распиновка обоих модулей
├── ebike2.code-workspace  # рабочее пространство VS Code
├── docs/history.md        # исторический журнал работ
├── shared/                # общий код для обоих модулей
│   ├── proto.h            # формат радиопакетов (единый источник)
│   ├── version.py         # генерация include/build_info.h перед сборкой
│   └── check_versions.py  # проверка согласованности версий
└── modules/
    ├── front/             # PlatformIO-проект переднего блока
    └── rear/              # PlatformIO-проект заднего блока (+ тест DHT)
```

`shared/proto.h` подключается в обоих модулях через `-I../../shared` в `build_flags`,
а `shared/version.py` — через `extra_scripts = pre:../../shared/version.py`.
Копий этих файлов в модулях нет: менять протокол нужно только в `shared/proto.h`.

## Сборка и прошивка

Все команды выполняются из папки нужного модуля (PlatformIO `pio` должен быть в PATH).

**Передний блок (`modules/front`):**
```bash
cd modules/front
pio run                 # собрать
pio run -t upload       # прошить по USB
pio device monitor      # монитор порта
```

**Задний блок (`modules/rear`):**
```bash
cd modules/rear
pio run                 # собрать (окружение nano)
pio run -t upload       # прошить; только при снятом разъёме X1 (COMM VESC)!
pio device monitor
```

**Тест датчика DHT22 (задний блок):**
```bash
cd modules/rear
pio run -e dht_test -t upload
pio device monitor -e dht_test
# после проверки вернуть боевую прошивку:
pio run -e nano -t upload
```

> В текущем Linux-окружении `pio` может отсутствовать. На Windows PlatformIO
> установлен в VSCode: `C:\Users\ASUS\.platformio\penv\Scripts\pio.exe`.

## Версии и протокол

- `VERSION` в каждом модуле меняется руками по SemVer: исправление — `1.0.1`,
  новая возможность — `1.1.0`, несовместимое изменение протокола — `2.0.0`.
- `version_state.json` обновляется сборкой (`shared/version.py`) и коммитится.
- `include/build_info.h` генерируется при сборке и в git не попадает.
- `PROTO_VERSION` задаётся в `shared/proto.h`; при несовместимом изменении формата
  пакетов поднимите его и мажорную версию обоих модулей.
- Все изменения фиксируются в [`CHANGELOG.md`](CHANGELOG.md).
- Проверка согласованности версий из корня репозитория:

```bash
python3 shared/check_versions.py
```

Скрипт проверяет формат `VERSION`, наличие `PROTO_VERSION`, корректность
`version_state.json` и наличие раздела текущей версии в `CHANGELOG.md`.

## Правила работы

Краткие правила для агентов и разработчиков — в [`AGENTS.md`](AGENTS.md).
История изменений и заметки о предыдущих сессиях — в [`docs/history.md`](docs/history.md).
