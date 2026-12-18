# Changelog

Формат основан на [Keep a Changelog](https://keepachangelog.com/ru/1.1.0/).
Версии модулей — SemVer (`X.Y.Z`), версия радиопротокола — `PROTO_VERSION`
в `shared/proto.h`.

## [Unreleased]

## [2.0.0] - 2026-12-18

### Changed
- Время поездки теперь считает задний блок (`modules/rear`) и передаёт в
  `Telemetry::tripSec`; передний блок только отображает полученное значение.
- Время поездки сбрасывается вместе с пробегом поездки командой `CMD_RESET_TRIP`
  и при выключении заднего блока (в EEPROM не сохраняется).
- `PROTO_VERSION` поднят с 4 до 5 (несовместимое изменение структуры телеметрии).

## [1.0.0] - 2026-12-18

### Added
- Единый проект `ebike2` с модулями `modules/front` и `modules/rear`.
- Общий радиопротокол `shared/proto.h` (PROTO_VERSION 4).
- Общий скрипт версионирования `shared/version.py` и проверка `shared/check_versions.py`.
- Документация: корневой `README.md`, `AGENTS.md`, `PINOUT.md`, README модулей.
