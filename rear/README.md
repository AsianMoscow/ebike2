# ebike2-rear — Задний блок: Arduino Nano

Опрашивает контроллер Flipsky 75100 (VESC) по UART, читает тормоз и DHT11, управляет стоп-лентой,
считает пробег (хранится в EEPROM) и 5 раз в секунду отправляет телеметрию на передний блок через HC-12.

Схема подключения всех проводов — в начале `platformio.ini`.
**Прошивать только при снятом разъёме X1** (иначе VESC мешает загрузке, а USB питает контроллер).

## Где что лежит

| Файл | Что это |
|---|---|
| `platformio.ini` | схема подключения, пины и все настройки |
| `src/main.cpp` | прошивка |
| `include/proto.h` | формат радиопакетов — **одинаковый** в `rear` и `front` |
| `VERSION` | версия, меняется руками при релизе |
| `version_state.json` | счётчик сборок, растёт сам — коммитить |
| `tools/version.py` | перед сборкой пишет `include/build_info.h` (в git не попадает) |

> `proto.h` поменял здесь — скопируй тот же файл в `front/include/` и закоммить в обоих репозиториях.
> Если версии протокола разные, передний блок пакеты игнорирует (`PROTO_VERSION`).

## Ветки

- `main` — то, что сейчас стоит на велосипеде. Напрямую сюда не коммитим.
- `dev` — рабочая ветка.
- `feature/имя` — отдельная доработка, от `dev`.

## Шпаргалка

Все команды — в PowerShell, в папке этого блока (`...\ebike2\rear`).

**Каждый день (мелкие правки в dev):**
```powershell
git switch dev
git add -A
git status            # проверить, что в списке только нужное
git commit -m "что сделал"
git push
```

**Новая доработка:**
```powershell
git switch dev
git pull
git switch -c feature/имя
# ... правки, сборка, проверка на велосипеде ...
git add -A
git commit -m "что сделал"
git switch dev
git merge --no-ff feature/имя
git log --oneline -5  # убедиться, что коммиты на месте
git branch -d feature/имя
git push
```

**Релиз (прошиваем в велосипед насовсем):**
```powershell
git switch dev
Set-Content -NoNewline -Encoding ascii VERSION "1.1.0"
git add -A
git commit -m "версия 1.1.0"
git switch main
git merge --no-ff dev
git tag v1.1.0
git push
git push --tags
# собрать и прошить из main
git switch dev
```
Версии: исправление — `1.0.1`, новая возможность — `1.1.0`, несовместимо (поменялся `proto.h`) — `2.0.0`.

**Срочное исправление (hotfix):**
```powershell
git switch main
git switch -c hotfix/имя
# ... правка ...
git add -A
git commit -m "исправил ..."
git switch main
git merge --no-ff hotfix/имя
git tag v1.0.1
git switch dev
git merge main
git branch -d hotfix/имя
git push --all
git push --tags
```

**Откатить прошивку на прошлую версию:**
```powershell
git switch --detach v1.0.0   # собрать и прошить
git switch dev               # вернуться
```

## Если что-то пошло не так

Ничего не удалять и не использовать `--force` / `reset --hard`. Сначала посмотреть:
```powershell
git status
git branch -a
git log --oneline -5 main dev
```
и прислать вывод.

- `version_state.json` изменён, хотя ничего не правил — это PlatformIO собрал проект. Закоммитить или `git restore version_state.json`. При конфликте брать больший `build`.
- «diverged» при `git pull` — не форсить, сначала `git log --oneline -5 origin/dev dev`.
