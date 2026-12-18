#!/usr/bin/env python3
"""Проверка версий проекта ebike2.

Запуск из корня репозитория:
    python3 shared/check_versions.py

Проверяет:
  - VERSION обоих модулей: SemVer X.Y.Z;
  - PROTO_VERSION в shared/proto.h: целое положительное число;
  - version_state.json обоих модулей: корректный счётчик build;
  - CHANGELOG.md существует и содержит запись текущей версии.
Возвращает код 0, если всё в порядке, и 1 при ошибках.
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SEMVER_RE = re.compile(r"^(0|[1-9]\d*)\.(0|[1-9]\d*)\.(0|[1-9]\d*)$")
PROTO_RE = re.compile(r"^\s*#define\s+PROTO_VERSION\s+(\d+)\b", re.MULTILINE)


def main() -> int:
    errors: list[str] = []
    versions: dict[str, str] = {}

    for mod in ("front", "rear"):
        ver_path = ROOT / "modules" / mod / "VERSION"
        try:
            version = ver_path.read_text(encoding="utf-8-sig").strip()
        except OSError as exc:
            errors.append(f"{ver_path.relative_to(ROOT)}: не читается ({exc})")
            continue
        if not SEMVER_RE.match(version):
            errors.append(
                f"{ver_path.relative_to(ROOT)}: '{version}' не SemVer (ожидается X.Y.Z)"
            )
        versions[mod] = version

        state_path = ROOT / "modules" / mod / "version_state.json"
        try:
            state = json.loads(state_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            errors.append(f"{state_path.relative_to(ROOT)}: ошибка чтения ({exc})")
            continue
        build = state.get("build") if isinstance(state, dict) else None
        if not isinstance(build, int) or build < 0:
            errors.append(
                f"{state_path.relative_to(ROOT)}: поле build должно быть целым >= 0"
            )

    proto_path = ROOT / "shared" / "proto.h"
    try:
        proto_text = proto_path.read_text(encoding="utf-8")
    except OSError as exc:
        errors.append(f"shared/proto.h: не читается ({exc})")
        proto_version = None
    else:
        m = PROTO_RE.search(proto_text)
        if not m or int(m.group(1)) < 1:
            errors.append("shared/proto.h: не найден корректный PROTO_VERSION")
            proto_version = None
        else:
            proto_version = int(m.group(1))

    changelog = ROOT / "CHANGELOG.md"
    if not changelog.exists():
        errors.append("CHANGELOG.md: файл отсутствует")
    else:
        cl_text = changelog.read_text(encoding="utf-8")
        for mod, version in versions.items():
            if f"[{version}]" not in cl_text:
                errors.append(
                    f"CHANGELOG.md: нет раздела [{version}] для модуля {mod}"
                )

    print("Версии ebike2:")
    for mod, version in versions.items():
        print(f"  {mod}: {version}")
    if proto_version is not None:
        print(f"  proto: {proto_version}")

    if errors:
        print("\nОшибки:")
        for err in errors:
            print(f"  - {err}")
        return 1
    print("Проверка версий пройдена.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
