# Скрипт PlatformIO, запускается перед каждой сборкой (extra_scripts = pre:../../shared/version.py).
# Берёт версию из файла VERSION, увеличивает счётчик сборок в version_state.json
# и пишет include/build_info.h:
#   FW_VERSION  "1.0.0"   — версия (меняется руками при релизе)
#   FW_BUILD    42        — номер сборки (растёт сам)
#   FW_DATE     "2026-11-09 05:10"
Import("env")
import datetime
import json
import os
import re

proj = env.subst("$PROJECT_DIR")

with open(os.path.join(proj, "VERSION"), encoding="utf-8-sig") as f:
    version = f.read().strip()

if not re.fullmatch(r"(0|[1-9]\d*)\.(0|[1-9]\d*)\.(0|[1-9]\d*)", version):
    raise ValueError("VERSION must be SemVer X.Y.Z, got: %r" % version)

state_path = os.path.join(proj, "version_state.json")
try:
    with open(state_path, encoding="utf-8") as f:
        state = json.load(f)
except Exception:
    state = {"build": 0}
state["build"] = int(state.get("build", 0)) + 1
with open(state_path, "w", encoding="utf-8") as f:
    json.dump(state, f, indent=2)
    f.write("\n")

date = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
inc = os.path.join(proj, "include")
os.makedirs(inc, exist_ok=True)
with open(os.path.join(inc, "build_info.h"), "w", encoding="utf-8") as f:
    f.write("// Файл создаётся автоматически при сборке (shared/version.py). Не править руками.\n")
    f.write("#pragma once\n")
    f.write('#define FW_VERSION "%s"\n' % version)
    f.write("#define FW_BUILD %d\n" % state["build"])
    f.write('#define FW_DATE "%s"\n' % date)

print("build_info.h: v%s build %d" % (version, state["build"]))
