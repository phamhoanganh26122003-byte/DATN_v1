# v2
"""Derive the STM32 application version solely from main.c line one."""
from pathlib import Path
import re
import sys

project = Path(__file__).resolve().parents[1]
source = project / "Core/Src/main.c"
header = project / "Core/Inc/robot_app_version.h"
first = source.open(encoding="utf-8").readline().strip()
match = re.fullmatch(r"/\* v([1-9][0-9]*) \*/", first)
if not match or int(match[1]) > 65535:
    sys.exit(f"Invalid main.c first-line version: {first!r}")
value = int(match[1])
content = f"/* v{value}; generated from main.c line one. */\n#ifndef ROBOT_APP_VERSION_H\n#define ROBOT_APP_VERSION_H\n#define ROBOT_APP_VERSION {value}u\n#endif\n"
if not header.exists() or header.read_text(encoding="ascii") != content:
    header.write_text(content, encoding="ascii")
print("OK")
