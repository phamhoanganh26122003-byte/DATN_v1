# v3
"""Validate STM32 application version SSOT in Core/Inc/robot_app_version.h (read-only, never overwrites)."""
from pathlib import Path
import re
import sys

project = Path(__file__).resolve().parents[1]
header = project / "Core/Inc/robot_app_version.h"
if not header.exists():
    sys.exit(f"Missing version SSOT header: {header}")
text = header.read_text(encoding="utf-8")
match = re.search(r"#define\s+ROBOT_APP_VERSION\s+([1-9][0-9]*)u\b", text)
if not match or int(match[1]) > 65535:
    sys.exit(f"Invalid ROBOT_APP_VERSION in {header}")
print("OK")
