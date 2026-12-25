"""Vietnam time zone that works without the tzdata package (Windows Python has no system zoneinfo)."""
from __future__ import annotations

from datetime import timedelta, timezone

try:
    from zoneinfo import ZoneInfo
    TZ_VN = ZoneInfo("Asia/Bangkok")
except Exception:                       # ZoneInfoNotFoundError when tzdata is not installed
    TZ_VN = timezone(timedelta(hours=7), "Asia/Bangkok")   # UTC+7, no daylight saving
