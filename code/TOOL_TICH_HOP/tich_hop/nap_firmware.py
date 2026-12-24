"""Nạp firmware LQR/LQG xuống STM32H723 qua ST-LINK ngay trong tool (gọi STM32_Programmer_CLI của ST).

- Không tự chạy: mọi lệnh ghi flash chỉ được gọi từ nút bấm có hộp xác nhận ở Tab 5.
- Kiểm file trước khi nạp: SHA256 (`SHA256.txt` cạnh file), bảng vector, kích thước, mã hệ số LQR/LQG nằm trong ảnh.
- Kiểm bo mạch trước khi ghi: chỉ ghi khi chip đúng họ STM32H72x/H73x (Device ID 0x483).
- C52: nút Nạp luôn lấy BẢN MỚI NHẤT. Mã C đổi sau lần biên dịch trước (so mã băm trong build/NGUON.txt) thì tool tự biên dịch
  bằng arm-none-eabi-gcc của STM32CubeIDE rồi mới nạp; chip đã có đúng bản đó thì không ghi lại.
- Kiểm ngược (verify) sau khi nạp; chỉ báo THÀNH CÔNG khi CLI trả mã 0 và có dòng verify đạt.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import string
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence

from .duong_dan import FIRMWARE

TOOL_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = TOOL_ROOT.parent
BIN_MAC_DINH = FIRMWARE / "build" / "ENCODER_LQR_LQG.bin"
CAU_HINH = TOOL_ROOT / "configs" / "nap_firmware.json"
THU_MUC_SAO_LUU = TOOL_ROOT / "results" / "sao_luu_firmware"

DIA_CHI_FLASH = 0x08000000
FLASH_MAX = 1024 * 1024                       # STM32H723ZG
DEVICE_ID_DUNG = 0x483                        # STM32H723/733/725/735/730
_RAM = ((0x20000000, 0x20020000), (0x24000000, 0x24050000), (0x30000000, 0x30008000))
_TEN_CLI = "STM32_Programmer_CLI.exe" if sys.platform.startswith("win") else "STM32_Programmer_CLI"

NoiDong = Callable[[str], None]


class LoiNap(RuntimeError):
    """Lỗi có câu hướng dẫn cho người dùng."""


# ---------------------------------------------------------------- tìm chương trình nạp
def _doc_cau_hinh() -> Optional[Path]:
    try:
        raw = str(json.loads(CAU_HINH.read_text(encoding="utf-8")).get("programmer_cli") or "").strip()
        return Path(raw) if raw else None
    except (OSError, ValueError, AttributeError):
        return None


def luu_cau_hinh(cli: Path) -> None:
    CAU_HINH.parent.mkdir(parents=True, exist_ok=True)
    CAU_HINH.write_text(json.dumps({"programmer_cli": str(cli)}, ensure_ascii=False, indent=2), encoding="utf-8")


def _goc_tim() -> List[Path]:
    if not sys.platform.startswith("win"):
        return [Path("/opt/st"), Path.home() / "STMicroelectronics"]
    return [Path(f"{c}:\\") for c in string.ascii_uppercase[2:] if os.path.isdir(f"{c}:\\")]


def tim_programmer(goc: Optional[Sequence[Path]] = None) -> Optional[Path]:
    """Tìm STM32_Programmer_CLI: cấu hình đã chọn → PATH → bản cài CubeProgrammer → bản đi kèm STM32CubeIDE.

    Chỉ dò các tên thư mục chuẩn của ST ở gốc mỗi ổ, không quét cả ổ đĩa.
    """
    p = _doc_cau_hinh()
    if p is not None and p.is_file():
        return p
    w = shutil.which("STM32_Programmer_CLI")
    if w:
        return Path(w)
    duoi = Path("STM32Cube") / "STM32CubeProgrammer" / "bin" / _TEN_CLI
    for g in (goc if goc is not None else _goc_tim()):
        for con in ("Program Files/STMicroelectronics", "Program Files (x86)/STMicroelectronics", "STMicroelectronics", "ST"):
            f = g / con / duoi
            if f.is_file():
                return f
        for mau in ("STM32CubeProgrammer*/bin", "*/STM32CubeProgrammer/bin"):
            try:
                for f in sorted(g.glob(mau), reverse=True):
                    if (f / _TEN_CLI).is_file():
                        return f / _TEN_CLI
            except OSError:
                pass
        ds: List[Path] = []
        for mau in ("STM32CubeIDE*", "ST/STM32CubeIDE*", "stm32cubeide*"):
            try:
                ds += sorted(g.glob(mau), reverse=True)
            except OSError:
                pass
        for ide in ds:
            for goc_ide in (ide / "STM32CubeIDE", ide):
                try:
                    hit = sorted((goc_ide / "plugins").glob(
                        "com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*/tools/bin/" + _TEN_CLI), reverse=True)
                except OSError:
                    hit = []
                if hit:
                    return hit[0]
    return None


# ---------------------------------------------------------------- kiểm file .bin
def _sha_khai(bin_path: Path) -> Optional[str]:
    try:
        for ln in (bin_path.parent / "SHA256.txt").read_text(encoding="utf-8", errors="replace").splitlines():
            m = re.match(r"^([0-9a-fA-F]{64})\s+\*?(.+?)\s*$", ln)
            if m and m.group(2) == bin_path.name:
                return m.group(1).lower()
    except OSError:
        pass
    return None


def kiem_file(bin_path: Path, ma_tool: Optional[int] = None) -> Dict[str, Any]:
    """Kiểm ảnh nạp. `ok=False` → không cho nạp. `khop_ma`: ảnh có đúng bộ hệ số LQR/LQG của tool không."""
    p = Path(bin_path)
    r: Dict[str, Any] = {"path": p, "ok": False, "loi": "", "kich_thuoc": 0, "sha256": None, "khop_sha": None, "khop_ma": None}
    if not p.is_file():
        r["loi"] = f"Không thấy file {p}"
        return r
    if p.suffix.lower() != ".bin":
        r["loi"] = "Chỉ nhận file .bin"
        return r
    b = p.read_bytes()
    r["kich_thuoc"], r["sha256"] = len(b), hashlib.sha256(b).hexdigest()
    if not 1024 <= len(b) <= FLASH_MAX:
        r["loi"] = f"Kích thước {len(b)} byte không hợp lệ cho flash 1 MB"
        return r
    sp, reset = struct.unpack("<2I", b[:8])
    if not any(a < sp <= z for a, z in _RAM) or not (DIA_CHI_FLASH < reset < DIA_CHI_FLASH + FLASH_MAX and reset & 1):
        r["loi"] = "Không phải ảnh nạp STM32H723 tại 0x08000000 (bảng vector sai)"
        return r
    khai = _sha_khai(p)
    if khai is not None:
        r["khop_sha"] = khai == r["sha256"]
        if not r["khop_sha"]:
            r["loi"] = "SHA256 không khớp SHA256.txt: file bị hỏng hoặc đã bị sửa"
            return r
    if ma_tool is not None:
        r["khop_ma"] = struct.pack("<I", int(ma_tool) & 0xFFFFFFFF) in b
    r["ok"] = True
    return r


# ---------------------------------------------------------------- mã nguồn → bản mới nhất (C52)
_CO_C = ("-mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx -ICore/Inc "
         "-IDrivers/STM32H7xx_HAL_Driver/Inc -IDrivers/STM32H7xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32H7xx/Include "
         "-IDrivers/CMSIS/Include -O2 -ffunction-sections -fdata-sections -Wall --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb").split()
_CO_LD = ("-mcpu=cortex-m7 -TSTM32H723ZGTX_FLASH.ld --specs=nosys.specs -Wl,--gc-sections -static --specs=nano.specs -mfpu=fpv5-d16 "
          "-mfloat-abi=hard -mthumb -Wl,--start-group -lc -lm -Wl,--end-group").split()


def ma_nguon(fw: Path = FIRMWARE) -> Optional[str]:
    """Mã băm phần mã nguồn của dự án (Core + file liên kết). Bỏ qua khác biệt CRLF/LF do git."""
    ds = sorted([f for f in (fw / "Core").rglob("*") if f.suffix.lower() in (".c", ".h", ".s")] + list(fw.glob("*.ld")),
                key=lambda f: f.relative_to(fw).as_posix().lower())             # Windows và Linux sắp cùng thứ tự
    if not ds:
        return None
    h = hashlib.sha256()
    for f in ds:
        h.update(f.relative_to(fw).as_posix().encode() + b"\0" + f.read_bytes().replace(b"\r\n", b"\n") + b"\0")
    return h.hexdigest()


def nguon_da_doi(fw: Path = FIRMWARE) -> bool:
    """True: mã C khác lúc biên dịch file .bin đang có, phải biên dịch lại mới là bản mới nhất."""
    try:
        cu = (fw / "build" / "NGUON.txt").read_text("utf-8").split()[0]
    except (OSError, IndexError):
        return False                                     # không có dấu thì tin file .bin đi kèm (đã kiểm SHA256)
    return ma_nguon(fw) not in (None, cu)


def tim_gcc(goc: Optional[Sequence[Path]] = None) -> Optional[Path]:
    """arm-none-eabi-gcc: trong PATH, hoặc bản đi kèm STM32CubeIDE / STM32CubeCLT."""
    ten = "arm-none-eabi-gcc" + (".exe" if sys.platform.startswith("win") else "")
    w = shutil.which("arm-none-eabi-gcc")
    if w:
        return Path(w)
    for g in (goc if goc is not None else _goc_tim()):
        for mau in ("STM32CubeIDE*", "ST/STM32CubeIDE*"):
            for ide in sorted(g.glob(mau), reverse=True):
                for goc_ide in (ide / "STM32CubeIDE", ide):
                    hit = sorted((goc_ide / "plugins").glob("com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin/" + ten), reverse=True)
                    if hit:
                        return hit[0]
        for mau in ("ST/STM32CubeCLT*", "STM32CubeCLT*"):
            for d in sorted(g.glob(mau), reverse=True):
                if (d / "GNU-tools-for-STM32" / "bin" / ten).is_file():
                    return d / "GNU-tools-for-STM32" / "bin" / ten
    return None


def bien_dich(gcc: Path, noi: Optional[NoiDong] = None, fw: Path = FIRMWARE) -> Path:
    """Biên dịch dự án ở thư mục tạm (tự xóa), chỉ ghi lại .bin + SHA256.txt + NGUON.txt khi thành công."""
    from concurrent.futures import ThreadPoolExecutor
    from .du_lieu_robot import ma_thiet_ke_tool

    gcc, fw = Path(gcc), Path(fw)
    kw: Dict[str, Any] = dict(cwd=str(fw), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
    if sys.platform.startswith("win"):
        kw["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    nguon = ma_nguon(fw)
    ds = sorted((fw / "Core" / "Src").glob("*.c")) + sorted((fw / "Drivers" / "STM32H7xx_HAL_Driver" / "Src").glob("*.c")) \
        + sorted((fw / "Core" / "Startup").glob("*.s"))
    if noi is not None:
        noi(f"Biên dịch {len(ds)} file bằng {gcc}")
    with tempfile.TemporaryDirectory(prefix="bien_dich_fw_") as tam:
        t = Path(tam)

        def _mot(f: Path) -> Path:
            o = t / (f.stem + ".o")
            co = [*_CO_C] if f.suffix == ".c" else [x for x in _CO_C if x != "-std=gnu11"] + ["-x", "assembler-with-cpp"]
            r = subprocess.run([str(gcc), *co, "-c", f.relative_to(fw).as_posix(), "-o", str(o)], **kw)
            if r.returncode != 0:
                loi = [x for x in r.stdout.decode("utf-8", "replace").splitlines() if "error" in x.lower()]
                raise LoiNap("Mã C có lỗi, chưa nạp gì: " + (loi[0] if loi else f.name))
            return o

        with ThreadPoolExecutor(max_workers=max(1, min(4, os.cpu_count() or 1))) as po:
            objs = list(po.map(_mot, ds))
        elf, ra = t / "f.elf", t / "f.bin"
        for lenh in ([str(gcc), "-o", str(elf), *map(str, objs), *_CO_LD],
                     [str(gcc.with_name(gcc.name.replace("gcc", "objcopy"))), "-O", "binary", str(elf), str(ra)]):
            r = subprocess.run(lenh, **kw)
            if r.returncode != 0:
                raise LoiNap("Không liên kết được firmware, chưa nạp gì: " + r.stdout.decode("utf-8", "replace").strip()[-300:])
        mt = ma_thiet_ke_tool(fw / "Core" / "Inc" / "lqg_rung_khau_v461.h")
        k = kiem_file(ra, mt["ma"])
        if not mt["ok"] or not k["ok"] or not k["khop_ma"]:
            raise LoiNap("Bản vừa biên dịch không đạt kiểm tra, chưa nạp gì: " + (mt["ly_do"] or k["loi"] or "thiếu mã hệ số LQR/LQG"))
        b = ra.read_bytes()
    d = fw / "build" / BIN_MAC_DINH.name
    d.parent.mkdir(exist_ok=True)
    d.write_bytes(b)
    (d.parent / "SHA256.txt").write_text(f"{hashlib.sha256(b).hexdigest()}  {d.name}\n", encoding="utf-8")
    (d.parent / "NGUON.txt").write_text(f"{nguon}  ma nguon Core + .ld luc bien dich {d.name}\n", encoding="utf-8")
    if noi is not None:
        noi(f"Biên dịch xong: {len(b)} byte")
    return d


# ---------------------------------------------------------------- gọi CLI
def chay_cli(cli: Path, args: Sequence[str], noi: Optional[NoiDong] = None, *, timeout_s: float = 120.0) -> Dict[str, Any]:
    """Chạy CLI, trả {ma, text}; `noi` nhận từng dòng (cả dòng tiến độ kết thúc bằng CR)."""
    kw: Dict[str, Any] = {}
    if sys.platform.startswith("win"):
        kw["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    try:
        pr = subprocess.Popen([str(cli), *[str(a) for a in args]], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              stdin=subprocess.DEVNULL, cwd=str(Path(cli).parent), **kw)
    except OSError as exc:
        raise LoiNap(f"Không chạy được {cli}: {exc}") from exc
    import threading
    qua_gio = threading.Event()

    def _het_gio() -> None:
        qua_gio.set()
        pr.kill()

    tm = threading.Timer(timeout_s, _het_gio)
    tm.daemon = True
    tm.start()
    out: List[str] = []
    buf = b""

    def _day(raw: bytes) -> None:
        ln = re.sub(r"\x1b\[[0-9;]*m", "", raw.decode("utf-8", errors="replace")).strip()
        if ln:
            out.append(ln)
            if noi is not None:
                noi(ln)

    try:
        assert pr.stdout is not None
        while True:
            c = pr.stdout.read1(4096)  # type: ignore[attr-defined]
            if not c:
                break
            buf += c
            phan = re.split(rb"[\r\n]", buf)
            buf = phan.pop()
            for x in phan:
                _day(x)
        _day(buf)
        ma = pr.wait()
    finally:
        tm.cancel()
        if pr.stdout is not None:
            pr.stdout.close()
    if qua_gio.is_set():
        raise LoiNap(f"CubeProgrammer không trả lời sau {timeout_s:.0f} s. Rút cắm lại ST-LINK rồi thử lại.")
    return {"ma": ma, "text": "\n".join(out)}


def phan_tram(dong: str) -> Optional[int]:
    m = re.search(r"(\d{1,3})\s*%", dong)
    return min(100, int(m.group(1))) if m else None


def _loi_de_hieu(text: str) -> str:
    t = text.lower()
    if "no debug probe" in t or "no st-link" in t or "st-link is not detected" in t or "no stlink" in t:
        return "Không thấy ST-LINK: cắm cáp USB của ST-LINK, kiểm driver."
    if "no stm32 target" in t or "cannot connect" in t or "unable to get core id" in t or "target device not found" in t:
        return "Thấy ST-LINK nhưng không kết nối được chip: kiểm dây SWDIO / SWCLK / GND / 3V3 và nguồn bo STM32."
    if "in use" in t or "already used" in t or "busy" in t:
        return "ST-LINK đang bị phần mềm khác giữ: đóng CubeIDE / CubeProgrammer rồi thử lại."
    if "read protection" in t or "readout protection" in t or "rdp" in t:
        return "Chip đang khóa đọc (RDP). Không tự mở khóa vì sẽ xóa toàn bộ flash; dùng CubeProgrammer để xử lý."
    loi = [x for x in text.splitlines() if x.lower().startswith("error")]
    return loi[-1] if loi else "CubeProgrammer báo lỗi, xem nhật ký."


_KET_NOI = {"em": ["-c", "port=SWD", "mode=HOTPLUG"], "ur": ["-c", "port=SWD", "mode=UR"], "thuong": ["-c", "port=SWD", "mode=NORMAL"]}


def _phan_tich_ket_noi(text: str) -> Dict[str, Any]:
    def lay(p: str) -> Optional[str]:
        m = re.search(p, text, re.I)
        return m.group(1).strip() if m else None
    did = lay(r"Device ID\s*:\s*0x([0-9a-f]+)")
    v = lay(r"Voltage\s*:\s*([\d.]+)\s*V")
    return {"device_id": int(did, 16) if did else None, "ten_chip": lay(r"Device name\s*:\s*(.+)"),
            "sn": lay(r"ST-LINK SN\s*:\s*(\S+)"), "dien_ap": float(v) if v else None}


def _bat_buoc_dung_chip(tt: Dict[str, Any]) -> None:
    if tt["device_id"] is None:
        raise LoiNap("Không đọc được mã chip → không nạp.")
    if tt["device_id"] != DEVICE_ID_DUNG:
        raise LoiNap(f"Chip đang nối là 0x{tt['device_id']:03X} ({tt['ten_chip'] or '?'}), không phải STM32H723 → không nạp.")


def doc_bo_mach(cli: Path, noi: Optional[NoiDong] = None) -> Dict[str, Any]:
    """Chỉ đọc (không reset, không ghi): nhận ST-LINK, loại chip, điện áp."""
    r = chay_cli(cli, _KET_NOI["em"], noi, timeout_s=30.0)
    tt = _phan_tich_ket_noi(r["text"])
    if r["ma"] != 0 or tt["device_id"] is None:
        raise LoiNap(_loi_de_hieu(r["text"]))
    _bat_buoc_dung_chip(tt)
    return tt


def doc_flash(cli: Path, noi: Optional[NoiDong] = None) -> bytes:
    """Đọc 1 MB flash (không reset, không ghi vào chip); trả ảnh đã bỏ phần trống 0xFF ở cuối."""
    fd, ten = tempfile.mkstemp(suffix=".bin", prefix="doc_flash_")
    os.close(fd)
    f = Path(ten)
    try:
        r = chay_cli(cli, [*_KET_NOI["em"], "-r", hex(DIA_CHI_FLASH), hex(FLASH_MAX), str(f)], noi, timeout_s=180.0)
        if r["ma"] != 0:
            raise LoiNap(_loi_de_hieu(r["text"]))
        _bat_buoc_dung_chip(_phan_tich_ket_noi(r["text"]))
        return f.read_bytes().rstrip(b"\xff")
    finally:
        try:
            f.unlink()
        except OSError:
            pass


def chip_da_co(cli: Path, bin_path: Path, noi: Optional[NoiDong] = None) -> bool:
    """Chỉ đọc đúng độ dài file cần nạp (vài trăm ms) để biết chip đã có bản này chưa."""
    b = Path(bin_path).read_bytes()
    n = (len(b) + 3) // 4 * 4
    fd, ten = tempfile.mkstemp(suffix=".bin", prefix="doc_flash_")
    os.close(fd)
    try:
        r = chay_cli(cli, [*_KET_NOI["em"], "-r", hex(DIA_CHI_FLASH), hex(n), ten], noi, timeout_s=60.0)
        if r["ma"] != 0:
            raise LoiNap(_loi_de_hieu(r["text"]))
        _bat_buoc_dung_chip(_phan_tich_ket_noi(r["text"]))
        return Path(ten).read_bytes()[:len(b)] == b
    finally:
        try:
            os.unlink(ten)
        except OSError:
            pass


def nhan_dien_anh(flash: bytes, bin_path: Path, ma_tool: Optional[int]) -> Dict[str, Any]:
    """So ảnh đang nằm trong chip với file sẽ nạp."""
    moi = Path(bin_path).read_bytes()
    goc = moi.rstrip(b"\xff")
    trung = len(goc) > 0 and flash[:len(goc)] == goc          # sector sau có thể còn dữ liệu cũ, không ảnh hưởng
    co_ma = ma_tool is not None and struct.pack("<I", int(ma_tool)) in flash
    if not flash:
        t = "chip trống (chưa có firmware)"
    elif trung:
        t = "đúng bản firmware LQR/LQG của tool"
    elif co_ma:
        t = "firmware khác bản này nhưng cùng bộ hệ số LQR/LQG"
    else:
        t = "firmware khác, không có bộ hệ số LQR/LQG của tool"
    return {"trung": trung, "co_ma": co_ma, "trong": not flash, "mo_ta": t}


def luu_sao_luu(flash: bytes) -> Optional[Path]:
    """Lưu bản đang có trong chip để khôi phục được; bản đã lưu rồi thì không ghi thêm file."""
    if not flash:
        return None
    sha = hashlib.sha256(flash).hexdigest()
    THU_MUC_SAO_LUU.mkdir(parents=True, exist_ok=True)
    for f in THU_MUC_SAO_LUU.glob(f"*_{sha[:8]}.bin"):
        f.touch()                                             # C55: đánh dấu là bản mới nhất để phần dọn bản cũ giữ lại
        return f
    p = THU_MUC_SAO_LUU / f"stm32_{time.strftime('%Y%m%d_%H%M%S')}_{sha[:8]}.bin"
    p.write_bytes(flash)
    return p


def nap(cli: Path, bin_path: Path, sha256: str, noi: Optional[NoiDong] = None) -> Dict[str, Any]:
    """Nạp + kiểm ngược + khởi động lại. `sha256` là mã của file lúc kiểm (file đổi giữa chừng thì từ chối)."""
    p = Path(bin_path)
    if hashlib.sha256(p.read_bytes()).hexdigest() != sha256:
        raise LoiNap("File .bin đã đổi sau lúc kiểm. Kiểm lại rồi nạp.")
    doc_bo_mach(cli, noi)                                   # đúng chip mới đi tiếp
    # Giữ nguyên ví dụ của ST: ghi → -v ngay sau ghi → -rst khởi động lại
    lenh = ["-w", str(p), hex(DIA_CHI_FLASH), "-v", "-rst"]
    r = chay_cli(cli, [*_KET_NOI["ur"], *lenh], noi, timeout_s=180.0)
    da_ghi = re.search(r"erasing|memory programming|download in progress", r["text"], re.I) is not None
    if r["ma"] != 0 and not da_ghi:                          # dây NRST không nối: thử lại kiểu thường, chưa ghi gì nên an toàn
        if noi is not None:
            noi("Kết nối dưới reset không được, thử lại kiểu thường…")
        r = chay_cli(cli, [*_KET_NOI["thuong"], *lenh], noi, timeout_s=180.0)
        da_ghi = re.search(r"erasing|memory programming|download in progress", r["text"], re.I) is not None
    dat = r["ma"] == 0 and re.search(r"verified successfully", r["text"], re.I) is not None
    if not dat:
        them = (" Flash có thể đang dở dang: ĐỪNG cấp nguồn động lực, bấm Nạp lại hoặc khôi phục bản sao lưu." if da_ghi else " Chưa ghi gì vào chip.")
        raise LoiNap(_loi_de_hieu(r["text"]) + them)
    return {"ok": True, "text": r["text"]}
