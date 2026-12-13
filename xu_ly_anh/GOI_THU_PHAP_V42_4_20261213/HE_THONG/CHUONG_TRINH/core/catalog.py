"""Character sample inventory, Windows-safe Unicode catalog, and manual label audit trail."""
from __future__ import annotations

import csv
import hashlib
import json
import os
import re
import shutil
import unicodedata
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
try:
    from .tzvn import TZ_VN as _TZ_VN_SAFE
except ImportError:                     # module loaded outside the core package
    from tzvn import TZ_VN as _TZ_VN_SAFE  # type: ignore

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")

TZ_VN = _TZ_VN_SAFE
CATEGORIES = ("KY_TU", "CAN_XAC_NHAN", "XOAY_BUT", "HIEU_CHUAN")
COMPAT_STATUSES = ("VERIFIED_COMPATIBLE", "PROVISIONAL", "UNSUPPORTED")
WIN_RESERVED = {
    "CON", "PRN", "AUX", "NUL",
    *{f"COM{i}" for i in range(1, 10)},
    *{f"LPT{i}" for i in range(1, 10)},
}


def _strip_accents(text: str) -> str:
    """Fold Vietnamese diacritics ONLY for secondary lower-priority suggestions, never primary exact lookup."""
    s = unicodedata.normalize("NFC", str(text or "")).replace("Đ", "D").replace("đ", "d")
    s = unicodedata.normalize("NFKD", s)
    return "".join(ch for ch in s if not unicodedata.combining(ch))


def now_iso() -> str:
    return datetime.now(TZ_VN).isoformat()


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for blk in iter(lambda: f.read(4 * 1024 * 1024), b""):
            h.update(blk)
    return h.hexdigest()


def safe_char_slug(char_label: str) -> str:
    """Return a Windows-safe ASCII folder slug while never altering displayed Unicode metadata."""
    text = unicodedata.normalize("NFC", str(char_label or "").strip())
    if not text:
        return "EMPTY_LABEL"
    # Pure ASCII [A-Za-z0-9_-] that is not a Windows reserved device name keeps clean name (e.g. 'C' -> 'C')
    if re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,30}", text) and text.upper() not in WIN_RESERVED:
        return text
    # Unicode / special-char safe deterministic slug with codepoint + short hash to prevent collisions
    ascii_hint = unicodedata.normalize("NFKD", text.replace("Đ", "D").replace("đ", "d"))
    ascii_hint = "".join(ch for ch in ascii_hint if ch.isascii() and (ch.isalnum() or ch in ("_", "-")))
    ascii_hint = ascii_hint[:16] or "CHAR"
    digest = hashlib.sha256(text.encode("utf-8")).hexdigest()[:6]
    if len(text) == 1:
        return f"U{ord(text):04X}_{ascii_hint}_{digest}"
    return f"UNI_{ascii_hint}_{digest}"


def extract_video_frame_and_meta(video_path: Path, target_frame_id: Optional[int] = None) -> Dict[str, Any]:
    """Read video metadata and extract one raw unmodified evidence frame (defaults to ~last unobscured frame)."""
    import av
    vp = Path(video_path)
    c = av.open(str(vp))
    st = c.streams.video[0]
    tb = str(st.time_base)
    fps = float(st.average_rate) if st.average_rate else 29.97
    w, h = int(st.width), int(st.height)
    est_n = int(st.frames or 0)
    req_fid = max(0, est_n - 2) if target_frame_id is None and est_n > 2 else target_frame_id

    total = 0
    picked_bgr = None
    picked_fid = 0
    picked_pts = None
    picked_ts = 0.0
    last_bgr = None
    last_fid = 0
    last_pts = None
    last_ts = 0.0

    for idx, frame in enumerate(c.decode(video=0)):
        total = idx + 1
        ts = float(frame.pts * st.time_base) if (frame.pts is not None and st.time_base is not None) else (idx / fps)
        if req_fid is not None and idx == req_fid:
            picked_bgr = frame.to_ndarray(format="bgr24")
            picked_fid, picked_pts, picked_ts = idx, frame.pts, ts
        if idx >= max(0, est_n - 3) or idx == 0:
            last_bgr = frame.to_ndarray(format="bgr24")
            last_fid, last_pts, last_ts = idx, frame.pts, ts
    c.close()

    if picked_bgr is None:
        picked_bgr, picked_fid, picked_pts, picked_ts = last_bgr, last_fid, last_pts, last_ts

    return {
        "video_name": vp.name,
        "source_path": str(vp.resolve()),
        "width": w,
        "height": h,
        "fps": round(fps, 4),
        "frame_count": total,
        "time_base": tb,
        "evidence_frame_id": int(picked_fid),
        "evidence_pts": picked_pts,
        "evidence_time_base": tb,
        "evidence_timestamp_s": round(float(picked_ts), 6),
        "evidence_bgr": picked_bgr,
    }


def readonly_letter_data_root(tool_root: Path) -> Optional[Path]:
    """Read-only external data/outputs root from configs/tool_config.json (used by parallel working copies)."""
    try:
        tr = Path(tool_root).resolve()
        cfp = tr / "configs" / "tool_config.json"
        if not cfp.is_file():
            return None
        ldr = json.loads(cfp.read_text("utf-8-sig")).get("robot_d1_export", {}).get("letter_data_root")
        if not ldr:
            return None
        dr = Path(ldr).resolve()
        if dr.is_dir() and dr != tr:
            return dr
    except Exception:
        return None
    return None


class CatalogManager:
    """Manages data/ky_tu, CAN_XAC_NHAN, XOAY_BUT, HIEU_CHUAN, and catalog CSV/JSON."""

    def __init__(self, tool_root: Path) -> None:
        self.tool_root = Path(tool_root).resolve()
        self.data_dir = self.tool_root / "data"
        self.outputs_dir = self.tool_root / "outputs"
        self.ky_tu_dir = self.data_dir / "ky_tu"
        self.can_xac_nhan_dir = self.data_dir / "CAN_XAC_NHAN"
        self.xoay_but_dir = self.data_dir / "XOAY_BUT"
        self.hieu_chuan_dir = self.data_dir / "HIEU_CHUAN"
        for d in (self.data_dir, self.outputs_dir, self.ky_tu_dir, self.can_xac_nhan_dir, self.xoay_but_dir, self.hieu_chuan_dir):
            d.mkdir(parents=True, exist_ok=True)
        self._ro_root: Optional[Path] = readonly_letter_data_root(self.tool_root)
        self.catalog_json = self.data_dir / "danh_muc_ky_tu.json"
        self.catalog_csv = self.data_dir / "danh_muc_ky_tu.csv"
        self.compat_json = self.data_dir / "kiem_tra_tuong_thich_26_video.json"
        self._compat_cache: Optional[Dict[str, Dict[str, Any]]] = None
        self._samples_cache: Optional[List[Dict[str, Any]]] = None

    @property
    def active_data_dir(self) -> Path:
        """Local data/ if populated, else read-only letter_data_root/data when configured."""
        if (self.data_dir / "danh_muc_ky_tu.json").is_file() or any(self.ky_tu_dir.iterdir()):
            return self.data_dir
        if self._ro_root is not None and (self._ro_root / "data").is_dir():
            return self._ro_root / "data"
        return self.data_dir

    def _load_compat_index(self) -> Dict[str, Dict[str, Any]]:
        if self._compat_cache is not None:
            return self._compat_cache
        idx: Dict[str, Dict[str, Any]] = {}
        cpath = self.compat_json
        if not cpath.is_file() and self._ro_root is not None:
            alt = self._ro_root / "data" / "kiem_tra_tuong_thich_26_video.json"
            if alt.is_file():
                cpath = alt
        if cpath.is_file():
            try:
                raw = json.loads(cpath.read_text("utf-8"))
                rows = raw.get("entries", raw) if isinstance(raw, dict) else raw
                if isinstance(rows, list):
                    for r in rows:
                        if r.get("sha256"):
                            idx[str(r["sha256"])] = r
                        if r.get("video_name"):
                            idx[str(r["video_name"])] = r
            except Exception:
                pass
        self._compat_cache = idx
        return idx

    def _next_mau_name(self, parent_dir: Path) -> str:
        existing = [p.name for p in parent_dir.iterdir()] if parent_dir.exists() else []
        nums = []
        for n in existing:
            m = re.match(r"mau_(\d+)$", n)
            if m:
                nums.append(int(m.group(1)))
        nxt = max(nums, default=0) + 1
        return f"mau_{nxt:03d}"

    def _target_sample_dir(self, category: str, char_label: str, preferred_sample_id: Optional[str] = None) -> Tuple[Path, str, str]:
        if category == "KY_TU":
            slug = safe_char_slug(char_label)
            char_dir = self.ky_tu_dir / slug
            char_dir.mkdir(parents=True, exist_ok=True)
            mau = preferred_sample_id if (preferred_sample_id and re.fullmatch(r"mau_\d+", preferred_sample_id) and not (char_dir / preferred_sample_id).exists()) else self._next_mau_name(char_dir)
            return char_dir / mau, slug, mau
        bucket = {
            "CAN_XAC_NHAN": self.can_xac_nhan_dir,
            "XOAY_BUT": self.xoay_but_dir,
            "HIEU_CHUAN": self.hieu_chuan_dir,
        }[category]
        bucket.mkdir(parents=True, exist_ok=True)
        sid = preferred_sample_id or self._next_mau_name(bucket)
        if (bucket / sid).exists():
            idx = 1
            while (bucket / f"{sid}_{idx}").exists():
                idx += 1
            sid = f"{sid}_{idx}"
        return bucket / sid, category, sid

    def scan_all_samples(self) -> List[Dict[str, Any]]:
        """Discover all sample directories from disk and return sorted catalog entries.
        Reads local data/ first; if empty and letter_data_root is configured, reads that data/ read-only."""
        def _scan_root(base_data: Path) -> List[Dict[str, Any]]:
            found: List[Dict[str, Any]] = []
            kt_dir = base_data / "ky_tu"
            if kt_dir.exists():
                for char_dir in sorted(kt_dir.iterdir()):
                    if not char_dir.is_dir():
                        continue
                    for mau_dir in sorted(char_dir.iterdir()):
                        if not mau_dir.is_dir():
                            continue
                        ent = self._read_sample_dir(mau_dir, default_cat="KY_TU", base_data=base_data)
                        if ent:
                            found.append(ent)
            for cat in ("CAN_XAC_NHAN", "XOAY_BUT", "HIEU_CHUAN"):
                bdir = base_data / cat
                if bdir.exists():
                    for sdir in sorted(bdir.iterdir()):
                        if not sdir.is_dir():
                            continue
                        ent = self._read_sample_dir(sdir, default_cat=cat, base_data=base_data)
                        if ent:
                            found.append(ent)
            return found

        entries = _scan_root(self.data_dir)
        if not entries and self._ro_root is not None and (self._ro_root / "data").is_dir():
            entries = _scan_root(self._ro_root / "data")
        entries.sort(key=lambda e: (e["category"] != "KY_TU", e["category"], e["char_label"], e["video_name"]))
        self._samples_cache = entries
        return entries

    def _read_sample_dir(self, sdir: Path, default_cat: str, base_data: Optional[Path] = None) -> Optional[Dict[str, Any]]:
        src_p = sdir / "source.json"
        lbl_p = sdir / "nhan_ky_tu.json"
        if not src_p.exists() or not lbl_p.exists():
            return None
        if (sdir / "superseded.json").exists():
            # Sample replaced by a newer recording of the same character: kept on disk for provenance,
            # hidden from the catalog so each character has exactly one active sample.
            return None
        src = json.loads(src_p.read_text("utf-8"))
        lbl = json.loads(lbl_p.read_text("utf-8"))
        cat = str(lbl.get("category", default_cat))
        char_label = unicodedata.normalize("NFC", str(lbl.get("char_label", "")))
        slug = str(lbl.get("folder_slug") or (safe_char_slug(char_label) if cat == "KY_TU" else cat))
        mau_id = str(lbl.get("mau_id") or sdir.name)
        ev_img = sdir / "anh_bang_chung.png"
        strip_img = sdir / "strip_qua_trinh.jpg"
        src_path = str(src.get("source_path", ""))
        src_exists = bool(src_path and Path(src_path).is_file())
        compat_p = sdir / "compatibility.json"
        compat: Dict[str, Any] = {}
        if compat_p.is_file():
            try:
                compat = json.loads(compat_p.read_text("utf-8"))
            except Exception:
                compat = {}
        if not compat:
            cidx = self._load_compat_index()
            compat = dict(cidx.get(str(src.get("sha256", ""))) or cidx.get(str(src.get("video_name", ""))) or {})
        if not compat:
            # New/unclassified sample default: PROVISIONAL unless category is XOAY_BUT/HIEU_CHUAN or later audited UNSUPPORTED
            compat = {
                "compatibility_status": "PROVISIONAL" if cat in ("KY_TU", "CAN_XAC_NHAN") else "UNSUPPORTED",
                "eligible_for_pose": bool(cat in ("KY_TU", "CAN_XAC_NHAN")),
                "block_type": "UNVERIFIED_NEW_VIDEO" if cat in ("KY_TU", "CAN_XAC_NHAN") else cat,
                "recommended_geometry": "marker_geometry_24face_transfer_40_47.json" if cat in ("KY_TU", "CAN_XAC_NHAN") else "CHUA_XAC_DINH_HOAC_KHONG_TUONG_THICH",
                "lock_reason": "" if cat in ("KY_TU", "CAN_XAC_NHAN") else f"Nhóm {cat} không thuộc danh mục ký tự viết chữ.",
            }
        compat_status = str(compat.get("compatibility_status", "PROVISIONAL"))
        eligible = bool(compat.get("eligible_for_pose", compat_status in ("VERIFIED_COMPATIBLE", "PROVISIONAL")))
        return {
            "sample_key": str(sdir.relative_to(base_data or self.data_dir)).replace("\\", "/"),
            "sample_dir": str(sdir),
            "category": cat,
            "char_label": char_label,
            "folder_slug": slug,
            "mau_id": mau_id,
            "confirmation_status": lbl.get("confirmation_status", "CAN_XAC_NHAN"),
            "proposed_candidates": lbl.get("proposed_candidates", []),
            "evidence_note": lbl.get("evidence_note", ""),
            "preexisting_ink_note": lbl.get("preexisting_ink_note", ""),
            "video_name": src.get("video_name", ""),
            "source_path": src_path,
            "source_exists": src_exists,
            "sha256": src.get("sha256", ""),
            "width": src.get("width"),
            "height": src.get("height"),
            "fps": src.get("fps"),
            "frame_count": src.get("frame_count"),
            "evidence_frame_id": src.get("evidence_frame_id"),
            "evidence_pts": src.get("evidence_pts"),
            "evidence_time_base": src.get("evidence_time_base", ""),
            "evidence_timestamp_s": src.get("evidence_timestamp_s"),
            "evidence_image": str(ev_img) if ev_img.exists() else "",
            "strip_image": str(strip_img) if strip_img.exists() else "",
            "linked_runs": src.get("linked_runs", []),
            "history": lbl.get("history", []),
            "compatibility": compat,
            "compatibility_status": compat_status,
            "eligible_for_pose": eligible,
            "lock_reason": str(compat.get("lock_reason", "")),
        }

    def rebuild_catalog_index(self) -> List[Dict[str, Any]]:
        """Regenerate danh_muc_ky_tu.json and danh_muc_ky_tu.csv cleanly from disk."""
        entries = self.scan_all_samples()
        payload = {
            "schema_version": "1.0",
            "updated_at": now_iso(),
            "total_samples": len(entries),
            "ky_tu_count": sum(1 for e in entries if e["category"] == "KY_TU"),
            "can_xac_nhan_count": sum(1 for e in entries if e["category"] == "CAN_XAC_NHAN"),
            "xoay_but_count": sum(1 for e in entries if e["category"] == "XOAY_BUT"),
            "hieu_chuan_count": sum(1 for e in entries if e["category"] == "HIEU_CHUAN"),
            "entries": entries,
        }
        self.catalog_json.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

        csv_cols = [
            "category", "char_label", "folder_slug", "mau_id", "confirmation_status",
            "video_name", "source_path", "sha256", "frame_count",
            "evidence_frame_id", "evidence_pts", "evidence_time_base", "evidence_timestamp_s",
            "proposed_candidates", "evidence_note", "preexisting_ink_note", "sample_key",
        ]
        with self.catalog_csv.open("w", encoding="utf-8-sig", newline="") as f:
            w = csv.DictWriter(f, fieldnames=csv_cols)
            w.writeheader()
            for e in entries:
                row = {c: e.get(c, "") for c in csv_cols}
                row["proposed_candidates"] = ";".join(e.get("proposed_candidates") or [])
                w.writerow(row)
        return entries

    def add_sample(
        self,
        video_path: Path,
        category: str,
        char_label: str,
        confirmation_status: str,
        evidence_note: str = "",
        preexisting_ink_note: str = "",
        proposed_candidates: Optional[List[str]] = None,
        evidence_frame_id: Optional[int] = None,
        evidence_png_override: Optional[Path] = None,
        strip_jpg_override: Optional[Path] = None,
        preferred_sample_id: Optional[str] = None,
        linked_runs: Optional[List[str]] = None,
        meta_override: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Register a video into data/ky_tu or CAN_XAC_NHAN/XOAY_BUT/HIEU_CHUAN without altering the source video."""
        if category not in CATEGORIES:
            raise ValueError(f"Invalid category: {category}")
        vp = Path(video_path).resolve()
        if not vp.is_file():
            raise FileNotFoundError(f"Source video not found: {vp}")

        norm_label = unicodedata.normalize("NFC", str(char_label or "").strip())
        if category == "KY_TU" and not norm_label:
            raise ValueError("Character label is required for KY_TU")
        if category != "KY_TU" and not norm_label:
            norm_label = category

        sh = (meta_override or {}).get("sha256") or sha256_file(vp)
        if meta_override and evidence_png_override and Path(evidence_png_override).is_file():
            vmeta = dict(meta_override)
        else:
            vmeta = extract_video_frame_and_meta(vp, target_frame_id=evidence_frame_id)

        sdir, slug, mau_id = self._target_sample_dir(category, norm_label, preferred_sample_id=preferred_sample_id)
        sdir.mkdir(parents=True, exist_ok=True)

        ev_path = sdir / "anh_bang_chung.png"
        if evidence_png_override and Path(evidence_png_override).is_file():
            shutil.copy2(evidence_png_override, ev_path)
        else:
            import cv2
            ok, buf = cv2.imencode(".png", vmeta["evidence_bgr"])
            if ok:
                buf.tofile(str(ev_path))
        if strip_jpg_override and Path(strip_jpg_override).is_file():
            shutil.copy2(strip_jpg_override, sdir / "strip_qua_trinh.jpg")

        source_doc = {
            "video_name": vmeta["video_name"],
            "source_path": vmeta["source_path"],
            "sha256": sh,
            "width": vmeta["width"],
            "height": vmeta["height"],
            "fps": vmeta["fps"],
            "frame_count": vmeta["frame_count"],
            "time_base": vmeta["time_base"],
            "evidence_frame_id": vmeta["evidence_frame_id"],
            "evidence_pts": vmeta["evidence_pts"],
            "evidence_time_base": vmeta["evidence_time_base"],
            "evidence_timestamp_s": vmeta["evidence_timestamp_s"],
            "original_preserved": True,
            "linked_runs": list(linked_runs or []),
            "created_at": now_iso(),
        }
        (sdir / "source.json").write_text(json.dumps(source_doc, ensure_ascii=False, indent=2), encoding="utf-8")

        label_doc = {
            "schema_version": "1.0",
            "category": category,
            "char_label": norm_label,
            "folder_slug": slug,
            "mau_id": mau_id,
            "confirmation_status": confirmation_status,
            "proposed_candidates": list(proposed_candidates or []),
            "evidence_note": evidence_note,
            "preexisting_ink_note": preexisting_ink_note,
            "history": [
                {
                    "timestamp": now_iso(),
                    "action": "CREATED",
                    "category": category,
                    "char_label": norm_label,
                    "confirmation_status": confirmation_status,
                    "note": evidence_note,
                }
            ],
        }
        (sdir / "nhan_ky_tu.json").write_text(json.dumps(label_doc, ensure_ascii=False, indent=2), encoding="utf-8")
        self.rebuild_catalog_index()
        return self._read_sample_dir(sdir, category) or {}

    def edit_or_confirm_label(
        self,
        sample_dir: Path,
        new_category: str,
        new_char_label: str,
        confirmation_status: str,
        note: str = "",
        proposed_candidates: Optional[List[str]] = None,
        new_evidence_frame_id: Optional[int] = None,
    ) -> Dict[str, Any]:
        """Update/confirm character label manually, log full audit history, and relocate folder safely if needed."""
        if new_category not in CATEGORIES:
            raise ValueError(f"Unknown category: {new_category}")
        old_dir = Path(sample_dir).resolve()
        lbl_p = old_dir / "nhan_ky_tu.json"
        src_p = old_dir / "source.json"
        lbl = json.loads(lbl_p.read_text("utf-8"))
        src = json.loads(src_p.read_text("utf-8"))

        norm_label = unicodedata.normalize("NFC", str(new_char_label or "").strip()) or new_category
        old_cat = lbl.get("category", "")
        old_lbl = lbl.get("char_label", "")
        old_st = lbl.get("confirmation_status", "")

        if new_evidence_frame_id is not None and src.get("source_path") and Path(src["source_path"]).is_file():
            vmeta = extract_video_frame_and_meta(Path(src["source_path"]), target_frame_id=int(new_evidence_frame_id))
            import cv2
            ok, buf = cv2.imencode(".png", vmeta["evidence_bgr"])
            if ok:
                buf.tofile(str(old_dir / "anh_bang_chung.png"))
            src.update(
                evidence_frame_id=vmeta["evidence_frame_id"],
                evidence_pts=vmeta["evidence_pts"],
                evidence_time_base=vmeta["evidence_time_base"],
                evidence_timestamp_s=vmeta["evidence_timestamp_s"],
            )
            src_p.write_text(json.dumps(src, ensure_ascii=False, indent=2), encoding="utf-8")

        same_bucket = (old_cat == new_category) and (new_category != "KY_TU" or safe_char_slug(old_lbl) == safe_char_slug(norm_label))
        if same_bucket:
            target_dir = old_dir
            slug = lbl.get("folder_slug") or safe_char_slug(norm_label)
            mau_id = lbl.get("mau_id") or old_dir.name
        else:
            target_dir, slug, mau_id = self._target_sample_dir(new_category, norm_label)
            target_dir.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(old_dir), str(target_dir))
            # Clean empty parent folder if a char folder lost its last sample
            try:
                if old_dir.parent.parent == self.ky_tu_dir and not any(old_dir.parent.iterdir()):
                    old_dir.parent.rmdir()
            except OSError:
                pass
            lbl_p = target_dir / "nhan_ky_tu.json"

        lbl["category"] = new_category
        lbl["char_label"] = norm_label
        lbl["folder_slug"] = slug
        lbl["mau_id"] = mau_id
        lbl["confirmation_status"] = confirmation_status
        if proposed_candidates is not None:
            lbl["proposed_candidates"] = list(proposed_candidates)
        if note:
            lbl["evidence_note"] = note
        lbl.setdefault("history", []).append({
            "timestamp": now_iso(),
            "action": "MANUAL_EDIT_OR_CONFIRM",
            "old_category": old_cat,
            "old_char_label": old_lbl,
            "old_confirmation_status": old_st,
            "new_category": new_category,
            "new_char_label": norm_label,
            "new_confirmation_status": confirmation_status,
            "note": note,
        })
        lbl_p.write_text(json.dumps(lbl, ensure_ascii=False, indent=2), encoding="utf-8")
        self.rebuild_catalog_index()
        return self._read_sample_dir(target_dir, new_category) or {}

    def relink_video_source(self, sample_dir: Path, new_video_path: Path, verify_sha256: bool = True) -> Dict[str, Any]:
        """Relink a relocated source video path while preserving original SHA-256 provenance."""
        sdir = Path(sample_dir).resolve()
        src_p = sdir / "source.json"
        if not src_p.is_file():
            raise FileNotFoundError(f"source.json not found in {sdir}")
        nvp = Path(new_video_path).resolve()
        if not nvp.is_file():
            raise FileNotFoundError(f"Không tìm thấy file video nguồn mới: {nvp}")
        src = json.loads(src_p.read_text("utf-8"))
        old_sha = str(src.get("sha256") or "")
        new_sha = sha256_file(nvp)
        if verify_sha256 and old_sha and new_sha != old_sha:
            raise ValueError(
                f"SHA-256 video mới ({new_sha[:12]}...) KHÔNG khớp video gốc ({old_sha[:12]}...). "
                "Từ chối liên kết nhầm file nguồn."
            )
        old_path = str(src.get("source_path") or "")
        src["source_path"] = str(nvp)
        src.setdefault("relink_history", []).append({
            "timestamp": now_iso(),
            "old_source_path": old_path,
            "new_source_path": str(nvp),
            "sha256": new_sha,
            "sha256_matched": (new_sha == old_sha) if old_sha else True,
        })
        src_p.write_text(json.dumps(src, ensure_ascii=False, indent=2), encoding="utf-8")
        self.rebuild_catalog_index()
        return self._read_sample_dir(sdir, "KY_TU") or {}

    def link_run_to_sample(self, sample_dir: Path, run_dir: Path) -> None:
        sdir = Path(sample_dir)
        src_p = sdir / "source.json"
        if not src_p.exists():
            return
        src = json.loads(src_p.read_text("utf-8"))
        runs = list(src.get("linked_runs", []))
        rp_str = str(Path(run_dir).resolve())
        if rp_str not in runs:
            runs.insert(0, rp_str)
        src["linked_runs"] = runs
        src_p.write_text(json.dumps(src, ensure_ascii=False, indent=2), encoding="utf-8")
        self.rebuild_catalog_index()

    def search_samples_detailed(
        self, query: str = "", category_filter: Optional[str] = "KY_TU_VA_XAC_NHAN"
    ) -> Dict[str, Any]:
        """Exact Unicode NFC search first; accentless suggestions isolated in 'accentless_suggestions'."""
        all_e = self._samples_cache if self._samples_cache is not None else self.scan_all_samples()
        q = unicodedata.normalize("NFC", str(query or "").strip()).lower()
        q_no_acc = _strip_accents(q)
        exact_scored: List[Tuple[int, Dict[str, Any]]] = []
        fallback_scored: List[Tuple[int, Dict[str, Any]]] = []
        cf = category_filter or "KY_TU_VA_XAC_NHAN"
        for e in all_e:
            cat = e["category"]
            if cf == "KY_TU_VA_XAC_NHAN":
                if cat not in ("KY_TU", "CAN_XAC_NHAN"):
                    continue
            elif cf != "TAT_CA" and cat != cf:
                continue
            if not q:
                exact_scored.append((0, e))
                continue
            lbl = unicodedata.normalize("NFC", e.get("char_label", "")).lower()
            vname = e.get("video_name", "").lower()
            props = [unicodedata.normalize("NFC", p).lower() for p in (e.get("proposed_candidates") or [])]
            if lbl == q:
                exact_scored.append((0, e))
            elif q in props:
                exact_scored.append((1, e))
            elif (len(q) >= 2 and (q in lbl or q in vname)) or (q == vname):
                exact_scored.append((2, e))
            else:
                lbl_no_acc = _strip_accents(lbl)
                props_no_acc = [_strip_accents(p) for p in props]
                if lbl_no_acc == q_no_acc and lbl != q:
                    fallback_scored.append((0, e))
                elif q_no_acc in props_no_acc:
                    fallback_scored.append((1, e))
        sort_key = lambda item: (item[0], item[1]["category"] != "KY_TU", item[1]["char_label"], item[1]["mau_id"], item[1]["video_name"])
        exact_scored.sort(key=sort_key)
        fallback_scored.sort(key=sort_key)
        exact = [it[1] for it in exact_scored]
        exact_keys = {e["sample_key"] for e in exact}
        suggestions = [it[1] for it in fallback_scored if it[1]["sample_key"] not in exact_keys]
        return {"query": q, "exact": exact, "accentless_suggestions": suggestions}

    def search_samples(self, query: str = "", category_filter: Optional[str] = "KY_TU_VA_XAC_NHAN") -> List[Dict[str, Any]]:
        return self.search_samples_detailed(query, category_filter)["exact"]
