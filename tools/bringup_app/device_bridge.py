"""Unified protocol client, virtual Rev 1.0 bring-up device, native BLE bridge,
and persistent bring-up checklist/measurement store.
"""

from __future__ import annotations

import datetime as dt
import hashlib
import json
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from sim.downloader import (
    ACK_VERIFY_REQ_44_STRUCT,
    ACK_VERIFY_RSP_STRUCT,
    DELETE_REQ_STRUCT,
    DELETE_RSP_STRUCT,
    DEV_STATUS_RSP_STRUCT,
    GET_HEADER_BYTES,
    GET_HEADER_REQ_STRUCT,
    LIST_ENTRY_STRUCT,
    LIST_HDR_STRUCT,
    MAX_CHUNK_BYTES,
    READ_CHUNK_REQ_STRUCT,
    READ_CHUNK_RSP_HDR_STRUCT,
    SET_FACTORY_CAL_REQ_BYTES,
    SET_FACTORY_CAL_RSP_STRUCT,
    UTC_TIME_STRUCT,
    CmdId,
    StatusCode,
    decode_request_frame,
    decode_response_frame,
    encode_request_frame,
    encode_response_frame,
)
from webapp.native_ble import NativeBleManager

from .hks_analyzer import (
    GUIDED_TEST_BY_ID,
    crc32_ieee,
    decode_and_audit_hks,
    decode_pmic_flags,
    generate_synthetic_bringup_hks,
)

TOTAL_RING_FLASH_KB = 127_744  # 998 x 128 KiB blocks on W25N01GWZEIG


# ---------------------------------------------------------------------------
# Protocol-Identical Virtual Rev 1.0 Sensor (for local verification before PCBA)
# ---------------------------------------------------------------------------


@dataclass
class _SimSession:
    session_id: int
    start_utc_ms: int
    duration_ms: int
    sample_count: int
    raw_bytes: bytes
    file_crc32: int
    file_sha256: bytes
    verified: bool = False
    label: str = ""


class BringupSimDevice:
    """In-memory virtual Rev 1.0 hockey_sensor speaking the exact 0xAA55/0x55AA protocol."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.fw_version = 0x01000000
        self.hw_rev = 0x0100
        self.usb_only_no_batt = False
        self.recording_state = 0
        self.utc_ms = int(time.time() * 1000)
        self.factory_cal_bytes: bytes | None = None
        self._sessions: dict[int, _SimSession] = {}
        self._next_sid = 9001
        # Pre-seed one clean stationary baseline session so LIST_SESSIONS immediately works
        self.record_maneuver("stationary_flat", duration_s=4.5)

    def _pmic_snapshot(self) -> tuple[int, int, int]:
        if self.usb_only_no_batt:
            # Phase 5 USB-only bring-up (no LiPo attached): VBUS_PRESENT | NTC_FAULT, FG_VALID clear
            return 0, 0, (1 << 0) | (1 << 3)
        # Phase 6 LiPo attached & charging on USB: VBUS_PRESENT | CHARGING | FG_VALID
        return 4025, 895, (1 << 0) | (1 << 1) | (1 << 6)

    def set_state(self, *, usb_only_no_batt: bool | None = None, recording_state: int | None = None) -> dict[str, Any]:
        with self._lock:
            if usb_only_no_batt is not None:
                self.usb_only_no_batt = bool(usb_only_no_batt)
            if recording_state is not None:
                self.recording_state = 1 if int(recording_state) else 0
            return self.summary()

    def record_maneuver(
        self,
        test_id: str = "stationary_flat",
        *,
        duration_s: float = 5.0,
        inject_fault: str | None = None,
    ) -> dict[str, Any]:
        if test_id not in GUIDED_TEST_BY_ID:
            raise ValueError(f"Unknown maneuver test_id: {test_id}")
        with self._lock:
            sid = self._next_sid
            self._next_sid += 1
            now_ms = int(time.time() * 1000)
            raw = generate_synthetic_bringup_hks(
                test_id,
                session_id=sid,
                start_utc_ms=now_ms,
                duration_s=duration_s,
                usb_only_no_batt=self.usb_only_no_batt,
                inject_fault=inject_fault,
                cal_block_override=self.factory_cal_bytes,
                seed=(sid * 17) & 0xFFFF,
            )
            audit = decode_and_audit_hks(raw)
            rec = _SimSession(
                session_id=sid,
                start_utc_ms=now_ms,
                duration_ms=int(round(audit["duration_s"] * 1000.0)),
                sample_count=int(audit["imu_summary"]["sample_count"]),
                raw_bytes=raw,
                file_crc32=crc32_ieee(raw),
                file_sha256=hashlib.sha256(raw).digest(),
                verified=False,
                label=f"{test_id}" + (f" [fault:{inject_fault}]" if inject_fault else ""),
            )
            self._sessions[sid] = rec
            return {
                "session_id": sid,
                "session_id_hex": f"{sid:016x}",
                "byte_size": len(raw),
                "sample_count": rec.sample_count,
                "test_id": test_id,
                "inject_fault": inject_fault,
            }

    def _free_kb(self) -> int:
        used_bytes = sum(len(s.raw_bytes) for s in self._sessions.values())
        return max(0, TOTAL_RING_FLASH_KB - (used_bytes // 1024))

    def summary(self) -> dict[str, Any]:
        vbatt, soc_x10, pmic_st = self._pmic_snapshot()
        return {
            "device_name": "hockey_sensor (Rev 1.0 Simulator)",
            "fw_version": f"0x{self.fw_version:08X}",
            "hw_rev": f"0x{self.hw_rev:04X}",
            "vbatt_mv": vbatt,
            "soc_pct": round(soc_x10 / 10.0, 1),
            "pmic_status": pmic_st,
            "pmic_flags": decode_pmic_flags(pmic_st),
            "usb_only_no_batt": self.usb_only_no_batt,
            "recording_state": self.recording_state,
            "flash_free_kb": self._free_kb(),
            "session_count": len(self._sessions),
        }

    def exchange(self, request_frame: bytes) -> bytes:
        with self._lock:
            try:
                cmd_id, seq, payload, crc_ok = decode_request_frame(request_frame)
            except Exception:
                return encode_response_frame(0, StatusCode.ERR_BAD_CRC, 0)

            if not crc_ok:
                return encode_response_frame(cmd_id, StatusCode.ERR_BAD_CRC, seq)

            if self.recording_state and cmd_id != CmdId.GET_DEVICE_STATUS:
                return encode_response_frame(cmd_id, StatusCode.ERR_BUSY_RECORDING, seq)

            if cmd_id == CmdId.GET_DEVICE_STATUS:
                if len(payload) != 0:
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                vbatt, soc_x10, pmic_st = self._pmic_snapshot()
                rsp = DEV_STATUS_RSP_STRUCT.pack(
                    self.fw_version,
                    self.hw_rev,
                    vbatt,
                    soc_x10,
                    self.recording_state,
                    pmic_st & 0xFF,
                    self._free_kb(),
                    self.utc_ms,
                )
                return encode_response_frame(cmd_id, StatusCode.OK, seq, rsp)

            if cmd_id == CmdId.SET_UTC_TIME:
                if len(payload) != UTC_TIME_STRUCT.size:
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                (utc_ms,) = UTC_TIME_STRUCT.unpack(payload)
                self.utc_ms = utc_ms
                return encode_response_frame(cmd_id, StatusCode.OK, seq, UTC_TIME_STRUCT.pack(utc_ms))

            if cmd_id == CmdId.SET_FACTORY_CAL:
                if len(payload) != SET_FACTORY_CAL_REQ_BYTES:
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                expected_crc = crc32_ieee(payload[:284])
                (actual_crc,) = SET_FACTORY_CAL_RSP_STRUCT.unpack_from(payload, 284)
                if expected_crc != actual_crc:
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                self.factory_cal_bytes = bytes(payload)
                return encode_response_frame(cmd_id, StatusCode.OK, seq, SET_FACTORY_CAL_RSP_STRUCT.pack(actual_crc))

            if cmd_id == CmdId.LIST_SESSIONS:
                if len(payload) != 0:
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                ordered = sorted(self._sessions.values(), key=lambda s: s.session_id)
                out = bytearray(LIST_HDR_STRUCT.pack(len(ordered), 0))
                for s in ordered:
                    flags = 1 | (2 if s.verified else 0)  # CLOSED | VERIFIED
                    out.extend(
                        LIST_ENTRY_STRUCT.pack(
                            s.session_id,
                            s.start_utc_ms,
                            s.duration_ms,
                            len(s.raw_bytes),
                            s.sample_count,
                            flags,
                        )
                    )
                return encode_response_frame(cmd_id, StatusCode.OK, seq, bytes(out))

            if cmd_id == CmdId.GET_HEADER:
                if len(payload) != GET_HEADER_REQ_STRUCT.size:
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                (sid,) = GET_HEADER_REQ_STRUCT.unpack(payload)
                sess = self._sessions.get(sid)
                if sess is None:
                    return encode_response_frame(cmd_id, StatusCode.ERR_SESSION_NOT_FOUND, seq)
                return encode_response_frame(cmd_id, StatusCode.OK, seq, sess.raw_bytes[:GET_HEADER_BYTES])

            if cmd_id == CmdId.READ_CHUNK:
                if len(payload) != READ_CHUNK_REQ_STRUCT.size:
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                sid, offset, length = READ_CHUNK_REQ_STRUCT.unpack(payload)
                sess = self._sessions.get(sid)
                if sess is None:
                    return encode_response_frame(cmd_id, StatusCode.ERR_SESSION_NOT_FOUND, seq)
                if length == 0 or length > MAX_CHUNK_BYTES:
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                if offset >= len(sess.raw_bytes):
                    return encode_response_frame(cmd_id, StatusCode.ERR_OFFSET_OUT_OF_RANGE, seq)
                chunk = sess.raw_bytes[offset : offset + length]
                rsp = READ_CHUNK_RSP_HDR_STRUCT.pack(offset, len(chunk)) + chunk
                return encode_response_frame(cmd_id, StatusCode.OK, seq, rsp)

            if cmd_id == CmdId.ACK_VERIFY:
                if len(payload) not in (12, 44):
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                if len(payload) == 44:
                    sid, exp_crc, exp_sha = ACK_VERIFY_REQ_44_STRUCT.unpack(payload)
                    check_sha = any(b != 0 for b in exp_sha)
                else:
                    sid, exp_crc = struct.unpack("<QI", payload)
                    exp_sha = b"\x00" * 32
                    check_sha = False
                sess = self._sessions.get(sid)
                if sess is None:
                    return encode_response_frame(cmd_id, StatusCode.ERR_SESSION_NOT_FOUND, seq)
                if exp_crc != sess.file_crc32 or (check_sha and exp_sha != sess.file_sha256):
                    return encode_response_frame(cmd_id, StatusCode.ERR_VERIFY_MISMATCH, seq)
                sess.verified = True
                return encode_response_frame(cmd_id, StatusCode.OK, seq, ACK_VERIFY_RSP_STRUCT.pack(1, 2 if check_sha else 1))

            if cmd_id == CmdId.DELETE_SESSION:
                if len(payload) != DELETE_REQ_STRUCT.size:
                    return encode_response_frame(cmd_id, StatusCode.ERR_INVALID_PARAM, seq)
                sid, force = DELETE_REQ_STRUCT.unpack(payload)
                sess = self._sessions.get(sid)
                if sess is None:
                    return encode_response_frame(cmd_id, StatusCode.ERR_SESSION_NOT_FOUND, seq)
                if not force and not sess.verified:
                    return encode_response_frame(cmd_id, StatusCode.ERR_NOT_VERIFIED, seq)
                freed = max(1, (len(sess.raw_bytes) + 131071) // 131072) * 131072
                del self._sessions[sid]
                return encode_response_frame(cmd_id, StatusCode.OK, seq, DELETE_RSP_STRUCT.pack(freed))

            return encode_response_frame(cmd_id, StatusCode.ERR_UNKNOWN_CMD, seq)


# ---------------------------------------------------------------------------
# High-Level Protocol Client (works over Native BLE or Simulator)
# ---------------------------------------------------------------------------


class ProtocolClient:
    """High-level helper speaking 0xAA55/0x55AA commands over any exchange(bytes)->bytes callable."""

    def __init__(self, exchange_fn: Callable[[bytes], bytes]) -> None:
        self._exchange = exchange_fn
        self._seq = 1

    def _call(self, cmd_id: CmdId, payload: bytes = b"") -> tuple[bytes, dict[str, Any]]:
        seq = self._seq
        self._seq = (self._seq + 1) & 0xFF
        req = encode_request_frame(int(cmd_id), seq, payload)
        t0 = time.perf_counter()
        rsp_raw = self._exchange(req)
        rtt_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        rsp_cmd, rsp_status, rsp_seq, rsp_payload, _rsp_crc = decode_response_frame(rsp_raw)
        trace = {
            "cmd": cmd_id.name,
            "cmd_hex": f"0x{int(cmd_id):02X}",
            "seq": seq,
            "status": rsp_status.name,
            "status_code": int(rsp_status),
            "tx_bytes": len(req),
            "rx_bytes": len(rsp_raw),
            "rtt_ms": rtt_ms,
        }
        if rsp_cmd != int(cmd_id) or rsp_seq != seq:
            raise RuntimeError(f"Protocol framing mismatch: expected cmd={int(cmd_id)} seq={seq}, got cmd={rsp_cmd} seq={rsp_seq}")
        if rsp_status != StatusCode.OK:
            raise RuntimeError(f"{cmd_id.name} rejected with {trace['status']} (0x{rsp_status:02X})")
        return rsp_payload, trace

    def get_device_status(self) -> tuple[dict[str, Any], dict[str, Any]]:
        pl, trace = self._call(CmdId.GET_DEVICE_STATUS)
        fw, hw, vbatt, soc_x10, rec, pmic, free_kb, utc_ms = DEV_STATUS_RSP_STRUCT.unpack(pl)
        return (
            {
                "fw_version": f"0x{fw:08X}",
                "hw_rev": f"0x{hw:04X}",
                "vbatt_mv": vbatt,
                "soc_pct": round(soc_x10 / 10.0, 1),
                "recording_state": rec,
                "pmic_status": pmic,
                "pmic_status_hex": f"0x{pmic:02X}",
                "pmic_flags": decode_pmic_flags(pmic),
                "flash_free_kb": free_kb,
                "utc_ms": utc_ms,
            },
            trace,
        )

    def set_utc_time(self, utc_ms: int | None = None) -> tuple[int, dict[str, Any]]:
        now_ms = int(utc_ms if utc_ms is not None else time.time() * 1000)
        pl, trace = self._call(CmdId.SET_UTC_TIME, UTC_TIME_STRUCT.pack(now_ms))
        (echoed,) = UTC_TIME_STRUCT.unpack(pl)
        return echoed, trace

    def list_sessions(self) -> tuple[list[dict[str, Any]], dict[str, Any]]:
        pl, trace = self._call(CmdId.LIST_SESSIONS)
        count, _rsv = LIST_HDR_STRUCT.unpack_from(pl, 0)
        entries: list[dict[str, Any]] = []
        off = LIST_HDR_STRUCT.size
        for _ in range(count):
            sid, start_ms, dur_ms, byte_size, samples, flags = LIST_ENTRY_STRUCT.unpack_from(pl, off)
            off += LIST_ENTRY_STRUCT.size
            entries.append(
                {
                    "session_id": sid,
                    "session_id_hex": f"{sid:016x}",
                    "start_utc_ms": start_ms,
                    "duration_s": round(dur_ms / 1000.0, 2),
                    "byte_size": byte_size,
                    "sample_count": samples,
                    "closed": bool(flags & 1),
                    "verified": bool(flags & 2),
                    "recovered": bool(flags & 4),
                    "flags": flags,
                }
            )
        return entries, trace

    def download_session(
        self,
        session_id: int,
        *,
        expected_size: int | None = None,
        verify: bool = True,
        chunk_size: int = 2048,
    ) -> dict[str, Any]:
        traces: list[dict[str, Any]] = []
        t_start = time.perf_counter()

        if expected_size is None:
            entries, t_list = self.list_sessions()
            traces.append(t_list)
            match = next((e for e in entries if e["session_id"] == session_id), None)
            if match is None:
                raise RuntimeError(f"Session {session_id} not found on device.")
            expected_size = int(match["byte_size"])

        hdr_bytes, t_hdr = self._call(CmdId.GET_HEADER, GET_HEADER_REQ_STRUCT.pack(session_id))
        traces.append(t_hdr)

        buf = bytearray()
        offset = 0
        chunk_calls = 0
        req_chunk = max(256, min(MAX_CHUNK_BYTES, int(chunk_size)))
        while offset < expected_size:
            take = min(req_chunk, expected_size - offset)
            pl, _t_chk = self._call(CmdId.READ_CHUNK, READ_CHUNK_REQ_STRUCT.pack(session_id, offset, take))
            rx_off, actual_len = READ_CHUNK_RSP_HDR_STRUCT.unpack_from(pl, 0)
            if rx_off != offset or actual_len == 0:
                raise RuntimeError(f"READ_CHUNK offset mismatch at {offset} (got offset={rx_off}, len={actual_len})")
            buf.extend(pl[READ_CHUNK_RSP_HDR_STRUCT.size : READ_CHUNK_RSP_HDR_STRUCT.size + actual_len])
            offset += actual_len
            chunk_calls += 1

        raw = bytes(buf)
        file_crc32 = crc32_ieee(raw)
        file_sha256 = hashlib.sha256(raw).digest()
        verify_info: dict[str, Any] = {"performed": False, "verified_status": 0, "hash_mode": 0}

        if verify:
            pl_ack, t_ack = self._call(CmdId.ACK_VERIFY, ACK_VERIFY_REQ_44_STRUCT.pack(session_id, file_crc32, file_sha256))
            traces.append(t_ack)
            v_status, h_mode = ACK_VERIFY_RSP_STRUCT.unpack(pl_ack)
            verify_info = {
                "performed": True,
                "verified_status": v_status,
                "hash_mode": h_mode,
                "hash_mode_name": "CRC32+SHA256" if h_mode == 2 else "CRC32",
            }

        elapsed_s = max(1e-6, time.perf_counter() - t_start)
        return {
            "session_id": session_id,
            "header_416b_ok": len(hdr_bytes) == GET_HEADER_BYTES and raw[:GET_HEADER_BYTES] == hdr_bytes,
            "raw_bytes": raw,
            "byte_size": len(raw),
            "chunk_calls": chunk_calls,
            "elapsed_s": round(elapsed_s, 3),
            "throughput_kbps": round((len(raw) / 1024.0) / elapsed_s, 2),
            "file_crc32": f"0x{file_crc32:08X}",
            "file_sha256": file_sha256.hex(),
            "ack_verify": verify_info,
            "traces": traces,
        }

    def delete_session(self, session_id: int, *, force: bool = False) -> tuple[int, dict[str, Any]]:
        pl, trace = self._call(CmdId.DELETE_SESSION, DELETE_REQ_STRUCT.pack(session_id, 1 if force else 0))
        (freed_bytes,) = DELETE_RSP_STRUCT.unpack(pl)
        return freed_bytes, trace

    def set_factory_cal(self, cal_block_288b: bytes) -> tuple[int, dict[str, Any]]:
        if len(cal_block_288b) != SET_FACTORY_CAL_REQ_BYTES:
            raise ValueError(f"Expected {SET_FACTORY_CAL_REQ_BYTES} B calibration block, got {len(cal_block_288b)} B")
        pl, trace = self._call(CmdId.SET_FACTORY_CAL, bytes(cal_block_288b))
        (cal_crc32,) = SET_FACTORY_CAL_RSP_STRUCT.unpack(pl)
        return cal_crc32, trace


# ---------------------------------------------------------------------------
# Persistent Bring-Up Checklist & DMM Measurement Store
# ---------------------------------------------------------------------------

RAIL_CHECKS: tuple[dict[str, Any], ...] = (
    {"id": "res_vbus", "phase": "continuity", "label": "/VBUS_5V -> GND", "probe": "C19.1", "unit": "kOhm", "min": 10.0, "max": 100000.0, "expected": "> 10 kΩ"},
    {"id": "res_vbusout", "phase": "continuity", "label": "/VBUSOUT -> GND", "probe": "C31.1 / C34.1", "unit": "kOhm", "min": 10.0, "max": 100000.0, "expected": "> 10 kΩ"},
    {"id": "res_vsys", "phase": "continuity", "label": "/VSYS -> GND", "probe": "C29.1", "unit": "kOhm", "min": 10.0, "max": 100000.0, "expected": "> 10 kΩ"},
    {"id": "res_1v8", "phase": "continuity", "label": "/VDD_1V8 -> GND", "probe": "C20.1 / J2.1", "unit": "kOhm", "min": 1.0, "max": 100000.0, "expected": "> 1 kΩ"},
    {"id": "res_3v0", "phase": "continuity", "label": "/VDD_3V0 -> GND", "probe": "C21.1", "unit": "kOhm", "min": 5.0, "max": 100000.0, "expected": "> 5 kΩ"},
    {"id": "res_vbat", "phase": "continuity", "label": "/VBAT -> GND (no batt)", "probe": "BT1.1", "unit": "kOhm", "min": 10.0, "max": 100000.0, "expected": "> 10 kΩ"},
    {"id": "v_vbus", "phase": "voltage", "label": "/VBUS_5V (USB-only)", "probe": "C19.1", "unit": "V", "min": 4.75, "max": 5.25, "expected": "4.75 – 5.25 V"},
    {"id": "v_vbusout", "phase": "voltage", "label": "/VBUSOUT (USB-only)", "probe": "C31.1 / C34.1", "unit": "V", "min": 4.65, "max": 5.25, "expected": "4.65 – 5.25 V"},
    {"id": "v_vsys", "phase": "voltage", "label": "/VSYS (USB-only)", "probe": "C29.1", "unit": "V", "min": 3.60, "max": 5.25, "expected": "3.60 – 5.25 V"},
    {"id": "v_1v8", "phase": "voltage", "label": "/VDD_1V8 (BUCK1)", "probe": "C20.1 / J2.1", "unit": "V", "min": 1.75, "max": 1.85, "expected": "1.75 – 1.85 V (nom 1.80 V)"},
    {"id": "v_3v0", "phase": "voltage", "label": "/VDD_3V0 (BUCK2)", "probe": "C21.1", "unit": "V", "min": 2.90, "max": 3.10, "expected": "2.90 – 3.10 V (nom 3.00 V)"},
    {"id": "v_nreset", "phase": "voltage", "label": "/NRESET (released)", "probe": "J2.10", "unit": "V", "min": 1.70, "max": 1.85, "expected": "1.70 – 1.85 V"},
    {"id": "i_usb_blank", "phase": "voltage", "label": "Blank USB Input Current", "probe": "USB meter", "unit": "mA", "min": 1.0, "max": 35.0, "expected": "1 – 35 mA (typ 10–25 mA)"},
)


class BringupStateStore:
    """Persists hardware bring-up checklist, DMM readings, and test verdicts to JSON."""

    def __init__(self, state_path: Path | str) -> None:
        self.path = Path(state_path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()

    def load(self) -> dict[str, Any]:
        with self._lock:
            if not self.path.exists():
                return self._default_state()
            try:
                data = json.loads(self.path.read_text(encoding="utf-8"))
                if isinstance(data, dict):
                    base = self._default_state()
                    base.update(data)
                    return base
            except Exception:
                pass
            return self._default_state()

    def save(self, patch: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            cur = self._default_state()
            if self.path.exists():
                try:
                    existing = json.loads(self.path.read_text(encoding="utf-8"))
                    if isinstance(existing, dict):
                        cur.update(existing)
                except Exception:
                    pass
            for key in ("board_serial", "notes", "checks", "measurements", "test_results"):
                if key in patch:
                    if isinstance(patch[key], dict) and isinstance(cur.get(key), dict):
                        cur[key].update(patch[key])
                    else:
                        cur[key] = patch[key]
            cur["updated_at"] = dt.datetime.now(tz=dt.timezone.utc).isoformat()
            self.path.write_text(json.dumps(cur, indent=2), encoding="utf-8")
            return cur

    def reset(self) -> dict[str, Any]:
        with self._lock:
            fresh = self._default_state()
            self.path.write_text(json.dumps(fresh, indent=2), encoding="utf-8")
            return fresh

    def render_markdown_report(self) -> str:
        st = self.load()
        lines = [
            f"# Hockey Sensor Rev 1.0 — Bring-Up Verification Report",
            f"- **Board Serial:** `{st.get('board_serial') or 'unspecified'}`",
            f"- **Updated (UTC):** `{st.get('updated_at') or 'n/a'}`",
            "",
            "## 1. DMM Rail Measurements",
            "| Check | Probe | Measured | Expected | Result |",
            "|---|---|---|---|---|",
        ]
        meas = st.get("measurements") or {}
        for rc in RAIL_CHECKS:
            raw_v = meas.get(rc["id"])
            if raw_v in (None, ""):
                val_str, verdict = "—", "PENDING"
            else:
                try:
                    num = float(raw_v)
                    ok = rc["min"] <= num <= rc["max"]
                    val_str = f"{num:g} {rc['unit']}"
                    verdict = "PASS" if ok else "FAIL"
                except ValueError:
                    val_str, verdict = str(raw_v), "INVALID"
            lines.append(f"| {rc['label']} | `{rc['probe']}` | {val_str} | {rc['expected']} | **{verdict}** |")

        lines.extend(["", "## 2. Guided Sensor & Motion Tests", "| Test | Result | Summary |", "|---|---|---|"])
        results = st.get("test_results") or {}
        for tid, meta in GUIDED_TEST_BY_ID.items():
            res = results.get(tid)
            if not res:
                lines.append(f"| {meta['title']} | PENDING | Not run yet |")
            else:
                verdict = "PASS" if res.get("overall_passed") else "FAIL"
                summary = res.get("summary", "")
                lines.append(f"| {meta['title']} | **{verdict}** | {summary} |")

        if st.get("notes"):
            lines.extend(["", "## 3. Notes", str(st["notes"])])
        return "\n".join(lines) + "\n"

    @staticmethod
    def _default_state() -> dict[str, Any]:
        return {
            "board_serial": "REV1-SN001",
            "notes": "",
            "checks": {},
            "measurements": {},
            "test_results": {},
            "updated_at": None,
        }


__all__ = [
    "BringupSimDevice",
    "BringupStateStore",
    "NativeBleManager",
    "ProtocolClient",
    "RAIL_CHECKS",
]
