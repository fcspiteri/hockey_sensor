"""Virtual BLE hockey sensor device (NUS protocol-identical) & demo session seeder."""

from __future__ import annotations

import datetime as dt
import threading
import time
from pathlib import Path
from typing import Any

from sim.downloader import (
    CmdId,
    SimulatedDeviceTransport,
    decode_request_frame,
)
from sim.physics_sim import SimConfig, simulate_session

from .db import SessionStore
from .processor import process_hks_bytes

_SIM_SPECS = (
    {
        "filename": "sim_2001.hks",
        "session_id": 2001,
        "days_ago": 0,
        "hours_ago": 2,
        "rink_preset": "NHL_200X85FT",
        "duration_s": 135.0,
        "num_shifts": 3,
        "seed": 101,
    },
    {
        "filename": "sim_2002.hks",
        "session_id": 2002,
        "days_ago": 1,
        "hours_ago": 18,
        "rink_preset": "IIHF_60X30M",
        "duration_s": 115.0,
        "num_shifts": 2,
        "seed": 202,
    },
)

_SEED_SPECS = (
    {
        "filename": "seed_1001.hks",
        "session_id": 1001,
        "days_ago": 9,
        "rink_preset": "NHL_200X85FT",
        "duration_s": 140.0,
        "num_shifts": 3,
        "seed": 11,
        "title": "Tuesday Night Pickup — Rink A",
        "notes": "Focus on quick transitions through neutral zone and tight corner crossovers.",
    },
    {
        "filename": "seed_1002.hks",
        "session_id": 1002,
        "days_ago": 5,
        "rink_preset": "NHL_200X85FT",
        "duration_s": 165.0,
        "num_shifts": 4,
        "seed": 27,
        "title": "Beer League Game vs. North Stars",
        "notes": "High tempo third period; two hard board battles along left half-wall.",
    },
    {
        "filename": "seed_1003.hks",
        "session_id": 1003,
        "days_ago": 2,
        "rink_preset": "IIHF_60X30M",
        "duration_s": 130.0,
        "num_shifts": 3,
        "seed": 54,
        "title": "Olympic Sheet Scrimmage",
        "notes": "Extra ice width allowed longer wide-lane speed bursts.",
    },
)


def generate_simulated_hks(
    *,
    session_id: int,
    start_utc_ms: int,
    rink_preset: str = "NHL_200X85FT",
    duration_s: float = 135.0,
    num_shifts: int = 3,
    seed: int = 42,
    start_mode: str = "BENCH_START",
) -> bytes:
    """Generate a physically consistent .hks binary log using sim.physics_sim."""
    cfg = SimConfig(
        rink_preset=rink_preset,
        session_id=int(session_id),
        start_utc_ms=int(start_utc_ms),
        duration_s=float(duration_s),
        num_shifts=int(num_shifts),
        start_mode=start_mode,
        seed=int(seed),
    )
    return simulate_session(cfg).hks_bytes


def _load_or_generate_hks(cache_file: Path, **sim_kwargs: Any) -> bytes:
    if cache_file.exists():
        return cache_file.read_bytes()
    cache_file.parent.mkdir(parents=True, exist_ok=True)
    raw = generate_simulated_hks(**sim_kwargs)
    cache_file.write_bytes(raw)
    return raw


class SimBleDeviceManager:
    """Thread-safe virtual hockey_sensor BLE device implementing the exact binary protocol."""

    def __init__(self, device_dir: Path | str) -> None:
        self.device_dir = Path(device_dir)
        self.device_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._transport: SimulatedDeviceTransport | None = None
        self._session_files: dict[int, Path] = {}
        self._next_session_id = 2003

    def ensure_ready(self) -> None:
        with self._lock:
            if self._transport is not None:
                return
            now_ms = int(dt.datetime.now(tz=dt.timezone.utc).timestamp() * 1000)
            transport = SimulatedDeviceTransport(
                vbatt_mv=3960,
                soc_pct_x10=875,
                utc_ms=now_ms,
            )

            existing_files = sorted(self.device_dir.glob("*.hks"))
            if existing_files:
                for p in existing_files:
                    sid = transport.add_session(p.read_bytes())
                    self._session_files[sid] = p
                    self._next_session_id = max(self._next_session_id, sid + 1)
            else:
                for spec in _SIM_SPECS:
                    start_ms = now_ms - (spec["days_ago"] * 86_400_000) - (spec["hours_ago"] * 3_600_000)
                    path = self.device_dir / spec["filename"]
                    raw = _load_or_generate_hks(
                        path,
                        session_id=spec["session_id"],
                        start_utc_ms=start_ms,
                        rink_preset=spec["rink_preset"],
                        duration_s=spec["duration_s"],
                        num_shifts=spec["num_shifts"],
                        seed=spec["seed"],
                    )
                    sid = transport.add_session(raw)
                    self._session_files[sid] = path
                    self._next_session_id = max(self._next_session_id, sid + 1)

            self._transport = transport

    def exchange(self, request_frame: bytes) -> bytes:
        self.ensure_ready()
        with self._lock:
            assert self._transport is not None
            rsp = self._transport.exchange(request_frame)
            # Keep disk cache synchronized if a session was deleted over BLE
            try:
                cmd_id, _seq, _payload, crc_ok = decode_request_frame(request_frame)
                if crc_ok and cmd_id == CmdId.DELETE_SESSION:
                    active = set(self._transport.session_ids)
                    for sid in list(self._session_files.keys()):
                        if sid not in active:
                            path = self._session_files.pop(sid)
                            if path.exists():
                                path.unlink()
            except Exception:
                pass
            return rsp

    def get_info(self) -> dict[str, Any]:
        self.ensure_ready()
        with self._lock:
            assert self._transport is not None
            return {
                "device_name": "hockey_sensor (Simulated BLE)",
                "fw_version": f"0x{self._transport.fw_version:08X}",
                "hw_rev": f"0x{self._transport.hw_rev:04X}",
                "vbatt_mv": self._transport.vbatt_mv,
                "soc_pct": round(self._transport.soc_pct_x10 / 10.0, 1),
                "flash_free_kb": self._transport.flash_free_kb(),
                "session_count": len(self._transport.session_ids),
            }

    def record_new_session(
        self,
        *,
        rink_preset: str = "NHL_200X85FT",
        num_shifts: int = 3,
        duration_s: float = 135.0,
    ) -> dict[str, Any]:
        self.ensure_ready()
        with self._lock:
            assert self._transport is not None
            sid = self._next_session_id
            self._next_session_id += 1
            now_ms = int(time.time() * 1000)
            seed = (sid * 37 + now_ms) % 100_000
            raw = generate_simulated_hks(
                session_id=sid,
                start_utc_ms=now_ms,
                rink_preset=rink_preset,
                duration_s=duration_s,
                num_shifts=num_shifts,
                seed=seed,
            )
            path = self.device_dir / f"sim_{sid}.hks"
            path.write_bytes(raw)
            self._transport.add_session(raw)
            self._session_files[sid] = path
            return {
                "session_id": sid,
                "session_id_hex": f"{sid:016x}",
                "byte_size": len(raw),
                "rink_preset": rink_preset,
                "num_shifts": num_shifts,
            }


def seed_initial_sessions_if_empty(store: SessionStore, data_dir: Path | str) -> int:
    """Seed realistic past sessions on first startup if the database is empty."""
    if store.count_sessions() > 0:
        return 0

    seed_dir = Path(data_dir) / "seed_sessions"
    seed_dir.mkdir(parents=True, exist_ok=True)
    now_ms = int(dt.datetime.now(tz=dt.timezone.utc).timestamp() * 1000)
    added = 0

    for spec in _SEED_SPECS:
        start_ms = now_ms - (spec["days_ago"] * 86_400_000)
        cache_path = seed_dir / spec["filename"]
        raw = _load_or_generate_hks(
            cache_path,
            session_id=spec["session_id"],
            start_utc_ms=start_ms,
            rink_preset=spec["rink_preset"],
            duration_s=spec["duration_s"],
            num_shifts=spec["num_shifts"],
            seed=spec["seed"],
        )
        processed = process_hks_bytes(
            raw,
            source="seed",
            title=spec["title"],
            notes=spec["notes"],
            uploaded_at_ms=start_ms + 300_000,
        )
        _, is_dup = store.save_session(processed)
        if not is_dup:
            added += 1

    return added
