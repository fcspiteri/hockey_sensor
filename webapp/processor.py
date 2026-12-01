"""Session decoder and 6-layer ES-EKF + RTS processor for .hks telemetry logs."""

from __future__ import annotations

import datetime as dt
import hashlib
import uuid
from typing import Any

from sim.flash_codec import GRAVITY_MPS2, decode_hks_session
from sim.fusion_pipeline import FusionConfig, run_fusion

MOVING_SPEED_THRESHOLD_MPS = 0.5

RINK_GEOMETRY_PRESETS: dict[str, dict[str, Any]] = {
    "NHL_200X85FT": {
        "preset": "NHL_200X85FT",
        "label": "NHL (200 × 85 ft)",
        "length_m": 60.96,
        "width_m": 25.908,
        "corner_radius_m": 8.5344,
        "goal_line_from_boards_m": 3.3528,
        "blue_line_from_boards_m": 22.86,
        "default_bench_gate_xy_m": [-6.0, 12.954],
    },
    "IIHF_60X30M": {
        "preset": "IIHF_60X30M",
        "label": "IIHF Olympic (60 × 30 m)",
        "length_m": 60.0,
        "width_m": 30.0,
        "corner_radius_m": 8.5,
        "goal_line_from_boards_m": 4.0,
        "blue_line_from_boards_m": 22.5,
        "default_bench_gate_xy_m": [-6.0, 15.0],
    },
    "CUSTOM": {
        "preset": "CUSTOM",
        "label": "Custom Rink (56 × 26 m)",
        "length_m": 56.0,
        "width_m": 26.0,
        "corner_radius_m": 7.5,
        "goal_line_from_boards_m": 3.5,
        "blue_line_from_boards_m": 21.0,
        "default_bench_gate_xy_m": [-5.0, 13.0],
    },
}

_RINK_SHORT_LABEL = {
    "NHL_200X85FT": "NHL",
    "IIHF_60X30M": "IIHF",
    "CUSTOM": "Rink",
}


def _compute_moving_avg_speed(points: list[dict[str, Any]]) -> float:
    on_ice = [p for p in points if p["state"] != "BENCH"]
    if not on_ice:
        return 0.0
    moving = [float(p["speed"]) for p in on_ice if float(p["speed"]) >= MOVING_SPEED_THRESHOLD_MPS]
    if moving:
        return float(sum(moving) / len(moving))
    return float(sum(float(p["speed"]) for p in on_ice) / len(on_ice))


def _default_title(recorded_at_ms: int, rink_preset: str) -> str:
    prefix = _RINK_SHORT_LABEL.get(rink_preset, "Hockey")
    if recorded_at_ms > 0:
        stamp = dt.datetime.fromtimestamp(recorded_at_ms / 1000.0, tz=dt.timezone.utc).astimezone()
        return f"{prefix} Session — {stamp.strftime('%b %d, %Y %H:%M')}"
    return f"{prefix} Session"


def _assign_shift_number(t_s: float, shifts: list[dict[str, Any]], hint_idx: int) -> tuple[int, int]:
    idx = hint_idx
    n = len(shifts)
    while idx < n and t_s > float(shifts[idx]["end_s"]):
        idx += 1
    if idx < n and float(shifts[idx]["start_s"]) <= t_s <= float(shifts[idx]["end_s"]):
        return int(shifts[idx]["shift_id"]), idx
    return 0, idx


def process_hks_bytes(
    raw_bytes: bytes,
    *,
    source: str = "ble",
    title: str | None = None,
    notes: str = "",
    uploaded_at_ms: int | None = None,
) -> dict[str, Any]:
    """Decode raw .hks binary telemetry, run ES-EKF+RTS fusion, and prepare storage record."""
    if not raw_bytes:
        raise ValueError("Empty .hks payload")

    raw = bytes(raw_bytes)
    file_sha256 = hashlib.sha256(raw).hexdigest()
    decoded = decode_hks_session(raw, require_footer=True, verify_so3=True)

    output_hz = 10
    report = run_fusion(
        decoded,
        fusion_config=FusionConfig(ekf_hz=50, output_hz=output_hz),
    )

    hdr = decoded.header
    summary = report["session_summary"]
    raw_shifts = report["shifts"]
    raw_traj = report["trajectory"]

    now_ms = int(dt.datetime.now(tz=dt.timezone.utc).timestamp() * 1000)
    recorded_at_ms = int(hdr.start_utc_ms) if int(hdr.start_utc_ms) > 0 else now_ms
    upload_ms = int(uploaded_at_ms) if uploaded_at_ms is not None else now_ms

    clean_title = (title or "").strip() or _default_title(recorded_at_ms, hdr.rink_preset)

    # Group trajectory points by shift and compute moving averages
    shift_points: dict[int, list[dict[str, Any]]] = {int(s["shift_id"]): [] for s in raw_shifts}
    compact_points: list[list[Any]] = []
    shift_hint = 0
    for pt in raw_traj:
        t_val = float(pt["t"])
        shift_num, shift_hint = _assign_shift_number(t_val, raw_shifts, shift_hint)
        if shift_num > 0:
            shift_points[shift_num].append(pt)
        accel_g = float(pt["accel_mag"]) / GRAVITY_MPS2
        compact_points.append(
            [
                round(t_val, 3),
                round(float(pt["x"]), 3),
                round(float(pt["y"]), 3),
                round(float(pt["speed"]), 3),
                round(accel_g, 2),
                str(pt["state"]),
                shift_num,
            ]
        )

    shifts_out: list[dict[str, Any]] = []
    for s in raw_shifts:
        s_num = int(s["shift_id"])
        pts = shift_points.get(s_num, [])
        moving_avg = _compute_moving_avg_speed(pts) if pts else float(s["avg_speed_mps"])
        shifts_out.append(
            {
                "shift_number": s_num,
                "start_s": round(float(s["start_s"]), 2),
                "end_s": round(float(s["end_s"]), 2),
                "duration_s": round(float(s["duration_s"]), 2),
                "distance_m": round(float(s["distance_m"]), 2),
                "peak_speed_mps": round(float(s["peak_speed_mps"]), 3),
                "avg_speed_mps": round(float(s["avg_speed_mps"]), 3),
                "avg_speed_moving_mps": round(moving_avg, 3),
                "peak_accel_mps2": round(float(s["peak_accel_mps2"]), 2),
                "high_intensity_bouts": int(s["high_intensity_bouts"]),
            }
        )

    shift_count = len(shifts_out)
    avg_shift_len_s = (
        sum(float(s["duration_s"]) for s in shifts_out) / shift_count if shift_count > 0 else 0.0
    )
    session_moving_avg = _compute_moving_avg_speed(raw_traj)
    if session_moving_avg == 0.0 and shifts_out:
        session_moving_avg = sum(float(s["avg_speed_moving_mps"]) for s in shifts_out) / len(shifts_out)

    return {
        "id": uuid.uuid4().hex[:16],
        "session_id_hex": str(summary["session_id"]),
        "device_id": str(summary["device_id"]),
        "title": clean_title,
        "recorded_at_ms": recorded_at_ms,
        "uploaded_at_ms": upload_ms,
        "rink_preset": str(hdr.rink_preset),
        "bench_gate_x": float(hdr.bench_gate_xy_m[0]),
        "bench_gate_y": float(hdr.bench_gate_xy_m[1]),
        "total_duration_s": round(float(summary["total_duration_s"]), 2),
        "total_ice_time_s": round(float(summary["total_ice_time_s"]), 2),
        "total_distance_m": round(float(summary["total_distance_m"]), 2),
        "shift_count": shift_count,
        "avg_shift_length_s": round(avg_shift_len_s, 2),
        "max_speed_mps": round(float(summary["peak_speed_mps"]), 3),
        "avg_speed_moving_mps": round(session_moving_avg, 3),
        "peak_accel_mps2": round(float(summary["peak_accel_mps2"]), 2),
        "battery_used_pct": round(float(summary["battery_used_pct"]), 2),
        "file_sha256": file_sha256,
        "source": str(source),
        "notes": str(notes or "").strip(),
        "shifts": shifts_out,
        "sample_hz": float(output_hz),
        "trajectory_points": compact_points,
    }
