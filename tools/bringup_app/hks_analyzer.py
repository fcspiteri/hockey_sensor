"""Binary .hks session decoder, integrity auditor, guided physical motion evaluator,
and synthetic Rev 1.0 test-session generator.

Matches Rev 1.0 firmware constants in firmware/include/hks_contract.h:
  - U3 LSM6DSOXTR: 208 Hz, +/-16 g (9.80665 / 2048 m/s^2/LSB), +/-2000 dps (70 mdps/LSB)
  - U5 MMC5603NJ:  50 Hz, +/-30 G 20-bit centered [-524288, +524287] @ 100/16384 uT/LSB
  - U6 LPS22HHTR:  25 Hz, pressure stored as Pa*64 (1/64 Pa/LSB), temp 0.01 C/LSB
  - U2 NPM1300:    1 Hz PMIC telemetry; tolerates USB-only bring-up (vbatt_mv=0, FG_VALID=0)
"""

from __future__ import annotations

import hashlib
import math
import struct
import time
import zlib
from dataclasses import dataclass
from typing import Any

import numpy as np

# Wire format constants (identical to firmware/include/hks_contract.h)
FRAME_SYNC = 0xAA55
FRAME_HDR_STRUCT = struct.Struct("<HBBHHQI")  # 20 B
CRC_STRUCT = struct.Struct("<I")  # 4 B
FRAME_OVERHEAD = FRAME_HDR_STRUCT.size + CRC_STRUCT.size  # 24 B

SESSION_HDR_STRUCT = struct.Struct("<4sHHIIQQQHHHHffffBBHffI")  # 80 B
IMU_BATCH_HDR_STRUCT = struct.Struct("<HHhH")  # 8 B
IMU_SAMPLE_STRUCT = struct.Struct("<hhhhhh")  # 12 B
HIGH_G_BATCH_HDR_STRUCT = struct.Struct("<HHBBH")  # 8 B
HIGH_G_SAMPLE_STRUCT = struct.Struct("<hhh")  # 6 B
AUX_ENV_STRUCT = struct.Struct("<iiiIhHhHHH")  # 28 B
EVENT_MARKER_STRUCT = struct.Struct("<HHfQ")  # 16 B
CAL_BLOCK_BODY_STRUCT = struct.Struct("<HHQ9f9f3f9f3f9f9f3f3f9fff")  # 284 B
CAL_BLOCK_STRUCT = struct.Struct("<HHQ9f9f3f9f3f9f9f3f3f9fffI")  # 288 B
SESSION_FOOTER_STRUCT = struct.Struct("<QIIIIIIQ32s")  # 72 B
SESSION_FOOTER_FRAME_BYTES = FRAME_OVERHEAD + SESSION_FOOTER_STRUCT.size  # 96 B

MSG_SESSION_HEADER = 0x01
MSG_IMU_BATCH = 0x02
MSG_HIGH_G_BATCH = 0x03
MSG_AUX_ENV = 0x04
MSG_EVENT_MARKER = 0x05
MSG_CALIBRATION_BLOCK = 0x06
MSG_SESSION_FOOTER = 0x07

GRAVITY_MPS2 = 9.80665
ACCEL_SCALE_MPS2_PER_LSB = GRAVITY_MPS2 / 2048.0
GYRO_SCALE_RADS_PER_LSB = 0.070 * (math.pi / 180.0)
GYRO_SCALE_DPS_PER_LSB = 0.070
MAG_SCALE_UT_PER_LSB = 100.0 / 16384.0
PRESSURE_PA_PER_LSB = 1.0 / 64.0

MAG_RAW_MIN = -524288
MAG_RAW_MAX = 524287

AUX_MAG_FRESH = 1 << 0
AUX_BARO_FRESH = 1 << 1
AUX_PMIC_FRESH = 1 << 2
AUX_MAG_SET_RESET = 1 << 3

PMIC_FLAG_NAMES: tuple[tuple[int, str], ...] = (
    (1 << 0, "VBUS_PRESENT"),
    (1 << 1, "CHARGING"),
    (1 << 2, "CHARGE_DONE"),
    (1 << 3, "NTC_FAULT"),
    (1 << 4, "LOW_BATT"),
    (1 << 5, "THERM_WARN"),
    (1 << 6, "FG_VALID"),
    (1 << 7, "I2C_ERR"),
)

END_REASON_NAMES: dict[int, str] = {
    0: "BUTTON_STOP",
    1: "USB_DOCK",
    2: "LOW_BATT",
    3: "FLASH_FULL",
    4: "WATCHDOG_RECOVER",
}

EVENT_CODE_NAMES: dict[int, str] = {
    1: "SESSION_START",
    2: "BUTTON_MARK",
    3: "IMPACT_SPIKE",
    4: "SHIFT_HINT_ON",
    5: "SHIFT_HINT_OFF",
    6: "LOW_BATT",
    7: "BOARD_COLLISION",
    8: "SESSION_END",
}

CANONICAL_R_BS: tuple[float, ...] = (0.0, 0.0, 1.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0)
IDENTITY_3X3: tuple[float, ...] = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)


def crc32_ieee(data: bytes | bytearray | memoryview) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def decode_pmic_flags(pmic_status: int) -> list[str]:
    return [name for mask, name in PMIC_FLAG_NAMES if (pmic_status & mask) != 0]


# ---------------------------------------------------------------------------
# Guided Motion Test Catalog
# ---------------------------------------------------------------------------

GUIDED_TESTS: tuple[dict[str, Any], ...] = (
    {
        "id": "stationary_flat",
        "order": 1,
        "title": "Flat & Stationary Baseline (+Z_S Up)",
        "duration_hint": "4–5 seconds",
        "axes_tested": "Accel +Z, Gyro zero-rate, Mag |B|, Baro P/T",
        "instruction": (
            "Place the Rev 1.0 PCB flat on a stable non-metallic surface with the component "
            "side (+Z_S ⊙ OUT) facing UP. Press SW1 (LED turns Green), leave the board "
            "completely untouched for 4–5 seconds, then press SW1 again (LED returns to Amber)."
        ),
        "expected": (
            "Accel ≈ [0, 0, +9.81] m/s² (|a| ≈ 9.81), Gyro mean |ω| < 8 dps & std < 3 dps, "
            "MMC5603NJ |B| ∈ [15, 90] µT, LPS22HHTR P ∈ [800, 1100] hPa, ODR ≈ 208 Hz."
        ),
    },
    {
        "id": "orient_x_up",
        "order": 2,
        "title": "Stand Upright (+X_S ↑ TOP Facing Ceiling)",
        "duration_hint": "3–4 seconds",
        "axes_tested": "Accel +X_S polarity & scale",
        "instruction": (
            "Hold or prop the board vertically so the top chip-antenna edge (+X_S ↑ TOP) "
            "points straight UP toward the ceiling. Press SW1 (Green), hold steady for "
            "3–4 seconds, then press SW1 again (Amber)."
        ),
        "expected": "Accel X ≈ +9.81 m/s² (> +7.8 m/s²); |Accel Y| and |Accel Z| < 2.8 m/s².",
    },
    {
        "id": "orient_y_up",
        "order": 3,
        "title": "Side Edge Up (+Y_S ← Facing Ceiling)",
        "duration_hint": "3–4 seconds",
        "axes_tested": "Accel +Y_S polarity & scale",
        "instruction": (
            "Hold or prop the board vertically on its right edge (SW1 side down) so the +Y_S "
            "arrow (+Y_S ←, left edge) points straight UP toward the ceiling. Press SW1 (Green), "
            "hold steady for 3–4 seconds, then press SW1 again (Amber)."
        ),
        "expected": "Accel Y ≈ +9.81 m/s² (> +7.8 m/s²); |Accel X| and |Accel Z| < 2.8 m/s².",
    },
    {
        "id": "orient_z_down",
        "order": 4,
        "title": "Flip Face-Down (-Z_S Facing Ceiling)",
        "duration_hint": "3–4 seconds",
        "axes_tested": "Accel -Z_S symmetry & negative sign",
        "instruction": (
            "Place the board upside-down with the component side (+Z_S) facing DOWN toward "
            "the desk. Press SW1 (Green), keep still for 3–4 seconds, then press SW1 again (Amber)."
        ),
        "expected": "Accel Z ≈ -9.81 m/s² (< -7.8 m/s²); |Accel X| and |Accel Y| < 2.8 m/s².",
    },
    {
        "id": "gyro_spin_z",
        "order": 5,
        "title": "Controlled Yaw Rotation (±Z_S Spin)",
        "duration_hint": "5–6 seconds",
        "axes_tested": "Gyro Z_S right-hand polarity & cross-axis isolation",
        "instruction": (
            "Keep the board flat (+Z_S UP). Press SW1 (Green), smoothly rotate the board "
            "counter-clockwise by ~180° (+ω_z), pause 0.5 s, rotate clockwise back ~180° (-ω_z), "
            "then press SW1 again (Amber)."
        ),
        "expected": (
            "Peak +ω_z > +45 dps AND peak -ω_z < -45 dps; Z-axis peak exceeds X/Y cross-axis "
            "by > 1.8×; integrated yaw excursion ≥ 60°."
        ),
    },
    {
        "id": "mag_sweep_360",
        "order": 6,
        "title": "Magnetometer 360° Flat Sweep",
        "duration_hint": "6–8 seconds",
        "axes_tested": "MMC5603NJ X/Y responsiveness, heading sweep & |B| stability",
        "instruction": (
            "Hold the board away from laptop magnets/steel. Press SW1 (Green), slowly rotate "
            "the board a full 360° flat in the horizontal plane (or a slow figure-8) over "
            "6–8 seconds, then press SW1 again (Amber)."
        ),
        "expected": (
            "MMC5603NJ X and Y peak-to-peak swing ≥ 15 µT, heading sweep ≥ 240°, "
            "mean |B| ∈ [15, 110] µT, SET/RESET active."
        ),
    },
    {
        "id": "free_inspect",
        "order": 7,
        "title": "General Upload & Binary Integrity Audit",
        "duration_hint": "Any recording",
        "axes_tested": "CRC32, SHA-256, header/footer framing, all sensor ranges",
        "instruction": (
            "Download any recorded session (or upload a .hks file) to verify full binary framing, "
            "CRC32-IEEE, SHA-256 footer digest, sample counts, and sensor health without requiring "
            "a specific motion pattern."
        ),
        "expected": "0 bad CRCs, valid pre-footer SHA-256, valid HKS1 header & footer, non-empty IMU & AUX.",
    },
)

GUIDED_TEST_BY_ID: dict[str, dict[str, Any]] = {t["id"]: t for t in GUIDED_TESTS}


# ---------------------------------------------------------------------------
# Binary .hks Decoder & Integrity Checker
# ---------------------------------------------------------------------------


@dataclass
class CheckResult:
    name: str
    passed: bool
    measured: str
    expected: str
    detail: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "passed": self.passed,
            "measured": self.measured,
            "expected": self.expected,
            "detail": self.detail,
        }


def _downsample_series(times_s: np.ndarray, values: np.ndarray, max_points: int = 240) -> tuple[list[float], list[list[float]]]:
    n = len(times_s)
    if n == 0:
        return [], []
    if n <= max_points:
        idx = np.arange(n)
    else:
        idx = np.linspace(0, n - 1, max_points).astype(int)
    t_out = [round(float(times_s[i]), 3) for i in idx]
    if values.ndim == 1:
        v_out = [[round(float(values[i]), 3)] for i in idx]
    else:
        v_out = [[round(float(values[i, c]), 3) for c in range(values.shape[1])] for i in idx]
    return t_out, v_out


def decode_and_audit_hks(raw: bytes) -> dict[str, Any]:
    """Parse a raw .hks binary session without crashing on USB-only bring-up edge cases."""
    total_len = len(raw)
    whole_crc32 = crc32_ieee(raw)
    whole_sha256 = hashlib.sha256(raw).hexdigest()

    integrity_checks: list[CheckResult] = []
    frame_counts: dict[str, int] = {
        "session_header": 0,
        "imu_batch": 0,
        "high_g_batch": 0,
        "aux_env": 0,
        "event_marker": 0,
        "calibration_block": 0,
        "session_footer": 0,
        "unknown": 0,
    }
    bad_crc_frames = 0
    bad_sync_offset: int | None = None
    truncated = False

    header_info: dict[str, Any] | None = None
    cal_info: dict[str, Any] | None = None
    footer_info: dict[str, Any] | None = None
    footer_offset: int | None = None
    events: list[dict[str, Any]] = []

    imu_t_us: list[float] = []
    imu_acc_raw: list[tuple[int, int, int]] = []
    imu_gyr_raw: list[tuple[int, int, int]] = []
    imu_temps_c: list[float] = []

    aux_t_us: list[int] = []
    aux_mag_raw: list[tuple[int, int, int]] = []
    aux_mag_fresh: list[bool] = []
    aux_mag_sr: list[bool] = []
    aux_pressure_pa: list[float] = []
    aux_baro_fresh: list[bool] = []
    aux_baro_temp_c: list[float] = []
    aux_vbatt_mv: list[int] = []
    aux_batt_temp_c: list[float] = []
    aux_soc_pct: list[float] = []
    aux_pmic_status: list[int] = []
    aux_pmic_fresh: list[bool] = []

    pos = 0
    while pos < total_len:
        if pos + FRAME_OVERHEAD > total_len:
            truncated = True
            break
        sync, msg_type, flags, payload_len, seq, ts_us, _reserved = FRAME_HDR_STRUCT.unpack_from(raw, pos)
        if sync != FRAME_SYNC:
            bad_sync_offset = pos
            break
        frame_len = FRAME_OVERHEAD + payload_len
        if pos + frame_len > total_len:
            truncated = True
            break

        expected_crc = crc32_ieee(memoryview(raw)[pos : pos + FRAME_HDR_STRUCT.size + payload_len])
        (actual_crc,) = CRC_STRUCT.unpack_from(raw, pos + FRAME_HDR_STRUCT.size + payload_len)
        if expected_crc != actual_crc:
            bad_crc_frames += 1

        payload = memoryview(raw)[pos + FRAME_HDR_STRUCT.size : pos + FRAME_HDR_STRUCT.size + payload_len]

        if msg_type == MSG_SESSION_HEADER and payload_len == SESSION_HDR_STRUCT.size:
            frame_counts["session_header"] += 1
            (
                magic,
                fmt_ver,
                hw_rev,
                fw_ver,
                cal_crc,
                session_id,
                start_utc_ms,
                device_id,
                imu_odr,
                hg_odr,
                mag_odr,
                baro_odr,
                accel_scale,
                gyro_scale,
                hg_scale,
                mag_scale,
                rink_preset,
                mount_loc,
                player_h,
                bg_x,
                bg_y,
                _rsv,
            ) = SESSION_HDR_STRUCT.unpack(payload)
            header_info = {
                "magic": magic.decode("ascii", errors="replace"),
                "format_version": fmt_ver,
                "hw_rev": f"0x{hw_rev:04X}",
                "hw_rev_int": hw_rev,
                "fw_version": f"0x{fw_ver:08X}",
                "fw_version_int": fw_ver,
                "cal_crc32": f"0x{cal_crc:08X}",
                "session_id": session_id,
                "session_id_hex": f"{session_id:016x}",
                "start_utc_ms": start_utc_ms,
                "device_id_hex": f"{device_id:016x}",
                "imu_odr_hz": imu_odr,
                "high_g_odr_hz": hg_odr,
                "mag_odr_hz": mag_odr,
                "baro_odr_hz": baro_odr,
                "accel_scale_mps2_per_lsb": accel_scale,
                "gyro_scale_rads_per_lsb": gyro_scale,
                "mag_scale_ut_per_lsb": mag_scale,
                "rink_preset": rink_preset,
                "mount_location": mount_loc,
                "player_height_cm": player_h,
                "frame_flags": flags,
            }

        elif msg_type == MSG_CALIBRATION_BLOCK and payload_len == CAL_BLOCK_STRUCT.size:
            frame_counts["calibration_block"] += 1
            unpacked = CAL_BLOCK_STRUCT.unpack(payload)
            cal_crc_expected = crc32_ieee(payload[:284])
            cal_crc_actual = unpacked[-1]
            cal_info = {
                "cal_version": unpacked[0],
                "flags": unpacked[1],
                "cal_utc_ms": unpacked[2],
                "accel_bias_mps2": [round(float(x), 5) for x in unpacked[21:24]],
                "gyro_bias_rads": [round(float(x), 5) for x in unpacked[33:36]],
                "mag_hard_iron_ut": [round(float(x), 4) for x in unpacked[57:60]],
                "baseline_mag_norm_ut": round(float(unpacked[69]), 2),
                "baseline_mag_dip_deg": round(float(unpacked[70]), 2),
                "cal_crc32_ok": cal_crc_expected == cal_crc_actual,
                "cal_crc32": f"0x{cal_crc_actual:08X}",
            }

        elif msg_type == MSG_IMU_BATCH and payload_len >= IMU_BATCH_HDR_STRUCT.size:
            frame_counts["imu_batch"] += 1
            sample_count, odr_hz, temp_x100, _rsv = IMU_BATCH_HDR_STRUCT.unpack_from(payload, 0)
            imu_temps_c.append(temp_x100 / 100.0)
            dt_us = (1_000_000.0 / odr_hz) if odr_hz > 0 else (1_000_000.0 / 208.0)
            avail = (payload_len - IMU_BATCH_HDR_STRUCT.size) // IMU_SAMPLE_STRUCT.size
            cnt = min(sample_count, avail)
            off = IMU_BATCH_HDR_STRUCT.size
            for k in range(cnt):
                ax, ay, az, gx, gy, gz = IMU_SAMPLE_STRUCT.unpack_from(payload, off)
                off += IMU_SAMPLE_STRUCT.size
                imu_t_us.append(float(ts_us) + k * dt_us)
                imu_acc_raw.append((ax, ay, az))
                imu_gyr_raw.append((gx, gy, gz))

        elif msg_type == MSG_HIGH_G_BATCH:
            frame_counts["high_g_batch"] += 1

        elif msg_type == MSG_AUX_ENV and payload_len == AUX_ENV_STRUCT.size:
            frame_counts["aux_env"] += 1
            mx, my, mz, p_x64, b_temp, vbatt, batt_temp, soc, pmic_st, val_flags = AUX_ENV_STRUCT.unpack(payload)
            aux_t_us.append(ts_us)
            aux_mag_raw.append((mx, my, mz))
            aux_mag_fresh.append(bool(val_flags & AUX_MAG_FRESH))
            aux_mag_sr.append(bool(val_flags & AUX_MAG_SET_RESET))
            aux_pressure_pa.append(p_x64 * PRESSURE_PA_PER_LSB)
            aux_baro_fresh.append(bool(val_flags & AUX_BARO_FRESH))
            aux_baro_temp_c.append(b_temp / 100.0)
            aux_vbatt_mv.append(vbatt)
            aux_batt_temp_c.append(batt_temp / 100.0)
            aux_soc_pct.append(soc / 10.0)
            aux_pmic_status.append(pmic_st)
            aux_pmic_fresh.append(bool(val_flags & AUX_PMIC_FRESH))

        elif msg_type == MSG_EVENT_MARKER and payload_len == EVENT_MARKER_STRUCT.size:
            frame_counts["event_marker"] += 1
            ev_code, sev, val_f32, detail_u64 = EVENT_MARKER_STRUCT.unpack(payload)
            events.append(
                {
                    "timestamp_us": ts_us,
                    "event_code": ev_code,
                    "event_name": EVENT_CODE_NAMES.get(ev_code, f"EVENT_{ev_code}"),
                    "severity": sev,
                    "value": round(float(val_f32), 4),
                    "detail_u64": detail_u64,
                }
            )

        elif msg_type == MSG_SESSION_FOOTER and payload_len == SESSION_FOOTER_STRUCT.size:
            frame_counts["session_footer"] += 1
            footer_offset = pos
            (
                end_utc_ms,
                tot_imu,
                drop_imu,
                tot_hg,
                drop_hg,
                tot_aux,
                end_reason,
                tot_bytes,
                pre_sha,
            ) = SESSION_FOOTER_STRUCT.unpack(payload)
            computed_pre_sha = hashlib.sha256(memoryview(raw)[:pos]).digest()
            footer_info = {
                "end_utc_ms": end_utc_ms,
                "total_imu_samples": tot_imu,
                "dropped_imu_samples": drop_imu,
                "total_high_g_samples": tot_hg,
                "dropped_high_g_samples": drop_hg,
                "total_aux_samples": tot_aux,
                "end_reason": END_REASON_NAMES.get(end_reason, f"CODE_{end_reason}"),
                "total_bytes": tot_bytes,
                "pre_footer_sha256_ok": computed_pre_sha == pre_sha,
                "pre_footer_sha256": pre_sha.hex(),
            }
        else:
            frame_counts["unknown"] += 1

        pos += frame_len

    # Build binary integrity checks
    integrity_checks.append(
        CheckResult(
            name="Frame Sync & Alignment",
            passed=(bad_sync_offset is None and not truncated and total_len >= SESSION_FOOTER_FRAME_BYTES),
            measured="Clean stream" if (bad_sync_offset is None and not truncated) else f"Error at byte {bad_sync_offset or pos}",
            expected="All frames 0xAA55 aligned, zero truncation",
        )
    )
    integrity_checks.append(
        CheckResult(
            name="Per-Frame CRC32-IEEE",
            passed=(bad_crc_frames == 0),
            measured=f"{bad_crc_frames} bad CRC frame(s)",
            expected="0 bad CRC frames",
        )
    )
    integrity_checks.append(
        CheckResult(
            name="Session Header (0x01) & Magic",
            passed=(header_info is not None and header_info["magic"] == "HKS1" and header_info["format_version"] == 1),
            measured=(
                f"{header_info['magic']} v{header_info['format_version']} hw={header_info['hw_rev']} fw={header_info['fw_version']}"
                if header_info
                else "Missing"
            ),
            expected="HKS1 v1 (hw_rev=0x0100)",
        )
    )
    integrity_checks.append(
        CheckResult(
            name="Calibration Block (0x06) CRC32",
            passed=(cal_info is not None and cal_info["cal_crc32_ok"]),
            measured=(f"CRC OK ({cal_info['cal_crc32']})" if cal_info and cal_info["cal_crc32_ok"] else "Missing or CRC mismatch"),
            expected="Present with valid CRC32",
        )
    )
    integrity_checks.append(
        CheckResult(
            name="Session Footer (0x07) & Pre-Footer SHA-256",
            passed=(
                footer_info is not None
                and footer_info["pre_footer_sha256_ok"]
                and footer_info["total_bytes"] == total_len
                and footer_offset == total_len - SESSION_FOOTER_FRAME_BYTES
            ),
            measured=(
                f"SHA-256 {'OK' if footer_info['pre_footer_sha256_ok'] else 'MISMATCH'}, "
                f"total_bytes={footer_info['total_bytes']} (actual {total_len})"
                if footer_info
                else "Missing footer"
            ),
            expected="Present at EOF with matching SHA-256 & byte size",
        )
    )

    # Convert sensor arrays to SI units using header scales (fallback to Rev 1.0 defaults)
    accel_scale = header_info["accel_scale_mps2_per_lsb"] if header_info and header_info["accel_scale_mps2_per_lsb"] > 0 else ACCEL_SCALE_MPS2_PER_LSB
    gyro_scale_rads = header_info["gyro_scale_rads_per_lsb"] if header_info and header_info["gyro_scale_rads_per_lsb"] > 0 else GYRO_SCALE_RADS_PER_LSB
    gyro_scale_dps = gyro_scale_rads * (180.0 / math.pi)
    mag_scale = header_info["mag_scale_ut_per_lsb"] if header_info and header_info["mag_scale_ut_per_lsb"] > 0 else MAG_SCALE_UT_PER_LSB

    if imu_t_us:
        t0_us = imu_t_us[0]
        imu_t_s = (np.asarray(imu_t_us, dtype=np.float64) - t0_us) * 1e-6
        acc_mps2 = np.asarray(imu_acc_raw, dtype=np.float64) * accel_scale
        gyr_dps = np.asarray(imu_gyr_raw, dtype=np.float64) * gyro_scale_dps
    else:
        t0_us = float(aux_t_us[0]) if aux_t_us else 0.0
        imu_t_s = np.zeros((0,), dtype=np.float64)
        acc_mps2 = np.zeros((0, 3), dtype=np.float64)
        gyr_dps = np.zeros((0, 3), dtype=np.float64)

    if aux_t_us:
        aux_t_s = (np.asarray(aux_t_us, dtype=np.float64) - t0_us) * 1e-6
        mag_ut = np.asarray(aux_mag_raw, dtype=np.float64) * mag_scale
        press_hpa = np.asarray(aux_pressure_pa, dtype=np.float64) / 100.0
    else:
        aux_t_s = np.zeros((0,), dtype=np.float64)
        mag_ut = np.zeros((0, 3), dtype=np.float64)
        press_hpa = np.zeros((0,), dtype=np.float64)

    # Compute summary telemetry statistics
    duration_s = float(imu_t_s[-1] - imu_t_s[0]) if len(imu_t_s) >= 2 else (float(aux_t_s[-1] - aux_t_s[0]) if len(aux_t_s) >= 2 else 0.0)
    eff_imu_odr = (len(imu_t_s) - 1) / duration_s if (len(imu_t_s) >= 2 and duration_s > 0.05) else 0.0

    imu_summary: dict[str, Any] = {"sample_count": int(len(imu_t_s)), "effective_odr_hz": round(eff_imu_odr, 2)}
    if len(imu_t_s) > 0:
        acc_norm = np.linalg.norm(acc_mps2, axis=1)
        imu_summary.update(
            {
                "accel_mean_mps2": [round(float(x), 3) for x in np.mean(acc_mps2, axis=0)],
                "accel_std_mps2": [round(float(x), 3) for x in np.std(acc_mps2, axis=0)],
                "accel_norm_mean_mps2": round(float(np.mean(acc_norm)), 3),
                "gyro_mean_dps": [round(float(x), 3) for x in np.mean(gyr_dps, axis=0)],
                "gyro_std_dps": [round(float(x), 3) for x in np.std(gyr_dps, axis=0)],
                "gyro_min_dps": [round(float(x), 2) for x in np.min(gyr_dps, axis=0)],
                "gyro_max_dps": [round(float(x), 2) for x in np.max(gyr_dps, axis=0)],
                "temp_mean_c": round(float(np.mean(imu_temps_c)), 2) if imu_temps_c else None,
            }
        )

    mag_fresh_idx = [i for i, f in enumerate(aux_mag_fresh) if f]
    baro_fresh_idx = [i for i, f in enumerate(aux_baro_fresh) if f]
    pmic_fresh_idx = [i for i, f in enumerate(aux_pmic_fresh) if f]

    aux_summary: dict[str, Any] = {
        "frame_count": int(len(aux_t_s)),
        "mag_fresh_count": len(mag_fresh_idx),
        "baro_fresh_count": len(baro_fresh_idx),
        "pmic_fresh_count": len(pmic_fresh_idx),
        "mag_set_reset_seen": any(aux_mag_sr),
    }
    if mag_fresh_idx:
        m_sub = mag_ut[mag_fresh_idx]
        m_norm = np.linalg.norm(m_sub, axis=1)
        aux_summary.update(
            {
                "mag_mean_ut": [round(float(x), 2) for x in np.mean(m_sub, axis=0)],
                "mag_ptp_ut": [round(float(x), 2) for x in (np.max(m_sub, axis=0) - np.min(m_sub, axis=0))],
                "mag_norm_mean_ut": round(float(np.mean(m_norm)), 2),
                "mag_norm_min_ut": round(float(np.min(m_norm)), 2),
                "mag_norm_max_ut": round(float(np.max(m_norm)), 2),
            }
        )
    if baro_fresh_idx:
        p_sub = press_hpa[baro_fresh_idx]
        bt_sub = np.asarray([aux_baro_temp_c[i] for i in baro_fresh_idx], dtype=np.float64)
        aux_summary.update(
            {
                "pressure_mean_hpa": round(float(np.mean(p_sub)), 2),
                "pressure_std_hpa": round(float(np.std(p_sub)), 3),
                "baro_temp_mean_c": round(float(np.mean(bt_sub)), 2),
            }
        )
    if aux_vbatt_mv:
        last_pmic = aux_pmic_status[-1]
        aux_summary.update(
            {
                "vbatt_last_mv": int(aux_vbatt_mv[-1]),
                "soc_last_pct": round(float(aux_soc_pct[-1]), 1),
                "batt_temp_last_c": round(float(aux_batt_temp_c[-1]), 2),
                "pmic_status_hex": f"0x{last_pmic:02X}",
                "pmic_flags": decode_pmic_flags(last_pmic),
            }
        )

    # Charts (downsampled for responsive browser canvas rendering)
    acc_t_ds, acc_v_ds = _downsample_series(imu_t_s, acc_mps2)
    _, gyr_v_ds = _downsample_series(imu_t_s, gyr_dps)
    mag_t_ds, mag_v_ds = _downsample_series(aux_t_s[mag_fresh_idx] if mag_fresh_idx else np.zeros((0,)), mag_ut[mag_fresh_idx] if mag_fresh_idx else np.zeros((0, 3)))
    baro_t_ds, baro_v_ds = _downsample_series(aux_t_s[baro_fresh_idx] if baro_fresh_idx else np.zeros((0,)), press_hpa[baro_fresh_idx] if baro_fresh_idx else np.zeros((0,)))

    return {
        "byte_size": total_len,
        "whole_file_crc32": f"0x{whole_crc32:08X}",
        "whole_file_crc32_int": whole_crc32,
        "whole_file_sha256": whole_sha256,
        "duration_s": round(duration_s, 3),
        "frame_counts": frame_counts,
        "header": header_info,
        "calibration": cal_info,
        "footer": footer_info,
        "events": events,
        "integrity_checks": [c.to_dict() for c in integrity_checks],
        "integrity_passed": all(c.passed for c in integrity_checks),
        "imu_summary": imu_summary,
        "aux_summary": aux_summary,
        "charts": {
            "imu_t_s": acc_t_ds,
            "accel_mps2": acc_v_ds,
            "gyro_dps": gyr_v_ds,
            "mag_t_s": mag_t_ds,
            "mag_ut": mag_v_ds,
            "baro_t_s": baro_t_ds,
            "pressure_hpa": [row[0] for row in baro_v_ds],
        },
        # Internal numpy arrays stripped before JSON serialization by evaluate_guided_test
        "_arrays": {
            "imu_t_s": imu_t_s,
            "acc_mps2": acc_mps2,
            "gyr_dps": gyr_dps,
            "mag_ut": mag_ut[mag_fresh_idx] if mag_fresh_idx else np.zeros((0, 3)),
            "mag_sr_any": any(aux_mag_sr),
            "press_hpa": press_hpa[baro_fresh_idx] if baro_fresh_idx else np.zeros((0,)),
            "baro_temp_c": np.asarray([aux_baro_temp_c[i] for i in baro_fresh_idx], dtype=np.float64) if baro_fresh_idx else np.zeros((0,)),
        },
    }


def _angular_span_deg(angles_rad: np.ndarray) -> float:
    """Largest contiguous angular coverage (0..360 deg) spanned by a set of headings."""
    if len(angles_rad) < 3:
        return 0.0
    ang = np.sort(np.mod(np.degrees(angles_rad), 360.0))
    gaps = np.diff(ang)
    wrap_gap = (ang[0] + 360.0) - ang[-1]
    max_gap = float(max(np.max(gaps), wrap_gap))
    return max(0.0, 360.0 - max_gap)


def evaluate_guided_test(raw: bytes, test_id: str = "free_inspect") -> dict[str, Any]:
    """Decode .hks session and evaluate it against the chosen guided physical motion test."""
    if test_id not in GUIDED_TEST_BY_ID:
        raise ValueError(f"Unknown test_id: {test_id}")

    audit = decode_and_audit_hks(raw)
    arrays = audit.pop("_arrays")
    imu_t_s: np.ndarray = arrays["imu_t_s"]
    acc: np.ndarray = arrays["acc_mps2"]
    gyr: np.ndarray = arrays["gyr_dps"]
    mag: np.ndarray = arrays["mag_ut"]
    mag_sr_any: bool = arrays["mag_sr_any"]
    press_hpa: np.ndarray = arrays["press_hpa"]
    baro_temp_c: np.ndarray = arrays["baro_temp_c"]

    motion_checks: list[CheckResult] = []
    n_imu = len(imu_t_s)
    dur = float(audit["duration_s"])

    # Common sample presence check
    motion_checks.append(
        CheckResult(
            name="IMU Sample Capture",
            passed=(n_imu >= 100 and dur >= 0.8),
            measured=f"{n_imu} samples ({dur:.2f} s @ {audit['imu_summary']['effective_odr_hz']:.1f} Hz)",
            expected=">= 100 samples (>= 0.8 s recording)",
        )
    )

    if n_imu >= 20:
        # Trim 0.4 s button press/release edges on static tests if recording is long enough
        trim_mask = (imu_t_s >= 0.4) & (imu_t_s <= max(0.5, dur - 0.4)) if dur >= 1.8 else np.ones(n_imu, dtype=bool)
        if int(np.sum(trim_mask)) < 20:
            trim_mask = np.ones(n_imu, dtype=bool)
        acc_mid = acc[trim_mask]
        gyr_mid = gyr[trim_mask]
        acc_mean = np.mean(acc_mid, axis=0)
        acc_std = np.std(acc_mid, axis=0)
        acc_norm_mean = float(np.mean(np.linalg.norm(acc_mid, axis=1)))
        gyr_mean = np.mean(gyr_mid, axis=0)
        gyr_std = np.std(gyr_mid, axis=0)

        if test_id == "stationary_flat":
            motion_checks.append(
                CheckResult(
                    name="Gravity Magnitude |a|",
                    passed=(8.8 <= acc_norm_mean <= 10.8),
                    measured=f"{acc_norm_mean:.3f} m/s²",
                    expected="8.80 – 10.80 m/s² (nominal 9.81)",
                )
            )
            motion_checks.append(
                CheckResult(
                    name="Gravity Vector (+Z_S Up)",
                    passed=(8.4 <= acc_mean[2] <= 11.2 and abs(acc_mean[0]) < 2.2 and abs(acc_mean[1]) < 2.2),
                    measured=f"[{acc_mean[0]:+.2f}, {acc_mean[1]:+.2f}, {acc_mean[2]:+.2f}] m/s²",
                    expected="[0±2.2, 0±2.2, +9.81±1.4] m/s²",
                )
            )
            max_acc_std = float(np.max(acc_std))
            motion_checks.append(
                CheckResult(
                    name="Accelerometer Noise (Stationary)",
                    passed=(max_acc_std < 0.6),
                    measured=f"max std = {max_acc_std:.3f} m/s²",
                    expected="< 0.60 m/s²",
                )
            )
            max_gyr_bias = float(np.max(np.abs(gyr_mean)))
            max_gyr_std = float(np.max(gyr_std))
            motion_checks.append(
                CheckResult(
                    name="Gyroscope Zero-Rate Bias & Noise",
                    passed=(max_gyr_bias < 8.0 and max_gyr_std < 3.0),
                    measured=f"mean [{gyr_mean[0]:+.2f}, {gyr_mean[1]:+.2f}, {gyr_mean[2]:+.2f}] dps, max std {max_gyr_std:.2f} dps",
                    expected="|mean| < 8.0 dps, std < 3.0 dps",
                )
            )
            # Magnetometer & Barometer checks on stationary baseline
            if len(mag) >= 5:
                m_norm = float(np.mean(np.linalg.norm(mag, axis=1)))
                motion_checks.append(
                    CheckResult(
                        name="MMC5603NJ Earth Magnetic Field",
                        passed=(15.0 <= m_norm <= 95.0 and mag_sr_any),
                        measured=f"|B| = {m_norm:.1f} µT (SET/RESET={'ON' if mag_sr_any else 'OFF'})",
                        expected="15 – 95 µT (Earth ~25–65 µT), SET/RESET ON",
                    )
                )
            else:
                motion_checks.append(
                    CheckResult(
                        name="MMC5603NJ Earth Magnetic Field",
                        passed=False,
                        measured=f"{len(mag)} fresh mag samples",
                        expected=">= 5 fresh mag samples (check TWIM0 0x30)",
                    )
                )
            if len(press_hpa) >= 5:
                p_mean = float(np.mean(press_hpa))
                t_mean = float(np.mean(baro_temp_c))
                motion_checks.append(
                    CheckResult(
                        name="LPS22HHTR Barometric Pressure & Temp",
                        passed=(800.0 <= p_mean <= 1100.0 and 5.0 <= t_mean <= 55.0),
                        measured=f"{p_mean:.2f} hPa, {t_mean:.1f} °C",
                        expected="800 – 1100 hPa, 5 – 55 °C",
                    )
                )
            else:
                motion_checks.append(
                    CheckResult(
                        name="LPS22HHTR Barometric Pressure & Temp",
                        passed=False,
                        measured=f"{len(press_hpa)} fresh baro samples",
                        expected=">= 5 fresh baro samples (check TWIM0 0x5D)",
                    )
                )

        elif test_id in ("orient_x_up", "orient_y_up", "orient_z_down"):
            target_map = {
                "orient_x_up": (0, +1.0, "+X_S"),
                "orient_y_up": (1, +1.0, "+Y_S"),
                "orient_z_down": (2, -1.0, "-Z_S"),
            }
            axis_idx, sign, label = target_map[test_id]
            other_axes = [i for i in range(3) if i != axis_idx]
            primary_val = float(acc_mean[axis_idx])
            other_max = float(max(abs(acc_mean[other_axes[0]]), abs(acc_mean[other_axes[1]])))

            motion_checks.append(
                CheckResult(
                    name="Gravity Magnitude |a|",
                    passed=(8.8 <= acc_norm_mean <= 10.8),
                    measured=f"{acc_norm_mean:.3f} m/s²",
                    expected="8.80 – 10.80 m/s²",
                )
            )
            axis_ok = (primary_val > 7.8) if sign > 0 else (primary_val < -7.8)
            motion_checks.append(
                CheckResult(
                    name=f"Dominant Axis Alignment ({label})",
                    passed=(axis_ok and other_max < 2.8),
                    measured=f"[{acc_mean[0]:+.2f}, {acc_mean[1]:+.2f}, {acc_mean[2]:+.2f}] m/s²",
                    expected=f"{label} {'≥ +7.8' if sign > 0 else '≤ -7.8'} m/s², other axes |a| < 2.8 m/s²",
                )
            )

        elif test_id == "gyro_spin_z":
            gz = gyr[:, 2]
            gz_max = float(np.max(gz))
            gz_min = float(np.min(gz))
            gz_peak = max(abs(gz_max), abs(gz_min))
            xy_peak = float(max(np.max(np.abs(gyr[:, 0])), np.max(np.abs(gyr[:, 1]))))
            dt = np.diff(imu_t_s)
            if len(dt) > 0:
                yaw_deg = np.concatenate(([0.0], np.cumsum(0.5 * (gz[:-1] + gz[1:]) * dt)))
                yaw_excursion = float(np.max(yaw_deg) - np.min(yaw_deg))
            else:
                yaw_excursion = 0.0

            motion_checks.append(
                CheckResult(
                    name="CCW (+ω_z) & CW (-ω_z) Peak Rates",
                    passed=(gz_max > 45.0 and gz_min < -45.0),
                    measured=f"max = {gz_max:+.1f} dps, min = {gz_min:+.1f} dps",
                    expected="max > +45 dps AND min < -45 dps",
                )
            )
            motion_checks.append(
                CheckResult(
                    name="Z-Axis Dominance (Low Cross-Axis Bleed)",
                    passed=(gz_peak > 1.8 * max(xy_peak, 1.0)),
                    measured=f"peak |ω_z| = {gz_peak:.1f} dps vs max |ω_xy| = {xy_peak:.1f} dps (ratio {gz_peak / max(xy_peak, 0.1):.2f}×)",
                    expected="|ω_z| > 1.8× |ω_xy|",
                )
            )
            motion_checks.append(
                CheckResult(
                    name="Integrated Yaw Excursion",
                    passed=(yaw_excursion >= 60.0),
                    measured=f"{yaw_excursion:.1f}° peak-to-peak",
                    expected=">= 60° (nominal ~180° sweep)",
                )
            )

        elif test_id == "mag_sweep_360":
            if len(mag) >= 25:
                ptp = np.max(mag, axis=0) - np.min(mag, axis=0)
                m_norm = np.linalg.norm(mag, axis=1)
                # Center X/Y before heading span so modest desk hard-iron doesn't mask a healthy 360° circle
                mx_c = mag[:, 0] - 0.5 * (np.max(mag[:, 0]) + np.min(mag[:, 0]))
                my_c = mag[:, 1] - 0.5 * (np.max(mag[:, 1]) + np.min(mag[:, 1]))
                span_deg = _angular_span_deg(np.arctan2(my_c, mx_c))
                motion_checks.append(
                    CheckResult(
                        name="MMC5603NJ X/Y Dynamic Swing",
                        passed=(float(ptp[0]) >= 15.0 and float(ptp[1]) >= 15.0),
                        measured=f"ΔBx = {ptp[0]:.1f} µT, ΔBy = {ptp[1]:.1f} µT, ΔBz = {ptp[2]:.1f} µT",
                        expected="ΔBx >= 15 µT AND ΔBy >= 15 µT",
                    )
                )
                motion_checks.append(
                    CheckResult(
                        name="Horizontal Heading Sweep Coverage",
                        passed=(span_deg >= 240.0),
                        measured=f"{span_deg:.1f}° covered",
                        expected=">= 240° (full 360° flat spin)",
                    )
                )
                motion_checks.append(
                    CheckResult(
                        name="Field Norm Range & SET/RESET",
                        passed=(15.0 <= float(np.mean(m_norm)) <= 110.0 and mag_sr_any),
                        measured=f"mean |B| = {np.mean(m_norm):.1f} µT (min {np.min(m_norm):.1f}, max {np.max(m_norm):.1f}), SR={'ON' if mag_sr_any else 'OFF'}",
                        expected="mean |B| ∈ [15, 110] µT, SET/RESET ON",
                    )
                )
            else:
                motion_checks.append(
                    CheckResult(
                        name="MMC5603NJ Fresh Sample Count",
                        passed=False,
                        measured=f"{len(mag)} fresh mag samples",
                        expected=">= 25 fresh mag samples (>= 0.5 s @ 50 Hz)",
                    )
                )

        elif test_id == "free_inspect":
            # General plausibility checks across all active sensors
            motion_checks.append(
                CheckResult(
                    name="Accelerometer Signal Active",
                    passed=(float(np.mean(np.linalg.norm(acc, axis=1))) >= 5.0),
                    measured=f"mean |a| = {float(np.mean(np.linalg.norm(acc, axis=1))):.2f} m/s²",
                    expected=">= 5.0 m/s² (non-stuck accel)",
                )
            )
            motion_checks.append(
                CheckResult(
                    name="MMC5603NJ Magnetometer Active",
                    passed=(len(mag) > 0 and 10.0 <= float(np.mean(np.linalg.norm(mag, axis=1))) <= 250.0),
                    measured=(f"{len(mag)} samples, mean |B|={float(np.mean(np.linalg.norm(mag, axis=1))):.1f} µT" if len(mag) > 0 else "0 fresh samples"),
                    expected="Fresh samples with |B| ∈ [10, 250] µT",
                )
            )
            motion_checks.append(
                CheckResult(
                    name="LPS22HHTR Barometer Active",
                    passed=(len(press_hpa) > 0 and 750.0 <= float(np.mean(press_hpa)) <= 1120.0),
                    measured=(f"{len(press_hpa)} samples, mean P={float(np.mean(press_hpa)):.2f} hPa" if len(press_hpa) > 0 else "0 fresh samples"),
                    expected="Fresh samples with P ∈ [750, 1120] hPa",
                )
            )

    motion_passed = all(c.passed for c in motion_checks)
    overall_passed = bool(audit["integrity_passed"] and motion_passed)

    audit["test_id"] = test_id
    audit["test_meta"] = GUIDED_TEST_BY_ID[test_id]
    audit["motion_checks"] = [c.to_dict() for c in motion_checks]
    audit["motion_passed"] = motion_passed
    audit["overall_passed"] = overall_passed
    return audit


# ---------------------------------------------------------------------------
# Synthetic Rev 1.0 Binary .hks Session Generator (for Simulator & Unit Tests)
# ---------------------------------------------------------------------------


def _wrap_frame(msg_type: int, flags: int, seq: int, ts_us: int, payload: bytes) -> bytes:
    hdr = FRAME_HDR_STRUCT.pack(FRAME_SYNC, msg_type & 0xFF, flags & 0xFF, len(payload), seq & 0xFFFF, ts_us, 0)
    body = hdr + payload
    return body + CRC_STRUCT.pack(crc32_ieee(body))


def build_factory_cal_block(
    *,
    accel_bias_mps2: tuple[float, float, float] = (0.0, 0.0, 0.0),
    gyro_bias_rads: tuple[float, float, float] = (0.0, 0.0, 0.0),
    mag_hard_iron_ut: tuple[float, float, float] = (0.0, 0.0, 0.0),
    baseline_mag_norm_ut: float = 51.2,
    baseline_mag_dip_deg: float = 66.4,
    cal_utc_ms: int | None = None,
) -> tuple[bytes, int]:
    """Pack a contract-valid 288-byte 0x06 CALIBRATION_BLOCK payload with CRC32."""
    utc = int(cal_utc_ms if cal_utc_ms is not None else time.time() * 1000)
    vals = [
        *accel_bias_mps2,
        *gyro_bias_rads,
        *mag_hard_iron_ut,
        baseline_mag_norm_ut,
        baseline_mag_dip_deg,
    ]
    if any(not math.isfinite(float(v)) for v in vals):
        raise ValueError("Calibration parameters must be finite numbers")
    if not (5.0 <= float(baseline_mag_norm_ut) <= 200.0):
        raise ValueError("baseline_mag_norm_ut must be in [5.0, 200.0] uT")
    if not (-90.0 <= float(baseline_mag_dip_deg) <= 90.0):
        raise ValueError("baseline_mag_dip_deg must be in [-90.0, 90.0] deg")
    body = CAL_BLOCK_BODY_STRUCT.pack(
        1,  # cal_version
        0x000F,  # flags
        utc,
        *CANONICAL_R_BS,
        *IDENTITY_3X3,
        float(accel_bias_mps2[0]), float(accel_bias_mps2[1]), float(accel_bias_mps2[2]),
        *IDENTITY_3X3,
        float(gyro_bias_rads[0]), float(gyro_bias_rads[1]), float(gyro_bias_rads[2]),
        *CANONICAL_R_BS,
        *IDENTITY_3X3,
        0.0, 0.0, 0.0,  # high_g_bias
        float(mag_hard_iron_ut[0]), float(mag_hard_iron_ut[1]), float(mag_hard_iron_ut[2]),
        *IDENTITY_3X3,
        float(baseline_mag_norm_ut),
        float(baseline_mag_dip_deg),
    )
    crc = crc32_ieee(body)
    return body + CRC_STRUCT.pack(crc), crc


def _pack_default_cal_block(cal_utc_ms: int) -> tuple[bytes, int]:
    return build_factory_cal_block(cal_utc_ms=cal_utc_ms)


def generate_synthetic_bringup_hks(
    test_id: str = "stationary_flat",
    *,
    session_id: int | None = None,
    start_utc_ms: int | None = None,
    duration_s: float = 5.0,
    usb_only_no_batt: bool = False,
    inject_fault: str | None = None,
    cal_block_override: bytes | None = None,
    seed: int = 42,
) -> bytes:
    """Build a wire-authentic Rev 1.0 .hks binary session matching a guided physical test.

    Supported inject_fault values (for testing failure detection):
      - "inverted_z": flips accel Z sign
      - "bad_crc": corrupts one IMU batch frame CRC32
      - "dead_mag": zeroes magnetometer readings & clears MAG_FRESH
      - "wrong_axis_spin": puts gyro spin on X instead of Z
    """
    rng = np.random.default_rng(seed)
    now_ms = int(start_utc_ms if start_utc_ms is not None else time.time() * 1000)
    sid = int(session_id if session_id is not None else (now_ms * 1000 + rng.integers(1, 999)))

    imu_odr = 208
    mag_odr = 50
    baro_odr = 25
    n_imu = max(208, int(round(duration_s * imu_odr)))
    n_aux = max(50, int(round(duration_s * mag_odr)))

    t_imu = np.arange(n_imu, dtype=np.float64) / imu_odr
    t_aux = np.arange(n_aux, dtype=np.float64) / mag_odr

    # Generate realistic physical signals in Sensor Frame S
    acc = np.zeros((n_imu, 3), dtype=np.float64)
    gyr = np.zeros((n_imu, 3), dtype=np.float64)
    mag = np.zeros((n_aux, 3), dtype=np.float64)

    # Nominal Earth magnetic vector (~51.2 uT, 66.4 deg dip -> horizontal ~20.5 uT, vertical -46.9 uT)
    b_horiz = 20.5
    b_vert = -46.9

    if test_id == "orient_x_up":
        acc[:, 0] = +GRAVITY_MPS2
        mag[:, :] = np.array([b_vert, 0.0, b_horiz])
    elif test_id == "orient_y_up":
        acc[:, 1] = +GRAVITY_MPS2
        mag[:, :] = np.array([0.0, b_vert, b_horiz])
    elif test_id == "orient_z_down":
        acc[:, 2] = -GRAVITY_MPS2
        mag[:, :] = np.array([b_horiz, 0.0, -b_vert])
    elif test_id == "gyro_spin_z":
        acc[:, 2] = +GRAVITY_MPS2
        # Smooth CCW (+120 dps) from 0.8..2.3 s, then CW (-120 dps) from 2.8..4.3 s
        w_ccw = 135.0 * np.exp(-0.5 * ((t_imu - 1.5) / 0.35) ** 2)
        w_cw = -135.0 * np.exp(-0.5 * ((t_imu - 3.5) / 0.35) ** 2)
        omega_z = w_ccw + w_cw
        if inject_fault == "wrong_axis_spin":
            gyr[:, 0] = omega_z
        else:
            gyr[:, 2] = omega_z
        yaw_rad = np.cumsum(omega_z * (math.pi / 180.0)) / imu_odr
        yaw_aux = np.interp(t_aux, t_imu, yaw_rad)
        mag[:, 0] = b_horiz * np.cos(-yaw_aux)
        mag[:, 1] = b_horiz * np.sin(-yaw_aux)
        mag[:, 2] = b_vert
    elif test_id == "mag_sweep_360":
        acc[:, 2] = +GRAVITY_MPS2
        # Full 380 deg flat yaw rotation over session duration
        yaw_rate_dps = 380.0 / max(duration_s, 1.0)
        gyr[:, 2] = yaw_rate_dps
        theta = 2.0 * math.pi * (t_aux / max(duration_s, 1.0)) * 1.05
        mag[:, 0] = b_horiz * np.cos(theta) + 1.5
        mag[:, 1] = b_horiz * np.sin(theta) - 0.8
        mag[:, 2] = b_vert + 0.5 * np.sin(2.0 * theta)
    else:
        # stationary_flat or free_inspect
        acc[:, 2] = +GRAVITY_MPS2
        mag[:, :] = np.array([b_horiz * 0.85, b_horiz * 0.52, b_vert])

    if inject_fault == "inverted_z":
        acc[:, 2] *= -1.0

    # Add realistic MEMS noise & tiny residual bias
    acc += rng.normal(0.0, 0.035, size=acc.shape) + np.array([0.04, -0.03, 0.02])
    gyr += rng.normal(0.0, 0.18, size=gyr.shape) + np.array([0.35, -0.25, 0.15])
    mag += rng.normal(0.0, 0.25, size=mag.shape)

    if cal_block_override is not None and len(cal_block_override) == CAL_BLOCK_STRUCT.size:
        cal_payload = bytes(cal_block_override)
        (cal_crc,) = CRC_STRUCT.unpack_from(cal_payload, 284)
    else:
        cal_payload, cal_crc = _pack_default_cal_block(now_ms)
    base_flags = 1 << 5  # UTC_SYNCED

    hdr_payload = SESSION_HDR_STRUCT.pack(
        b"HKS1",
        1,  # format_version
        0x0100,  # hw_rev
        0x01000000,  # fw_version
        cal_crc,
        sid,
        now_ms,
        0x484B533533343001,  # device_id
        imu_odr,
        0,  # high_g_odr_hz = 0 (U4 DNP on Rev 1.0)
        mag_odr,
        baro_odr,
        ACCEL_SCALE_MPS2_PER_LSB,
        GYRO_SCALE_RADS_PER_LSB,
        0.980665,
        MAG_SCALE_UT_PER_LSB,
        0,  # NHL_200X85FT
        0,  # STERNUM_POCKET
        180,
        -6.0,
        12.954,
        0,
    )

    chunks: list[bytes] = []
    seq = 0
    t0_us = 1_000_000

    chunks.append(_wrap_frame(MSG_SESSION_HEADER, base_flags, seq, t0_us, hdr_payload))
    seq += 1
    chunks.append(_wrap_frame(MSG_CALIBRATION_BLOCK, base_flags, seq, t0_us, cal_payload))
    seq += 1
    chunks.append(_wrap_frame(MSG_EVENT_MARKER, base_flags, seq, t0_us, EVENT_MARKER_STRUCT.pack(1, 0, 0.0, sid)))
    seq += 1

    # Emit interleaved IMU batches (20 samples / batch ≈ 10 Hz) and AUX frames (50 Hz)
    batch_size = 20
    imu_idx = 0
    aux_idx = 0
    corrupted_once = False

    while imu_idx < n_imu or aux_idx < n_aux:
        if imu_idx < n_imu:
            end_i = min(n_imu, imu_idx + batch_size)
            cnt = end_i - imu_idx
            batch_ts = t0_us + int(round(t_imu[imu_idx] * 1_000_000.0))
            buf = bytearray(IMU_BATCH_HDR_STRUCT.pack(cnt, imu_odr, 2450, 0))
            for k in range(imu_idx, end_i):
                ax_q = int(np.clip(round(acc[k, 0] / ACCEL_SCALE_MPS2_PER_LSB), -32767, 32767))
                ay_q = int(np.clip(round(acc[k, 1] / ACCEL_SCALE_MPS2_PER_LSB), -32767, 32767))
                az_q = int(np.clip(round(acc[k, 2] / ACCEL_SCALE_MPS2_PER_LSB), -32767, 32767))
                gx_q = int(np.clip(round(gyr[k, 0] / GYRO_SCALE_DPS_PER_LSB), -32767, 32767))
                gy_q = int(np.clip(round(gyr[k, 1] / GYRO_SCALE_DPS_PER_LSB), -32767, 32767))
                gz_q = int(np.clip(round(gyr[k, 2] / GYRO_SCALE_DPS_PER_LSB), -32767, 32767))
                buf.extend(IMU_SAMPLE_STRUCT.pack(ax_q, ay_q, az_q, gx_q, gy_q, gz_q))
            frame = bytearray(_wrap_frame(MSG_IMU_BATCH, base_flags, seq, batch_ts, bytes(buf)))
            if inject_fault == "bad_crc" and not corrupted_once:
                frame[-1] ^= 0xFF
                corrupted_once = True
            chunks.append(bytes(frame))
            seq += 1
            imu_idx = end_i

        # Emit ~5 AUX frames per IMU batch
        target_aux = min(n_aux, int(round((imu_idx / imu_odr) * mag_odr)) if imu_idx < n_imu else n_aux)
        while aux_idx < target_aux:
            aux_ts = t0_us + int(round(t_aux[aux_idx] * 1_000_000.0))
            baro_fresh = (aux_idx % 2 == 0)
            pmic_fresh = (aux_idx % 50 == 0)
            if inject_fault == "dead_mag":
                mx_q = my_q = mz_q = 0
                val_flags = (AUX_BARO_FRESH if baro_fresh else 0) | (AUX_PMIC_FRESH if pmic_fresh else 0)
            else:
                mx_q = int(np.clip(round(mag[aux_idx, 0] / MAG_SCALE_UT_PER_LSB), MAG_RAW_MIN, MAG_RAW_MAX))
                my_q = int(np.clip(round(mag[aux_idx, 1] / MAG_SCALE_UT_PER_LSB), MAG_RAW_MIN, MAG_RAW_MAX))
                mz_q = int(np.clip(round(mag[aux_idx, 2] / MAG_SCALE_UT_PER_LSB), MAG_RAW_MIN, MAG_RAW_MAX))
                val_flags = AUX_MAG_FRESH | AUX_MAG_SET_RESET | (AUX_BARO_FRESH if baro_fresh else 0) | (AUX_PMIC_FRESH if pmic_fresh else 0)

            p_pa = 101325.0 + float(rng.normal(0.0, 2.5))
            p_x64 = int(round(p_pa * 64.0))
            if usb_only_no_batt:
                vbatt_mv, soc_x10, pmic_st, b_temp = 0, 0, (1 << 0) | (1 << 3), 2000  # VBUS_PRESENT | NTC_FAULT
            else:
                vbatt_mv, soc_x10, pmic_st, b_temp = 4020, 890, (1 << 0) | (1 << 1) | (1 << 6), 2380

            aux_pl = AUX_ENV_STRUCT.pack(mx_q, my_q, mz_q, p_x64, 2410, vbatt_mv, b_temp, soc_x10, pmic_st, val_flags)
            chunks.append(_wrap_frame(MSG_AUX_ENV, base_flags, seq, aux_ts, aux_pl))
            seq += 1
            aux_idx += 1

    end_ts_us = t0_us + int(round(duration_s * 1_000_000.0))
    chunks.append(_wrap_frame(MSG_EVENT_MARKER, base_flags, seq, end_ts_us, EVENT_MARKER_STRUCT.pack(8, 0, 0.0, 0)))
    seq += 1

    pre_footer_bytes = b"".join(chunks)
    pre_footer_sha = hashlib.sha256(pre_footer_bytes).digest()
    total_bytes = len(pre_footer_bytes) + SESSION_FOOTER_FRAME_BYTES
    end_utc_ms = now_ms + int(round(duration_s * 1000.0))

    ftr_payload = SESSION_FOOTER_STRUCT.pack(
        end_utc_ms,
        n_imu,
        0,
        0,
        0,
        n_aux,
        0,  # BUTTON_STOP
        total_bytes,
        pre_footer_sha,
    )
    footer_frame = _wrap_frame(MSG_SESSION_FOOTER, base_flags, seq, end_ts_us, ftr_payload)
    return pre_footer_bytes + footer_frame
