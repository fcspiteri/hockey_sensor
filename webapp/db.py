"""SQLite persistence layer for stored hockey sensor sessions."""

from __future__ import annotations

from contextlib import contextmanager
import json
import sqlite3
import threading
from pathlib import Path
from typing import Any, Iterator

from .processor import RINK_GEOMETRY_PRESETS

_SCHEMA_SQL = """
CREATE TABLE IF NOT EXISTS sessions (
    id TEXT PRIMARY KEY,
    session_id_hex TEXT NOT NULL,
    device_id TEXT NOT NULL,
    title TEXT NOT NULL,
    recorded_at_ms INTEGER NOT NULL,
    uploaded_at_ms INTEGER NOT NULL,
    rink_preset TEXT NOT NULL,
    bench_gate_x REAL NOT NULL,
    bench_gate_y REAL NOT NULL,
    total_duration_s REAL NOT NULL,
    total_ice_time_s REAL NOT NULL,
    total_distance_m REAL NOT NULL,
    shift_count INTEGER NOT NULL,
    avg_shift_length_s REAL NOT NULL,
    max_speed_mps REAL NOT NULL,
    avg_speed_moving_mps REAL NOT NULL,
    peak_accel_mps2 REAL NOT NULL,
    battery_used_pct REAL NOT NULL,
    file_sha256 TEXT NOT NULL UNIQUE,
    source TEXT NOT NULL,
    notes TEXT NOT NULL DEFAULT ''
);

CREATE TABLE IF NOT EXISTS shifts (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    session_id TEXT NOT NULL REFERENCES sessions(id) ON DELETE CASCADE,
    shift_number INTEGER NOT NULL,
    start_s REAL NOT NULL,
    end_s REAL NOT NULL,
    duration_s REAL NOT NULL,
    distance_m REAL NOT NULL,
    peak_speed_mps REAL NOT NULL,
    avg_speed_mps REAL NOT NULL,
    avg_speed_moving_mps REAL NOT NULL,
    peak_accel_mps2 REAL NOT NULL,
    high_intensity_bouts INTEGER NOT NULL
);

CREATE TABLE IF NOT EXISTS session_trajectories (
    session_id TEXT PRIMARY KEY REFERENCES sessions(id) ON DELETE CASCADE,
    sample_hz REAL NOT NULL,
    points_json TEXT NOT NULL
);

CREATE INDEX IF NOT EXISTS idx_sessions_recorded ON sessions(recorded_at_ms DESC, uploaded_at_ms DESC);
CREATE INDEX IF NOT EXISTS idx_shifts_session ON shifts(session_id, shift_number);
"""

_SESSION_COLUMNS = (
    "id",
    "session_id_hex",
    "device_id",
    "title",
    "recorded_at_ms",
    "uploaded_at_ms",
    "rink_preset",
    "bench_gate_x",
    "bench_gate_y",
    "total_duration_s",
    "total_ice_time_s",
    "total_distance_m",
    "shift_count",
    "avg_shift_length_s",
    "max_speed_mps",
    "avg_speed_moving_mps",
    "peak_accel_mps2",
    "battery_used_pct",
    "file_sha256",
    "source",
    "notes",
)


def _row_to_session_dict(row: sqlite3.Row) -> dict[str, Any]:
    return {k: row[k] for k in _SESSION_COLUMNS}


class SessionStore:
    """Thread-safe SQLite storage for processed hockey sessions, shifts, and trajectories."""

    def __init__(self, db_path: Path | str) -> None:
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._init_db()

    @contextmanager
    def _connect(self) -> Iterator[sqlite3.Connection]:
        conn = sqlite3.connect(str(self.db_path), timeout=30.0, check_same_thread=False)
        conn.row_factory = sqlite3.Row
        try:
            conn.execute("PRAGMA foreign_keys = ON")
            conn.execute("PRAGMA journal_mode = WAL")
            with conn:
                yield conn
        finally:
            conn.close()

    def _init_db(self) -> None:
        with self._lock, self._connect() as conn:
            conn.executescript(_SCHEMA_SQL)

    def count_sessions(self) -> int:
        with self._lock, self._connect() as conn:
            row = conn.execute("SELECT COUNT(*) AS cnt FROM sessions").fetchone()
            return int(row["cnt"]) if row else 0

    def has_sha256(self, file_sha256: str) -> str | None:
        with self._lock, self._connect() as conn:
            row = conn.execute(
                "SELECT id FROM sessions WHERE file_sha256 = ?",
                (file_sha256,),
            ).fetchone()
            return str(row["id"]) if row else None

    def list_uploaded_session_ids(self) -> set[str]:
        with self._lock, self._connect() as conn:
            rows = conn.execute("SELECT session_id_hex FROM sessions").fetchall()
            return {str(r["session_id_hex"]).lower() for r in rows}

    def save_session(self, processed: dict[str, Any]) -> tuple[dict[str, Any], bool]:
        """Persist a processed session idempotently by file_sha256. Returns (session, is_duplicate)."""
        with self._lock, self._connect() as conn:
            existing = conn.execute(
                f"SELECT {', '.join(_SESSION_COLUMNS)} FROM sessions WHERE file_sha256 = ?",
                (processed["file_sha256"],),
            ).fetchone()
            if existing is not None:
                return _row_to_session_dict(existing), True

            conn.execute(
                """
                INSERT INTO sessions (
                    id, session_id_hex, device_id, title, recorded_at_ms, uploaded_at_ms,
                    rink_preset, bench_gate_x, bench_gate_y, total_duration_s, total_ice_time_s,
                    total_distance_m, shift_count, avg_shift_length_s, max_speed_mps,
                    avg_speed_moving_mps, peak_accel_mps2, battery_used_pct, file_sha256,
                    source, notes
                ) VALUES (
                    :id, :session_id_hex, :device_id, :title, :recorded_at_ms, :uploaded_at_ms,
                    :rink_preset, :bench_gate_x, :bench_gate_y, :total_duration_s, :total_ice_time_s,
                    :total_distance_m, :shift_count, :avg_shift_length_s, :max_speed_mps,
                    :avg_speed_moving_mps, :peak_accel_mps2, :battery_used_pct, :file_sha256,
                    :source, :notes
                )
                """,
                processed,
            )

            for sh in processed["shifts"]:
                conn.execute(
                    """
                    INSERT INTO shifts (
                        session_id, shift_number, start_s, end_s, duration_s, distance_m,
                        peak_speed_mps, avg_speed_mps, avg_speed_moving_mps, peak_accel_mps2,
                        high_intensity_bouts
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        processed["id"],
                        int(sh["shift_number"]),
                        float(sh["start_s"]),
                        float(sh["end_s"]),
                        float(sh["duration_s"]),
                        float(sh["distance_m"]),
                        float(sh["peak_speed_mps"]),
                        float(sh["avg_speed_mps"]),
                        float(sh["avg_speed_moving_mps"]),
                        float(sh["peak_accel_mps2"]),
                        int(sh["high_intensity_bouts"]),
                    ),
                )

            conn.execute(
                """
                INSERT INTO session_trajectories (session_id, sample_hz, points_json)
                VALUES (?, ?, ?)
                """,
                (
                    processed["id"],
                    float(processed["sample_hz"]),
                    json.dumps(processed["trajectory_points"], separators=(",", ":")),
                ),
            )

            saved = conn.execute(
                f"SELECT {', '.join(_SESSION_COLUMNS)} FROM sessions WHERE id = ?",
                (processed["id"],),
            ).fetchone()
            assert saved is not None
            return _row_to_session_dict(saved), False

    def get_dashboard_summary(self) -> dict[str, Any]:
        """Compute aggregate metrics across all games plus ordered session list."""
        with self._lock, self._connect() as conn:
            rows = conn.execute(
                f"SELECT {', '.join(_SESSION_COLUMNS)} FROM sessions ORDER BY recorded_at_ms DESC, uploaded_at_ms DESC"
            ).fetchall()
            sessions = [_row_to_session_dict(r) for r in rows]
            game_count = len(sessions)

            shift_agg = conn.execute(
                "SELECT COUNT(*) AS cnt, COALESCE(SUM(duration_s), 0.0) AS sum_dur FROM shifts"
            ).fetchone()
            total_shifts_tbl = int(shift_agg["cnt"]) if shift_agg else 0
            sum_shift_dur_s = float(shift_agg["sum_dur"]) if shift_agg else 0.0

            if game_count == 0:
                overall = {
                    "game_count": 0,
                    "total_shifts": 0,
                    "avg_shifts_per_game": 0.0,
                    "avg_ice_time_per_game_s": 0.0,
                    "avg_shift_length_s": 0.0,
                    "avg_distance_per_game_m": 0.0,
                    "total_distance_m": 0.0,
                    "max_speed_ever_mps": 0.0,
                    "avg_speed_moving_mps": 0.0,
                }
            else:
                total_shifts = sum(int(s["shift_count"]) for s in sessions)
                total_ice_s = sum(float(s["total_ice_time_s"]) for s in sessions)
                total_dist_m = sum(float(s["total_distance_m"]) for s in sessions)
                max_speed = max(float(s["max_speed_mps"]) for s in sessions)
                avg_moving = sum(float(s["avg_speed_moving_mps"]) for s in sessions) / game_count
                avg_shift_len_s = (
                    sum_shift_dur_s / total_shifts_tbl if total_shifts_tbl > 0 else 0.0
                )

                overall = {
                    "game_count": game_count,
                    "total_shifts": total_shifts,
                    "avg_shifts_per_game": round(total_shifts / game_count, 2),
                    "avg_ice_time_per_game_s": round(total_ice_s / game_count, 2),
                    "avg_shift_length_s": round(avg_shift_len_s, 2),
                    "avg_distance_per_game_m": round(total_dist_m / game_count, 2),
                    "total_distance_m": round(total_dist_m, 2),
                    "max_speed_ever_mps": round(max_speed, 3),
                    "avg_speed_moving_mps": round(avg_moving, 3),
                }

            return {
                "overall": overall,
                "sessions": sessions,
            }

    def get_session_detail(self, session_id: str) -> dict[str, Any] | None:
        """Return full session record, rink geometry, shifts, and trajectory points."""
        with self._lock, self._connect() as conn:
            row = conn.execute(
                f"SELECT {', '.join(_SESSION_COLUMNS)} FROM sessions WHERE id = ?",
                (session_id,),
            ).fetchone()
            if row is None:
                return None

            sess = _row_to_session_dict(row)
            shift_rows = conn.execute(
                """
                SELECT shift_number, start_s, end_s, duration_s, distance_m,
                       peak_speed_mps, avg_speed_mps, avg_speed_moving_mps,
                       peak_accel_mps2, high_intensity_bouts
                FROM shifts
                WHERE session_id = ?
                ORDER BY shift_number ASC
                """,
                (session_id,),
            ).fetchall()
            shifts = [
                {
                    "shift_number": int(r["shift_number"]),
                    "start_s": float(r["start_s"]),
                    "end_s": float(r["end_s"]),
                    "duration_s": float(r["duration_s"]),
                    "distance_m": float(r["distance_m"]),
                    "peak_speed_mps": float(r["peak_speed_mps"]),
                    "avg_speed_mps": float(r["avg_speed_mps"]),
                    "avg_speed_moving_mps": float(r["avg_speed_moving_mps"]),
                    "peak_accel_mps2": float(r["peak_accel_mps2"]),
                    "high_intensity_bouts": int(r["high_intensity_bouts"]),
                }
                for r in shift_rows
            ]

            traj_row = conn.execute(
                "SELECT sample_hz, points_json FROM session_trajectories WHERE session_id = ?",
                (session_id,),
            ).fetchone()
            points = json.loads(traj_row["points_json"]) if traj_row else []
            sample_hz = float(traj_row["sample_hz"]) if traj_row else 10.0

            preset_key = sess["rink_preset"]
            rink = dict(RINK_GEOMETRY_PRESETS.get(preset_key, RINK_GEOMETRY_PRESETS["NHL_200X85FT"]))
            rink["bench_gate_xy_m"] = [sess["bench_gate_x"], sess["bench_gate_y"]]

            return {
                "session": sess,
                "rink": rink,
                "shifts": shifts,
                "sample_hz": sample_hz,
                "trajectory": points,
            }

    def update_session(
        self,
        session_id: str,
        *,
        title: str | None = None,
        notes: str | None = None,
    ) -> dict[str, Any] | None:
        with self._lock, self._connect() as conn:
            existing = conn.execute(
                f"SELECT {', '.join(_SESSION_COLUMNS)} FROM sessions WHERE id = ?",
                (session_id,),
            ).fetchone()
            if existing is None:
                return None

            new_title = existing["title"] if title is None else (title.strip() or existing["title"])
            new_notes = existing["notes"] if notes is None else notes.strip()
            conn.execute(
                "UPDATE sessions SET title = ?, notes = ? WHERE id = ?",
                (new_title, new_notes, session_id),
            )
            updated = conn.execute(
                f"SELECT {', '.join(_SESSION_COLUMNS)} FROM sessions WHERE id = ?",
                (session_id,),
            ).fetchone()
            assert updated is not None
            return _row_to_session_dict(updated)

    def delete_session(self, session_id: str) -> bool:
        with self._lock, self._connect() as conn:
            cur = conn.execute("DELETE FROM sessions WHERE id = ?", (session_id,))
            return cur.rowcount > 0
