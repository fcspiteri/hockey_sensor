"""Local HTTP server for the Hockey Sensor Rev 1.0 Bring-Up & Verification App."""

from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import argparse
import base64
import json
import mimetypes
import sys
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import unquote, urlparse

from webapp.native_ble import NativeBleError, NativeBleManager, NativeBleUnavailableError

from .device_bridge import (
    RAIL_CHECKS,
    BringupSimDevice,
    BringupStateStore,
    ProtocolClient,
)
from .hks_analyzer import (
    GUIDED_TESTS,
    GUIDED_TEST_BY_ID,
    build_factory_cal_block,
    evaluate_guided_test,
)

_APP_DIR = Path(__file__).resolve().parent
_STATIC_DIR = _APP_DIR / "static"
_DEFAULT_DATA_DIR = _APP_DIR / "data"
_MAX_UPLOAD_BYTES = 32 * 1024 * 1024

mimetypes.add_type("application/javascript", ".js")
mimetypes.add_type("text/css", ".css")
mimetypes.add_type("image/svg+xml", ".svg")


class BringupContext:
    def __init__(
        self,
        *,
        data_dir: Path | str = _DEFAULT_DATA_DIR,
        static_dir: Path = _STATIC_DIR,
        native_ble: NativeBleManager | None = None,
        sim_device: BringupSimDevice | None = None,
    ) -> None:
        self.data_dir = Path(data_dir)
        self.data_dir.mkdir(parents=True, exist_ok=True)
        self.static_dir = static_dir.resolve()
        self.state_store = BringupStateStore(self.data_dir / "bringup_state.json")
        self.native_ble = native_ble or NativeBleManager()
        self.sim_device = sim_device or BringupSimDevice()

    def client_for(self, transport: str) -> ProtocolClient:
        if transport == "sim":
            return ProtocolClient(self.sim_device.exchange)
        if transport == "ble":
            if not self.native_ble.status().get("connected"):
                raise RuntimeError("Native BLE device is not connected. Scan & connect to 'hockey_sensor' first.")
            return ProtocolClient(self.native_ble.exchange)
        raise ValueError(f"Unsupported backend transport: {transport}")


def _make_handler(ctx: BringupContext) -> type[BaseHTTPRequestHandler]:
    class BringupHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            if args and len(args) >= 2 and str(args[1]).startswith(("4", "5")):
                sys.stderr.write(f"[bringup] {self.address_string()} - {format % args}\n")

        def _read_body(self, max_bytes: int = _MAX_UPLOAD_BYTES) -> bytes:
            raw_len = self.headers.get("Content-Length")
            if raw_len is None:
                return b""
            length = int(raw_len)
            if length < 0 or length > max_bytes:
                raise ValueError(f"Content-Length out of range: {length}")
            return self.rfile.read(length) if length > 0 else b""

        def _send_bytes(self, status: int, body: bytes, content_type: str, extra_headers: dict[str, str] | None = None) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            if extra_headers:
                for k, v in extra_headers.items():
                    self.send_header(k, v)
            self.end_headers()
            if body:
                self.wfile.write(body)

        def _send_json(self, status: int, payload: Any) -> None:
            raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._send_bytes(status, raw, "application/json; charset=utf-8")

        def _send_error_json(self, status: int, message: str) -> None:
            self._send_json(status, {"error": message})

        def _serve_static(self, rel_path: str) -> None:
            clean = rel_path.lstrip("/") or "index.html"
            target = (ctx.static_dir / clean).resolve()
            try:
                target.relative_to(ctx.static_dir)
            except ValueError:
                self._send_error_json(HTTPStatus.FORBIDDEN, "Forbidden path")
                return
            if target.is_dir():
                target = (target / "index.html").resolve()
            if not target.exists() or not target.is_file():
                self._send_error_json(HTTPStatus.NOT_FOUND, "Not found")
                return
            ctype, _ = mimetypes.guess_type(str(target))
            if not ctype:
                ctype = "application/octet-stream"
            if ctype.startswith(("text/", "application/javascript", "application/json", "image/svg+xml")):
                ctype = f"{ctype}; charset=utf-8"
            self._send_bytes(HTTPStatus.OK, target.read_bytes(), ctype)

        def do_GET(self) -> None:
            path = unquote(urlparse(self.path).path)

            if path == "/api/health":
                self._send_json(
                    HTTPStatus.OK,
                    {
                        "status": "ok",
                        "app": "hockey_sensor_bringup",
                        "ble": ctx.native_ble.status(),
                        "sim": ctx.sim_device.summary(),
                    },
                )
                return

            if path == "/api/catalog":
                self._send_json(
                    HTTPStatus.OK,
                    {
                        "rail_checks": list(RAIL_CHECKS),
                        "guided_tests": list(GUIDED_TESTS),
                    },
                )
                return

            if path == "/api/checklist":
                self._send_json(HTTPStatus.OK, ctx.state_store.load())
                return

            if path == "/api/report.md":
                md = ctx.state_store.render_markdown_report().encode("utf-8")
                self._send_bytes(
                    HTTPStatus.OK,
                    md,
                    "text/markdown; charset=utf-8",
                    {"Content-Disposition": 'attachment; filename="hockey_sensor_bringup_report.md"'},
                )
                return

            if path == "/api/ble/status":
                self._send_json(HTTPStatus.OK, ctx.native_ble.status())
                return

            if path == "/api/sim/status":
                self._send_json(HTTPStatus.OK, ctx.sim_device.summary())
                return

            if not path.startswith("/api/"):
                self._serve_static(path)
                return

            self._send_error_json(HTTPStatus.NOT_FOUND, "Unknown API endpoint")

        def do_POST(self) -> None:
            path = unquote(urlparse(self.path).path)
            try:
                body = self._read_body()
            except ValueError as exc:
                self._send_error_json(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, str(exc))
                return

            def parse_json() -> dict[str, Any]:
                if not body:
                    return {}
                obj = json.loads(body.decode("utf-8"))
                if not isinstance(obj, dict):
                    raise ValueError("JSON body must be an object")
                return obj

            if path == "/api/checklist":
                try:
                    updated = ctx.state_store.save(parse_json())
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, f"Invalid checklist update: {exc}")
                    return
                self._send_json(HTTPStatus.OK, updated)
                return

            if path == "/api/checklist/reset":
                self._send_json(HTTPStatus.OK, ctx.state_store.reset())
                return

            # ---- Native BLE (bleak) endpoints ----
            if path == "/api/ble/scan":
                try:
                    timeout_s = max(1.0, min(10.0, float(parse_json().get("timeout_s", 4.0))))
                    devices = ctx.native_ble.scan(timeout_s=timeout_s)
                    self._send_json(HTTPStatus.OK, {"devices": devices})
                except NativeBleUnavailableError as exc:
                    self._send_json(HTTPStatus.NOT_IMPLEMENTED, {"error": str(exc), "install_hint": "pip3 install bleak"})
                except Exception as exc:
                    self._send_error_json(HTTPStatus.INTERNAL_SERVER_ERROR, f"BLE scan failed: {exc}")
                return

            if path == "/api/ble/connect":
                try:
                    p = parse_json()
                    addr = str(p.get("address") or "").strip()
                    name = str(p.get("name") or "").strip()
                    if not addr:
                        self._send_error_json(HTTPStatus.BAD_REQUEST, "Missing Bluetooth address")
                        return
                    res = ctx.native_ble.connect(addr, name=name)
                    self._send_json(HTTPStatus.OK, res)
                except NativeBleUnavailableError as exc:
                    self._send_json(HTTPStatus.NOT_IMPLEMENTED, {"error": str(exc)})
                except NativeBleError as exc:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, str(exc))
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_GATEWAY, f"BLE connect failed: {exc}")
                return

            if path == "/api/ble/disconnect":
                ctx.native_ble.disconnect()
                self._send_json(HTTPStatus.OK, {"disconnected": True})
                return

            if path == "/api/ble/exchange":
                if not body:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, "Empty binary frame")
                    return
                try:
                    rsp = ctx.native_ble.exchange(body)
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_GATEWAY, f"BLE exchange failed: {exc}")
                    return
                self._send_bytes(HTTPStatus.OK, rsp, "application/octet-stream")
                return

            # ---- Simulator endpoints ----
            if path == "/api/sim/exchange":
                if not body:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, "Empty binary frame")
                    return
                self._send_bytes(HTTPStatus.OK, ctx.sim_device.exchange(body), "application/octet-stream")
                return

            if path == "/api/sim/state":
                try:
                    p = parse_json()
                    res = ctx.sim_device.set_state(
                        usb_only_no_batt=p.get("usb_only_no_batt"),
                        recording_state=p.get("recording_state"),
                    )
                    self._send_json(HTTPStatus.OK, res)
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, str(exc))
                return

            if path == "/api/sim/record-maneuver":
                try:
                    p = parse_json()
                    test_id = str(p.get("test_id") or "stationary_flat")
                    duration_s = max(1.5, min(20.0, float(p.get("duration_s", 5.0))))
                    fault = p.get("inject_fault") or None
                    created = ctx.sim_device.record_maneuver(test_id, duration_s=duration_s, inject_fault=fault)
                    self._send_json(HTTPStatus.CREATED, created)
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, str(exc))
                return

            # ---- High-level Device Protocol Suite & Download+Analyze ----
            if path == "/api/device/probe":
                try:
                    p = parse_json()
                    transport = str(p.get("transport") or "sim")
                    sync_time = bool(p.get("sync_time", True))
                    client = ctx.client_for(transport)
                    traces: list[dict[str, Any]] = []
                    status_obj, t_st = client.get_device_status()
                    traces.append(t_st)
                    synced_utc: int | None = None
                    if sync_time and not status_obj["recording_state"]:
                        synced_utc, t_utc = client.set_utc_time()
                        traces.append(t_utc)
                    sessions: list[dict[str, Any]] = []
                    if not status_obj["recording_state"]:
                        sessions, t_ls = client.list_sessions()
                        traces.append(t_ls)
                    self._send_json(
                        HTTPStatus.OK,
                        {
                            "transport": transport,
                            "device_status": status_obj,
                            "synced_utc_ms": synced_utc,
                            "sessions": sessions,
                            "traces": traces,
                        },
                    )
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_GATEWAY, str(exc))
                return

            if path == "/api/device/download-and-analyze":
                try:
                    p = parse_json()
                    transport = str(p.get("transport") or "sim")
                    test_id = str(p.get("test_id") or "free_inspect")
                    if test_id not in GUIDED_TEST_BY_ID:
                        self._send_error_json(HTTPStatus.BAD_REQUEST, f"Unknown test_id: {test_id}")
                        return
                    verify = bool(p.get("verify", True))
                    client = ctx.client_for(transport)
                    sid = p.get("session_id")
                    expected_size = p.get("byte_size")
                    if sid is None:
                        sessions, _ = client.list_sessions()
                        if not sessions:
                            self._send_error_json(HTTPStatus.NOT_FOUND, "No recorded sessions found on device.")
                            return
                        latest = max(sessions, key=lambda s: int(s["session_id"]))
                        sid = int(latest["session_id"])
                        expected_size = int(latest["byte_size"])
                    else:
                        sid = int(sid)
                        expected_size = int(expected_size) if expected_size is not None else None

                    dl = client.download_session(sid, expected_size=expected_size, verify=verify)
                    raw_hks: bytes = dl.pop("raw_bytes")
                    analysis = evaluate_guided_test(raw_hks, test_id=test_id)
                    # Record verdict into persistent bring-up checklist store
                    ctx.state_store.save(
                        {
                            "test_results": {
                                test_id: {
                                    "overall_passed": analysis["overall_passed"],
                                    "session_id": sid,
                                    "summary": f"{'PASS' if analysis['overall_passed'] else 'FAIL'} ({analysis['imu_summary']['sample_count']} IMU samples, {analysis['duration_s']} s)",
                                }
                            }
                        }
                    )
                    self._send_json(HTTPStatus.OK, {"download": dl, "analysis": analysis})
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_GATEWAY, str(exc))
                return

            if path == "/api/device/delete-session":
                try:
                    p = parse_json()
                    transport = str(p.get("transport") or "sim")
                    sid = int(p["session_id"])
                    force = bool(p.get("force", False))
                    client = ctx.client_for(transport)
                    freed, trace = client.delete_session(sid, force=force)
                    self._send_json(HTTPStatus.OK, {"deleted": True, "session_id": sid, "freed_bytes": freed, "trace": trace})
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_GATEWAY, str(exc))
                return

            if path == "/api/cal/build":
                try:
                    p = parse_json()
                    cal_bytes, cal_crc = build_factory_cal_block(
                        accel_bias_mps2=tuple(float(x) for x in p.get("accel_bias_mps2", [0.0, 0.0, 0.0])),
                        gyro_bias_rads=tuple(float(x) for x in p.get("gyro_bias_rads", [0.0, 0.0, 0.0])),
                        mag_hard_iron_ut=tuple(float(x) for x in p.get("mag_hard_iron_ut", [0.0, 0.0, 0.0])),
                        baseline_mag_norm_ut=float(p.get("baseline_mag_norm_ut", 51.2)),
                        baseline_mag_dip_deg=float(p.get("baseline_mag_dip_deg", 66.4)),
                    )
                    self._send_json(
                        HTTPStatus.OK,
                        {
                            "cal_block_b64": base64.b64encode(cal_bytes).decode("ascii"),
                            "cal_crc32": f"0x{cal_crc:08X}",
                            "cal_crc32_int": cal_crc,
                            "byte_size": len(cal_bytes),
                        },
                    )
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, f"Invalid calibration parameters: {exc}")
                return

            if path == "/api/device/set-factory-cal":
                try:
                    p = parse_json()
                    transport = str(p.get("transport") or "sim")
                    if p.get("cal_block_b64"):
                        cal_bytes = base64.b64decode(str(p["cal_block_b64"]), validate=True)
                    else:
                        cal_bytes, _ = build_factory_cal_block(
                            accel_bias_mps2=tuple(float(x) for x in p.get("accel_bias_mps2", [0.0, 0.0, 0.0])),
                            gyro_bias_rads=tuple(float(x) for x in p.get("gyro_bias_rads", [0.0, 0.0, 0.0])),
                            mag_hard_iron_ut=tuple(float(x) for x in p.get("mag_hard_iron_ut", [0.0, 0.0, 0.0])),
                            baseline_mag_norm_ut=float(p.get("baseline_mag_norm_ut", 51.2)),
                            baseline_mag_dip_deg=float(p.get("baseline_mag_dip_deg", 66.4)),
                        )
                    client = ctx.client_for(transport)
                    cal_crc, trace = client.set_factory_cal(cal_bytes)
                    self._send_json(
                        HTTPStatus.OK,
                        {
                            "written": True,
                            "cal_crc32": f"0x{cal_crc:08X}",
                            "cal_crc32_int": cal_crc,
                            "trace": trace,
                        },
                    )
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_GATEWAY, str(exc))
                return

            # ---- Direct .hks Analysis (Web Bluetooth, Web Serial, or local file upload) ----
            if path == "/api/analyze":
                ctype = (self.headers.get("Content-Type") or "").lower()
                try:
                    if "application/json" in ctype:
                        p = parse_json()
                        raw_hks = base64.b64decode(str(p.get("hks_b64") or ""), validate=True)
                        test_id = str(p.get("test_id") or "free_inspect")
                    else:
                        raw_hks = body
                        test_id = str(self.headers.get("X-Test-Id") or "free_inspect")
                    if not raw_hks:
                        self._send_error_json(HTTPStatus.BAD_REQUEST, "Empty .hks payload")
                        return
                    analysis = evaluate_guided_test(raw_hks, test_id=test_id)
                    ctx.state_store.save(
                        {
                            "test_results": {
                                test_id: {
                                    "overall_passed": analysis["overall_passed"],
                                    "session_id": analysis["header"]["session_id"] if analysis.get("header") else None,
                                    "summary": f"{'PASS' if analysis['overall_passed'] else 'FAIL'} ({analysis['imu_summary']['sample_count']} IMU samples, {analysis['duration_s']} s)",
                                }
                            }
                        }
                    )
                    self._send_json(HTTPStatus.OK, {"analysis": analysis})
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, f"Analysis failed: {exc}")
                return

            self._send_error_json(HTTPStatus.NOT_FOUND, "Unknown API endpoint")

    return BringupHandler


def create_server(
    host: str = "127.0.0.1",
    port: int = 8010,
    *,
    data_dir: Path | str = _DEFAULT_DATA_DIR,
) -> tuple[ThreadingHTTPServer, BringupContext]:
    ctx = BringupContext(data_dir=data_dir)
    server = ThreadingHTTPServer((host, port), _make_handler(ctx))
    server.daemon_threads = True
    return server, ctx


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Hockey Sensor Rev 1.0 Bring-Up & Verification App")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8010, help="Bind port (default: 8010)")
    parser.add_argument("--data-dir", default=str(_DEFAULT_DATA_DIR), help="Directory for bring-up state JSON")
    parser.add_argument("--open", action="store_true", help="Open the app automatically in default browser")
    args = parser.parse_args(argv)

    server, ctx = create_server(args.host, args.port, data_dir=args.data_dir)
    actual_port = server.server_address[1]
    url = f"http://localhost:{actual_port}"
    print(f"Hockey Sensor Rev 1.0 Bring-Up App running at {url}")
    print(f"  Native BLE (bleak): {'AVAILABLE' if ctx.native_ble.available else 'not installed (pip3 install bleak)'}")
    print("  Supports: Native BLE (bleak), Chrome/Edge Web Bluetooth, Web Serial (USB CDC-ACM), and Rev 1.0 Simulator")
    if args.open:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down Bring-Up App...")
    finally:
        ctx.native_ble.disconnect()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
