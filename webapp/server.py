"""Locally hosted HTTP server for the Hockey Sensor web application."""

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
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import unquote, urlparse

from sim.flash_codec import CodecError

from .db import SessionStore
from .native_ble import NativeBleError, NativeBleManager, NativeBleUnavailableError
from .processor import RINK_GEOMETRY_PRESETS, process_hks_bytes
from .sim_device import SimBleDeviceManager, seed_initial_sessions_if_empty

_WEBAPP_DIR = Path(__file__).resolve().parent
_STATIC_DIR = _WEBAPP_DIR / "static"
_DEFAULT_DATA_DIR = _WEBAPP_DIR / "data"
_DEFAULT_DB_PATH = _DEFAULT_DATA_DIR / "hockey_sensor.db"
_MAX_UPLOAD_BYTES = 64 * 1024 * 1024  # 64 MiB

mimetypes.add_type("application/javascript", ".js")
mimetypes.add_type("text/css", ".css")
mimetypes.add_type("image/svg+xml", ".svg")


class AppContext:
    def __init__(
        self,
        *,
        store: SessionStore,
        sim_device: SimBleDeviceManager,
        native_ble: NativeBleManager | None = None,
        static_dir: Path = _STATIC_DIR,
    ) -> None:
        self.store = store
        self.sim_device = sim_device
        self.native_ble = native_ble or NativeBleManager()
        self.static_dir = static_dir.resolve()


def _make_handler(ctx: AppContext) -> type[BaseHTTPRequestHandler]:
    class HockeySensorHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            # Keep terminal output concise while logging API errors
            if args and len(args) >= 2 and str(args[1]).startswith(("4", "5")):
                sys.stderr.write(f"[http] {self.address_string()} - {format % args}\n")

        def _read_body(self, max_bytes: int = _MAX_UPLOAD_BYTES) -> bytes:
            raw_len = self.headers.get("Content-Length")
            if raw_len is None:
                return b""
            length = int(raw_len)
            if length < 0 or length > max_bytes:
                raise ValueError(f"Content-Length out of allowed range: {length}")
            if length == 0:
                return b""
            return self.rfile.read(length)

        def _send_bytes(
            self,
            status: int,
            body: bytes,
            content_type: str,
        ) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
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
            if clean == "":
                clean = "index.html"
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
            parsed = urlparse(self.path)
            path = unquote(parsed.path)

            if path == "/api/health":
                self._send_json(
                    HTTPStatus.OK,
                    {
                        "status": "ok",
                        "session_count": ctx.store.count_sessions(),
                        "sim_device_ready": True,
                    },
                )
                return

            if path == "/api/dashboard":
                summary = ctx.store.get_dashboard_summary()
                summary["rink_presets"] = RINK_GEOMETRY_PRESETS
                self._send_json(HTTPStatus.OK, summary)
                return

            if path == "/api/sim-ble/info":
                info = ctx.sim_device.get_info()
                info["uploaded_session_ids"] = sorted(ctx.store.list_uploaded_session_ids())
                self._send_json(HTTPStatus.OK, info)
                return

            if path == "/api/ble/status":
                self._send_json(HTTPStatus.OK, ctx.native_ble.status())
                return

            if path.startswith("/api/sessions/"):
                sid = path[len("/api/sessions/") :].strip("/")
                if not sid or "/" in sid:
                    self._send_error_json(HTTPStatus.NOT_FOUND, "Session not found")
                    return
                detail = ctx.store.get_session_detail(sid)
                if detail is None:
                    self._send_error_json(HTTPStatus.NOT_FOUND, "Session not found")
                    return
                self._send_json(HTTPStatus.OK, detail)
                return

            if not path.startswith("/api/"):
                self._serve_static(path)
                return

            self._send_error_json(HTTPStatus.NOT_FOUND, "Unknown API endpoint")

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            path = unquote(parsed.path)

            try:
                body = self._read_body()
            except ValueError as exc:
                self._send_error_json(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, str(exc))
                return

            if path == "/api/ble/scan":
                timeout_s = 4.0
                if body:
                    try:
                        timeout_s = float(json.loads(body.decode("utf-8")).get("timeout_s", 4.0))
                    except Exception:
                        pass
                timeout_s = max(1.0, min(10.0, timeout_s))
                try:
                    devices = ctx.native_ble.scan(timeout_s=timeout_s)
                    self._send_json(HTTPStatus.OK, {"devices": devices})
                except NativeBleUnavailableError as exc:
                    self._send_json(
                        HTTPStatus.NOT_IMPLEMENTED,
                        {"error": str(exc), "install_hint": "pip3 install bleak"},
                    )
                except Exception as exc:
                    self._send_error_json(HTTPStatus.INTERNAL_SERVER_ERROR, f"BLE scan failed: {exc}")
                return

            if path == "/api/ble/connect":
                try:
                    payload = json.loads(body.decode("utf-8")) if body else {}
                    addr = str(payload.get("address") or "").strip()
                    name = str(payload.get("name") or "").strip()
                except Exception:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, "Invalid JSON payload")
                    return
                if not addr:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, "Missing Bluetooth address")
                    return
                try:
                    res = ctx.native_ble.connect(addr, name=name)
                    self._send_json(HTTPStatus.OK, res)
                except NativeBleUnavailableError as exc:
                    self._send_json(
                        HTTPStatus.NOT_IMPLEMENTED,
                        {"error": str(exc), "install_hint": "pip3 install bleak"},
                    )
                except NativeBleError as exc:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, str(exc))
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_GATEWAY, f"BLE connection failed: {exc}")
                return

            if path == "/api/ble/exchange":
                if not body:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, "Empty binary frame")
                    return
                timeout_s: float | None = None
                hdr_timeout = self.headers.get("X-BLE-Timeout-Ms")
                if hdr_timeout:
                    try:
                        ms = float(hdr_timeout)
                        timeout_s = max(1.0, min(120.0, ms / 1000.0))
                    except ValueError:
                        timeout_s = None
                try:
                    rsp = ctx.native_ble.exchange(body, timeout_s=timeout_s)
                except NativeBleUnavailableError as exc:
                    self._send_json(
                        HTTPStatus.NOT_IMPLEMENTED,
                        {"error": str(exc), "install_hint": "pip3 install bleak"},
                    )
                    return
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_GATEWAY, f"Native BLE error: {exc}")
                    return
                self._send_bytes(HTTPStatus.OK, rsp, "application/octet-stream")
                return

            if path == "/api/ble/disconnect":
                ctx.native_ble.disconnect()
                self._send_json(HTTPStatus.OK, {"disconnected": True})
                return

            if path == "/api/sim-ble/exchange":
                if not body:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, "Empty binary frame")
                    return
                try:
                    rsp = ctx.sim_device.exchange(body)
                except Exception as exc:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, f"BLE transport error: {exc}")
                    return
                self._send_bytes(HTTPStatus.OK, rsp, "application/octet-stream")
                return

            if path == "/api/sim-ble/record":
                params: dict[str, Any] = {}
                if body:
                    try:
                        params = json.loads(body.decode("utf-8"))
                    except Exception:
                        self._send_error_json(HTTPStatus.BAD_REQUEST, "Invalid JSON payload")
                        return
                preset = str(params.get("rink_preset", "NHL_200X85FT"))
                if preset not in RINK_GEOMETRY_PRESETS:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, f"Invalid rink_preset: {preset}")
                    return
                num_shifts = int(params.get("num_shifts", 3))
                num_shifts = max(1, min(6, num_shifts))
                duration_s = float(params.get("duration_s", 135.0))
                duration_s = max(45.0, min(300.0, duration_s))
                created = ctx.sim_device.record_new_session(
                    rink_preset=preset,
                    num_shifts=num_shifts,
                    duration_s=duration_s,
                )
                self._send_json(HTTPStatus.CREATED, created)
                return

            if path == "/api/sessions/upload":
                ctype = (self.headers.get("Content-Type") or "").lower()
                title: str | None = None
                notes = ""
                source = "ble"
                raw_hks: bytes

                if "application/json" in ctype:
                    try:
                        payload = json.loads(body.decode("utf-8"))
                        b64 = str(payload.get("hks_b64") or "")
                        raw_hks = base64.b64decode(b64, validate=True)
                        title = payload.get("title")
                        notes = str(payload.get("notes") or "")
                        source = str(payload.get("source") or "ble")
                    except Exception as exc:
                        self._send_error_json(HTTPStatus.BAD_REQUEST, f"Invalid upload JSON: {exc}")
                        return
                else:
                    raw_hks = body
                    title = self.headers.get("X-Session-Title")
                    notes = self.headers.get("X-Session-Notes", "")
                    source = self.headers.get("X-Session-Source", "file")

                if not raw_hks:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, "Empty .hks session upload")
                    return

                try:
                    processed = process_hks_bytes(
                        raw_hks,
                        source=source,
                        title=title,
                        notes=notes,
                    )
                except (CodecError, ValueError) as exc:
                    self._send_error_json(HTTPStatus.BAD_REQUEST, f"Invalid .hks file: {exc}")
                    return
                except Exception as exc:
                    self._send_error_json(HTTPStatus.INTERNAL_SERVER_ERROR, f"Fusion processing failed: {exc}")
                    return

                saved, is_dup = ctx.store.save_session(processed)
                status = HTTPStatus.OK if is_dup else HTTPStatus.CREATED
                self._send_json(
                    status,
                    {
                        "session": saved,
                        "duplicate": is_dup,
                    },
                )
                return

            self._send_error_json(HTTPStatus.NOT_FOUND, "Unknown API endpoint")

        def do_PATCH(self) -> None:
            parsed = urlparse(self.path)
            path = unquote(parsed.path)
            if not path.startswith("/api/sessions/"):
                self._send_error_json(HTTPStatus.NOT_FOUND, "Unknown API endpoint")
                return
            sid = path[len("/api/sessions/") :].strip("/")
            if not sid or "/" in sid:
                self._send_error_json(HTTPStatus.NOT_FOUND, "Session not found")
                return
            try:
                body = self._read_body(1024 * 1024)
                payload = json.loads(body.decode("utf-8")) if body else {}
            except Exception as exc:
                self._send_error_json(HTTPStatus.BAD_REQUEST, f"Invalid JSON body: {exc}")
                return

            title = payload.get("title") if "title" in payload else None
            notes = payload.get("notes") if "notes" in payload else None
            updated = ctx.store.update_session(
                sid,
                title=str(title) if title is not None else None,
                notes=str(notes) if notes is not None else None,
            )
            if updated is None:
                self._send_error_json(HTTPStatus.NOT_FOUND, "Session not found")
                return
            self._send_json(HTTPStatus.OK, {"session": updated})

        def do_DELETE(self) -> None:
            parsed = urlparse(self.path)
            path = unquote(parsed.path)
            if not path.startswith("/api/sessions/"):
                self._send_error_json(HTTPStatus.NOT_FOUND, "Unknown API endpoint")
                return
            sid = path[len("/api/sessions/") :].strip("/")
            if not sid or "/" in sid:
                self._send_error_json(HTTPStatus.NOT_FOUND, "Session not found")
                return
            deleted = ctx.store.delete_session(sid)
            if not deleted:
                self._send_error_json(HTTPStatus.NOT_FOUND, "Session not found")
                return
            self._send_json(HTTPStatus.OK, {"deleted": True, "id": sid})

    return HockeySensorHandler


def create_server(
    host: str = "127.0.0.1",
    port: int = 8000,
    *,
    db_path: Path | str = _DEFAULT_DB_PATH,
    data_dir: Path | str = _DEFAULT_DATA_DIR,
    seed: bool = True,
) -> tuple[ThreadingHTTPServer, AppContext]:
    """Initialize SQLite store, virtual BLE sensor, optional demo seed, and HTTP server."""
    data_root = Path(data_dir)
    data_root.mkdir(parents=True, exist_ok=True)
    store = SessionStore(db_path)
    if seed:
        seed_initial_sessions_if_empty(store, data_root)
    sim_device = SimBleDeviceManager(data_root / "sim_device")
    sim_device.ensure_ready()

    ctx = AppContext(store=store, sim_device=sim_device, native_ble=NativeBleManager())
    server = ThreadingHTTPServer((host, port), _make_handler(ctx))
    server.daemon_threads = True
    return server, ctx


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Hockey Sensor Local Web App Server")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8000, help="Bind port (default: 8000)")
    parser.add_argument("--db", default=str(_DEFAULT_DB_PATH), help="SQLite DB path")
    parser.add_argument("--data-dir", default=str(_DEFAULT_DATA_DIR), help="Data/cache directory")
    parser.add_argument("--no-seed", action="store_true", help="Skip seeding demo sessions on empty DB")
    parser.add_argument("--seed-only", action="store_true", help="Seed DB & virtual BLE cache then exit")
    args = parser.parse_args(argv)

    data_root = Path(args.data_dir)
    data_root.mkdir(parents=True, exist_ok=True)
    store = SessionStore(args.db)
    seeded = 0 if args.no_seed else seed_initial_sessions_if_empty(store, data_root)
    sim_device = SimBleDeviceManager(data_root / "sim_device")
    sim_device.ensure_ready()

    if args.seed_only:
        print(
            f"Seeded {seeded} new sessions (total={store.count_sessions()}), "
            f"virtual BLE sessions={sim_device.get_info()['session_count']}."
        )
        return 0

    ctx = AppContext(store=store, sim_device=sim_device)
    server = ThreadingHTTPServer((args.host, args.port), _make_handler(ctx))
    server.daemon_threads = True
    actual_port = server.server_address[1]
    print(f"Hockey Sensor Web App running at http://localhost:{actual_port} (bound to {args.host}:{actual_port})")
    print("Note: Chrome/Edge Web Bluetooth requires localhost or HTTPS.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down Hockey Sensor Web App...")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
