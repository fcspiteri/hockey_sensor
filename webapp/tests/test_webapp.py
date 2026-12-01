"""Unit & integration tests for the Hockey Sensor local web application."""

from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import json
import subprocess
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path

from sim.downloader import CmdId, DownloadClient, StatusCode
from webapp.db import SessionStore
from webapp.processor import process_hks_bytes
from webapp.server import create_server
from webapp.sim_device import generate_simulated_hks


class _HttpBinaryTransport:
    """Adapter allowing sim.downloader.DownloadClient to talk to /api/sim-ble/exchange."""

    def __init__(self, base_url: str) -> None:
        self.url = f"{base_url}/api/sim-ble/exchange"

    def exchange(self, request_frame: bytes) -> bytes:
        req = urllib.request.Request(
            self.url,
            data=request_frame,
            headers={"Content-Type": "application/octet-stream"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=10) as resp:
            return resp.read()


class TestWebAppBackend(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.hks_a = generate_simulated_hks(
            session_id=3001,
            start_utc_ms=1764000000000,
            rink_preset="NHL_200X85FT",
            duration_s=95.0,
            num_shifts=2,
            seed=71,
        )
        cls.hks_b = generate_simulated_hks(
            session_id=3002,
            start_utc_ms=1764100000000,
            rink_preset="IIHF_60X30M",
            duration_s=105.0,
            num_shifts=3,
            seed=82,
        )

    def test_processor_and_moving_speed(self) -> None:
        proc = process_hks_bytes(self.hks_a, source="file", title="Unit Test Game")
        self.assertGreater(proc["shift_count"], 0)
        self.assertGreater(proc["total_ice_time_s"], 10.0)
        self.assertGreater(proc["total_distance_m"], 20.0)
        self.assertGreater(proc["max_speed_mps"], 2.0)
        self.assertGreater(proc["avg_speed_moving_mps"], 0.5)
        self.assertLessEqual(proc["avg_speed_moving_mps"], proc["max_speed_mps"])
        self.assertTrue(proc["trajectory_points"])
        for pt in proc["trajectory_points"]:
            self.assertEqual(len(pt), 7)
            self.assertGreaterEqual(pt[1], -35.0)
            self.assertLessEqual(pt[1], 35.0)
            self.assertGreaterEqual(pt[2], -20.0)
            self.assertLessEqual(pt[2], 20.0)

    def test_sqlite_store_aggregates_and_dedup(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            store = SessionStore(Path(tmp) / "test.db")
            p1 = process_hks_bytes(self.hks_a, source="ble", title="Game 1")
            p2 = process_hks_bytes(self.hks_b, source="ble", title="Game 2")

            s1, dup1 = store.save_session(p1)
            self.assertFalse(dup1)
            _, dup_repeat = store.save_session(p1)
            self.assertTrue(dup_repeat)
            s2, dup2 = store.save_session(p2)
            self.assertFalse(dup2)

            dash = store.get_dashboard_summary()
            ov = dash["overall"]
            self.assertEqual(ov["game_count"], 2)
            expected_shifts = p1["shift_count"] + p2["shift_count"]
            self.assertEqual(ov["total_shifts"], expected_shifts)
            self.assertAlmostEqual(ov["avg_shifts_per_game"], expected_shifts / 2.0, places=2)
            expected_dist = p1["total_distance_m"] + p2["total_distance_m"]
            self.assertAlmostEqual(ov["total_distance_m"], expected_dist, places=1)
            self.assertAlmostEqual(ov["avg_distance_per_game_m"], expected_dist / 2.0, places=1)

            all_shift_durs = [sh["duration_s"] for sh in p1["shifts"]] + [
                sh["duration_s"] for sh in p2["shifts"]
            ]
            expected_avg_shift_len = sum(all_shift_durs) / len(all_shift_durs)
            self.assertAlmostEqual(ov["avg_shift_length_s"], expected_avg_shift_len, places=1)

            detail = store.get_session_detail(s1["id"])
            self.assertIsNotNone(detail)
            assert detail is not None
            self.assertEqual(len(detail["shifts"]), p1["shift_count"])
            self.assertTrue(store.delete_session(s2["id"]))
            self.assertEqual(store.count_sessions(), 1)

    def test_http_server_and_ble_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            server, _ctx = create_server(
                host="127.0.0.1",
                port=0,
                db_path=tmp_path / "srv.db",
                data_dir=tmp_path / "data",
                seed=False,
            )
            port = server.server_address[1]
            base_url = f"http://127.0.0.1:{port}"
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                # 1. Index HTML, Health & initial empty dashboard
                with urllib.request.urlopen(f"{base_url}/", timeout=5) as resp:
                    html = resp.read().decode("utf-8")
                    self.assertIn('id="view-guide"', html)
                    self.assertIn('id="sensor-picker-list"', html)
                    self.assertIn('id="ble-proposed-banner"', html)

                with urllib.request.urlopen(f"{base_url}/api/health", timeout=5) as resp:
                    health = json.loads(resp.read().decode("utf-8"))
                    self.assertEqual(health["status"], "ok")
                    self.assertEqual(health["session_count"], 0)

                # 1b. Native BLE status & graceful 501 when bleak is not installed
                with urllib.request.urlopen(f"{base_url}/api/ble/status", timeout=5) as resp:
                    ble_st = json.loads(resp.read().decode("utf-8"))
                    self.assertIn("available", ble_st)
                    self.assertIn("install_hint", ble_st)
                    if not ble_st["available"]:
                        scan_req = urllib.request.Request(
                            f"{base_url}/api/ble/scan",
                            data=b"{}",
                            headers={"Content-Type": "application/json"},
                            method="POST",
                        )
                        with self.assertRaises(urllib.error.HTTPError) as scan_err:
                            urllib.request.urlopen(scan_req, timeout=5)
                        self.assertEqual(scan_err.exception.code, 501)

                # 2. Exercise virtual BLE device using official sim.downloader.DownloadClient
                client = DownloadClient(_HttpBinaryTransport(base_url))
                dev_status = client.get_device_status()
                self.assertGreater(dev_status.vbatt_mv, 3000)
                echoed_utc = client.set_utc_time(1764200000000)
                self.assertEqual(echoed_utc, 1764200000000)

                entries = client.list_sessions()
                self.assertGreaterEqual(len(entries), 2)
                dl = client.download_session(entries[0].session_id, verify=True)
                self.assertEqual(dl.verified_status, 1)
                self.assertEqual(dl.hash_mode, 2)

                # 3. Upload downloaded session bytes to web app backend
                up_req = urllib.request.Request(
                    f"{base_url}/api/sessions/upload",
                    data=dl.raw_bytes,
                    headers={
                        "Content-Type": "application/octet-stream",
                        "X-Session-Source": "sim-ble",
                        "X-Session-Title": "BLE Synced Session",
                    },
                    method="POST",
                )
                with urllib.request.urlopen(up_req, timeout=90) as resp:
                    self.assertEqual(resp.status, 201)
                    up_json = json.loads(resp.read().decode("utf-8"))
                    sid = up_json["session"]["id"]

                # 4. Verify dashboard & detail endpoints
                with urllib.request.urlopen(f"{base_url}/api/dashboard", timeout=5) as resp:
                    dash = json.loads(resp.read().decode("utf-8"))
                    self.assertEqual(dash["overall"]["game_count"], 1)
                    self.assertEqual(dash["sessions"][0]["id"], sid)

                with urllib.request.urlopen(f"{base_url}/api/sessions/{sid}", timeout=5) as resp:
                    det = json.loads(resp.read().decode("utf-8"))
                    self.assertEqual(det["session"]["title"], "BLE Synced Session")
                    self.assertGreater(len(det["trajectory"]), 50)

                # 5. PATCH & DELETE
                patch_req = urllib.request.Request(
                    f"{base_url}/api/sessions/{sid}",
                    data=json.dumps({"title": "Renamed Session", "notes": "Updated"}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="PATCH",
                )
                with urllib.request.urlopen(patch_req, timeout=5) as resp:
                    patched = json.loads(resp.read().decode("utf-8"))
                    self.assertEqual(patched["session"]["title"], "Renamed Session")

                del_req = urllib.request.Request(f"{base_url}/api/sessions/{sid}", method="DELETE")
                with urllib.request.urlopen(del_req, timeout=5) as resp:
                    deleted = json.loads(resp.read().decode("utf-8"))
                    self.assertTrue(deleted["deleted"])

                # 6. Corrupt upload rejected cleanly
                bad_req = urllib.request.Request(
                    f"{base_url}/api/sessions/upload",
                    data=b"not-a-valid-hks-file",
                    headers={"Content-Type": "application/octet-stream"},
                    method="POST",
                )
                with self.assertRaises(urllib.error.HTTPError) as ctx_err:
                    urllib.request.urlopen(bad_req, timeout=5)
                self.assertEqual(ctx_err.exception.code, 400)
            finally:
                server.shutdown()
                server.server_close()

    def test_frontend_js_syntax_and_protocol_parity(self) -> None:
        js_dir = Path(__file__).resolve().parent.parent / "static" / "js"
        for js_file in sorted(js_dir.glob("*.js")):
            proc = subprocess.run(["node", "--check", str(js_file)], capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, f"Syntax check failed for {js_file}: {proc.stderr}")

        # Verify JS crc32Ieee, frame encoding, ACK_VERIFY timeout, and nRF5340 candidate scoring parity
        script = f"""
        import {{ crc32Ieee, encodeRequestFrame, scoreNrf5340Candidate, NativeBleHttpTransport, CmdId, ACK_VERIFY_TIMEOUT_MS, DEFAULT_BLE_TIMEOUT_MS }} from {json.dumps((js_dir / "ble-protocol.js").as_uri())};
        const vec = new TextEncoder().encode("123456789");
        if (crc32Ieee(vec) !== 0xCBF43926) throw new Error("CRC mismatch");
        const req = encodeRequestFrame(CmdId.GET_DEVICE_STATUS, 7);
        if (req.length !== 10 || req[0] !== 0x55 || req[1] !== 0xAA) throw new Error("Req sync mismatch");
        if (ACK_VERIFY_TIMEOUT_MS < 45000 || DEFAULT_BLE_TIMEOUT_MS !== 6000) throw new Error("Unexpected BLE timeouts");
        const hwNrf = scoreNrf5340Candidate({{ name: "hockey_sensor", id: "abc", hasNus: true }});
        const simNrf = scoreNrf5340Candidate({{ name: "Sim", id: "sim", hasNus: true, isSimulated: true }});
        const other = scoreNrf5340Candidate({{ name: "Heart Rate Strap", id: "hr1", hasNus: false }});
        if (!hwNrf.isNrf5340Match || hwNrf.score <= simNrf.score) throw new Error("Expected hw nRF5340 highest score");
        if (simNrf.score <= other.score || other.isNrf5340Match) throw new Error("Unexpected candidate ranking");
        if (typeof NativeBleHttpTransport !== "function") throw new Error("Missing NativeBleHttpTransport");
        console.log("JS_PARITY_OK");
        """
        proc = subprocess.run(["node", "--input-type=module", "-e", script], capture_output=True, text=True)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("JS_PARITY_OK", proc.stdout)

        # Verify NativeBleManager auto-timeout selects >=60s for ACK_VERIFY (0x04) and 6s otherwise
        from webapp.native_ble import ACK_VERIFY_TIMEOUT_S, DEFAULT_EXCHANGE_TIMEOUT_S, NativeBleManager

        ack_frame = bytes([0x55, 0xAA, 0x04, 0x01, 0x2C, 0x00]) + b"\x00" * 48
        status_frame = bytes([0x55, 0xAA, 0x06, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
        self.assertEqual(NativeBleManager._resolve_timeout_s(ack_frame, None), ACK_VERIFY_TIMEOUT_S)
        self.assertGreaterEqual(ACK_VERIFY_TIMEOUT_S, 60.0)
        self.assertEqual(NativeBleManager._resolve_timeout_s(status_frame, None), DEFAULT_EXCHANGE_TIMEOUT_S)


if __name__ == "__main__":
    unittest.main()
