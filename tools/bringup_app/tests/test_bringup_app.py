"""Automated verification tests for the Rev 1.0 Board Bring-Up & Verification App."""

from __future__ import annotations

import base64
import json
import tempfile
import threading
import unittest
import urllib.request
from pathlib import Path

from tools.bringup_app.device_bridge import BringupSimDevice, ProtocolClient
from tools.bringup_app.hks_analyzer import (
    GUIDED_TESTS,
    evaluate_guided_test,
    generate_synthetic_bringup_hks,
)
from tools.bringup_app.server import create_server


class TestHksAnalyzerAndGuidedMotions(unittest.TestCase):
    def test_all_guided_motion_tests_pass_clean_maneuvers(self) -> None:
        for spec in GUIDED_TESTS:
            tid = spec["id"]
            with self.subTest(test_id=tid):
                raw = generate_synthetic_bringup_hks(
                    tid,
                    duration_s=7.0 if tid == "mag_sweep_360" else 5.0,
                    seed=100 + spec["order"],
                )
                res = evaluate_guided_test(raw, test_id=tid)
                self.assertTrue(res["integrity_passed"], f"{tid} integrity failed: {res['integrity_checks']}")
                self.assertTrue(res["motion_passed"], f"{tid} motion failed: {res['motion_checks']}")
                self.assertTrue(res["overall_passed"])
                self.assertGreaterEqual(res["imu_summary"]["sample_count"], 500)

    def test_usb_only_no_battery_session_passes_gracefully(self) -> None:
        raw = generate_synthetic_bringup_hks(
            "stationary_flat",
            duration_s=4.5,
            usb_only_no_batt=True,
            seed=7,
        )
        res = evaluate_guided_test(raw, test_id="stationary_flat")
        self.assertTrue(res["overall_passed"])
        self.assertEqual(res["aux_summary"]["vbatt_last_mv"], 0)
        self.assertIn("VBUS_PRESENT", res["aux_summary"]["pmic_flags"])
        self.assertNotIn("FG_VALID", res["aux_summary"]["pmic_flags"])

    def test_fault_injections_fail_expected_checks(self) -> None:
        # 1. Inverted Z fails stationary_flat gravity check
        res_inv = evaluate_guided_test(
            generate_synthetic_bringup_hks("stationary_flat", inject_fault="inverted_z"),
            test_id="stationary_flat",
        )
        self.assertFalse(res_inv["overall_passed"])
        self.assertTrue(res_inv["integrity_passed"])
        self.assertFalse(res_inv["motion_passed"])

        # 2. Bad CRC fails binary integrity check
        res_crc = evaluate_guided_test(
            generate_synthetic_bringup_hks("orient_x_up", inject_fault="bad_crc"),
            test_id="orient_x_up",
        )
        self.assertFalse(res_crc["integrity_passed"])
        self.assertFalse(res_crc["overall_passed"])

        # 3. Dead mag fails mag_sweep_360
        res_mag = evaluate_guided_test(
            generate_synthetic_bringup_hks("mag_sweep_360", duration_s=7.0, inject_fault="dead_mag"),
            test_id="mag_sweep_360",
        )
        self.assertFalse(res_mag["motion_passed"])
        self.assertFalse(res_mag["overall_passed"])

        # 4. Wrong spin axis fails gyro_spin_z
        res_spin = evaluate_guided_test(
            generate_synthetic_bringup_hks("gyro_spin_z", inject_fault="wrong_axis_spin"),
            test_id="gyro_spin_z",
        )
        self.assertFalse(res_spin["motion_passed"])
        self.assertFalse(res_spin["overall_passed"])


class TestProtocolAndServerIntegration(unittest.TestCase):
    def test_protocol_client_full_session_lifecycle(self) -> None:
        sim = BringupSimDevice()
        client = ProtocolClient(sim.exchange)

        st, t_st = client.get_device_status()
        self.assertEqual(st["fw_version"], "0x01000000")
        self.assertEqual(st["hw_rev"], "0x0100")
        self.assertEqual(t_st["status_code"], 0)

        utc_echo, _ = client.set_utc_time(1765000000000)
        self.assertEqual(utc_echo, 1765000000000)

        sessions, _ = client.list_sessions()
        self.assertGreaterEqual(len(sessions), 1)
        sid = sessions[0]["session_id"]

        # Unverified delete without force must fail
        with self.assertRaises(RuntimeError):
            client.delete_session(sid, force=False)

        dl = client.download_session(sid, verify=True)
        self.assertTrue(dl["header_416b_ok"])
        self.assertEqual(dl["ack_verify"]["verified_status"], 1)
        self.assertEqual(dl["ack_verify"]["hash_mode"], 2)

        # Verified delete succeeds
        freed, _ = client.delete_session(sid, force=False)
        self.assertGreaterEqual(freed, 131072)

        # SET_FACTORY_CAL (0x08): write custom calibration & verify next recorded session embeds it
        from tools.bringup_app.hks_analyzer import build_factory_cal_block

        cal_bytes, expected_crc = build_factory_cal_block(
            accel_bias_mps2=(0.05, -0.02, 0.08),
            gyro_bias_rads=(0.002, -0.001, 0.003),
            mag_hard_iron_ut=(2.5, -1.8, 0.9),
        )
        echoed_crc, t_cal = client.set_factory_cal(cal_bytes)
        self.assertEqual(echoed_crc, expected_crc)
        self.assertEqual(t_cal["status_code"], 0)

        # Corrupted inner cal_crc32 must be rejected
        bad_cal = bytearray(cal_bytes)
        bad_cal[284] ^= 0xFF
        with self.assertRaises(RuntimeError):
            client.set_factory_cal(bytes(bad_cal))

    def test_http_server_endpoints_and_static_assets(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            server, _ctx = create_server("127.0.0.1", 0, data_dir=Path(tmp))
            port = server.server_address[1]
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            base = f"http://127.0.0.1:{port}"
            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
            try:
                def get_json(path: str) -> dict:
                    with opener.open(f"{base}{path}", timeout=5) as r:
                        self.assertEqual(r.status, 200)
                        return json.loads(r.read().decode("utf-8"))

                def post_json(path: str, payload: dict) -> dict:
                    req = urllib.request.Request(
                        f"{base}{path}",
                        data=json.dumps(payload).encode("utf-8"),
                        headers={"Content-Type": "application/json"},
                        method="POST",
                    )
                    with opener.open(req, timeout=10) as r:
                        self.assertIn(r.status, (200, 201))
                        return json.loads(r.read().decode("utf-8"))

                # Static HTML/CSS/JS served cleanly
                for asset in ("/", "/styles.css", "/app.js"):
                    with opener.open(f"{base}{asset}", timeout=5) as r:
                        self.assertEqual(r.status, 200)
                        self.assertGreater(len(r.read()), 500)

                health = get_json("/api/health")
                self.assertEqual(health["status"], "ok")

                # Checklist persistence + Markdown report
                saved = post_json("/api/checklist", {"board_serial": "REV1-TEST99", "measurements": {"v_1v8": "1.80"}})
                self.assertEqual(saved["board_serial"], "REV1-TEST99")
                with opener.open(f"{base}/api/report.md", timeout=5) as r:
                    md = r.read().decode("utf-8")
                    self.assertIn("REV1-TEST99", md)
                    self.assertIn("1.8 V", md)
                    self.assertIn("**PASS**", md)

                # Probe + record maneuver + download & verify
                probe = post_json("/api/device/probe", {"transport": "sim", "sync_time": True})
                self.assertEqual(probe["device_status"]["hw_rev"], "0x0100")

                created = post_json("/api/sim/record-maneuver", {"test_id": "gyro_spin_z", "duration_s": 5.0})
                dl_res = post_json(
                    "/api/device/download-and-analyze",
                    {"transport": "sim", "session_id": created["session_id"], "test_id": "gyro_spin_z"},
                )
                self.assertTrue(dl_res["analysis"]["overall_passed"])
                self.assertEqual(dl_res["download"]["ack_verify"]["hash_mode_name"], "CRC32+SHA256")

                # Direct /api/analyze upload endpoint
                raw = generate_synthetic_bringup_hks("orient_y_up", duration_s=4.0)
                up_res = post_json(
                    "/api/analyze",
                    {"hks_b64": base64.b64encode(raw).decode("ascii"), "test_id": "orient_y_up"},
                )
                self.assertTrue(up_res["analysis"]["overall_passed"])

                # /api/cal/build + /api/device/set-factory-cal endpoint
                built = post_json("/api/cal/build", {"accel_bias_mps2": [0.03, -0.04, 0.02]})
                self.assertEqual(built["byte_size"], 288)
                flashed = post_json(
                    "/api/device/set-factory-cal",
                    {"transport": "sim", "cal_block_b64": built["cal_block_b64"]},
                )
                self.assertTrue(flashed["written"])
                self.assertEqual(flashed["cal_crc32"], built["cal_crc32"])
            finally:
                server.shutdown()
                server.server_close()
                thread.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
