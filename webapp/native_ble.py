"""Optional native OS BLE transport using bleak (CoreBluetooth / BlueZ / WinRT)."""

from __future__ import annotations

import asyncio
import importlib.util
import struct
import threading
from typing import Any

NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

_RSP_HEADER_STRUCT = struct.Struct("<HBBBBH")
_CMD_ACK_VERIFY = 0x04
DEFAULT_EXCHANGE_TIMEOUT_S = 6.0
ACK_VERIFY_TIMEOUT_S = 60.0


class NativeBleError(RuntimeError):
    """Base error for native backend BLE operations."""


class NativeBleUnavailableError(NativeBleError):
    """Raised when bleak is not installed in the Python environment."""


class NativeBleManager:
    """Manages native BLE scanning and NUS GATT sessions on a background asyncio loop."""

    def __init__(self) -> None:
        self._available = importlib.util.find_spec("bleak") is not None
        self._lock = threading.Lock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._client: Any = None
        self._device_name: str | None = None
        self._device_address: str | None = None
        self._rx_buf = bytearray()
        self._rsp_future: asyncio.Future[bytes] | None = None
        self._tx_lock: asyncio.Lock | None = None

    @property
    def available(self) -> bool:
        return self._available

    def status(self) -> dict[str, Any]:
        return {
            "available": self._available,
            "backend": "bleak" if self._available else None,
            "connected": bool(self._client is not None and getattr(self._client, "is_connected", False)),
            "device_name": self._device_name,
            "device_address": self._device_address,
            "install_hint": "pip3 install bleak",
        }

    def _ensure_loop(self) -> asyncio.AbstractEventLoop:
        with self._lock:
            if self._loop is not None and self._loop.is_running():
                return self._loop
            loop = asyncio.new_event_loop()
            ready = threading.Event()

            def _runner() -> None:
                asyncio.set_event_loop(loop)
                self._tx_lock = asyncio.Lock()
                ready.set()
                loop.run_forever()

            thread = threading.Thread(target=_runner, name="hks-native-ble", daemon=True)
            thread.start()
            ready.wait(timeout=2.0)
            self._loop = loop
            self._thread = thread
            return loop

    def _run_coro(self, coro: Any, timeout_s: float = 15.0) -> Any:
        if not self._available:
            coro.close()
            raise NativeBleUnavailableError(
                "Native backend BLE scanner requires 'bleak' (install with: pip3 install bleak)."
            )
        loop = self._ensure_loop()
        fut = asyncio.run_coroutine_threadsafe(coro, loop)
        return fut.result(timeout=timeout_s)

    def scan(self, timeout_s: float = 4.0) -> list[dict[str, Any]]:
        return self._run_coro(self._scan_async(timeout_s), timeout_s=timeout_s + 5.0)

    async def _scan_async(self, timeout_s: float) -> list[dict[str, Any]]:
        from bleak import BleakScanner  # type: ignore[import-not-found]

        discovered = await BleakScanner.discover(timeout=timeout_s, return_adv=True)
        devices: list[dict[str, Any]] = []
        for address, pair in discovered.items():
            dev, adv = pair
            uuids = [str(u).lower() for u in (getattr(adv, "service_uuids", None) or [])]
            name = getattr(dev, "name", None) or getattr(adv, "local_name", None) or ""
            rssi = getattr(adv, "rssi", None)
            devices.append(
                {
                    "id": str(address),
                    "name": str(name),
                    "rssi": int(rssi) if rssi is not None else None,
                    "services": uuids,
                    "has_nus": NUS_SERVICE_UUID in uuids,
                }
            )
        return devices

    def connect(self, address: str, name: str = "") -> dict[str, Any]:
        return self._run_coro(self._connect_async(address, name), timeout_s=20.0)

    def _on_tx_notify(self, _sender: Any, data: bytearray) -> None:
        self._rx_buf.extend(data)
        while len(self._rx_buf) >= 2:
            if self._rx_buf[0] == 0xAA and self._rx_buf[1] == 0x55:
                break
            del self._rx_buf[0]
        if len(self._rx_buf) < _RSP_HEADER_STRUCT.size:
            return
        _sync, _cmd, _st, _seq, _rsv, payload_len = _RSP_HEADER_STRUCT.unpack_from(self._rx_buf, 0)
        total_len = _RSP_HEADER_STRUCT.size + payload_len + 4
        if len(self._rx_buf) < total_len:
            return
        frame = bytes(self._rx_buf[:total_len])
        del self._rx_buf[:total_len]
        if self._rsp_future is not None and not self._rsp_future.done():
            self._rsp_future.set_result(frame)

    async def _connect_async(self, address: str, name: str) -> dict[str, Any]:
        from bleak import BleakClient  # type: ignore[import-not-found]

        await self._disconnect_async()
        client = BleakClient(address)
        await client.connect()
        try:
            services = client.services
            nus = services.get_service(NUS_SERVICE_UUID) if services else None
            if nus is None:
                raise NativeBleError(
                    f"Selected device '{name or address}' does not expose Nordic UART Service ({NUS_SERVICE_UUID})."
                )
            self._rx_buf.clear()
            await client.start_notify(NUS_TX_UUID, self._on_tx_notify)
        except Exception:
            await client.disconnect()
            raise

        self._client = client
        self._device_address = str(address)
        self._device_name = str(name or getattr(client, "address", address))
        return {
            "connected": True,
            "device_name": self._device_name,
            "device_address": self._device_address,
        }

    @staticmethod
    def _resolve_timeout_s(request_frame: bytes, timeout_s: float | None) -> float:
        if timeout_s is not None:
            return float(timeout_s)
        if len(request_frame) >= 6 and request_frame[0] == 0x55 and request_frame[1] == 0xAA:
            if request_frame[2] == _CMD_ACK_VERIFY:
                return ACK_VERIFY_TIMEOUT_S
        return DEFAULT_EXCHANGE_TIMEOUT_S

    def exchange(self, request_frame: bytes, timeout_s: float | None = None) -> bytes:
        raw = bytes(request_frame)
        eff_timeout = self._resolve_timeout_s(raw, timeout_s)
        return self._run_coro(self._exchange_async(raw, eff_timeout), timeout_s=eff_timeout + 2.0)

    async def _exchange_async(self, request_frame: bytes, timeout_s: float) -> bytes:
        if self._client is None or not getattr(self._client, "is_connected", False):
            raise NativeBleError("Native BLE device is not connected.")
        assert self._tx_lock is not None
        assert self._loop is not None
        async with self._tx_lock:
            self._rx_buf.clear()
            self._rsp_future = self._loop.create_future()
            for off in range(0, len(request_frame), 20):
                chunk = request_frame[off : off + 20]
                await self._client.write_gatt_char(NUS_RX_UUID, chunk, response=False)
            try:
                return await asyncio.wait_for(self._rsp_future, timeout=timeout_s)
            finally:
                self._rsp_future = None

    def disconnect(self) -> None:
        if not self._available or self._loop is None:
            self._client = None
            self._device_name = None
            self._device_address = None
            return
        self._run_coro(self._disconnect_async(), timeout_s=8.0)

    async def _disconnect_async(self) -> None:
        client = self._client
        self._client = None
        self._device_name = None
        self._device_address = None
        if client is not None:
            try:
                if getattr(client, "is_connected", False):
                    try:
                        await client.stop_notify(NUS_TX_UUID)
                    except Exception:
                        pass
                    await client.disconnect()
            except Exception:
                pass
