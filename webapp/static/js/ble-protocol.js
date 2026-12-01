/**
 * Hockey Sensor Binary Download Protocol & BLE Nordic UART Service (NUS) Client.
 * Matches firmware/include/hks_protocol.h, firmware/app/src/main.c, and sim/downloader.py.
 */

export const NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
export const NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
export const NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";

export const REQ_SYNC = 0xaa55;
export const RSP_SYNC = 0x55aa;
export const MAX_CHUNK_BYTES = 4096;
export const GET_HEADER_BYTES = 416;
export const DEFAULT_BLE_TIMEOUT_MS = 6000;
export const ACK_VERIFY_TIMEOUT_MS = 60000;

export const CmdId = Object.freeze({
  LIST_SESSIONS: 0x01,
  GET_HEADER: 0x02,
  READ_CHUNK: 0x03,
  ACK_VERIFY: 0x04,
  DELETE_SESSION: 0x05,
  GET_DEVICE_STATUS: 0x06,
  SET_UTC_TIME: 0x07,
});

export const StatusCode = Object.freeze({
  OK: 0x00,
  ERR_BAD_CRC: 0x01,
  ERR_UNKNOWN_CMD: 0x02,
  ERR_SESSION_NOT_FOUND: 0x03,
  ERR_OFFSET_OUT_OF_RANGE: 0x04,
  ERR_NOT_VERIFIED: 0x05,
  ERR_FLASH_IO: 0x06,
  ERR_BUSY_RECORDING: 0x07,
  ERR_VERIFY_MISMATCH: 0x08,
  ERR_INVALID_PARAM: 0x09,
});

const STATUS_NAMES = Object.fromEntries(
  Object.entries(StatusCode).map(([k, v]) => [v, k]),
);

const CMD_NAMES = Object.fromEntries(
  Object.entries(CmdId).map(([k, v]) => [v, k]),
);

// Standard IEEE 802.3 CRC32 lookup table (poly 0xEDB88320)
const CRC32_TABLE = (() => {
  const tbl = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    let c = i;
    for (let k = 0; k < 8; k++) {
      c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    }
    tbl[i] = c >>> 0;
  }
  return tbl;
})();

export function crc32Ieee(bytes) {
  let crc = 0xffffffff;
  for (let i = 0; i < bytes.length; i++) {
    crc = CRC32_TABLE[(crc ^ bytes[i]) & 0xff] ^ (crc >>> 8);
  }
  return (crc ^ 0xffffffff) >>> 0;
}

export async function sha256Bytes(bytes) {
  const copy = new Uint8Array(bytes.byteLength);
  copy.set(bytes);
  const digest = await globalThis.crypto.subtle.digest("SHA-256", copy.buffer);
  return new Uint8Array(digest);
}

export function bytesToHex(bytes) {
  let out = "";
  for (let i = 0; i < bytes.length; i++) {
    out += bytes[i].toString(16).padStart(2, "0");
  }
  return out;
}

export function encodeRequestFrame(cmdId, seq, payload = new Uint8Array(0)) {
  const frame = new Uint8Array(6 + payload.length + 4);
  const dv = new DataView(frame.buffer);
  dv.setUint16(0, REQ_SYNC, true);
  dv.setUint8(2, cmdId & 0xff);
  dv.setUint8(3, seq & 0xff);
  dv.setUint16(4, payload.length, true);
  frame.set(payload, 6);
  const crc = crc32Ieee(frame.subarray(0, 6 + payload.length));
  dv.setUint32(6 + payload.length, crc, true);
  return frame;
}

export function decodeResponseFrame(raw) {
  if (raw.length < 12) {
    throw new Error(`Truncated response frame: ${raw.length} B`);
  }
  const dv = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);
  const sync = dv.getUint16(0, true);
  if (sync !== RSP_SYNC) {
    throw new Error(`Invalid response sync 0x${sync.toString(16)}`);
  }
  const cmdId = dv.getUint8(2);
  const status = dv.getUint8(3);
  const seq = dv.getUint8(4);
  const payloadLen = dv.getUint16(6, true);
  const expectedTotal = 8 + payloadLen + 4;
  if (raw.length !== expectedTotal) {
    throw new Error(`Response length ${raw.length} != expected ${expectedTotal}`);
  }
  const crcOffset = 8 + payloadLen;
  const expectedCrc = crc32Ieee(raw.subarray(0, crcOffset));
  const actualCrc = dv.getUint32(crcOffset, true);
  if (expectedCrc !== actualCrc) {
    throw new Error(
      `Response CRC mismatch: expected 0x${expectedCrc.toString(16)}, got 0x${actualCrc.toString(16)}`,
    );
  }
  return {
    cmdId,
    status,
    seq,
    payload: raw.slice(8, crcOffset),
    crc32: actualCrc,
  };
}

/**
 * Score a BLE candidate device to determine whether it matches the nRF5340 hockey_sensor pod.
 */
export function scoreNrf5340Candidate({
  name = "",
  id = "",
  hasNus = false,
  isSimulated = false,
} = {}) {
  const norm = `${name} ${id}`.toLowerCase();
  const hasHockeyName = norm.includes("hockey_sensor") || norm.includes("hockey sensor");
  const hasNrfName = norm.includes("nrf5340") || norm.includes("hks") || norm.includes("nordic") || norm.includes("nus");
  const isNrf5340Match = Boolean(hasNus || hasHockeyName || hasNrfName);

  if (isSimulated) {
    return {
      isNrf5340Match: true,
      score: 60,
      label: "Simulated nRF5340-QKAA",
      reason: "Virtual nRF5340 NUS device (fallback when hardware is unpaired)",
    };
  }
  if (hasHockeyName && hasNus) {
    return {
      isNrf5340Match: true,
      score: 120,
      label: "Proposed · nRF5340 Pod",
      reason: "Matches hockey_sensor + Nordic UART Service",
    };
  }
  if (hasHockeyName || norm.includes("nrf5340")) {
    return {
      isNrf5340Match: true,
      score: 110,
      label: "Proposed · nRF5340",
      reason: "Name matches hockey_sensor / nRF5340",
    };
  }
  if (hasNus || hasNrfName) {
    return {
      isNrf5340Match: true,
      score: 95,
      label: "Proposed · Nordic NUS",
      reason: hasNus ? "Exposes Nordic UART Service (6e400001)" : "Matches Nordic / HKS device prefix",
    };
  }
  return {
    isNrf5340Match: false,
    score: 10,
    label: "Bluetooth Device",
    reason: "Other BLE device (requires Nordic UART Service to sync)",
  };
}

export async function listRememberedBluetoothDevices() {
  const bt = globalThis.navigator?.bluetooth;
  if (!bt || typeof bt.getDevices !== "function") {
    return [];
  }
  try {
    return await bt.getDevices();
  } catch {
    return [];
  }
}

export async function discoverAllBluetoothDevices() {
  const bt = globalThis.navigator?.bluetooth;
  if (!bt) {
    throw new Error(
      "Web Bluetooth is not available in this browser. Use Chrome or Edge on localhost, or connect the Simulated Sensor.",
    );
  }
  return await bt.requestDevice({
    acceptAllDevices: true,
    optionalServices: [NUS_SERVICE_UUID, "device_information", "battery_service"],
  });
}

export async function discoverNrf5340Devices() {
  const bt = globalThis.navigator?.bluetooth;
  if (!bt) {
    throw new Error(
      "Web Bluetooth is not available in this browser. Use Chrome or Edge on localhost, or connect the Simulated Sensor.",
    );
  }
  return await bt.requestDevice({
    filters: [
      { namePrefix: "hockey_sensor" },
      { namePrefix: "nRF5340" },
      { namePrefix: "HKS" },
      { namePrefix: "Nordic" },
      { services: [NUS_SERVICE_UUID] },
    ],
    optionalServices: [NUS_SERVICE_UUID, "device_information", "battery_service"],
  });
}

/**
 * Real Web Bluetooth transport over Nordic UART Service (NUS).
 * Handles GATT MTU write slicing (<=20 B) and fragmented TX notify reassembly.
 */
export class WebBluetoothNusTransport {
  constructor({ device = null, onDisconnect = null } = {}) {
    this.device = device;
    this.server = null;
    this.rxChar = null;
    this.txChar = null;
    this.onDisconnect = onDisconnect;
    this._rxBuffer = new Uint8Array(0);
    this._pendingResolve = null;
    this._pendingReject = null;
    this._pendingTimer = null;
    this._queue = Promise.resolve();
    this._boundNotify = (ev) => this._handleNotification(ev);
    this._boundDisconnected = () => this._handleDisconnect();
  }

  get name() {
    return this.device?.name || "hockey_sensor";
  }

  get connected() {
    return Boolean(this.server && this.server.connected && this.rxChar && this.txChar);
  }

  async connect(deviceOverride = null) {
    if (deviceOverride) {
      this.device = deviceOverride;
    }
    if (!this.device) {
      this.device = await discoverAllBluetoothDevices();
    }
    this.device.removeEventListener("gattserverdisconnected", this._boundDisconnected);
    this.device.addEventListener("gattserverdisconnected", this._boundDisconnected);
    this.server = await this.device.gatt.connect();
    let service;
    try {
      service = await this.server.getPrimaryService(NUS_SERVICE_UUID);
    } catch {
      await this.disconnect().catch(() => {});
      throw new Error(
        `Selected device "${this.name}" does not expose the Hockey Sensor Nordic UART Service (${NUS_SERVICE_UUID}). Please select your nRF5340 hockey_sensor pod.`,
      );
    }
    this.rxChar = await service.getCharacteristic(NUS_RX_UUID);
    this.txChar = await service.getCharacteristic(NUS_TX_UUID);
    this.txChar.addEventListener("characteristicvaluechanged", this._boundNotify);
    await this.txChar.startNotifications();
  }

  async disconnect() {
    try {
      if (this.txChar) {
        this.txChar.removeEventListener("characteristicvaluechanged", this._boundNotify);
        await this.txChar.stopNotifications().catch(() => {});
      }
      if (this.device) {
        this.device.removeEventListener("gattserverdisconnected", this._boundDisconnected);
      }
      if (this.server && this.server.connected) {
        this.server.disconnect();
      }
    } finally {
      this.rxChar = null;
      this.txChar = null;
      this.server = null;
      this._rejectPending(new Error("Bluetooth device disconnected"));
    }
  }

  _handleDisconnect() {
    this._rejectPending(new Error("Bluetooth link disconnected"));
    if (this.onDisconnect) {
      this.onDisconnect();
    }
  }

  _rejectPending(err) {
    if (this._pendingTimer) {
      clearTimeout(this._pendingTimer);
      this._pendingTimer = null;
    }
    if (this._pendingReject) {
      const rej = this._pendingReject;
      this._pendingResolve = null;
      this._pendingReject = null;
      rej(err);
    }
  }

  _handleNotification(event) {
    const view = event.target.value;
    const chunk = new Uint8Array(view.buffer, view.byteOffset, view.byteLength);
    const merged = new Uint8Array(this._rxBuffer.length + chunk.length);
    merged.set(this._rxBuffer, 0);
    merged.set(chunk, this._rxBuffer.length);
    this._rxBuffer = merged;

    // Resync until RSP_SYNC (0x55AA LE -> 0xAA, 0x55) appears
    while (this._rxBuffer.length >= 2) {
      if (this._rxBuffer[0] === 0xaa && this._rxBuffer[1] === 0x55) {
        break;
      }
      this._rxBuffer = this._rxBuffer.slice(1);
    }

    if (this._rxBuffer.length < 8) {
      return;
    }
    const dv = new DataView(
      this._rxBuffer.buffer,
      this._rxBuffer.byteOffset,
      this._rxBuffer.byteLength,
    );
    const payloadLen = dv.getUint16(6, true);
    const totalLen = 8 + payloadLen + 4;
    if (this._rxBuffer.length < totalLen) {
      return;
    }

    const frame = this._rxBuffer.slice(0, totalLen);
    this._rxBuffer = this._rxBuffer.slice(totalLen);
    if (this._pendingTimer) {
      clearTimeout(this._pendingTimer);
      this._pendingTimer = null;
    }
    if (this._pendingResolve) {
      const res = this._pendingResolve;
      this._pendingResolve = null;
      this._pendingReject = null;
      res(frame);
    }
  }

  exchange(requestFrame, timeoutMs = DEFAULT_BLE_TIMEOUT_MS) {
    const task = this._queue.then(() => this._exchangeLocked(requestFrame, timeoutMs));
    this._queue = task.catch(() => {});
    return task;
  }

  async _exchangeLocked(requestFrame, timeoutMs = DEFAULT_BLE_TIMEOUT_MS) {
    if (!this.connected) {
      throw new Error("Bluetooth sensor is not connected");
    }
    this._rxBuffer = new Uint8Array(0);
    const responsePromise = new Promise((resolve, reject) => {
      this._pendingResolve = resolve;
      this._pendingReject = reject;
      this._pendingTimer = setTimeout(() => {
        this._rejectPending(new Error("BLE response timed out"));
      }, timeoutMs);
    });

    // Write in 20-byte GATT chunks so default ATT_MTU=23 works reliably
    const sliceBytes = 20;
    const canWriteNoRsp = Boolean(this.rxChar.properties?.writeWithoutResponse);
    for (let off = 0; off < requestFrame.length; off += sliceBytes) {
      const slice = requestFrame.subarray(off, Math.min(requestFrame.length, off + sliceBytes));
      if (canWriteNoRsp && this.rxChar.writeValueWithoutResponse) {
        await this.rxChar.writeValueWithoutResponse(slice);
      } else {
        await this.rxChar.writeValue(slice);
      }
    }

    return await responsePromise;
  }
}

/**
 * Simulated BLE Transport backed by /api/sim-ble/exchange using identical binary frames.
 */
export class SimBleHttpTransport {
  constructor() {
    this.isSimulated = true;
    this.connected = false;
    this.name = "hockey_sensor (Simulated BLE)";
  }

  async connect() {
    this.connected = true;
  }

  async disconnect() {
    this.connected = false;
  }

  async exchange(requestFrame) {
    if (!this.connected) {
      throw new Error("Simulated BLE sensor is not connected");
    }
    const resp = await fetch("/api/sim-ble/exchange", {
      method: "POST",
      headers: { "Content-Type": "application/octet-stream" },
      body: requestFrame,
    });
    if (!resp.ok) {
      let msg = `HTTP ${resp.status}`;
      try {
        const j = await resp.json();
        if (j.error) msg = j.error;
      } catch {
        // ignore
      }
      throw new Error(msg);
    }
    const buf = await resp.arrayBuffer();
    return new Uint8Array(buf);
  }
}

/**
 * Native OS BLE Transport backed by /api/ble/* (CoreBluetooth/BlueZ/WinRT via bleak).
 */
export class NativeBleHttpTransport {
  constructor({ address, name = "" }) {
    this.address = address;
    this.name = name || address;
    this.isNativeBle = true;
    this.connected = false;
  }

  async connect() {
    const resp = await fetch("/api/ble/connect", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ address: this.address, name: this.name }),
    });
    const data = await resp.json().catch(() => ({}));
    if (!resp.ok) {
      throw new Error(data.error || `Native BLE connect failed (HTTP ${resp.status})`);
    }
    this.name = data.device_name || this.name;
    this.connected = true;
  }

  async disconnect() {
    this.connected = false;
    await fetch("/api/ble/disconnect", { method: "POST" }).catch(() => {});
  }

  async exchange(requestFrame, timeoutMs = DEFAULT_BLE_TIMEOUT_MS) {
    if (!this.connected) {
      throw new Error("Native BLE sensor is not connected");
    }
    const resp = await fetch("/api/ble/exchange", {
      method: "POST",
      headers: {
        "Content-Type": "application/octet-stream",
        "X-BLE-Timeout-Ms": String(timeoutMs),
      },
      body: requestFrame,
    });
    if (!resp.ok) {
      let msg = `HTTP ${resp.status}`;
      try {
        const j = await resp.json();
        if (j.error) msg = j.error;
      } catch {
        // ignore
      }
      throw new Error(msg);
    }
    const buf = await resp.arrayBuffer();
    return new Uint8Array(buf);
  }
}

/**
 * High-level protocol client shared by both Web Bluetooth and Simulated BLE transports.
 */
export class HksDeviceClient {
  constructor(transport, { maxRetries = 3, onLog = null } = {}) {
    this.transport = transport;
    this.maxRetries = maxRetries;
    this.onLog = onLog;
    this._seq = 0;
  }

  _log(msg) {
    if (this.onLog) {
      this.onLog(msg);
    }
  }

  _nextSeq() {
    const s = this._seq;
    this._seq = (this._seq + 1) & 0xff;
    return s;
  }

  async _transact(cmdId, reqPayload = new Uint8Array(0), { timeoutMs = DEFAULT_BLE_TIMEOUT_MS } = {}) {
    let lastErr = null;
    const cmdName = CMD_NAMES[cmdId] || `0x${cmdId.toString(16)}`;
    for (let attempt = 0; attempt <= this.maxRetries; attempt++) {
      const seq = this._nextSeq();
      const frame = encodeRequestFrame(cmdId, seq, reqPayload);
      try {
        const rawRsp = await this.transport.exchange(frame, timeoutMs);
        const rsp = decodeResponseFrame(rawRsp);
        if (rsp.seq !== seq) {
          throw new Error(`Response seq ${rsp.seq} != request seq ${seq}`);
        }
        if (rsp.cmdId !== cmdId) {
          throw new Error(`Response cmd 0x${rsp.cmdId.toString(16)} != 0x${cmdId.toString(16)}`);
        }
        if (rsp.status === StatusCode.ERR_BAD_CRC) {
          lastErr = new Error(`${cmdName}: device reported ERR_BAD_CRC`);
          continue;
        }
        if (rsp.status !== StatusCode.OK) {
          const stName = STATUS_NAMES[rsp.status] || `0x${rsp.status.toString(16)}`;
          throw new Error(`${cmdName} rejected: ${stName}`);
        }
        return rsp.payload;
      } catch (err) {
        lastErr = err;
        if (attempt === this.maxRetries || String(err.message).includes("rejected:")) {
          throw err;
        }
      }
    }
    throw lastErr;
  }

  async getDeviceStatus() {
    const pl = await this._transact(CmdId.GET_DEVICE_STATUS);
    if (pl.length !== 24) {
      throw new Error(`GET_DEVICE_STATUS length ${pl.length} != 24`);
    }
    const dv = new DataView(pl.buffer, pl.byteOffset, pl.byteLength);
    const status = {
      fwVersion: dv.getUint32(0, true),
      hwRev: dv.getUint16(4, true),
      vbattMv: dv.getUint16(6, true),
      socPct: dv.getUint16(8, true) / 10.0,
      recordingState: dv.getUint8(10),
      pmicStatus: dv.getUint8(11),
      flashFreeKb: dv.getUint32(12, true),
      utcMs: Number(dv.getBigUint64(16, true)),
    };
    this._log(
      `GET_DEVICE_STATUS OK: batt=${status.socPct.toFixed(1)}% (${status.vbattMv} mV), flashFree=${status.flashFreeKb} KB`,
    );
    return status;
  }

  async setUtcTime(utcMs = Date.now()) {
    const buf = new Uint8Array(8);
    new DataView(buf.buffer).setBigUint64(0, BigInt(Math.trunc(utcMs)), true);
    const pl = await this._transact(CmdId.SET_UTC_TIME, buf);
    const echoed = Number(new DataView(pl.buffer, pl.byteOffset, pl.byteLength).getBigUint64(0, true));
    this._log(`SET_UTC_TIME OK: utc_ms=${echoed}`);
    return echoed;
  }

  async listSessions() {
    const pl = await this._transact(CmdId.LIST_SESSIONS);
    if (pl.length < 4) {
      throw new Error(`LIST_SESSIONS payload too short: ${pl.length} B`);
    }
    const dv = new DataView(pl.buffer, pl.byteOffset, pl.byteLength);
    const count = dv.getUint16(0, true);
    const expected = 4 + count * 32;
    if (pl.length !== expected) {
      throw new Error(`LIST_SESSIONS payload len ${pl.length} != ${expected}`);
    }
    const entries = [];
    for (let i = 0; i < count; i++) {
      const off = 4 + i * 32;
      const sessionId = dv.getBigUint64(off, true);
      const startUtcMs = Number(dv.getBigUint64(off + 8, true));
      const durationMs = dv.getUint32(off + 16, true);
      const byteSize = dv.getUint32(off + 20, true);
      const sampleCount = dv.getUint32(off + 24, true);
      const flags = dv.getUint32(off + 28, true);
      entries.push({
        sessionId,
        sessionIdHex: sessionId.toString(16).padStart(16, "0"),
        startUtcMs,
        durationMs,
        byteSize,
        sampleCount,
        flags,
        verified: (flags & 0x02) !== 0,
      });
    }
    this._log(`LIST_SESSIONS OK: ${entries.length} session(s) on flash`);
    return entries;
  }

  async getHeader(sessionId) {
    const buf = new Uint8Array(8);
    new DataView(buf.buffer).setBigUint64(0, BigInt(sessionId), true);
    const pl = await this._transact(CmdId.GET_HEADER, buf);
    if (pl.length !== GET_HEADER_BYTES) {
      throw new Error(`GET_HEADER length ${pl.length} != ${GET_HEADER_BYTES}`);
    }
    return pl;
  }

  async readChunk(sessionId, offsetBytes, lengthBytes = MAX_CHUNK_BYTES) {
    const buf = new Uint8Array(14);
    const dv = new DataView(buf.buffer);
    dv.setBigUint64(0, BigInt(sessionId), true);
    dv.setUint32(8, offsetBytes >>> 0, true);
    dv.setUint16(12, lengthBytes & 0xffff, true);
    const pl = await this._transact(CmdId.READ_CHUNK, buf);
    if (pl.length < 6) {
      throw new Error(`READ_CHUNK response too short: ${pl.length} B`);
    }
    const rdv = new DataView(pl.buffer, pl.byteOffset, pl.byteLength);
    const rspOff = rdv.getUint32(0, true);
    const actualLen = rdv.getUint16(4, true);
    if (rspOff !== offsetBytes) {
      throw new Error(`READ_CHUNK offset mismatch: ${rspOff} != ${offsetBytes}`);
    }
    const data = pl.slice(6);
    if (data.length !== actualLen) {
      throw new Error(`READ_CHUNK actualLen ${actualLen} != ${data.length}`);
    }
    return data;
  }

  async ackVerify(sessionId, fileCrc32, fileSha256Bytes) {
    const buf = new Uint8Array(44);
    const dv = new DataView(buf.buffer);
    dv.setBigUint64(0, BigInt(sessionId), true);
    dv.setUint32(8, fileCrc32 >>> 0, true);
    buf.set(fileSha256Bytes, 12);
    const pl = await this._transact(CmdId.ACK_VERIFY, buf, { timeoutMs: ACK_VERIFY_TIMEOUT_MS });
    if (pl.length !== 2) {
      throw new Error(`ACK_VERIFY payload len ${pl.length} != 2`);
    }
    return {
      verifiedStatus: pl[0],
      hashMode: pl[1],
    };
  }

  async deleteSession(sessionId, force = false) {
    const buf = new Uint8Array(9);
    const dv = new DataView(buf.buffer);
    dv.setBigUint64(0, BigInt(sessionId), true);
    dv.setUint8(8, force ? 1 : 0);
    const pl = await this._transact(CmdId.DELETE_SESSION, buf);
    if (pl.length !== 4) {
      throw new Error(`DELETE_SESSION payload len ${pl.length} != 4`);
    }
    const freedBytes = new DataView(pl.buffer, pl.byteOffset, pl.byteLength).getUint32(0, true);
    this._log(`DELETE_SESSION OK: freed ${freedBytes} B`);
    return freedBytes;
  }

  async downloadSession(entry, onProgress = null) {
    const sid = BigInt(entry.sessionId);
    const total = Number(entry.byteSize);
    this._log(`Downloading session ${entry.sessionIdHex} (${total} B)...`);
    await this.getHeader(sid);

    const out = new Uint8Array(total);
    let offset = 0;
    while (offset < total) {
      const reqLen = Math.min(MAX_CHUNK_BYTES, total - offset);
      const chunk = await this.readChunk(sid, offset, reqLen);
      if (chunk.length === 0) {
        throw new Error(`Unexpected EOF at offset ${offset} / ${total}`);
      }
      out.set(chunk, offset);
      offset += chunk.length;
      if (onProgress) {
        onProgress(offset, total);
      }
    }

    const fileCrc = crc32Ieee(out);
    const fileSha = await sha256Bytes(out);
    const shaHex = bytesToHex(fileSha);
    const ack = await this.ackVerify(sid, fileCrc, fileSha);
    this._log(
      `ACK_VERIFY OK: crc32=0x${fileCrc.toString(16).padStart(8, "0")}, sha256=${shaHex.slice(0, 12)}..., mode=${ack.hashMode}`,
    );
    return {
      rawBytes: out,
      fileCrc32: fileCrc,
      fileSha256Hex: shaHex,
      verifiedStatus: ack.verifiedStatus,
      hashMode: ack.hashMode,
    };
  }
}
