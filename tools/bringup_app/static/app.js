/**
 * Hockey Sensor Rev 1.0 Bring-Up & Verification Console Frontend.
 * Supports Native BLE (bleak), Browser Web Bluetooth (NUS), Web Serial (USB CDC-ACM),
 * offline .hks upload, and Rev 1.0 Simulator mode.
 */

const NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
const NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
const NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";

const REQ_SYNC = 0xaa55;
const RSP_SYNC = 0x55aa;

const CmdId = Object.freeze({
  LIST_SESSIONS: 0x01,
  GET_HEADER: 0x02,
  READ_CHUNK: 0x03,
  ACK_VERIFY: 0x04,
  DELETE_SESSION: 0x05,
  GET_DEVICE_STATUS: 0x06,
  SET_UTC_TIME: 0x07,
  SET_FACTORY_CAL: 0x08,
});

const STATUS_NAMES = {
  0x00: "OK",
  0x01: "ERR_BAD_CRC",
  0x02: "ERR_UNKNOWN_CMD",
  0x03: "ERR_SESSION_NOT_FOUND",
  0x04: "ERR_OFFSET_OUT_OF_RANGE",
  0x05: "ERR_NOT_VERIFIED",
  0x06: "ERR_FLASH_IO",
  0x07: "ERR_BUSY_RECORDING",
  0x08: "ERR_VERIFY_MISMATCH",
  0x09: "ERR_INVALID_PARAM",
};

const PMIC_BITS = [
  [1 << 0, "VBUS_PRESENT"],
  [1 << 1, "CHARGING"],
  [1 << 2, "CHARGE_DONE"],
  [1 << 3, "NTC_FAULT"],
  [1 << 4, "LOW_BATT"],
  [1 << 5, "THERM_WARN"],
  [1 << 6, "FG_VALID"],
  [1 << 7, "I2C_ERR"],
];

const MILESTONES = [
  { id: "vis_solder", label: "Phase 1: Loupe / microscope check passed on U1–U7, J1, Y1, Y2, A1 (RFANT3216120A5T), and LD1/LD2 polarity (K=Left, A=Right)." },
  { id: "swd_unlock", label: "Phase 4: Recovered CP_NETWORK then CP_APPLICATION at 1.8 V and flashed merged_domains.hex." },
  { id: "led_amber", label: "Phase 5: Boot LED pulses Amber heartbeat (confirms W25N01GWZEIG NAND JEDEC 0xEF 0xBA 0x21 passed)." },
  { id: "usb_enum", label: "Phase 5: USB CDC-ACM enumerated cleanly as 'hockey_sensor' on host." },
  { id: "ble_adv", label: "Phase 5: BLE 'hockey_sensor' advertising NUS and responding to GET_DEVICE_STATUS / SET_UTC_TIME." },
  { id: "sw1_toggle", label: "Phase 5: Short-pressing SW1 toggles Amber heartbeat (Idle) ↔ Green heartbeat (Recording)." },
  { id: "batt_pol", label: "Phase 6: Verified 402025 LiPo polarity (+3.5–4.2 V) & NTC (~10 kΩ) before connecting BT1." },
  { id: "batt_chg", label: "Phase 6: Verified 500 mA VBUS ILIM & ~100 mA (0.5 C) charging (CHARGING + FG_VALID set, NTC_FAULT clear)." },
  { id: "ship_mode", label: "Phase 6: Held SW1 ≥ 3 s → 3 quick Red blinks → released SW1 → VDD_1V8 & VDD_3V0 dropped to 0.00 V; woke cleanly." },
];

// IEEE 802.3 CRC32 table
const CRC32_TABLE = (() => {
  const tbl = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    let c = i;
    for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    tbl[i] = c >>> 0;
  }
  return tbl;
})();

function crc32Ieee(bytes) {
  let crc = 0xffffffff;
  for (let i = 0; i < bytes.length; i++) crc = CRC32_TABLE[(crc ^ bytes[i]) & 0xff] ^ (crc >>> 8);
  return (crc ^ 0xffffffff) >>> 0;
}

async function sha256Bytes(bytes) {
  const copy = new Uint8Array(bytes.byteLength);
  copy.set(bytes);
  return new Uint8Array(await crypto.subtle.digest("SHA-256", copy.buffer));
}

function encodeReq(cmdId, seq, payload = new Uint8Array(0)) {
  const frame = new Uint8Array(6 + payload.length + 4);
  const dv = new DataView(frame.buffer);
  dv.setUint16(0, REQ_SYNC, true);
  dv.setUint8(2, cmdId & 0xff);
  dv.setUint8(3, seq & 0xff);
  dv.setUint16(4, payload.length, true);
  frame.set(payload, 6);
  dv.setUint32(6 + payload.length, crc32Ieee(frame.subarray(0, 6 + payload.length)), true);
  return frame;
}

function decodeRsp(raw) {
  if (raw.length < 12) throw new Error(`Truncated response (${raw.length} B)`);
  const dv = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);
  const sync = dv.getUint16(0, true);
  if (sync !== RSP_SYNC) throw new Error(`Invalid sync 0x${sync.toString(16)}`);
  const cmdId = dv.getUint8(2);
  const status = dv.getUint8(3);
  const seq = dv.getUint8(4);
  const payloadLen = dv.getUint16(6, true);
  const total = 8 + payloadLen + 4;
  if (raw.length !== total) throw new Error(`Length mismatch: got ${raw.length}, expected ${total}`);
  const expCrc = crc32Ieee(raw.subarray(0, 8 + payloadLen));
  const gotCrc = dv.getUint32(8 + payloadLen, true);
  if (expCrc !== gotCrc) throw new Error("Response CRC32 mismatch");
  return { cmdId, status, seq, payload: raw.subarray(8, 8 + payloadLen) };
}

function concatBytes(parts) {
  const total = parts.reduce((acc, p) => acc + p.length, 0);
  const out = new Uint8Array(total);
  let off = 0;
  for (const p of parts) {
    out.set(p, off);
    off += p.length;
  }
  return out;
}

function bytesToBase64(bytes) {
  let bin = "";
  const chunk = 0x8000;
  for (let i = 0; i < bytes.length; i += chunk) {
    bin += String.fromCharCode(...bytes.subarray(i, i + chunk));
  }
  return btoa(bin);
}

function base64ToBytes(b64) {
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}

// ---------------------------------------------------------------------------
// Direct Browser Transports: Web Bluetooth (NUS) & Web Serial (USB CDC-ACM)
// ---------------------------------------------------------------------------

class BrowserFrameCollector {
  constructor() {
    this.buf = new Uint8Array(0);
    this.waiter = null;
  }
  reset() {
    this.buf = new Uint8Array(0);
  }
  push(chunk) {
    this.buf = concatBytes([this.buf, chunk]);
    while (this.buf.length >= 2) {
      if (this.buf[0] === 0xaa && this.buf[1] === 0x55) break;
      this.buf = this.buf.subarray(1);
    }
    if (this.buf.length < 8) return;
    const dv = new DataView(this.buf.buffer, this.buf.byteOffset, this.buf.byteLength);
    const plen = dv.getUint16(6, true);
    const total = 8 + plen + 4;
    if (this.buf.length < total) return;
    const frame = this.buf.slice(0, total);
    this.buf = this.buf.subarray(total);
    if (this.waiter) {
      const resolve = this.waiter;
      this.waiter = null;
      resolve(frame);
    }
  }
  waitFrame(timeoutMs = 8000) {
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this.waiter = null;
        reject(new Error(`Device response timed out after ${timeoutMs} ms`));
      }, timeoutMs);
      this.waiter = (frame) => {
        clearTimeout(timer);
        resolve(frame);
      };
    });
  }
}

class WebBleTransport {
  constructor() {
    this.device = null;
    this.rxChar = null;
    this.txChar = null;
    this.collector = new BrowserFrameCollector();
  }
  get connected() {
    return Boolean(this.device?.gatt?.connected && this.rxChar && this.txChar);
  }
  async connect() {
    if (!navigator.bluetooth) throw new Error("Web Bluetooth is unavailable in this browser (use Chrome/Edge or Native BLE).");
    const dev = await navigator.bluetooth.requestDevice({
      filters: [{ services: [NUS_SERVICE_UUID] }, { namePrefix: "hockey_sensor" }],
      optionalServices: [NUS_SERVICE_UUID],
    });
    const server = await dev.gatt.connect();
    const svc = await server.getPrimaryService(NUS_SERVICE_UUID);
    this.rxChar = await svc.getCharacteristic(NUS_RX_UUID);
    this.txChar = await svc.getCharacteristic(NUS_TX_UUID);
    this.collector.reset();
    this.txChar.addEventListener("characteristicvaluechanged", (e) => {
      const dv = e.target.value;
      this.collector.push(new Uint8Array(dv.buffer, dv.byteOffset, dv.byteLength));
    });
    await this.txChar.startNotifications();
    this.device = dev;
    return dev.name || dev.id;
  }
  disconnect() {
    if (this.device?.gatt?.connected) this.device.gatt.disconnect();
    this.device = this.rxChar = this.txChar = null;
  }
  async exchange(reqBytes, timeoutMs = 8000) {
    if (!this.connected) throw new Error("Web Bluetooth device is not connected.");
    this.collector.reset();
    const wait = this.collector.waitFrame(timeoutMs);
    for (let off = 0; off < reqBytes.length; off += 20) {
      const slice = reqBytes.subarray(off, off + 20);
      if (this.rxChar.writeValueWithoutResponse) {
        await this.rxChar.writeValueWithoutResponse(slice);
      } else {
        await this.rxChar.writeValue(slice);
      }
    }
    return await wait;
  }
}

class WebSerialTransport {
  constructor() {
    this.port = null;
    this.reader = null;
    this.writer = null;
    this.collector = new BrowserFrameCollector();
    this._running = false;
  }
  get connected() {
    return Boolean(this.port && this.writer && this._running);
  }
  async connect() {
    if (!navigator.serial) throw new Error("Web Serial is unavailable in this browser (use Chrome/Edge).");
    const port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200 });
    this.port = port;
    this.writer = port.writable.getWriter();
    this.reader = port.readable.getReader();
    this.collector.reset();
    this._running = true;
    this._readLoop();
    return "USB CDC-ACM";
  }
  async _readLoop() {
    try {
      while (this._running && this.reader) {
        const { value, done } = await this.reader.read();
        if (done) break;
        if (value) this.collector.push(value);
      }
    } catch (_) {
      // Closed cleanly
    } finally {
      this._running = false;
    }
  }
  async disconnect() {
    this._running = false;
    try { if (this.reader) await this.reader.cancel(); } catch (_) {}
    try { if (this.writer) this.writer.releaseLock(); } catch (_) {}
    try { if (this.port) await this.port.close(); } catch (_) {}
    this.port = this.reader = this.writer = null;
  }
  async exchange(reqBytes, timeoutMs = 8000) {
    if (!this.connected) throw new Error("USB CDC-ACM serial port is not open.");
    this.collector.reset();
    const wait = this.collector.waitFrame(timeoutMs);
    await this.writer.write(reqBytes);
    return await wait;
  }
}

class BrowserProtocolClient {
  constructor(transport) {
    this.transport = transport;
    this.seq = 1;
  }
  async call(cmdId, payload = new Uint8Array(0), timeoutMs = 8000) {
    const seq = this.seq;
    this.seq = (this.seq + 1) & 0xff;
    const req = encodeReq(cmdId, seq, payload);
    const t0 = performance.now();
    const rspRaw = await this.transport.exchange(req, timeoutMs);
    const rttMs = Math.round((performance.now() - t0) * 100) / 100;
    const rsp = decodeRsp(rspRaw);
    const cmdName = Object.keys(CmdId).find((k) => CmdId[k] === cmdId) || `0x${cmdId.toString(16)}`;
    const statusName = STATUS_NAMES[rsp.status] || `0x${rsp.status.toString(16)}`;
    const trace = {
      cmd: cmdName,
      cmd_hex: `0x${cmdId.toString(16).padStart(2, "0").toUpperCase()}`,
      seq,
      status: statusName,
      status_code: rsp.status,
      tx_bytes: req.length,
      rx_bytes: rspRaw.length,
      rtt_ms: rttMs,
    };
    if (rsp.cmdId !== cmdId || rsp.seq !== seq) throw new Error("Command/seq mismatch");
    if (rsp.status !== 0) throw new Error(`${cmdName} rejected: ${statusName}`);
    return { payload: rsp.payload, trace };
  }
  async probe() {
    const traces = [];
    const { payload: stPl, trace: tSt } = await this.call(CmdId.GET_DEVICE_STATUS);
    traces.push(tSt);
    const dv = new DataView(stPl.buffer, stPl.byteOffset, stPl.byteLength);
    const fw = dv.getUint32(0, true);
    const hw = dv.getUint16(4, true);
    const vbatt = dv.getUint16(6, true);
    const socX10 = dv.getUint16(8, true);
    const rec = dv.getUint8(10);
    const pmic = dv.getUint8(11);
    const freeKb = dv.getUint32(12, true);
    const utcMs = Number(dv.getBigUint64(16, true));
    const device_status = {
      fw_version: `0x${fw.toString(16).padStart(8, "0").toUpperCase()}`,
      hw_rev: `0x${hw.toString(16).padStart(4, "0").toUpperCase()}`,
      vbatt_mv: vbatt,
      soc_pct: Math.round(socX10) / 10,
      recording_state: rec,
      pmic_status: pmic,
      pmic_status_hex: `0x${pmic.toString(16).padStart(2, "0").toUpperCase()}`,
      pmic_flags: PMIC_BITS.filter(([m]) => (pmic & m) !== 0).map(([, n]) => n),
      flash_free_kb: freeKb,
      utc_ms: utcMs,
    };

    let synced_utc_ms = null;
    let sessions = [];
    if (!rec) {
      const nowPl = new Uint8Array(8);
      new DataView(nowPl.buffer).setBigUint64(0, BigInt(Date.now()), true);
      const { trace: tUtc } = await this.call(CmdId.SET_UTC_TIME, nowPl);
      traces.push(tUtc);
      synced_utc_ms = Date.now();
      const resList = await this.listSessions();
      sessions = resList.sessions;
      traces.push(resList.trace);
    }
    return { device_status, synced_utc_ms, sessions, traces };
  }
  async listSessions() {
    const { payload, trace } = await this.call(CmdId.LIST_SESSIONS);
    const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const count = dv.getUint16(0, true);
    const sessions = [];
    let off = 4;
    for (let i = 0; i < count; i++) {
      const sid = dv.getBigUint64(off, true);
      const startMs = Number(dv.getBigUint64(off + 8, true));
      const durMs = dv.getUint32(off + 16, true);
      const byteSize = dv.getUint32(off + 20, true);
      const samples = dv.getUint32(off + 24, true);
      const flags = dv.getUint32(off + 28, true);
      off += 32;
      sessions.push({
        session_id: Number(sid),
        session_id_bigint: sid,
        session_id_hex: sid.toString(16).padStart(16, "0"),
        start_utc_ms: startMs,
        duration_s: Math.round(durMs / 10) / 100,
        byte_size: byteSize,
        sample_count: samples,
        closed: Boolean(flags & 1),
        verified: Boolean(flags & 2),
        recovered: Boolean(flags & 4),
        flags,
      });
    }
    return { sessions, trace };
  }
  async downloadSession(sessionId, byteSize) {
    const t0 = performance.now();
    const sidBig = BigInt(sessionId);
    const hdrReq = new Uint8Array(8);
    new DataView(hdrReq.buffer).setBigUint64(0, sidBig, true);
    await this.call(CmdId.GET_HEADER, hdrReq);

    const parts = [];
    let offset = 0;
    let chunkCalls = 0;
    while (offset < byteSize) {
      const take = Math.min(2048, byteSize - offset);
      const reqPl = new Uint8Array(14);
      const dv = new DataView(reqPl.buffer);
      dv.setBigUint64(0, sidBig, true);
      dv.setUint32(8, offset, true);
      dv.setUint16(12, take, true);
      const { payload } = await this.call(CmdId.READ_CHUNK, reqPl, 12000);
      const rdv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
      const rxOff = rdv.getUint32(0, true);
      const actLen = rdv.getUint16(4, true);
      if (rxOff !== offset || actLen === 0) throw new Error(`Chunk mismatch at ${offset}`);
      parts.push(payload.slice(6, 6 + actLen));
      offset += actLen;
      chunkCalls++;
    }
    const raw = concatBytes(parts);
    const crc = crc32Ieee(raw);
    const sha = await sha256Bytes(raw);
    const ackPl = new Uint8Array(44);
    const adv = new DataView(ackPl.buffer);
    adv.setBigUint64(0, sidBig, true);
    adv.setUint32(8, crc, true);
    ackPl.set(sha, 12);
    const { payload: ackRsp } = await this.call(CmdId.ACK_VERIFY, ackPl, 60000);
    const elapsedS = Math.max(0.001, (performance.now() - t0) / 1000);
    return {
      raw,
      download: {
        session_id: Number(sessionId),
        byte_size: raw.length,
        chunk_calls: chunkCalls,
        elapsed_s: Math.round(elapsedS * 1000) / 1000,
        throughput_kbps: Math.round((raw.length / 1024 / elapsedS) * 100) / 100,
        file_crc32: `0x${crc.toString(16).padStart(8, "0").toUpperCase()}`,
        ack_verify: {
          performed: true,
          verified_status: ackRsp[0],
          hash_mode: ackRsp[1],
          hash_mode_name: ackRsp[1] === 2 ? "CRC32+SHA256" : "CRC32",
        },
      },
    };
  }
  async deleteSession(sessionId, force = false) {
    const pl = new Uint8Array(9);
    const dv = new DataView(pl.buffer);
    dv.setBigUint64(0, BigInt(sessionId), true);
    dv.setUint8(8, force ? 1 : 0);
    await this.call(CmdId.DELETE_SESSION, pl);
  }
  async setFactoryCal(calBytes288) {
    if (calBytes288.length !== 288) throw new Error(`Expected 288 B cal block, got ${calBytes288.length} B`);
    const { payload, trace } = await this.call(CmdId.SET_FACTORY_CAL, calBytes288, 12000);
    const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const calCrc = dv.getUint32(0, true);
    return { cal_crc32: `0x${calCrc.toString(16).padStart(8, "0").toUpperCase()}`, cal_crc32_int: calCrc, trace };
  }
}

// ---------------------------------------------------------------------------
// Application State & Helpers
// ---------------------------------------------------------------------------

const state = {
  transport: "sim", // "ble" | "web-ble" | "web-serial" | "sim"
  railChecks: [],
  guidedTests: [],
  checklist: { board_serial: "REV1-SN001", notes: "", checks: {}, measurements: {}, test_results: {} },
  activeTestId: "stationary_flat",
  sessions: [],
  nativeBleStatus: null,
  lastAnalysis: null,
  webBle: new WebBleTransport(),
  webSerial: new WebSerialTransport(),
};

const darkSchemeQuery = window.matchMedia("(prefers-color-scheme: dark)");

const $ = (id) => document.getElementById(id);

function announce(msg, isError = false) {
  const el = $("live-status");
  el.textContent = msg;
  el.style.color = isError ? "var(--fail-fg)" : "var(--accent)";
}

async function apiJson(url, opts = {}) {
  const res = await fetch(url, opts);
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.error || `HTTP ${res.status}`);
  return data;
}

function updateConnPill(text, mode = "idle") {
  $("conn-pill-text").textContent = text;
  $("conn-pill").dataset.state = mode;
}

// ---------------------------------------------------------------------------
// Accessible Tabs (Arrow keys, Home/End, click)
// ---------------------------------------------------------------------------

function initTabs() {
  const tablist = $("workflow-tablist");
  const tabs = Array.from(tablist.querySelectorAll('[role="tab"]'));

  function selectTab(targetTab, focusIt = false) {
    for (const tab of tabs) {
      const selected = tab === targetTab;
      tab.setAttribute("aria-selected", String(selected));
      tab.tabIndex = selected ? 0 : -1;
      const panel = $(tab.dataset.panel);
      if (panel) panel.hidden = !selected;
    }
    if (focusIt) targetTab.focus();
    targetTab.scrollIntoView({ block: "nearest", inline: "nearest" });
  }

  tablist.addEventListener("click", (e) => {
    const btn = e.target.closest('[role="tab"]');
    if (btn) selectTab(btn);
  });

  tablist.addEventListener("keydown", (e) => {
    const idx = tabs.indexOf(document.activeElement);
    if (idx === -1) return;
    let next = -1;
    if (e.key === "ArrowRight") next = (idx + 1) % tabs.length;
    else if (e.key === "ArrowLeft") next = (idx - 1 + tabs.length) % tabs.length;
    else if (e.key === "Home") next = 0;
    else if (e.key === "End") next = tabs.length - 1;
    if (next !== -1) {
      e.preventDefault();
      selectTab(tabs[next], true);
    }
  });
}

// ---------------------------------------------------------------------------
// Step 1: Hardware Bring-Up Rails & Milestones
// ---------------------------------------------------------------------------

function gradeMeasurement(rc, rawVal) {
  if (rawVal === undefined || rawVal === null || String(rawVal).trim() === "") {
    return { verdict: "pending", label: "PENDING" };
  }
  const num = Number(rawVal);
  if (Number.isNaN(num)) return { verdict: "fail", label: "INVALID" };
  const ok = num >= rc.min && num <= rc.max;
  return ok ? { verdict: "pass", label: "PASS" } : { verdict: "fail", label: "FAIL" };
}

function updateChecklistProgress() {
  let passed = 0;
  const total = state.railChecks.length + MILESTONES.length;
  for (const rc of state.railChecks) {
    if (gradeMeasurement(rc, state.checklist.measurements[rc.id]).verdict === "pass") passed++;
  }
  for (const m of MILESTONES) {
    if (state.checklist.checks[m.id]) passed++;
  }
  $("checklist-progress").textContent = `${passed} / ${total} checks passed`;
}

let saveTimer = null;
function scheduleChecklistSave(patch) {
  clearTimeout(saveTimer);
  saveTimer = setTimeout(async () => {
    try {
      state.checklist = await apiJson("/api/checklist", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(patch),
      });
      updateChecklistProgress();
    } catch (err) {
      announce(`Could not save checklist: ${err.message}`, true);
    }
  }, 250);
}

function renderBringupStep() {
  $("board-serial").value = state.checklist.board_serial || "REV1-SN001";
  $("board-notes").value = state.checklist.notes || "";

  const tbody = $("rails-tbody");
  tbody.innerHTML = "";
  for (const rc of state.railChecks) {
    const val = state.checklist.measurements[rc.id] ?? "";
    const g = gradeMeasurement(rc, val);
    const tr = document.createElement("tr");
    tr.innerHTML = `
      <td>${rc.phase === "continuity" ? "Phase 1 (Ω)" : "Phase 2 (USB)"}</td>
      <th scope="row">${rc.label}</th>
      <td><code>${rc.probe}</code></td>
      <td>${rc.expected}</td>
      <td>
        <label class="visually-hidden" for="meas-${rc.id}">Measured ${rc.label} (${rc.unit})</label>
        <input type="text" inputmode="decimal" class="meas-input" id="meas-${rc.id}" data-rail-id="${rc.id}" value="${String(val)}" placeholder="${rc.unit}">
        <span class="muted">${rc.unit}</span>
      </td>
      <td><span class="badge" id="verdict-${rc.id}" data-verdict="${g.verdict}">${g.label}</span></td>
    `;
    tbody.appendChild(tr);
  }

  tbody.querySelectorAll(".meas-input").forEach((inp) => {
    inp.addEventListener("input", (e) => {
      const id = e.target.dataset.railId;
      const rc = state.railChecks.find((r) => r.id === id);
      state.checklist.measurements[id] = e.target.value;
      const g = gradeMeasurement(rc, e.target.value);
      const badge = $(`verdict-${id}`);
      badge.dataset.verdict = g.verdict;
      badge.textContent = g.label;
      updateChecklistProgress();
      scheduleChecklistSave({ measurements: { [id]: e.target.value } });
    });
  });

  const mList = $("milestone-list");
  mList.innerHTML = "";
  for (const m of MILESTONES) {
    const row = document.createElement("div");
    row.className = "check-row";
    const checked = Boolean(state.checklist.checks[m.id]);
    row.innerHTML = `
      <input type="checkbox" id="chk-${m.id}" ${checked ? "checked" : ""}>
      <label for="chk-${m.id}">${m.label}</label>
    `;
    row.querySelector("input").addEventListener("change", (e) => {
      state.checklist.checks[m.id] = e.target.checked;
      updateChecklistProgress();
      scheduleChecklistSave({ checks: { [m.id]: e.target.checked } });
    });
    mList.appendChild(row);
  }
  updateChecklistProgress();
}

// ---------------------------------------------------------------------------
// Step 2: Transport Selection, BLE/USB Connect & Protocol Probe
// ---------------------------------------------------------------------------

function syncTransportPanels() {
  $("panel-ble-controls").hidden = state.transport !== "ble";
  $("panel-web-ble-controls").hidden = state.transport !== "web-ble";
  $("panel-web-serial-controls").hidden = state.transport !== "web-serial";
  $("panel-sim-controls").hidden = state.transport !== "sim";

  const isSim = state.transport === "sim";
  $("btn-sim-run").hidden = !isSim;
  $("btn-sim-fault").hidden = !isSim;

  if (state.transport === "sim") {
    updateConnPill("Transport: Rev 1.0 Simulator", "connected");
  } else if (state.transport === "ble") {
    const st = state.nativeBleStatus;
    updateConnPill(
      st?.connected ? `BLE: ${st.device_name}` : "BLE: Not connected",
      st?.connected ? "connected" : "idle",
    );
  } else if (state.transport === "web-ble") {
    updateConnPill(
      state.webBle.connected ? `Web BLE: ${state.webBle.device?.name || "connected"}` : "Web BLE: Not paired",
      state.webBle.connected ? "connected" : "idle",
    );
  } else if (state.transport === "web-serial") {
    updateConnPill(
      state.webSerial.connected ? "USB CDC-ACM: Connected" : "USB Serial: Not open",
      state.webSerial.connected ? "connected" : "idle",
    );
  }
}

function renderDeviceStatus(ds, traces) {
  $("st-fw").textContent = `${ds.fw_version} / ${ds.hw_rev}`;
  $("st-batt").textContent = `${ds.vbatt_mv} mV (${ds.soc_pct.toFixed(1)}%)`;
  $("st-rec").textContent = ds.recording_state ? "RECORDING (Green LED)" : "IDLE (Amber LED)";
  $("st-flash").textContent = `${(ds.flash_free_kb / 1024).toFixed(1)} MiB free`;

  const flagsEl = $("pmic-flags-list");
  flagsEl.innerHTML = "";
  if (!ds.pmic_flags || ds.pmic_flags.length === 0) {
    flagsEl.innerHTML = `<span class="chip">0x00 (none)</span>`;
  } else {
    for (const f of ds.pmic_flags) {
      const span = document.createElement("span");
      const warn = ["NTC_FAULT", "LOW_BATT", "THERM_WARN", "I2C_ERR"].includes(f);
      span.className = `chip ${warn ? "chip-warn" : "chip-ok"}`;
      span.textContent = f;
      flagsEl.appendChild(span);
    }
  }

  const tbody = $("trace-tbody");
  tbody.innerHTML = "";
  for (const t of traces) {
    const tr = document.createElement("tr");
    tr.innerHTML = `
      <td><code>${t.cmd} (${t.cmd_hex})</code></td>
      <td>${t.seq}</td>
      <td><span class="badge" data-verdict="${t.status_code === 0 ? "pass" : "fail"}">${t.status}</span></td>
      <td>${t.tx_bytes} B → ${t.rx_bytes} B</td>
      <td>${t.rtt_ms} ms</td>
    `;
    tbody.appendChild(tr);
  }
}

async function runProbe() {
  announce("Running GET_DEVICE_STATUS, SET_UTC_TIME, and LIST_SESSIONS…");
  try {
    let result;
    if (state.transport === "sim" || state.transport === "ble") {
      result = await apiJson("/api/device/probe", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ transport: state.transport, sync_time: true }),
      });
    } else if (state.transport === "web-ble") {
      const client = new BrowserProtocolClient(state.webBle);
      result = await client.probe();
    } else if (state.transport === "web-serial") {
      const client = new BrowserProtocolClient(state.webSerial);
      result = await client.probe();
    }
    renderDeviceStatus(result.device_status, result.traces);
    state.sessions = result.sessions || [];
    renderSessionsTable();
    announce(`Protocol handshake PASS: ${result.device_status.fw_version}, ${state.sessions.length} session(s) on flash.`);
  } catch (err) {
    announce(`Protocol test failed: ${err.message}`, true);
  }
}

// ---------------------------------------------------------------------------
// Step 3: Session List, Download & Binary Integrity Audit
// ---------------------------------------------------------------------------

function renderSessionsTable() {
  const tbody = $("sessions-tbody");
  tbody.innerHTML = "";
  if (!state.sessions.length) {
    tbody.innerHTML = `<tr><td colspan="6" class="muted">No sessions found on device flash. Press SW1 to record a short test session.</td></tr>`;
    return;
  }
  for (const s of [...state.sessions].reverse()) {
    const tr = document.createElement("tr");
    const flags = [s.closed ? "CLOSED" : "OPEN", s.verified ? "VERIFIED" : "UNVERIFIED"].join(" · ");
    tr.innerHTML = `
      <td><code>#${s.session_id}</code></td>
      <td>${s.duration_s.toFixed(2)} s</td>
      <td>${(s.byte_size / 1024).toFixed(1)} KB</td>
      <td>${s.sample_count}</td>
      <td><span class="chip ${s.verified ? "chip-ok" : ""}">${flags}</span></td>
      <td>
        <div class="inline-actions">
          <button type="button" class="btn btn-sm btn-primary" data-dl-sid="${s.session_id}" data-dl-size="${s.byte_size}">Download &amp; Verify</button>
          <button type="button" class="btn btn-sm btn-ghost" data-del-sid="${s.session_id}">Delete</button>
        </div>
      </td>
    `;
    tbody.appendChild(tr);
  }

  tbody.querySelectorAll("[data-dl-sid]").forEach((btn) => {
    btn.addEventListener("click", () => {
      downloadAndInspect(Number(btn.dataset.dlSid), Number(btn.dataset.dlSize), "free_inspect");
    });
  });
  tbody.querySelectorAll("[data-del-sid]").forEach((btn) => {
    btn.addEventListener("click", () => deleteSession(Number(btn.dataset.delSid)));
  });
}

function renderUploadAudit(dl, analysis) {
  const pill = $("upload-verdict-pill");
  const ok = Boolean(analysis.overall_passed);
  pill.dataset.verdict = ok ? "pass" : "fail";
  pill.textContent = ok ? "PASS — INTEGRITY OK" : "FAIL — CHECK ERRORS";

  $("upload-audit-subtitle").textContent =
    `Session #${analysis.header?.session_id ?? "?"} · ${analysis.duration_s} s · ${analysis.imu_summary.sample_count} IMU samples @ ${analysis.imu_summary.effective_odr_hz} Hz`;

  $("dl-size").textContent = dl
    ? `${(dl.byte_size / 1024).toFixed(1)} KB (${dl.throughput_kbps} KB/s)`
    : `${(analysis.byte_size / 1024).toFixed(1)} KB (file upload)`;
  $("dl-crc").textContent = analysis.whole_file_crc32;
  $("dl-ack").textContent = dl?.ack_verify?.performed
    ? `OK (${dl.ack_verify.hash_mode_name})`
    : "Local file (no device ACK)";
  $("dl-frames").textContent = `${analysis.frame_counts.imu_batch} IMU / ${analysis.frame_counts.aux_env} AUX`;

  const tbody = $("integrity-tbody");
  tbody.innerHTML = "";
  const allChecks = [...analysis.integrity_checks, ...analysis.motion_checks];
  for (const c of allChecks) {
    const tr = document.createElement("tr");
    tr.innerHTML = `
      <th scope="row">${c.name}</th>
      <td><code>${c.measured}</code></td>
      <td>${c.expected}</td>
      <td><span class="badge" data-verdict="${c.passed ? "pass" : "fail"}">${c.passed ? "PASS" : "FAIL"}</span></td>
    `;
    tbody.appendChild(tr);
  }
}

async function downloadAndInspect(sessionId, byteSize, testId = "free_inspect") {
  announce(`Downloading session ${sessionId ?? "(latest)"} and verifying CRC32 + SHA-256…`);
  try {
    let data;
    if (state.transport === "sim" || state.transport === "ble") {
      data = await apiJson("/api/device/download-and-analyze", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          transport: state.transport,
          session_id: sessionId,
          byte_size: byteSize,
          test_id: testId,
          verify: true,
        }),
      });
    } else {
      const tr = state.transport === "web-ble" ? state.webBle : state.webSerial;
      const client = new BrowserProtocolClient(tr);
      let sid = sessionId;
      let sz = byteSize;
      if (!sid) {
        const { sessions } = await client.listSessions();
        if (!sessions.length) throw new Error("No recorded sessions found on device.");
        const latest = sessions.reduce((a, b) => (b.session_id > a.session_id ? b : a));
        sid = latest.session_id;
        sz = latest.byte_size;
      }
      const { raw, download } = await client.downloadSession(sid, sz);
      const res = await apiJson("/api/analyze", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ hks_b64: bytesToBase64(raw), test_id: testId }),
      });
      data = { download, analysis: res.analysis };
    }

    renderUploadAudit(data.download, data.analysis);
    if (testId !== "free_inspect") {
      renderMotionResults(data.analysis);
    }
    state.checklist.test_results[testId] = { overall_passed: data.analysis.overall_passed };
    renderMotionCards();
    announce(
      `${data.analysis.test_meta.title}: ${data.analysis.overall_passed ? "PASS" : "FAIL"} ` +
      `(${data.analysis.imu_summary.sample_count} IMU samples, CRC ${data.analysis.whole_file_crc32}).`,
      !data.analysis.overall_passed,
    );
    return data;
  } catch (err) {
    announce(`Download/verify failed: ${err.message}`, true);
    return null;
  }
}

async function deleteSession(sessionId) {
  try {
    if (state.transport === "sim" || state.transport === "ble") {
      await apiJson("/api/device/delete-session", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ transport: state.transport, session_id: sessionId, force: false }),
      });
    } else {
      const tr = state.transport === "web-ble" ? state.webBle : state.webSerial;
      await new BrowserProtocolClient(tr).deleteSession(sessionId, false);
    }
    announce(`Deleted verified session #${sessionId}.`);
    await runProbe();
  } catch (err) {
    announce(`Delete failed (verify session first): ${err.message}`, true);
  }
}

// ---------------------------------------------------------------------------
// Step 4: Guided Physical Motion Verification Lab & Canvas Waveforms
// ---------------------------------------------------------------------------

function renderMotionCards() {
  const container = $("motion-cards");
  container.innerHTML = "";
  const physicalTests = state.guidedTests.filter((t) => t.id !== "free_inspect");
  for (const t of physicalTests) {
    const saved = state.checklist.test_results?.[t.id];
    const verdict = saved ? (saved.overall_passed ? "pass" : "fail") : "pending";
    const verdictLabel = saved ? (saved.overall_passed ? "PASS" : "FAIL") : "PENDING";
    const btn = document.createElement("button");
    btn.type = "button";
    btn.className = "motion-tile";
    btn.setAttribute("aria-pressed", String(t.id === state.activeTestId));
    btn.innerHTML = `
      <div class="motion-tile-top">
        <strong>${t.order}. ${t.title}</strong>
        <span class="badge" data-verdict="${verdict}">${verdictLabel}</span>
      </div>
      <span class="muted">${t.axes_tested}</span>
    `;
    btn.addEventListener("click", () => {
      state.activeTestId = t.id;
      renderMotionCards();
      renderActiveMotionPrompt();
    });
    container.appendChild(btn);
  }
}

function renderActiveMotionPrompt() {
  const t = state.guidedTests.find((x) => x.id === state.activeTestId);
  if (!t) return;
  $("active-test-title").textContent = `${t.order}. ${t.title}`;
  $("active-test-axes").textContent = `${t.axes_tested} · Suggested duration: ${t.duration_hint}`;
  $("active-test-instruction").textContent = t.instruction;
  $("active-test-expected").textContent = t.expected;

  const saved = state.checklist.test_results?.[t.id];
  const pill = $("motion-verdict-pill");
  if (!saved) {
    pill.dataset.verdict = "pending";
    pill.textContent = "NOT RUN";
  } else {
    pill.dataset.verdict = saved.overall_passed ? "pass" : "fail";
    pill.textContent = saved.overall_passed ? "PASS" : "FAIL";
  }
}

function drawWaveform(canvasId, times, series, colors, unit) {
  const canvas = $(canvasId);
  const ctx = canvas.getContext("2d");
  const w = canvas.width;
  const h = canvas.height;
  const dark = darkSchemeQuery.matches;

  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = dark ? "#111824" : "#f8fafc";
  ctx.fillRect(0, 0, w, h);

  if (!times || times.length < 2 || !series || series.length < 2) {
    ctx.fillStyle = dark ? "#9fb0c6" : "#64748b";
    ctx.font = "13px system-ui, sans-serif";
    ctx.fillText("No telemetry captured yet", 18, h / 2);
    return;
  }

  const isMulti = Array.isArray(series[0]);
  const channels = isMulti ? series[0].length : 1;
  let yMin = Infinity;
  let yMax = -Infinity;
  for (let i = 0; i < series.length; i++) {
    for (let c = 0; c < channels; c++) {
      const v = isMulti ? series[i][c] : series[i];
      if (v < yMin) yMin = v;
      if (v > yMax) yMax = v;
    }
  }
  if (Math.abs(yMax - yMin) < 1e-3) {
    yMin -= 1;
    yMax += 1;
  } else {
    const pad = (yMax - yMin) * 0.12;
    yMin -= pad;
    yMax += pad;
  }

  const padL = 52;
  const padR = 12;
  const padT = 14;
  const padB = 24;
  const plotW = w - padL - padR;
  const plotH = h - padT - padB;
  const tMin = times[0];
  const tSpan = Math.max(0.01, times[times.length - 1] - tMin);

  // Horizontal grid + Y labels
  ctx.strokeStyle = dark ? "#243043" : "#e2e8f0";
  ctx.lineWidth = 1;
  ctx.fillStyle = dark ? "#9fb0c6" : "#475569";
  ctx.font = "11px ui-monospace, monospace";
  for (let k = 0; k <= 4; k++) {
    const frac = k / 4;
    const y = padT + frac * plotH;
    const val = yMax - frac * (yMax - yMin);
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(w - padR, y);
    ctx.stroke();
    ctx.fillText(val.toFixed(1), 4, y + 4);
  }
  ctx.fillText(`0.0 s`, padL, h - 6);
  ctx.fillText(`${tSpan.toFixed(1)} s (${unit})`, w - 108, h - 6);

  // Zero line if visible
  if (yMin < 0 && yMax > 0) {
    const y0 = padT + ((yMax - 0) / (yMax - yMin)) * plotH;
    ctx.strokeStyle = dark ? "#475569" : "#94a3b8";
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(padL, y0);
    ctx.lineTo(w - padR, y0);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  // Series lines
  for (let c = 0; c < channels; c++) {
    ctx.strokeStyle = colors[c % colors.length];
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    for (let i = 0; i < times.length; i++) {
      const x = padL + ((times[i] - tMin) / tSpan) * plotW;
      const v = isMulti ? series[i][c] : series[i];
      const y = padT + ((yMax - v) / (yMax - yMin)) * plotH;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }
}

function renderMotionResults(analysis) {
  state.lastAnalysis = analysis;
  const pill = $("motion-verdict-pill");
  pill.dataset.verdict = analysis.overall_passed ? "pass" : "fail";
  pill.textContent = analysis.overall_passed ? "PASS" : "FAIL";

  const tbody = $("motion-results-tbody");
  tbody.innerHTML = "";
  for (const c of [...analysis.integrity_checks, ...analysis.motion_checks]) {
    const tr = document.createElement("tr");
    tr.innerHTML = `
      <th scope="row">${c.name}</th>
      <td><code>${c.measured}</code></td>
      <td>${c.expected}</td>
      <td><span class="badge" data-verdict="${c.passed ? "pass" : "fail"}">${c.passed ? "PASS" : "FAIL"}</span></td>
    `;
    tbody.appendChild(tr);
  }

  const ch = analysis.charts;
  drawWaveform("chart-accel", ch.imu_t_s, ch.accel_mps2, ["#ef4444", "#16a34a", "#2563eb"], "m/s²");
  drawWaveform("chart-gyro", ch.imu_t_s, ch.gyro_dps, ["#ef4444", "#16a34a", "#2563eb"], "dps");
  drawWaveform("chart-mag", ch.mag_t_s, ch.mag_ut, ["#ef4444", "#16a34a", "#2563eb"], "µT");
  drawWaveform("chart-baro", ch.baro_t_s, ch.pressure_hpa, ["#d97706"], "hPa");

  // Auto-populate calibration bias estimates when clean baseline / mag sweep passes
  if (analysis.overall_passed && analysis.test_id === "stationary_flat" && analysis.imu_summary.accel_mean_mps2) {
    const am = analysis.imu_summary.accel_mean_mps2;
    const gm = analysis.imu_summary.gyro_mean_dps;
    $("cal-acc-x").value = am[0].toFixed(4);
    $("cal-acc-y").value = am[1].toFixed(4);
    $("cal-acc-z").value = (am[2] - 9.80665).toFixed(4);
    const d2r = Math.PI / 180;
    $("cal-gyr-x").value = (gm[0] * d2r).toFixed(5);
    $("cal-gyr-y").value = (gm[1] * d2r).toFixed(5);
    $("cal-gyr-z").value = (gm[2] * d2r).toFixed(5);
  }
  if (analysis.overall_passed && analysis.test_id === "mag_sweep_360" && ch.mag_ut?.length >= 10) {
    const xs = ch.mag_ut.map((r) => r[0]);
    const ys = ch.mag_ut.map((r) => r[1]);
    $("cal-mag-x").value = (0.5 * (Math.max(...xs) + Math.min(...xs))).toFixed(2);
    $("cal-mag-y").value = (0.5 * (Math.max(...ys) + Math.min(...ys))).toFixed(2);
    if (analysis.aux_summary.mag_norm_mean_ut) {
      $("cal-mag-norm").value = analysis.aux_summary.mag_norm_mean_ut.toFixed(1);
    }
  }
}

async function simulateManeuverAndVerify(injectFault = null) {
  const tid = state.activeTestId;
  announce(
    injectFault
      ? `Recording simulated fault (${injectFault}) for ${tid} and running protocol verification…`
      : `Recording simulated clean maneuver (${tid}) and downloading over binary protocol…`,
  );
  try {
    const created = await apiJson("/api/sim/record-maneuver", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ test_id: tid, duration_s: tid === "mag_sweep_360" ? 7.0 : 5.0, inject_fault: injectFault }),
    });
    await downloadAndInspect(created.session_id, created.byte_size, tid);
  } catch (err) {
    announce(`Simulator maneuver failed: ${err.message}`, true);
  }
}

// ---------------------------------------------------------------------------
// Event Wiring & Bootstrap
// ---------------------------------------------------------------------------

async function init() {
  initTabs();

  // Populate capability hints
  $("web-ble-hint").textContent = navigator.bluetooth
    ? "Available in this browser"
    : "Unavailable (use Native BLE or Chrome/Edge)";
  $("web-serial-hint").textContent = navigator.serial
    ? "Available in this browser"
    : "Unavailable (use Chrome/Edge)";

  // Load health, catalog, and persisted bring-up state
  const [health, catalog, checklist] = await Promise.all([
    apiJson("/api/health"),
    apiJson("/api/catalog"),
    apiJson("/api/checklist"),
  ]);
  state.nativeBleStatus = health.ble;
  state.railChecks = catalog.rail_checks;
  state.guidedTests = catalog.guided_tests;
  state.checklist = checklist;

  $("native-ble-hint").textContent = health.ble.available
    ? "bleak installed — ready to scan macOS/OS BLE"
    : "Install bleak: pip3 install bleak";

  // Populate file-upload test selector
  const sel = $("upload-test-select");
  for (const t of state.guidedTests) {
    const opt = document.createElement("option");
    opt.value = t.id;
    opt.textContent = `${t.order}. ${t.title}`;
    if (t.id === "free_inspect") opt.selected = true;
    sel.appendChild(opt);
  }

  renderBringupStep();
  renderMotionCards();
  renderActiveMotionPrompt();
  syncTransportPanels();

  // Board serial / notes autosave
  $("board-serial").addEventListener("input", (e) => scheduleChecklistSave({ board_serial: e.target.value }));
  $("board-notes").addEventListener("input", (e) => scheduleChecklistSave({ notes: e.target.value }));
  $("btn-reset-checklist").addEventListener("click", async () => {
    state.checklist = await apiJson("/api/checklist/reset", { method: "POST" });
    renderBringupStep();
    renderMotionCards();
    renderActiveMotionPrompt();
    announce("Bring-up checklist log reset.");
  });

  // Copy command buttons
  document.querySelectorAll(".btn-copy").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const txt = $(btn.dataset.copyTarget)?.textContent || "";
      await navigator.clipboard.writeText(txt);
      announce("Command copied to clipboard.");
    });
  });

  // Transport radios
  document.querySelectorAll('input[name="transport"]').forEach((radio) => {
    radio.addEventListener("change", (e) => {
      state.transport = e.target.value;
      syncTransportPanels();
    });
  });

  // Native BLE controls
  $("btn-ble-scan").addEventListener("click", async () => {
    announce("Scanning for BLE devices advertising Nordic UART Service (4 s)…");
    try {
      const { devices } = await apiJson("/api/ble/scan", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ timeout_s: 4.0 }),
      });
      const list = $("ble-device-list");
      list.innerHTML = "";
      const sorted = [...devices].sort((a, b) => {
        const aScore = (a.name.toLowerCase().includes("hockey") ? 2 : 0) + (a.has_nus ? 1 : 0);
        const bScore = (b.name.toLowerCase().includes("hockey") ? 2 : 0) + (b.has_nus ? 1 : 0);
        return bScore - aScore || (b.rssi ?? -120) - (a.rssi ?? -120);
      });
      if (!sorted.length) {
        list.innerHTML = `<p class="muted">No BLE peripherals found. Confirm board is powered and flashing succeeded.</p>`;
      }
      for (const d of sorted.slice(0, 15)) {
        const row = document.createElement("div");
        row.className = "device-row";
        row.innerHTML = `
          <div>
            <strong>${d.name || "(unnamed)"}</strong>
            <span class="muted"> · <code>${d.id}</code> · RSSI ${d.rssi ?? "?"} dBm ${d.has_nus ? "· NUS" : ""}</span>
          </div>
          <button type="button" class="btn btn-sm btn-primary">Connect</button>
        `;
        row.querySelector("button").addEventListener("click", async () => {
          announce(`Connecting to ${d.name || d.id}…`);
          try {
            state.nativeBleStatus = await apiJson("/api/ble/connect", {
              method: "POST",
              headers: { "Content-Type": "application/json" },
              body: JSON.stringify({ address: d.id, name: d.name }),
            });
            syncTransportPanels();
            announce(`Connected to ${state.nativeBleStatus.device_name} via Native BLE.`);
            await runProbe();
          } catch (err) {
            announce(`BLE connect failed: ${err.message}`, true);
          }
        });
        list.appendChild(row);
      }
      announce(`BLE scan found ${devices.length} peripheral(s).`);
    } catch (err) {
      announce(`BLE scan error: ${err.message}`, true);
    }
  });

  $("btn-ble-disconnect").addEventListener("click", async () => {
    await apiJson("/api/ble/disconnect", { method: "POST" });
    state.nativeBleStatus = await apiJson("/api/ble/status");
    syncTransportPanels();
    announce("Disconnected Native BLE.");
  });

  // Web Bluetooth controls
  $("btn-web-ble-connect").addEventListener("click", async () => {
    try {
      const name = await state.webBle.connect();
      syncTransportPanels();
      announce(`Paired with ${name} via Web Bluetooth.`);
      await runProbe();
    } catch (err) {
      announce(`Web Bluetooth error: ${err.message}`, true);
    }
  });
  $("btn-web-ble-disconnect").addEventListener("click", () => {
    state.webBle.disconnect();
    syncTransportPanels();
    announce("Disconnected Web Bluetooth.");
  });

  // Web Serial controls
  $("btn-web-serial-connect").addEventListener("click", async () => {
    try {
      await state.webSerial.connect();
      syncTransportPanels();
      announce("Opened USB CDC-ACM serial port.");
      await runProbe();
    } catch (err) {
      announce(`Web Serial error: ${err.message}`, true);
    }
  });
  $("btn-web-serial-disconnect").addEventListener("click", async () => {
    await state.webSerial.disconnect();
    syncTransportPanels();
    announce("Closed USB CDC-ACM port.");
  });

  // Simulator state toggle
  $("sim-usb-only").addEventListener("change", async (e) => {
    await apiJson("/api/sim/state", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ usb_only_no_batt: e.target.checked }),
    });
    await runProbe();
  });

  // Protocol & Session buttons
  $("btn-run-probe").addEventListener("click", runProbe);
  $("btn-refresh-sessions").addEventListener("click", runProbe);

  // Offline .hks file upload
  $("file-upload-form").addEventListener("submit", async (e) => {
    e.preventDefault();
    const file = $("hks-file-input").files?.[0];
    if (!file) return;
    const tid = $("upload-test-select").value;
    announce(`Uploading and auditing ${file.name}…`);
    try {
      const buf = new Uint8Array(await file.arrayBuffer());
      const res = await apiJson("/api/analyze", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ hks_b64: bytesToBase64(buf), test_id: tid }),
      });
      renderUploadAudit(null, res.analysis);
      if (tid !== "free_inspect") renderMotionResults(res.analysis);
      state.checklist.test_results[tid] = { overall_passed: res.analysis.overall_passed };
      renderMotionCards();
      announce(`Audit complete for ${file.name}: ${res.analysis.overall_passed ? "PASS" : "FAIL"}.`, !res.analysis.overall_passed);
    } catch (err) {
      announce(`File audit failed: ${err.message}`, true);
    }
  });

  // Guided Motion Lab actions
  $("btn-fetch-verify").addEventListener("click", () => downloadAndInspect(null, null, state.activeTestId));
  $("btn-sim-run").addEventListener("click", () => simulateManeuverAndVerify(null));
  $("btn-sim-fault").addEventListener("click", () => {
    const faultMap = {
      stationary_flat: "inverted_z",
      orient_x_up: "inverted_z",
      orient_y_up: "bad_crc",
      orient_z_down: "inverted_z",
      gyro_spin_z: "wrong_axis_spin",
      mag_sweep_360: "dead_mag",
    };
    simulateManeuverAndVerify(faultMap[state.activeTestId] || "bad_crc");
  });

  // Factory calibration writer (0x08 SET_FACTORY_CAL)
  $("btn-reset-cal-defaults").addEventListener("click", () => {
    $("cal-acc-x").value = "0.000";
    $("cal-acc-y").value = "0.000";
    $("cal-acc-z").value = "0.000";
    $("cal-gyr-x").value = "0.0000";
    $("cal-gyr-y").value = "0.0000";
    $("cal-gyr-z").value = "0.0000";
    $("cal-mag-x").value = "0.00";
    $("cal-mag-y").value = "0.00";
    $("cal-mag-z").value = "0.00";
    $("cal-mag-norm").value = "51.2";
    $("cal-mag-dip").value = "66.4";
    $("cal-verdict-pill").dataset.verdict = "pending";
    $("cal-verdict-pill").textContent = "DEFAULTS";
    $("cal-crc-status").textContent = "";
  });

  $("factory-cal-form").addEventListener("submit", async (e) => {
    e.preventDefault();
    const payload = {
      accel_bias_mps2: [Number($("cal-acc-x").value), Number($("cal-acc-y").value), Number($("cal-acc-z").value)],
      gyro_bias_rads: [Number($("cal-gyr-x").value), Number($("cal-gyr-y").value), Number($("cal-gyr-z").value)],
      mag_hard_iron_ut: [Number($("cal-mag-x").value), Number($("cal-mag-y").value), Number($("cal-mag-z").value)],
      baseline_mag_norm_ut: Number($("cal-mag-norm").value),
      baseline_mag_dip_deg: Number($("cal-mag-dip").value),
    };
    announce("Packing 288 B calibration block and writing to device NAND (0x08 SET_FACTORY_CAL)…");
    try {
      let res;
      if (state.transport === "sim" || state.transport === "ble") {
        res = await apiJson("/api/device/set-factory-cal", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ transport: state.transport, ...payload }),
        });
      } else {
        const built = await apiJson("/api/cal/build", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
        });
        const tr = state.transport === "web-ble" ? state.webBle : state.webSerial;
        res = await new BrowserProtocolClient(tr).setFactoryCal(base64ToBytes(built.cal_block_b64));
      }
      $("cal-verdict-pill").dataset.verdict = "pass";
      $("cal-verdict-pill").textContent = "FLASHED OK";
      $("cal-crc-status").textContent = `Confirmed NAND cal_crc32 = ${res.cal_crc32}`;
      announce(`SET_FACTORY_CAL (0x08) persisted to device NAND (cal_crc32=${res.cal_crc32}).`);
    } catch (err) {
      $("cal-verdict-pill").dataset.verdict = "fail";
      $("cal-verdict-pill").textContent = "WRITE FAILED";
      announce(`SET_FACTORY_CAL failed: ${err.message}`, true);
    }
  });

  // Re-render waveform canvases when OS color scheme changes
  darkSchemeQuery.addEventListener("change", () => {
    if (state.lastAnalysis) renderMotionResults(state.lastAnalysis);
  });

  // Run an initial simulator probe so Tab 2/3 immediately display live state
  await runProbe();
}

init().catch((err) => announce(`Initialization error: ${err.message}`, true));
