import {
  HksDeviceClient,
  NativeBleHttpTransport,
  SimBleHttpTransport,
  WebBluetoothNusTransport,
  discoverAllBluetoothDevices,
  discoverNrf5340Devices,
  listRememberedBluetoothDevices,
  scoreNrf5340Candidate,
} from "./ble-protocol.js";
import { renderDashboardTrendChart, renderShiftLengthsChart } from "./charts.js";
import { RinkTrackRenderer, SHIFT_PALETTE, STATE_COLORS } from "./rink-canvas.js";

const state = {
  unitSystem: localStorage.getItem("hks_units") || "metric",
  dashboard: null,
  sortBy: "recorded_at_ms",
  sortDir: "desc",
  currentDetail: null,
  selectedShift: 0,
  colorMode: "speed",
  showImpacts: true,
  playing: false,
  playbackIdx: 0,
  playbackSpeed: 2,
  rafId: null,
  lastRafTs: 0,
  bleTransport: null,
  bleClient: null,
  deviceStatus: null,
  deviceSessions: [],
  discoveredBleDevices: new Map(),
  nativeBleAvailable: false,
  nativeBleDevices: new Map(),
  availableSensors: [],
  selectedSensorKey: null,
  userPickedSensor: false,
  bleLogs: [],
  confirmCallback: null,
};

const $ = (id) => document.getElementById(id);

const els = {
  navDashboard: $("nav-dashboard"),
  navGuide: $("nav-guide"),
  unitMetricBtn: $("unit-metric-btn"),
  unitImperialBtn: $("unit-imperial-btn"),
  openSyncBtn: $("open-sync-btn"),
  heroSyncBtn: $("hero-sync-btn"),
  emptySyncBtn: $("empty-sync-btn"),
  guideOpenSyncBtn: $("guide-open-sync-btn"),
  bleStatusDot: $("ble-status-dot"),
  bleStatusLabel: $("ble-status-label"),

  viewDashboard: $("view-dashboard"),
  viewSession: $("view-session"),
  viewGuide: $("view-guide"),
  mainContent: $("main-content"),

  kpiAvgShifts: $("kpi-avg-shifts"),
  kpiTotalGames: $("kpi-total-games"),
  kpiAvgToi: $("kpi-avg-toi"),
  kpiTotalShiftsSub: $("kpi-total-shifts-sub"),
  kpiAvgShiftLen: $("kpi-avg-shift-len"),
  kpiAvgMovingSub: $("kpi-avg-moving-sub"),
  kpiAvgDist: $("kpi-avg-dist"),
  kpiPeakEverSub: $("kpi-peak-ever-sub"),
  kpiTotalDist: $("kpi-total-dist"),
  trendChart: $("dashboard-trend-chart"),
  sessionsCountBadge: $("sessions-count-badge"),
  sessionsEmpty: $("sessions-empty"),
  sessionsTableRegion: $("sessions-table-region"),
  sessionsTbody: $("sessions-tbody"),

  sessionMetaPills: $("session-meta-pills"),
  sessionTitleHeading: $("session-title-heading"),
  sessionNotesText: $("session-notes-text"),
  editSessionBtn: $("edit-session-btn"),
  deleteSessionBtn: $("delete-session-btn"),
  detToi: $("det-toi"),
  detToiSub: $("det-toi-sub"),
  detShiftCount: $("det-shift-count"),
  detShiftLenSub: $("det-shift-len-sub"),
  detAvgShift: $("det-avg-shift"),
  detShiftRangeSub: $("det-shift-range-sub"),
  detMaxSpeed: $("det-max-speed"),
  detPeakAccelSub: $("det-peak-accel-sub"),
  detAvgMoving: $("det-avg-moving"),
  detDistance: $("det-distance"),
  detBatterySub: $("det-battery-sub"),
  rinkSubtitle: $("rink-subtitle"),
  rinkCanvas: $("rink-canvas"),
  shiftFilterBar: $("shift-filter-bar"),
  toggleImpacts: $("toggle-impacts"),
  playPauseBtn: $("play-pause-btn"),
  trackScrubber: $("track-scrubber"),
  playbackTimeLabel: $("playback-time-label"),
  playbackSpeedSelect: $("playback-speed-select"),
  rinkLegend: $("rink-legend"),
  rinkHoverReadout: $("rink-hover-readout"),
  rinkFigcaption: $("rink-figcaption"),
  shiftLengthsChart: $("shift-lengths-chart"),
  shiftsTableMeta: $("shifts-table-meta"),
  shiftsTbody: $("shifts-tbody"),

  syncDialog: $("device-sync-dialog"),
  closeSyncDialogBtn: $("close-sync-dialog-btn"),
  tabBle: $("tab-ble"),
  tabFile: $("tab-file"),
  panelBle: $("panel-ble"),
  panelFile: $("panel-file"),
  bleProposedBanner: $("ble-proposed-banner"),
  bleProposedText: $("ble-proposed-text"),
  blePickerAlert: $("ble-picker-alert"),
  blePickerAlertText: $("ble-picker-alert-text"),
  copyAppUrlBtn: $("copy-app-url-btn"),
  sensorPickerList: $("sensor-picker-list"),
  connectSelectedSensorBtn: $("connect-selected-sensor-btn"),
  scanAllBleBtn: $("scan-all-ble-btn"),
  scanNrfBleBtn: $("scan-nrf-ble-btn"),
  disconnectBleBtn: $("disconnect-ble-btn"),
  bleSupportNote: $("ble-support-note"),
  deviceConnectedBox: $("device-connected-box"),
  devName: $("dev-name"),
  devBatt: $("dev-batt"),
  devFlash: $("dev-flash"),
  devFw: $("dev-fw"),
  syncClockBtn: $("sync-clock-btn"),
  simRecordBtn: $("sim-record-btn"),
  refreshDeviceBtn: $("refresh-device-btn"),
  uploadAllBleBtn: $("upload-all-ble-btn"),
  bleProgressWrap: $("ble-progress-wrap"),
  bleProgressLabel: $("ble-progress-label"),
  bleProgressPct: $("ble-progress-pct"),
  bleProgressBar: $("ble-progress-bar"),
  deviceSessionsTbody: $("device-sessions-tbody"),
  bleLogOutput: $("ble-log-output"),

  fileUploadForm: $("file-upload-form"),
  hksFileInput: $("hks-file-input"),
  fileTitleInput: $("file-title-input"),
  fileNotesInput: $("file-notes-input"),
  fileUploadSubmit: $("file-upload-submit"),

  editDialog: $("edit-session-dialog"),
  closeEditDialogBtn: $("close-edit-dialog-btn"),
  editSessionForm: $("edit-session-form"),
  editTitleInput: $("edit-title-input"),
  editNotesInput: $("edit-notes-input"),

  confirmDialog: $("confirm-dialog"),
  confirmTitle: $("confirm-title"),
  confirmMessage: $("confirm-message"),
  confirmOkBtn: $("confirm-ok-btn"),

  livePolite: $("live-polite"),
  liveAssertive: $("live-assertive"),
  toastContainer: $("toast-container"),
};

// ==================== FORMATTING HELPERS ====================
function announce(text, assertive = false) {
  const target = assertive ? els.liveAssertive : els.livePolite;
  target.textContent = "";
  requestAnimationFrame(() => {
    target.textContent = text;
  });
}

function showToast(message, isError = false) {
  const div = document.createElement("div");
  div.className = `toast${isError ? " is-error" : ""}`;
  div.textContent = message;
  els.toastContainer.appendChild(div);
  announce(message, isError);
  setTimeout(() => div.remove(), 4500);
}

function fmtDurationClock(sec) {
  const s = Math.max(0, Math.round(Number(sec) || 0));
  const m = Math.floor(s / 60);
  const r = s % 60;
  return `${m}:${String(r).padStart(2, "0")}`;
}

function fmtSeconds(sec) {
  return `${(Number(sec) || 0).toFixed(1)} s`;
}

function fmtDistance(meters, compact = false) {
  const m = Number(meters) || 0;
  if (state.unitSystem === "imperial") {
    const ft = m * 3.28084;
    if (ft >= 5280 && !compact) {
      return `${(ft / 5280).toFixed(2)} mi`;
    }
    return `${Math.round(ft).toLocaleString()} ft`;
  }
  if (m >= 1000 && !compact) {
    return `${(m / 1000).toFixed(2)} km`;
  }
  return `${Math.round(m).toLocaleString()} m`;
}

function fmtSpeed(mps) {
  const v = Number(mps) || 0;
  if (state.unitSystem === "imperial") {
    return `${(v * 2.23694).toFixed(1)} mph`;
  }
  return `${(v * 3.6).toFixed(1)} km/h`;
}

function fmtSpeedSecondary(mps) {
  return `${(Number(mps) || 0).toFixed(2)} m/s`;
}

function fmtDate(ms) {
  if (!ms) return "Unknown";
  return new Date(ms).toLocaleDateString(undefined, {
    month: "short",
    day: "numeric",
    year: "numeric",
  });
}

function fmtDateTime(ms) {
  if (!ms) return "Unknown";
  return new Date(ms).toLocaleString(undefined, {
    month: "short",
    day: "numeric",
    hour: "2-digit",
    minute: "2-digit",
  });
}

function fmtBytes(bytes) {
  const b = Number(bytes) || 0;
  if (b >= 1024 * 1024) return `${(b / (1024 * 1024)).toFixed(2)} MB`;
  if (b >= 1024) return `${(b / 1024).toFixed(1)} KB`;
  return `${b} B`;
}

// ==================== API HELPERS ====================
async function apiJson(url, options = {}) {
  const resp = await fetch(url, options);
  const text = await resp.text();
  let data = null;
  try {
    data = text ? JSON.parse(text) : {};
  } catch {
    throw new Error(`Unexpected response from ${url}`);
  }
  if (!resp.ok) {
    throw new Error(data?.error || `HTTP ${resp.status}`);
  }
  return data;
}

async function uploadHksBytesToServer(rawBytes, { source = "ble", title = "", notes = "" } = {}) {
  const headers = {
    "Content-Type": "application/octet-stream",
    "X-Session-Source": source,
  };
  if (title) headers["X-Session-Title"] = title;
  if (notes) headers["X-Session-Notes"] = notes;
  return await apiJson("/api/sessions/upload", {
    method: "POST",
    headers,
    body: rawBytes,
  });
}

// ==================== RINK CANVAS ====================
const rinkRenderer = new RinkTrackRenderer(els.rinkCanvas, {
  onHoverPoint: (pt) => {
    if (!pt) {
      els.rinkHoverReadout.textContent =
        "Hover or scrub along the track to inspect speed and position.";
      return;
    }
    const shiftLabel = pt.shift > 0 ? `Shift ${pt.shift}` : "Bench";
    els.rinkHoverReadout.textContent =
      `t=${pt.t.toFixed(1)}s | ${shiftLabel} (${pt.state}) | ${fmtSpeed(pt.speed)} (${pt.speed.toFixed(2)} m/s) | x=${pt.x.toFixed(1)}m, y=${pt.y.toFixed(1)}m | ${pt.accelG.toFixed(1)}g`;
  },
});

// ==================== DASHBOARD RENDERING ====================
function renderDashboard() {
  if (!state.dashboard) return;
  const { overall, sessions } = state.dashboard;

  els.kpiAvgShifts.textContent =
    overall.game_count > 0 ? overall.avg_shifts_per_game.toFixed(1) : "0.0";
  els.kpiTotalGames.textContent = `${overall.game_count} ${overall.game_count === 1 ? "game" : "games"} stored`;
  els.kpiAvgToi.textContent =
    overall.game_count > 0 ? fmtDurationClock(overall.avg_ice_time_per_game_s) : "0:00";
  els.kpiTotalShiftsSub.textContent = `Across ${overall.total_shifts} total shifts`;
  els.kpiAvgShiftLen.textContent =
    overall.total_shifts > 0 ? fmtSeconds(overall.avg_shift_length_s) : "0.0 s";
  els.kpiAvgMovingSub.textContent =
    overall.game_count > 0 ? `Avg moving ${fmtSpeed(overall.avg_speed_moving_mps)}` : "No moving data";
  els.kpiAvgDist.textContent =
    overall.game_count > 0 ? fmtDistance(overall.avg_distance_per_game_m) : fmtDistance(0);
  els.kpiPeakEverSub.textContent =
    overall.game_count > 0 ? `Peak speed ${fmtSpeed(overall.max_speed_ever_mps)}` : "No speed data";
  els.kpiTotalDist.textContent = fmtDistance(overall.total_distance_m);

  els.sessionsCountBadge.textContent = `${sessions.length} ${sessions.length === 1 ? "session" : "sessions"}`;
  renderDashboardTrendChart(els.trendChart, sessions, state.unitSystem);

  if (sessions.length === 0) {
    els.sessionsEmpty.hidden = false;
    els.sessionsTableRegion.hidden = true;
    return;
  }
  els.sessionsEmpty.hidden = true;
  els.sessionsTableRegion.hidden = false;

  const sorted = [...sessions].sort((a, b) => {
    const av = a[state.sortBy];
    const bv = b[state.sortBy];
    const cmp =
      typeof av === "string" ? av.localeCompare(String(bv)) : Number(av) - Number(bv);
    return state.sortDir === "asc" ? cmp : -cmp;
  });

  document.querySelectorAll("#sessions-table .sort-btn").forEach((btn) => {
    btn.classList.toggle("is-sorted", btn.dataset.sort === state.sortBy);
  });

  els.sessionsTbody.innerHTML = "";
  for (const s of sorted) {
    const tr = document.createElement("tr");
    tr.dataset.sessionId = s.id;

    const th = document.createElement("th");
    th.scope = "row";
    const titleLink = document.createElement("a");
    titleLink.href = `#/session/${s.id}`;
    titleLink.textContent = s.title;
    titleLink.style.display = "block";
    titleLink.style.color = "inherit";
    titleLink.style.textDecoration = "none";
    th.appendChild(titleLink);
    tr.appendChild(th);

    const tdDate = document.createElement("td");
    tdDate.textContent = fmtDate(s.recorded_at_ms);
    tr.appendChild(tdDate);

    const tdShifts = document.createElement("td");
    tdShifts.textContent = String(s.shift_count);
    tr.appendChild(tdShifts);

    const tdToi = document.createElement("td");
    tdToi.textContent = fmtDurationClock(s.total_ice_time_s);
    tr.appendChild(tdToi);

    const tdAvgShift = document.createElement("td");
    tdAvgShift.textContent = fmtSeconds(s.avg_shift_length_s);
    tr.appendChild(tdAvgShift);

    const tdDist = document.createElement("td");
    tdDist.textContent = fmtDistance(s.total_distance_m, true);
    tr.appendChild(tdDist);

    const tdMaxSpd = document.createElement("td");
    tdMaxSpd.textContent = fmtSpeed(s.max_speed_mps);
    tr.appendChild(tdMaxSpd);

    const tdAct = document.createElement("td");
    const actWrap = document.createElement("div");
    actWrap.className = "row-actions";

    const viewBtn = document.createElement("a");
    viewBtn.href = `#/session/${s.id}`;
    viewBtn.className = "btn btn-secondary btn-sm";
    viewBtn.textContent = "Inspect";
    actWrap.appendChild(viewBtn);

    const delBtn = document.createElement("button");
    delBtn.type = "button";
    delBtn.className = "btn btn-danger btn-sm";
    delBtn.textContent = "Delete";
    delBtn.addEventListener("click", (e) => {
      e.stopPropagation();
      confirmDeleteStoredSession(s);
    });
    actWrap.appendChild(delBtn);

    tdAct.appendChild(actWrap);
    tr.appendChild(tdAct);

    tr.addEventListener("click", (e) => {
      if (e.target.closest("button, a")) return;
      location.hash = `#/session/${s.id}`;
    });
    els.sessionsTbody.appendChild(tr);
  }
}

async function loadDashboard() {
  state.dashboard = await apiJson("/api/dashboard");
  renderDashboard();
  if (state.bleClient) {
    renderDeviceSessionsTable();
  }
}

// ==================== SESSION DETAIL VIEW ====================
function stopPlayback() {
  state.playing = false;
  if (state.rafId) {
    cancelAnimationFrame(state.rafId);
    state.rafId = null;
  }
  els.playPauseBtn.textContent = "Play Track";
}

function updatePlaybackUI() {
  if (!state.currentDetail) return;
  const pts = state.currentDetail.trajectory || [];
  const total = pts.length;
  if (total === 0) {
    els.playbackTimeLabel.textContent = "0:00 / 0:00";
    return;
  }
  const idx = Math.max(0, Math.min(total - 1, state.playbackIdx));
  els.trackScrubber.max = String(total - 1);
  els.trackScrubber.value = String(idx);
  const tCur = pts[idx][0];
  const tEnd = pts[total - 1][0];
  els.playbackTimeLabel.textContent = `${fmtDurationClock(tCur)} / ${fmtDurationClock(tEnd)}`;
}

function renderRinkLegend() {
  els.rinkLegend.innerHTML = "";
  if (state.colorMode === "speed") {
    const wrap = document.createElement("div");
    wrap.className = "legend-gradient";
    wrap.innerHTML = `<span>0</span><span class="legend-bar"></span><span>${fmtSpeed(
      state.currentDetail?.session.max_speed_mps || 9.0,
    )}</span>`;
    els.rinkLegend.appendChild(wrap);
  } else if (state.colorMode === "state") {
    for (const stName of ["STRIDING", "GLIDING", "STOPPING", "IMPACT"]) {
      const item = document.createElement("span");
      item.className = "legend-item";
      item.innerHTML = `<span class="legend-swatch" style="background:${STATE_COLORS[stName]}"></span>${stName}`;
      els.rinkLegend.appendChild(item);
    }
  } else {
    const shifts = state.currentDetail?.shifts || [];
    for (const sh of shifts) {
      const color = SHIFT_PALETTE[(sh.shift_number - 1) % SHIFT_PALETTE.length];
      const item = document.createElement("span");
      item.className = "legend-item";
      item.innerHTML = `<span class="legend-swatch" style="background:${color}"></span>Shift ${sh.shift_number}`;
      els.rinkLegend.appendChild(item);
    }
  }
}

function selectShift(shiftNum) {
  state.selectedShift = shiftNum;
  if (!state.currentDetail) return;

  els.shiftFilterBar.querySelectorAll(".shift-pill").forEach((pill) => {
    const isMatch = Number(pill.dataset.shift) === shiftNum;
    pill.classList.toggle("is-active", isMatch);
    pill.setAttribute("aria-pressed", isMatch ? "true" : "false");
  });

  els.shiftsTbody.querySelectorAll("tr").forEach((row) => {
    row.classList.toggle("is-selected", Number(row.dataset.shift) === shiftNum);
  });

  renderShiftLengthsChart(
    els.shiftLengthsChart,
    state.currentDetail.shifts,
    shiftNum,
    (chosen) => selectShift(chosen),
  );

  // If isolating a shift, ensure scrubber reaches at least the end of that shift
  if (shiftNum > 0) {
    const sh = state.currentDetail.shifts.find((s) => s.shift_number === shiftNum);
    if (sh) {
      const pts = state.currentDetail.trajectory;
      let endIdx = pts.length - 1;
      for (let i = pts.length - 1; i >= 0; i--) {
        if (pts[i][0] <= sh.end_s) {
          endIdx = i;
          break;
        }
      }
      state.playbackIdx = endIdx;
      updatePlaybackUI();
    }
  }

  rinkRenderer.setFilter({
    selectedShift: shiftNum,
    colorMode: state.colorMode,
    showImpacts: state.showImpacts,
    progressIndex: state.playbackIdx,
  });
}

function renderSessionDetail() {
  const detail = state.currentDetail;
  if (!detail) return;
  const { session: s, rink, shifts, trajectory } = detail;

  els.sessionMetaPills.innerHTML = "";
  const pills = [
    { text: fmtDateTime(s.recorded_at_ms), cls: "badge" },
    { text: rink.label || s.rink_preset, cls: "badge badge-ble" },
    { text: `Device ${s.device_id}`, cls: "badge" },
    { text: `Source: ${s.source.toUpperCase()}`, cls: "badge" },
  ];
  for (const p of pills) {
    const span = document.createElement("span");
    span.className = p.cls;
    span.textContent = p.text;
    els.sessionMetaPills.appendChild(span);
  }

  els.sessionTitleHeading.textContent = s.title;
  els.sessionNotesText.textContent = s.notes || "No session notes recorded.";

  const pctIce =
    s.total_duration_s > 0 ? ((s.total_ice_time_s / s.total_duration_s) * 100).toFixed(0) : "0";
  els.detToi.textContent = fmtDurationClock(s.total_ice_time_s);
  els.detToiSub.textContent = `${pctIce}% of ${fmtDurationClock(s.total_duration_s)} session`;

  els.detShiftCount.textContent = String(s.shift_count);
  els.detShiftLenSub.textContent = `Total ${shifts.length} detected shifts`;

  els.detAvgShift.textContent = fmtSeconds(s.avg_shift_length_s);
  if (shifts.length > 0) {
    const durs = shifts.map((sh) => sh.duration_s);
    els.detShiftRangeSub.textContent = `Range ${Math.min(...durs).toFixed(1)} – ${Math.max(...durs).toFixed(1)} s`;
  } else {
    els.detShiftRangeSub.textContent = "No shifts";
  }

  els.detMaxSpeed.textContent = fmtSpeed(s.max_speed_mps);
  els.detPeakAccelSub.textContent = `Peak impact ${(s.peak_accel_mps2 / 9.80665).toFixed(1)} g (${fmtSpeedSecondary(s.max_speed_mps)})`;

  els.detAvgMoving.textContent = fmtSpeed(s.avg_speed_moving_mps);
  els.detDistance.textContent = fmtDistance(s.total_distance_m);
  els.detBatterySub.textContent = `Battery used: ${s.battery_used_pct.toFixed(1)}%`;

  els.rinkSubtitle.textContent = `${rink.label} (${rink.length_m.toFixed(1)} × ${rink.width_m.toFixed(1)} m) • ${trajectory.length} fused track points`;
  els.rinkFigcaption.textContent = `Skating track overlay for ${s.title}: ${s.shift_count} shifts totaling ${fmtDistance(s.total_distance_m)}, max speed ${fmtSpeed(s.max_speed_mps)}, moving average ${fmtSpeed(s.avg_speed_moving_mps)}.`;

  // Shift filter pills
  els.shiftFilterBar.innerHTML = "";
  const allBtn = document.createElement("button");
  allBtn.type = "button";
  allBtn.className = `shift-pill${state.selectedShift === 0 ? " is-active" : ""}`;
  allBtn.dataset.shift = "0";
  allBtn.setAttribute("aria-pressed", state.selectedShift === 0 ? "true" : "false");
  allBtn.textContent = `All Shifts (${shifts.length})`;
  allBtn.addEventListener("click", () => selectShift(0));
  els.shiftFilterBar.appendChild(allBtn);

  for (const sh of shifts) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.className = `shift-pill${state.selectedShift === sh.shift_number ? " is-active" : ""}`;
    btn.dataset.shift = String(sh.shift_number);
    btn.setAttribute("aria-pressed", state.selectedShift === sh.shift_number ? "true" : "false");
    btn.textContent = `Shift ${sh.shift_number} (${sh.duration_s.toFixed(1)}s)`;
    btn.addEventListener("click", () => selectShift(sh.shift_number));
    els.shiftFilterBar.appendChild(btn);
  }

  // Shifts table
  els.shiftsTableMeta.textContent = `${shifts.length} shifts`;
  els.shiftsTbody.innerHTML = "";
  for (const sh of shifts) {
    const tr = document.createElement("tr");
    tr.dataset.shift = String(sh.shift_number);
    if (state.selectedShift === sh.shift_number) tr.classList.add("is-selected");

    const th = document.createElement("th");
    th.scope = "row";
    th.textContent = `Shift ${sh.shift_number}`;
    tr.appendChild(th);

    const cells = [
      `${fmtDurationClock(sh.start_s)} – ${fmtDurationClock(sh.end_s)}`,
      fmtSeconds(sh.duration_s),
      fmtDistance(sh.distance_m, true),
      fmtSpeed(sh.peak_speed_mps),
      fmtSpeed(sh.avg_speed_moving_mps),
      `${(sh.peak_accel_mps2 / 9.80665).toFixed(1)} g`,
    ];
    for (const val of cells) {
      const td = document.createElement("td");
      td.textContent = val;
      tr.appendChild(td);
    }

    tr.addEventListener("click", () => {
      selectShift(state.selectedShift === sh.shift_number ? 0 : sh.shift_number);
    });
    els.shiftsTbody.appendChild(tr);
  }

  renderShiftLengthsChart(els.shiftLengthsChart, shifts, state.selectedShift, (chosen) =>
    selectShift(chosen),
  );
  renderRinkLegend();
  updatePlaybackUI();
}

async function openSessionDetail(sessionId) {
  stopPlayback();
  const detail = await apiJson(`/api/sessions/${encodeURIComponent(sessionId)}`);
  state.currentDetail = detail;
  state.selectedShift = 0;
  state.playbackIdx = Math.max(0, (detail.trajectory?.length || 1) - 1);

  els.viewDashboard.hidden = true;
  els.viewGuide.hidden = true;
  els.viewSession.hidden = false;
  els.navDashboard.removeAttribute("aria-current");
  els.navGuide.removeAttribute("aria-current");

  renderSessionDetail();
  rinkRenderer.setData({
    rink: detail.rink,
    points: detail.trajectory,
    maxSpeedMps: detail.session.max_speed_mps,
  });
  rinkRenderer.setFilter({
    selectedShift: 0,
    colorMode: state.colorMode,
    showImpacts: state.showImpacts,
    progressIndex: state.playbackIdx,
  });
}

function showDashboardView() {
  stopPlayback();
  state.currentDetail = null;
  els.viewSession.hidden = true;
  els.viewGuide.hidden = true;
  els.viewDashboard.hidden = false;
  els.navDashboard.setAttribute("aria-current", "page");
  els.navGuide.removeAttribute("aria-current");
  renderDashboard();
}

function showGuideView() {
  stopPlayback();
  state.currentDetail = null;
  els.viewSession.hidden = true;
  els.viewDashboard.hidden = true;
  els.viewGuide.hidden = false;
  els.navDashboard.removeAttribute("aria-current");
  els.navGuide.setAttribute("aria-current", "page");
}

async function handleRoute() {
  const hash = location.hash || "#/";
  if (hash === "#/guide") {
    showGuideView();
    return;
  }
  const match = /^#\/session\/([^/]+)$/.exec(hash);
  if (match) {
    try {
      await openSessionDetail(decodeURIComponent(match[1]));
    } catch (err) {
      showToast(`Could not load session: ${err.message}`, true);
      location.hash = "#/";
    }
    return;
  }
  showDashboardView();
}

// ==================== PLAYBACK LOOP ====================
function startPlayback() {
  if (!state.currentDetail || !state.currentDetail.trajectory.length) return;
  const maxIdx = state.currentDetail.trajectory.length - 1;
  if (state.playbackIdx >= maxIdx) {
    state.playbackIdx = 0;
  }
  state.playing = true;
  state.lastRafTs = performance.now();
  els.playPauseBtn.textContent = "Pause";

  const step = (now) => {
    if (!state.playing || !state.currentDetail) return;
    const dt = (now - state.lastRafTs) / 1000.0;
    state.lastRafTs = now;
    const hz = state.currentDetail.sample_hz || 10;
    const advance = Math.max(1, Math.round(dt * hz * state.playbackSpeed));
    state.playbackIdx = Math.min(maxIdx, state.playbackIdx + advance);
    updatePlaybackUI();
    rinkRenderer.setFilter({ progressIndex: state.playbackIdx });
    if (state.playbackIdx >= maxIdx) {
      stopPlayback();
      return;
    }
    state.rafId = requestAnimationFrame(step);
  };
  state.rafId = requestAnimationFrame(step);
}

// ==================== BLUETOOTH & UPLOAD WORKFLOW ====================
function appendBleLog(line) {
  const ts = new Date().toLocaleTimeString();
  state.bleLogs.push(`[${ts}] ${line}`);
  if (state.bleLogs.length > 80) state.bleLogs.shift();
  els.bleLogOutput.textContent = state.bleLogs.join("\n");
  els.bleLogOutput.scrollTop = els.bleLogOutput.scrollHeight;
}

function updateBleHeaderStatus() {
  const connected = Boolean(state.bleClient && state.bleTransport?.connected);
  els.bleStatusDot.classList.toggle("is-connected", connected);
  els.bleStatusDot.classList.toggle("is-disconnected", !connected);
  els.bleStatusLabel.textContent = connected
    ? state.bleTransport.isSimulated
      ? "Sim Sensor Ready"
      : "Sensor Connected"
    : "Connect Sensor";
  els.disconnectBleBtn.hidden = !connected;
  els.deviceConnectedBox.hidden = !connected;
  els.simRecordBtn.hidden = !(connected && state.bleTransport?.isSimulated);
}

function getUploadedHexIds() {
  const set = new Set();
  for (const s of state.dashboard?.sessions || []) {
    if (s.session_id_hex) set.add(String(s.session_id_hex).toLowerCase());
  }
  return set;
}

function renderDeviceSessionsTable() {
  const uploaded = getUploadedHexIds();
  els.deviceSessionsTbody.innerHTML = "";

  if (state.deviceSessions.length === 0) {
    const tr = document.createElement("tr");
    const td = document.createElement("td");
    td.colSpan = 6;
    td.textContent = "No sessions stored on sensor flash.";
    tr.appendChild(td);
    els.deviceSessionsTbody.appendChild(tr);
    return;
  }

  for (const entry of state.deviceSessions) {
    const tr = document.createElement("tr");
    const isUploaded = uploaded.has(entry.sessionIdHex.toLowerCase());

    const th = document.createElement("th");
    th.scope = "row";
    th.textContent = `#${entry.sessionId.toString()} (${entry.sessionIdHex.slice(-6)})`;
    tr.appendChild(th);

    const tdRec = document.createElement("td");
    tdRec.textContent = fmtDateTime(entry.startUtcMs);
    tr.appendChild(tdRec);

    const tdDur = document.createElement("td");
    tdDur.textContent = fmtDurationClock(entry.durationMs / 1000);
    tr.appendChild(tdDur);

    const tdSize = document.createElement("td");
    tdSize.textContent = fmtBytes(entry.byteSize);
    tr.appendChild(tdSize);

    const tdSt = document.createElement("td");
    const badge = document.createElement("span");
    badge.className = `badge ${isUploaded ? "badge-ok" : "badge-warn"}`;
    badge.textContent = isUploaded ? "Stored" : "New on Device";
    tdSt.appendChild(badge);
    tr.appendChild(tdSt);

    const tdAct = document.createElement("td");
    const wrap = document.createElement("div");
    wrap.className = "row-actions";

    const upBtn = document.createElement("button");
    upBtn.type = "button";
    upBtn.className = "btn btn-primary btn-sm";
    upBtn.textContent = isUploaded ? "Re-sync" : "Upload";
    upBtn.addEventListener("click", () => uploadDeviceSession(entry));
    wrap.appendChild(upBtn);

    const delBtn = document.createElement("button");
    delBtn.type = "button";
    delBtn.className = "btn btn-danger btn-sm";
    delBtn.textContent = "Erase";
    delBtn.addEventListener("click", () => eraseDeviceSession(entry));
    wrap.appendChild(delBtn);

    tdAct.appendChild(wrap);
    tr.appendChild(tdAct);
    els.deviceSessionsTbody.appendChild(tr);
  }
}

async function refreshConnectedDevice() {
  if (!state.bleClient) return;
  const st = await state.bleClient.getDeviceStatus();
  state.deviceStatus = st;
  els.devName.textContent = state.bleTransport.name;
  els.devBatt.textContent = `${st.socPct.toFixed(1)}% (${st.vbattMv} mV)`;
  els.devFlash.textContent = `${(st.flashFreeKb / 1024).toFixed(1)} MB`;
  els.devFw.textContent = `0x${st.fwVersion.toString(16).padStart(8, "0")}`;
  state.deviceSessions = await state.bleClient.listSessions();
  renderDeviceSessionsTable();
}

async function connectTransport(transport) {
  if (state.bleTransport) {
    await state.bleTransport.disconnect().catch(() => {});
  }
  state.bleLogs = [];
  els.bleLogOutput.textContent = "Connecting...";
  try {
    await transport.connect();
    state.bleTransport = transport;
    state.bleClient = new HksDeviceClient(transport, {
      onLog: (m) => appendBleLog(m),
    });
    updateBleHeaderStatus();
    await refreshConnectedDevice();
    showToast(`Connected to ${transport.name}`);
  } catch (err) {
    state.bleTransport = null;
    state.bleClient = null;
    updateBleHeaderStatus();
    appendBleLog(`ERROR: ${err.message}`);
    showToast(err.message, true);
  }
}

async function uploadDeviceSession(entry) {
  if (!state.bleClient) return;
  els.bleProgressWrap.hidden = false;
  els.bleProgressBar.value = 0;
  els.bleProgressLabel.textContent = `Downloading session #${entry.sessionId}...`;
  els.bleProgressPct.textContent = "0%";

  try {
    const dl = await state.bleClient.downloadSession(entry, (done, total) => {
      const pct = Math.min(100, Math.round((done / Math.max(1, total)) * 100));
      els.bleProgressBar.value = pct;
      els.bleProgressPct.textContent = `${pct}%`;
    });

    els.bleProgressLabel.textContent = "Running ES-EKF + RTS sensor fusion...";
    const src = state.bleTransport?.isSimulated ? "sim-ble" : "ble";
    const res = await uploadHksBytesToServer(dl.rawBytes, { source: src });
    await loadDashboard();
    renderDeviceSessionsTable();
    showToast(
      res.duplicate
        ? `Session "${res.session.title}" is already stored.`
        : `Uploaded "${res.session.title}" (${res.session.shift_count} shifts, ${fmtDistance(res.session.total_distance_m)}).`,
    );
  } catch (err) {
    appendBleLog(`UPLOAD ERROR: ${err.message}`);
    showToast(`Upload failed: ${err.message}`, true);
  } finally {
    els.bleProgressWrap.hidden = true;
  }
}

async function uploadAllNewFromDevice() {
  if (!state.bleClient) return;
  const uploaded = getUploadedHexIds();
  const pending = state.deviceSessions.filter(
    (e) => !uploaded.has(e.sessionIdHex.toLowerCase()),
  );
  if (pending.length === 0) {
    showToast("All device sessions are already stored.");
    return;
  }
  for (const entry of pending) {
    await uploadDeviceSession(entry);
  }
}

function openConfirmDialog({ title, message, okLabel = "Delete", onConfirm }) {
  els.confirmTitle.textContent = title;
  els.confirmMessage.textContent = message;
  els.confirmOkBtn.textContent = okLabel;
  state.confirmCallback = onConfirm;
  els.confirmDialog.showModal();
}

function confirmDeleteStoredSession(session) {
  openConfirmDialog({
    title: "Delete Stored Session?",
    message: `Permanently delete "${session.title}" and its reconstructed rink tracks from local storage?`,
    okLabel: "Delete Session",
    onConfirm: async () => {
      await apiJson(`/api/sessions/${encodeURIComponent(session.id)}`, { method: "DELETE" });
      showToast(`Deleted "${session.title}".`);
      await loadDashboard();
      if (state.currentDetail?.session.id === session.id) {
        location.hash = "#/";
      }
    },
  });
}

function eraseDeviceSession(entry) {
  openConfirmDialog({
    title: "Erase Session from Sensor Flash?",
    message: `Erase session #${entry.sessionId} (${fmtBytes(entry.byteSize)}) from the connected sensor's flash memory?`,
    okLabel: "Erase from Flash",
    onConfirm: async () => {
      if (!state.bleClient) return;
      await state.bleClient.deleteSession(entry.sessionId, true);
      await refreshConnectedDevice();
      showToast(`Erased session #${entry.sessionId} from sensor flash.`);
    },
  });
}

// ==================== DIALOG LIGHT DISMISS FALLBACK ====================
function installClosedByFallback() {
  if ("closedBy" in HTMLDialogElement.prototype) return;
  const outside = (e, dialog) => {
    const r = dialog.getBoundingClientRect();
    return e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom;
  };
  for (const dialog of document.querySelectorAll('dialog[closedby="any"]')) {
    let pressedOutside = false;
    dialog.addEventListener("pointerdown", (e) => {
      pressedOutside = outside(e, dialog);
    });
    dialog.addEventListener("pointerup", (e) => {
      if (pressedOutside && outside(e, dialog)) dialog.close();
    });
  }
}

// ==================== EVENT WIRING ====================
function setUnitSystem(system) {
  state.unitSystem = system;
  localStorage.setItem("hks_units", system);
  els.unitMetricBtn.classList.toggle("is-active", system === "metric");
  els.unitMetricBtn.setAttribute("aria-pressed", system === "metric" ? "true" : "false");
  els.unitImperialBtn.classList.toggle("is-active", system === "imperial");
  els.unitImperialBtn.setAttribute("aria-pressed", system === "imperial" ? "true" : "false");
  renderDashboard();
  if (state.currentDetail) {
    renderSessionDetail();
    renderRinkLegend();
  }
}

function switchSyncTab(tabName) {
  const isBle = tabName === "ble";
  els.tabBle.classList.toggle("is-active", isBle);
  els.tabBle.setAttribute("aria-selected", isBle ? "true" : "false");
  els.tabFile.classList.toggle("is-active", !isBle);
  els.tabFile.setAttribute("aria-selected", !isBle ? "true" : "false");
  els.panelBle.hidden = !isBle;
  els.panelFile.hidden = isBle;
}

async function refreshAvailableSensors() {
  const remembered = await listRememberedBluetoothDevices();
  for (const dev of remembered) {
    if (dev?.id) {
      state.discoveredBleDevices.set(dev.id, dev);
    }
  }

  const candidates = [];
  for (const [id, dev] of state.nativeBleDevices.entries()) {
    const name = dev.name || `BLE Device (${id.slice(0, 8)})`;
    const matchInfo = scoreNrf5340Candidate({
      name,
      id,
      hasNus: Boolean(dev.has_nus),
      isSimulated: false,
    });
    const rssiTxt = dev.rssi !== null && dev.rssi !== undefined ? ` • ${dev.rssi} dBm` : "";
    candidates.push({
      key: `native:${id}`,
      kind: "native-ble",
      name,
      sub: `macOS BLE • ${id.slice(0, 14)}${rssiTxt} • ${matchInfo.reason}`,
      isSimulated: false,
      address: id,
      device: null,
      matchInfo,
    });
  }

  for (const [id, dev] of state.discoveredBleDevices.entries()) {
    const name = dev.name || `BLE Device (${id.slice(0, 8)})`;
    const matchInfo = scoreNrf5340Candidate({ name, id, hasNus: false, isSimulated: false });
    candidates.push({
      key: `ble:${id}`,
      kind: "web-ble",
      name,
      sub: `Web Bluetooth • ID ${id.slice(0, 12)} • ${matchInfo.reason}`,
      isSimulated: false,
      address: id,
      device: dev,
      matchInfo,
    });
  }

  const simMatch = scoreNrf5340Candidate({
    name: "hockey_sensor (Simulated BLE)",
    id: "sim-nrf5340",
    hasNus: true,
    isSimulated: true,
  });
  candidates.push({
    key: "sim:nrf5340",
    kind: "sim-ble",
    name: "hockey_sensor (Simulated nRF5340)",
    sub: `Local Virtual Sensor • NUS 6e400001 • ${simMatch.reason}`,
    isSimulated: true,
    address: null,
    device: null,
    matchInfo: simMatch,
  });

  candidates.sort((a, b) => b.matchInfo.score - a.matchInfo.score);
  state.availableSensors = candidates;

  if (
    !state.userPickedSensor ||
    !candidates.some((c) => c.key === state.selectedSensorKey)
  ) {
    const proposed = candidates.find((c) => c.matchInfo.isNrf5340Match) || candidates[0];
    state.selectedSensorKey = proposed ? proposed.key : null;
  }

  renderSensorPicker();
}

function renderSensorPicker() {
  const candidates = state.availableSensors;
  const proposed = candidates.find((c) => c.matchInfo.isNrf5340Match) || null;
  if (proposed) {
    els.bleProposedBanner.hidden = false;
    els.bleProposedText.textContent = `${proposed.name} — ${proposed.matchInfo.reason}`;
  } else {
    els.bleProposedBanner.hidden = true;
  }

  els.sensorPickerList.innerHTML = "";
  for (const cand of candidates) {
    const isSel = cand.key === state.selectedSensorKey;
    const label = document.createElement("label");
    label.className = `sensor-card${isSel ? " is-selected" : ""}`;

    const radio = document.createElement("input");
    radio.type = "radio";
    radio.name = "sensor-choice";
    radio.value = cand.key;
    radio.checked = isSel;
    radio.addEventListener("change", () => {
      state.selectedSensorKey = cand.key;
      state.userPickedSensor = true;
      renderSensorPicker();
    });
    label.appendChild(radio);

    const main = document.createElement("div");
    main.className = "sensor-card-main";

    const titleRow = document.createElement("div");
    titleRow.className = "sensor-card-title";
    const nameSpan = document.createElement("span");
    nameSpan.textContent = cand.name;
    titleRow.appendChild(nameSpan);

    const badge = document.createElement("span");
    badge.className = cand.matchInfo.isNrf5340Match
      ? cand.isSimulated
        ? "badge badge-ble"
        : "badge badge-recommended"
      : "badge";
    badge.textContent = cand.matchInfo.label;
    titleRow.appendChild(badge);
    main.appendChild(titleRow);

    const sub = document.createElement("div");
    sub.className = "sensor-card-sub";
    sub.textContent = cand.sub;
    main.appendChild(sub);

    label.appendChild(main);
    els.sensorPickerList.appendChild(label);
  }
}

async function connectSelectedSensor() {
  const chosen = state.availableSensors.find((c) => c.key === state.selectedSensorKey);
  if (!chosen) {
    showToast("Select a sensor first or scan for Bluetooth devices.", true);
    return;
  }
  if (chosen.kind === "sim-ble") {
    await connectTransport(new SimBleHttpTransport());
    return;
  }
  if (chosen.kind === "native-ble") {
    await connectTransport(
      new NativeBleHttpTransport({ address: chosen.address, name: chosen.name }),
    );
    return;
  }
  await connectTransport(
    new WebBluetoothNusTransport({
      device: chosen.device,
      onDisconnect: () => {
        state.bleClient = null;
        updateBleHeaderStatus();
        showToast("Bluetooth sensor disconnected.", true);
      },
    }),
  );
}

async function scanNativeBleDevices({ filterNrf5340 = false } = {}) {
  els.blePickerAlert.hidden = true;
  els.scanAllBleBtn.disabled = true;
  els.scanNrfBleBtn.disabled = true;
  appendBleLog("Scanning nearby Bluetooth Low Energy devices via local backend...");
  try {
    const res = await apiJson("/api/ble/scan", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ timeout_s: 4.0 }),
    });
    state.nativeBleDevices.clear();
    const list = res.devices || [];
    for (const d of list) {
      if (d?.id) {
        state.nativeBleDevices.set(d.id, d);
      }
    }
    state.userPickedSensor = false;
    await refreshAvailableSensors();
    if (filterNrf5340) {
      const nrf = state.availableSensors.find(
        (c) => c.kind === "native-ble" && c.matchInfo.isNrf5340Match,
      );
      if (nrf) {
        state.selectedSensorKey = nrf.key;
        renderSensorPicker();
      }
    }
    appendBleLog(`Native BLE scan found ${list.length} device(s). Select one above and click Connect Selected Sensor.`);
    if (list.length === 0) {
      showToast("No BLE devices found nearby. Ensure your hockey_sensor LED is Solid Amber.", true);
    }
  } catch (err) {
    appendBleLog(`NATIVE SCAN ERROR: ${err.message}`);
    showToast(err.message, true);
  } finally {
    els.scanAllBleBtn.disabled = false;
    els.scanNrfBleBtn.disabled = false;
  }
}

async function scanAndSelectDevice(discoverFn, { filterNrf5340 = false } = {}) {
  if (state.nativeBleAvailable) {
    await scanNativeBleDevices({ filterNrf5340 });
    return;
  }

  els.blePickerAlert.hidden = true;
  const startedAt = performance.now();
  try {
    const dev = await discoverFn();
    if (!dev) return;
    if (dev.id) {
      state.discoveredBleDevices.set(dev.id, dev);
      state.selectedSensorKey = `ble:${dev.id}`;
      state.userPickedSensor = true;
    }
    await refreshAvailableSensors();
    await connectSelectedSensor();
  } catch (err) {
    const elapsedMs = Math.round(performance.now() - startedAt);
    if (err?.name === "NotFoundError") {
      if (elapsedMs < 400) {
        const msg =
          `This embedded browser tab blocked or auto-cancelled the Web Bluetooth device chooser (${elapsedMs} ms). ` +
          `To scan and pair physical Bluetooth sensors: (1) open http://localhost:8000 in Google Chrome or Microsoft Edge, ` +
          `or (2) run "pip3 install bleak" in your terminal and restart the server for direct macOS Bluetooth scanning inside this tab, ` +
          `or (3) select the Simulated nRF5340 sensor above.`;
        els.blePickerAlertText.textContent = msg;
        els.blePickerAlert.hidden = false;
        appendBleLog(
          `Web Bluetooth chooser auto-cancelled in ${elapsedMs} ms (${err.message || "NotFoundError"}). Open http://localhost:8000 in Chrome/Edge or install bleak.`,
        );
        showToast("Embedded tab blocked Web Bluetooth chooser — open in Chrome/Edge or install bleak.", true);
      } else {
        appendBleLog("Bluetooth picker closed without selecting a device.");
      }
      return;
    }
    appendBleLog(`SCAN ERROR (${elapsedMs} ms): ${err.message}`);
    showToast(err.message, true);
  }
}

function wireEvents() {
  installClosedByFallback();

  els.unitMetricBtn.addEventListener("click", () => setUnitSystem("metric"));
  els.unitImperialBtn.addEventListener("click", () => setUnitSystem("imperial"));

  const openSyncModal = async () => {
    els.blePickerAlert.hidden = true;
    try {
      const nativeStatus = await apiJson("/api/ble/status");
      state.nativeBleAvailable = Boolean(nativeStatus?.available);
    } catch {
      state.nativeBleAvailable = false;
    }

    const hasWebBle = Boolean(navigator.bluetooth);
    const canScan = state.nativeBleAvailable || hasWebBle;
    if (state.nativeBleAvailable) {
      els.bleSupportNote.textContent =
        "Native macOS Bluetooth scanner active: click 'Scan All Bluetooth Devices' to populate all nearby sensors in the picker above and propose your nRF5340 pod.";
    } else if (hasWebBle) {
      els.bleSupportNote.textContent =
        "Click 'Scan All Bluetooth Devices' in Chrome/Edge to choose from all nearby BLE sensors, or 'Quick-Find nRF5340' to filter for hockey_sensor / nRF5340 pods.";
    } else {
      els.bleSupportNote.textContent =
        "Web Bluetooth API is unavailable in this browser. Open http://localhost:8000 in Chrome/Edge, install 'bleak' on the server, or connect the Simulated nRF5340 Sensor above.";
    }
    els.scanAllBleBtn.disabled = !canScan;
    els.scanNrfBleBtn.disabled = !canScan;
    await refreshAvailableSensors();
    els.syncDialog.showModal();
  };

  els.copyAppUrlBtn.addEventListener("click", async () => {
    const url = window.location.origin;
    try {
      await navigator.clipboard.writeText(url);
      showToast(`Copied ${url} — paste in Google Chrome or Edge to use Web Bluetooth.`);
    } catch {
      showToast(`Open ${url} in Google Chrome or Edge.`);
    }
  });

  els.openSyncBtn.addEventListener("click", openSyncModal);
  els.heroSyncBtn.addEventListener("click", openSyncModal);
  els.emptySyncBtn.addEventListener("click", openSyncModal);
  if (els.guideOpenSyncBtn) {
    els.guideOpenSyncBtn.addEventListener("click", openSyncModal);
  }
  els.closeSyncDialogBtn.addEventListener("click", () => els.syncDialog.close("close"));

  els.syncDialog.addEventListener("close", () => {
    els.syncDialog.returnValue = "";
  });

  els.tabBle.addEventListener("click", () => switchSyncTab("ble"));
  els.tabFile.addEventListener("click", () => switchSyncTab("file"));

  els.connectSelectedSensorBtn.addEventListener("click", connectSelectedSensor);
  els.scanAllBleBtn.addEventListener("click", () =>
    scanAndSelectDevice(discoverAllBluetoothDevices, { filterNrf5340: false }),
  );
  els.scanNrfBleBtn.addEventListener("click", () =>
    scanAndSelectDevice(discoverNrf5340Devices, { filterNrf5340: true }),
  );
  els.disconnectBleBtn.addEventListener("click", async () => {
    if (state.bleTransport) {
      await state.bleTransport.disconnect();
    }
    state.bleTransport = null;
    state.bleClient = null;
    state.deviceSessions = [];
    updateBleHeaderStatus();
    appendBleLog("Disconnected.");
  });

  els.syncClockBtn.addEventListener("click", async () => {
    if (!state.bleClient) return;
    try {
      await state.bleClient.setUtcTime(Date.now());
      showToast("Device UTC clock synchronized.");
    } catch (err) {
      showToast(err.message, true);
    }
  });

  els.refreshDeviceBtn.addEventListener("click", async () => {
    try {
      await refreshConnectedDevice();
    } catch (err) {
      showToast(err.message, true);
    }
  });

  els.simRecordBtn.addEventListener("click", async () => {
    try {
      els.simRecordBtn.disabled = true;
      const created = await apiJson("/api/sim-ble/record", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ rink_preset: "NHL_200X85FT", num_shifts: 3, duration_s: 130 }),
      });
      await refreshConnectedDevice();
      showToast(`Simulated new game #${created.session_id} on virtual flash.`);
    } catch (err) {
      showToast(err.message, true);
    } finally {
      els.simRecordBtn.disabled = false;
    }
  });

  els.uploadAllBleBtn.addEventListener("click", uploadAllNewFromDevice);

  els.fileUploadForm.addEventListener("submit", async (e) => {
    e.preventDefault();
    const file = els.hksFileInput.files?.[0];
    if (!file) return;
    els.fileUploadSubmit.disabled = true;
    els.fileUploadSubmit.textContent = "Processing...";
    try {
      const buf = new Uint8Array(await file.arrayBuffer());
      const res = await uploadHksBytesToServer(buf, {
        source: "file",
        title: els.fileTitleInput.value.trim(),
        notes: els.fileNotesInput.value.trim(),
      });
      await loadDashboard();
      els.fileUploadForm.reset();
      els.syncDialog.close("uploaded");
      showToast(`Stored "${res.session.title}".`);
      location.hash = `#/session/${res.session.id}`;
    } catch (err) {
      showToast(`File import failed: ${err.message}`, true);
    } finally {
      els.fileUploadSubmit.disabled = false;
      els.fileUploadSubmit.textContent = "Process & Store Session";
    }
  });

  // Sortable columns
  document.querySelectorAll("#sessions-table .sort-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const key = btn.dataset.sort;
      if (state.sortBy === key) {
        state.sortDir = state.sortDir === "asc" ? "desc" : "asc";
      } else {
        state.sortBy = key;
        state.sortDir = key === "title" ? "asc" : "desc";
      }
      renderDashboard();
    });
  });

  // Rink controls
  document.querySelectorAll("[data-color-mode]").forEach((btn) => {
    btn.addEventListener("click", () => {
      state.colorMode = btn.dataset.colorMode;
      document.querySelectorAll("[data-color-mode]").forEach((b) => {
        const active = b === btn;
        b.classList.toggle("is-active", active);
        b.setAttribute("aria-pressed", active ? "true" : "false");
      });
      renderRinkLegend();
      rinkRenderer.setFilter({ colorMode: state.colorMode });
    });
  });

  els.toggleImpacts.addEventListener("change", () => {
    state.showImpacts = els.toggleImpacts.checked;
    rinkRenderer.setFilter({ showImpacts: state.showImpacts });
  });

  els.playPauseBtn.addEventListener("click", () => {
    if (state.playing) stopPlayback();
    else startPlayback();
  });

  els.trackScrubber.addEventListener("input", () => {
    stopPlayback();
    state.playbackIdx = Number(els.trackScrubber.value);
    updatePlaybackUI();
    rinkRenderer.setFilter({ progressIndex: state.playbackIdx });
  });

  els.playbackSpeedSelect.addEventListener("change", () => {
    state.playbackSpeed = Number(els.playbackSpeedSelect.value) || 2;
  });

  // Edit & Delete session
  els.editSessionBtn.addEventListener("click", () => {
    if (!state.currentDetail) return;
    els.editTitleInput.value = state.currentDetail.session.title;
    els.editNotesInput.value = state.currentDetail.session.notes || "";
    els.editDialog.showModal();
  });

  els.closeEditDialogBtn.addEventListener("click", () => els.editDialog.close("cancel"));

  els.editDialog.addEventListener("close", async () => {
    const action = els.editDialog.returnValue;
    els.editDialog.returnValue = "";
    if (action !== "save" || !state.currentDetail) return;
    try {
      const sid = state.currentDetail.session.id;
      const res = await apiJson(`/api/sessions/${encodeURIComponent(sid)}`, {
        method: "PATCH",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          title: els.editTitleInput.value.trim(),
          notes: els.editNotesInput.value.trim(),
        }),
      });
      state.currentDetail.session = res.session;
      renderSessionDetail();
      await loadDashboard();
      showToast("Session details updated.");
    } catch (err) {
      showToast(err.message, true);
    }
  });

  els.deleteSessionBtn.addEventListener("click", () => {
    if (state.currentDetail) {
      confirmDeleteStoredSession(state.currentDetail.session);
    }
  });

  els.confirmDialog.addEventListener("close", async () => {
    const val = els.confirmDialog.returnValue;
    els.confirmDialog.returnValue = "";
    const cb = state.confirmCallback;
    state.confirmCallback = null;
    if (val === "confirm" && cb) {
      try {
        await cb();
      } catch (err) {
        showToast(err.message, true);
      }
    }
  });

  window.addEventListener("hashchange", handleRoute);
}

async function init() {
  setUnitSystem(state.unitSystem);
  updateBleHeaderStatus();
  wireEvents();
  try {
    await loadDashboard();
    await handleRoute();
  } catch (err) {
    showToast(`Failed to initialize dashboard: ${err.message}`, true);
  }
}

init();
