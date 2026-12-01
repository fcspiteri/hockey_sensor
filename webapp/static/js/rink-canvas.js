/**
 * Interactive 2D Ice Rink & Skating Trajectory Canvas Renderer.
 * Coordinate frame W: center ice = (0, 0), +X = attacking right, +Y = home bench side.
 */

const STATE_COLORS = {
  STRIDING: "#22c55e",
  GLIDING: "#38bdf8",
  STOPPING: "#f97316",
  IMPACT: "#ef4444",
  BENCH: "#64748b",
  UNKNOWN: "#a855f7",
};

const SHIFT_PALETTE = [
  "#38bdf8",
  "#22c55e",
  "#f97316",
  "#e879f9",
  "#facc15",
  "#fb7185",
  "#2dd4bf",
  "#a78bfa",
];

function lerpColor(c1, c2, t) {
  const r = Math.round(c1[0] + (c2[0] - c1[0]) * t);
  const g = Math.round(c1[1] + (c2[1] - c1[1]) * t);
  const b = Math.round(c1[2] + (c2[2] - c1[2]) * t);
  return `rgb(${r}, ${g}, ${b})`;
}

function speedToColor(speedMps, maxSpeedMps) {
  const norm = Math.max(0, Math.min(1, speedMps / Math.max(maxSpeedMps, 6.0)));
  const stops = [
    [56, 189, 248],  // cyan
    [34, 197, 94],   // green
    [250, 204, 21],  // yellow
    [249, 115, 22],  // orange
    [239, 68, 68],   // red
  ];
  const scaled = norm * (stops.length - 1);
  const idx = Math.min(stops.length - 2, Math.floor(scaled));
  return lerpColor(stops[idx], stops[idx + 1], scaled - idx);
}

export class RinkTrackRenderer {
  constructor(canvas, { onHoverPoint = null } = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.onHoverPoint = onHoverPoint;

    this.rink = null;
    this.points = [];
    this.maxSpeedMps = 9.0;
    this.selectedShift = 0; // 0 = all shifts
    this.colorMode = "speed"; // "speed" | "state" | "shift"
    this.showImpacts = true;
    this.progressIndex = 0;
    this.hoverPoint = null;
    this._view = null;

    this._ro = new ResizeObserver(() => this.resize());
    this._ro.observe(this.canvas);
    this.canvas.addEventListener("pointermove", (e) => this._handlePointerMove(e));
    this.canvas.addEventListener("pointerleave", () => {
      if (this.hoverPoint) {
        this.hoverPoint = null;
        if (this.onHoverPoint) this.onHoverPoint(null);
        this.render();
      }
    });
  }

  setData({ rink, points, maxSpeedMps }) {
    this.rink = rink;
    // Unpack compact rows: [t, x, y, speed, accel_g, state, shift_number]
    this.points = (points || []).map((row, idx) => ({
      idx,
      t: row[0],
      x: row[1],
      y: row[2],
      speed: row[3],
      accelG: row[4],
      state: row[5],
      shift: row[6],
    }));
    this.maxSpeedMps = Math.max(6.0, Number(maxSpeedMps) || 9.0);
    this.selectedShift = 0;
    this.progressIndex = Math.max(0, this.points.length - 1);
    this.hoverPoint = null;
    this.resize();
  }

  setFilter({ selectedShift, colorMode, showImpacts, progressIndex }) {
    if (selectedShift !== undefined) this.selectedShift = selectedShift;
    if (colorMode !== undefined) this.colorMode = colorMode;
    if (showImpacts !== undefined) this.showImpacts = showImpacts;
    if (progressIndex !== undefined) this.progressIndex = progressIndex;
    this.render();
  }

  getFilteredPoints() {
    if (this.selectedShift === 0) {
      return this.points;
    }
    return this.points.filter((p) => p.shift === this.selectedShift);
  }

  resize() {
    const rect = this.canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const cssW = Math.max(320, Math.round(rect.width || 960));
    const cssH = Math.max(200, Math.round(cssW / 2.25));
    this.canvas.width = Math.round(cssW * dpr);
    this.canvas.height = Math.round(cssH * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this._cssW = cssW;
    this._cssH = cssH;
    this.render();
  }

  _computeTransform() {
    if (!this.rink) return null;
    const L = this.rink.length_m;
    const W = this.rink.width_m;
    const padX = 28;
    const padY = 24;
    const availW = Math.max(100, this._cssW - padX * 2);
    const availH = Math.max(80, this._cssH - padY * 2);
    const scale = Math.min(availW / L, availH / W);
    const cx = this._cssW / 2;
    const cy = this._cssH / 2;
    return {
      scale,
      cx,
      cy,
      toPx: (x, y) => [cx + x * scale, cy - y * scale],
      toWorld: (px, py) => [(px - cx) / scale, (cy - py) / scale],
    };
  }

  _drawRoundedRinkPath(ctx, tr) {
    const L = this.rink.length_m;
    const W = this.rink.width_m;
    const R = this.rink.corner_radius_m;
    const [x0, y0] = tr.toPx(-L / 2, W / 2);
    const pxW = L * tr.scale;
    const pxH = W * tr.scale;
    const pxR = R * tr.scale;
    ctx.beginPath();
    ctx.roundRect(x0, y0, pxW, pxH, pxR);
  }

  _drawRinkBase(ctx, tr) {
    const L = this.rink.length_m;
    const W = this.rink.width_m;
    const goalFromBoards = this.rink.goal_line_from_boards_m;
    const blueFromBoards = this.rink.blue_line_from_boards_m;
    const scale = tr.scale;

    ctx.clearRect(0, 0, this._cssW, this._cssH);

    // Subtle arena dark surround
    ctx.fillStyle = "#091224";
    ctx.fillRect(0, 0, this._cssW, this._cssH);

    // Ice sheet surface
    this._drawRoundedRinkPath(ctx, tr);
    const iceGrad = ctx.createLinearGradient(0, 0, 0, this._cssH);
    iceGrad.addColorStop(0, "#eff7fd");
    iceGrad.addColorStop(0.5, "#f8fbff");
    iceGrad.addColorStop(1, "#e7f2fb");
    ctx.fillStyle = iceGrad;
    ctx.fill();

    // Clip ice markings inside boards
    ctx.save();
    this._drawRoundedRinkPath(ctx, tr);
    ctx.clip();

    // Goal lines
    const xGoalL = -L / 2 + goalFromBoards;
    const xGoalR = L / 2 - goalFromBoards;
    ctx.strokeStyle = "rgba(200, 16, 46, 0.72)";
    ctx.lineWidth = Math.max(1.5, 0.08 * scale);
    for (const xg of [xGoalL, xGoalR]) {
      const [px, yTop] = tr.toPx(xg, W / 2);
      const [, yBot] = tr.toPx(xg, -W / 2);
      ctx.beginPath();
      ctx.moveTo(px, yTop);
      ctx.lineTo(px, yBot);
      ctx.stroke();
    }

    // Blue lines
    const xBlueL = -L / 2 + blueFromBoards;
    const xBlueR = L / 2 - blueFromBoards;
    ctx.strokeStyle = "rgba(0, 56, 168, 0.72)";
    ctx.lineWidth = Math.max(3, 0.305 * scale);
    for (const xb of [xBlueL, xBlueR]) {
      const [px, yTop] = tr.toPx(xb, W / 2);
      const [, yBot] = tr.toPx(xb, -W / 2);
      ctx.beginPath();
      ctx.moveTo(px, yTop);
      ctx.lineTo(px, yBot);
      ctx.stroke();
    }

    // Center red line
    const [xCenter, yTop] = tr.toPx(0, W / 2);
    const [, yBot] = tr.toPx(0, -W / 2);
    ctx.strokeStyle = "rgba(200, 16, 46, 0.78)";
    ctx.lineWidth = Math.max(3, 0.305 * scale);
    ctx.beginPath();
    ctx.moveTo(xCenter, yTop);
    ctx.lineTo(xCenter, yBot);
    ctx.stroke();

    // Center faceoff circle (radius 4.572 m)
    const [cx, cy] = tr.toPx(0, 0);
    ctx.strokeStyle = "rgba(0, 56, 168, 0.65)";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(cx, cy, 4.572 * scale, 0, Math.PI * 2);
    ctx.stroke();
    ctx.fillStyle = "#0038a8";
    ctx.beginPath();
    ctx.arc(cx, cy, Math.max(2.5, 0.22 * scale), 0, Math.PI * 2);
    ctx.fill();

    // End-zone faceoff circles & dots
    const dotX = L / 2 - goalFromBoards - 6.096;
    const dotY = 6.7056;
    const circleR = 4.572 * scale;
    ctx.strokeStyle = "rgba(200, 16, 46, 0.52)";
    ctx.lineWidth = 1.4;
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const [fx, fy] = tr.toPx(sx * dotX, sy * dotY);
        ctx.beginPath();
        ctx.arc(fx, fy, circleR, 0, Math.PI * 2);
        ctx.stroke();
        ctx.fillStyle = "rgba(200, 16, 46, 0.72)";
        ctx.beginPath();
        ctx.arc(fx, fy, Math.max(2.2, 0.18 * scale), 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // Neutral zone faceoff dots
    const neutX = Math.max(2.0, Math.abs(xBlueR) - 1.524);
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const [nx, ny] = tr.toPx(sx * neutX, sy * dotY);
        ctx.fillStyle = "rgba(200, 16, 46, 0.72)";
        ctx.beginPath();
        ctx.arc(nx, ny, Math.max(2.2, 0.16 * scale), 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // Goal creases (1.83 m radius semi-circle facing center ice)
    const creaseR = 1.8288 * scale;
    ctx.fillStyle = "rgba(56, 189, 248, 0.35)";
    ctx.strokeStyle = "rgba(200, 16, 46, 0.75)";
    ctx.lineWidth = 1.4;
    const [gLx, gLy] = tr.toPx(xGoalL, 0);
    ctx.beginPath();
    ctx.arc(gLx, gLy, creaseR, -Math.PI / 2, Math.PI / 2);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    const [gRx, gRy] = tr.toPx(xGoalR, 0);
    ctx.beginPath();
    ctx.arc(gRx, gRy, creaseR, Math.PI / 2, (3 * Math.PI) / 2);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    ctx.restore();

    // Rink boards border
    this._drawRoundedRinkPath(ctx, tr);
    ctx.strokeStyle = "#1e293b";
    ctx.lineWidth = 3;
    ctx.stroke();

    // Bench gate marker
    const gate = this.rink.bench_gate_xy_m || [-6.0, W / 2];
    const [gx, gy] = tr.toPx(gate[0], gate[1]);
    ctx.fillStyle = "#16a34a";
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.rect(gx - 8, gy - 4, 16, 8);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = "#475569";
    ctx.font = "600 10px Inter, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("BENCH GATE", gx, gy < cy ? gy + 16 : gy - 10);
  }

  _pointColor(pt) {
    if (this.colorMode === "state") {
      return STATE_COLORS[pt.state] || STATE_COLORS.UNKNOWN;
    }
    if (this.colorMode === "shift") {
      if (pt.shift <= 0) return "#94a3b8";
      return SHIFT_PALETTE[(pt.shift - 1) % SHIFT_PALETTE.length];
    }
    return speedToColor(pt.speed, this.maxSpeedMps);
  }

  render() {
    if (!this.rink || !this._cssW) return;
    const tr = this._computeTransform();
    this._view = tr;
    this._drawRinkBase(this.ctx, tr);

    const ctx = this.ctx;
    const pts = this.points;
    if (pts.length === 0) return;

    const maxIdx = Math.min(pts.length - 1, Math.max(0, this.progressIndex));

    // Faint context track when isolating a single shift
    if (this.selectedShift !== 0) {
      ctx.save();
      ctx.strokeStyle = "rgba(100, 116, 139, 0.24)";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      let started = false;
      for (let i = 0; i <= maxIdx; i++) {
        const p = pts[i];
        if (p.state === "BENCH") {
          started = false;
          continue;
        }
        const [px, py] = tr.toPx(p.x, p.y);
        if (!started) {
          ctx.moveTo(px, py);
          started = true;
        } else {
          ctx.lineTo(px, py);
        }
      }
      ctx.stroke();
      ctx.restore();
    }

    // Active colored trajectory segments
    ctx.save();
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.lineWidth = 3.2;

    let activePts = [];
    for (let i = 0; i <= maxIdx; i++) {
      const p = pts[i];
      if (this.selectedShift !== 0 && p.shift !== this.selectedShift) continue;
      if (this.selectedShift === 0 && p.state === "BENCH") continue;
      activePts.push(p);
    }

    for (let i = 1; i < activePts.length; i++) {
      const a = activePts[i - 1];
      const b = activePts[i];
      // Avoid drawing jump lines across bench intervals
      if (b.t - a.t > 0.6 || (a.shift !== b.shift && this.selectedShift === 0)) {
        continue;
      }
      const [ax, ay] = tr.toPx(a.x, a.y);
      const [bx, by] = tr.toPx(b.x, b.y);
      ctx.strokeStyle = this._pointColor(b);
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      ctx.lineTo(bx, by);
      ctx.stroke();
    }
    ctx.restore();

    // High-g impact markers (> 12 g)
    if (this.showImpacts) {
      let lastImpT = -10;
      for (const p of activePts) {
        if (p.accelG > 12.0 && p.t - lastImpT >= 0.4) {
          lastImpT = p.t;
          const [ix, iy] = tr.toPx(p.x, p.y);
          this._drawImpactMarker(ctx, ix, iy);
        }
      }
    }

    // Current skater position marker (at scrubber head)
    const head = activePts.length > 0 ? activePts[activePts.length - 1] : pts[maxIdx];
    if (head) {
      const [hx, hy] = tr.toPx(head.x, head.y);
      ctx.save();
      ctx.fillStyle = "#0f172a";
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.arc(hx, hy, 6.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // Hover indicator
    if (this.hoverPoint) {
      const [vx, vy] = tr.toPx(this.hoverPoint.x, this.hoverPoint.y);
      ctx.save();
      ctx.fillStyle = "#ffffff";
      ctx.strokeStyle = "#0f172a";
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(vx, vy, 5.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }
  }

  _drawImpactMarker(ctx, cx, cy) {
    ctx.save();
    ctx.fillStyle = "#ef4444";
    ctx.strokeStyle = "#0f172a";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    const spikes = 5;
    const outerR = 7.5;
    const innerR = 3.5;
    for (let i = 0; i < spikes * 2; i++) {
      const r = i % 2 === 0 ? outerR : innerR;
      const ang = (i * Math.PI) / spikes - Math.PI / 2;
      const x = cx + Math.cos(ang) * r;
      const y = cy + Math.sin(ang) * r;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  _handlePointerMove(event) {
    if (!this._view || this.points.length === 0) return;
    const rect = this.canvas.getBoundingClientRect();
    const px = event.clientX - rect.left;
    const py = event.clientY - rect.top;
    const [wx, wy] = this._view.toWorld(px, py);

    const maxIdx = Math.min(this.points.length - 1, Math.max(0, this.progressIndex));
    let best = null;
    let bestD2 = Infinity;
    for (let i = 0; i <= maxIdx; i++) {
      const p = this.points[i];
      if (this.selectedShift !== 0 && p.shift !== this.selectedShift) continue;
      if (this.selectedShift === 0 && p.state === "BENCH") continue;
      const dx = p.x - wx;
      const dy = p.y - wy;
      const d2 = dx * dx + dy * dy;
      if (d2 < bestD2) {
        bestD2 = d2;
        best = p;
      }
    }

    const hit = best && bestD2 <= 6.25 ? best : null;
    if (hit !== this.hoverPoint) {
      this.hoverPoint = hit;
      if (this.onHoverPoint) this.onHoverPoint(hit);
      this.render();
    }
  }
}

export { STATE_COLORS, SHIFT_PALETTE };
