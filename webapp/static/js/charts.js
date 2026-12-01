/**
 * Lightweight accessible inline SVG charts for Dashboard trends & Shift Lengths.
 */

const SVG_NS = "http://www.w3.org/2000/svg";

function el(tag, attrs = {}, text = null) {
  const node = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) {
    node.setAttribute(k, String(v));
  }
  if (text !== null) node.textContent = text;
  return node;
}

export function renderDashboardTrendChart(container, sessions, unitSystem) {
  container.innerHTML = "";
  if (!sessions || sessions.length === 0) {
    const empty = document.createElement("p");
    empty.className = "panel-meta";
    empty.textContent = "Upload at least one session to view game-by-game workload trends.";
    container.appendChild(empty);
    return;
  }

  // Chronological order (oldest -> newest left to right)
  const ordered = [...sessions].reverse().slice(-12);
  const w = 780;
  const h = 230;
  const padL = 52;
  const padR = 52;
  const padT = 22;
  const padB = 42;
  const plotW = w - padL - padR;
  const plotH = h - padT - padB;

  const isImp = unitSystem === "imperial";
  const distVals = ordered.map((s) => (isImp ? s.total_distance_m * 3.28084 : s.total_distance_m));
  const toiMins = ordered.map((s) => s.total_ice_time_s / 60.0);
  const maxDist = Math.max(100, ...distVals) * 1.15;
  const maxToi = Math.max(2, ...toiMins) * 1.15;

  const svg = el("svg", {
    viewBox: `0 0 ${w} ${h}`,
    role: "img",
    "aria-label": "Game-by-game distance skated and time on ice bar chart",
  });
  svg.style.width = "100%";
  svg.style.height = "auto";

  // Gridlines
  for (let i = 0; i <= 4; i++) {
    const y = padT + (plotH * i) / 4;
    svg.appendChild(
      el("line", {
        x1: padL,
        y1: y,
        x2: w - padR,
        y2: y,
        stroke: "rgba(148,163,184,0.16)",
        "stroke-width": 1,
      }),
    );
    const dVal = Math.round(maxDist * (1 - i / 4));
    const tVal = (maxToi * (1 - i / 4)).toFixed(1);
    svg.appendChild(
      el(
        "text",
        {
          x: padL - 8,
          y: y + 4,
          "text-anchor": "end",
          fill: "#94a3b8",
          "font-size": 10.5,
        },
        `${dVal}${isImp ? "ft" : "m"}`,
      ),
    );
    svg.appendChild(
      el(
        "text",
        {
          x: w - padR + 8,
          y: y + 4,
          "text-anchor": "start",
          fill: "#fdba74",
          "font-size": 10.5,
        },
        `${tVal}m`,
      ),
    );
  }

  const slotW = plotW / ordered.length;
  const barW = Math.min(26, Math.max(10, slotW * 0.34));

  ordered.forEach((sess, idx) => {
    const cx = padL + slotW * (idx + 0.5);
    const dH = (distVals[idx] / maxDist) * plotH;
    const tH = (toiMins[idx] / maxToi) * plotH;

    // Distance bar
    const dBar = el("rect", {
      x: cx - barW - 2,
      y: padT + plotH - dH,
      width: barW,
      height: Math.max(2, dH),
      rx: 4,
      fill: "#38bdf8",
    });
    dBar.appendChild(
      el("title", {}, `${sess.title}: ${Math.round(distVals[idx])} ${isImp ? "ft" : "m"}`),
    );
    svg.appendChild(dBar);

    // Time on ice bar
    const tBar = el("rect", {
      x: cx + 2,
      y: padT + plotH - tH,
      width: barW,
      height: Math.max(2, tH),
      rx: 4,
      fill: "#f97316",
    });
    tBar.appendChild(
      el("title", {}, `${sess.title}: ${toiMins[idx].toFixed(1)} min TOI`),
    );
    svg.appendChild(tBar);

    const dObj = new Date(sess.recorded_at_ms || sess.uploaded_at_ms);
    const lbl = dObj.toLocaleDateString(undefined, { month: "short", day: "numeric" });
    svg.appendChild(
      el(
        "text",
        {
          x: cx,
          y: h - 14,
          "text-anchor": "middle",
          fill: "#94a3b8",
          "font-size": 10.5,
        },
        lbl,
      ),
    );
  });

  // Compact inline legend
  svg.appendChild(el("rect", { x: padL, y: 4, width: 10, height: 10, rx: 2, fill: "#38bdf8" }));
  svg.appendChild(
    el("text", { x: padL + 15, y: 13, fill: "#cbd5e1", "font-size": 11 }, isImp ? "Distance (ft)" : "Distance (m)"),
  );
  svg.appendChild(el("rect", { x: padL + 115, y: 4, width: 10, height: 10, rx: 2, fill: "#f97316" }));
  svg.appendChild(
    el("text", { x: padL + 130, y: 13, fill: "#cbd5e1", "font-size": 11 }, "Time on Ice (min)"),
  );

  container.appendChild(svg);
}

export function renderShiftLengthsChart(container, shifts, selectedShift, onSelectShift) {
  container.innerHTML = "";
  if (!shifts || shifts.length === 0) {
    const p = document.createElement("p");
    p.className = "panel-meta";
    p.textContent = "No on-ice shifts detected in this session.";
    container.appendChild(p);
    return;
  }

  const w = 540;
  const h = 225;
  const padL = 44;
  const padR = 16;
  const padT = 18;
  const padB = 34;
  const plotW = w - padL - padR;
  const plotH = h - padT - padB;
  const maxDur = Math.max(15, ...shifts.map((s) => s.duration_s)) * 1.18;

  const svg = el("svg", {
    viewBox: `0 0 ${w} ${h}`,
    role: "img",
    "aria-label": "Bar chart of shift lengths in seconds",
  });
  svg.style.width = "100%";
  svg.style.height = "auto";

  for (let i = 0; i <= 4; i++) {
    const y = padT + (plotH * i) / 4;
    svg.appendChild(
      el("line", {
        x1: padL,
        y1: y,
        x2: w - padR,
        y2: y,
        stroke: "rgba(148,163,184,0.16)",
        "stroke-width": 1,
      }),
    );
    const val = Math.round(maxDur * (1 - i / 4));
    svg.appendChild(
      el("text", { x: padL - 6, y: y + 4, "text-anchor": "end", fill: "#94a3b8", "font-size": 10.5 }, `${val}s`),
    );
  }

  const slotW = plotW / shifts.length;
  const barW = Math.min(48, Math.max(18, slotW * 0.56));

  shifts.forEach((sh, idx) => {
    const cx = padL + slotW * (idx + 0.5);
    const bh = (sh.duration_s / maxDur) * plotH;
    const yTop = padT + plotH - bh;
    const isSel = selectedShift === sh.shift_number;
    const dimmed = selectedShift !== 0 && !isSel;

    const grp = el("g", {
      tabindex: "0",
      role: "button",
      "aria-label": `Shift ${sh.shift_number}: ${sh.duration_s.toFixed(1)} seconds`,
      "aria-pressed": isSel ? "true" : "false",
    });
    grp.style.cursor = "pointer";

    const bar = el("rect", {
      x: cx - barW / 2,
      y: yTop,
      width: barW,
      height: Math.max(3, bh),
      rx: 5,
      fill: isSel ? "#38bdf8" : dimmed ? "rgba(56,189,248,0.3)" : "#22c55e",
      stroke: isSel ? "#ffffff" : "none",
      "stroke-width": isSel ? 1.5 : 0,
    });
    grp.appendChild(bar);
    grp.appendChild(
      el(
        "text",
        {
          x: cx,
          y: Math.max(12, yTop - 5),
          "text-anchor": "middle",
          fill: "#e2e8f0",
          "font-size": 10.5,
          "font-weight": "600",
        },
        `${sh.duration_s.toFixed(1)}s`,
      ),
    );
    grp.appendChild(
      el(
        "text",
        {
          x: cx,
          y: h - 12,
          "text-anchor": "middle",
          fill: "#94a3b8",
          "font-size": 10.5,
        },
        `S${sh.shift_number}`,
      ),
    );

    const trigger = () => onSelectShift(isSel ? 0 : sh.shift_number);
    grp.addEventListener("click", trigger);
    grp.addEventListener("keydown", (e) => {
      if (e.key === "Enter" || e.key === " ") {
        e.preventDefault();
        trigger();
      }
    });

    svg.appendChild(grp);
  });

  container.appendChild(svg);
}
