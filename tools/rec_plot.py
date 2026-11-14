#!/usr/bin/env python3
"""Draw a recorded driver run as a page you can open in a browser.

    python3 tools/rec_plot.py recordings/rec_001.csv

Writes recordings/rec_001.html next to the CSV and prints its path (--open also opens it). The page shows:
  * a map of the path the robot drove, seen from above, with the start pose at (0, 0) facing up,
    forward and backward driving in different colors, and every action (clamp, pistons, intake, lift)
    marked where it happened;
  * the points tools/rec_to_auton.py would turn into drive_distance() lines, numbered in order,
    so you can see how the replay will simplify the path;
  * lift angle and heading over time, a time slider (and Play) that moves the robot on the map,
    and the generated code.
Only the Python standard library is needed, and the page works offline.
"""
import argparse
import html
import json
import math
import re
import sys
import webbrowser
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rec_to_auton  # noqa: E402  (same folder)

ROBOT_SIZE_IN = 18  # Largest legal robot footprint; drawn as the robot's outline on the map.


def events(run, rows):
    """Actions in time order: (sample index, short label, kind)."""
    found = []
    names = {"grab": "Clamp", "rotate": "Rotate", "flippy": "Flip"}
    for column, name in names.items():
        if rows[0][column]:
            found.append((0, f"{name} on", "piston"))
        for i in range(1, run.n):
            if rows[i][column] != rows[i - 1][column]:
                found.append((i, f"{name} {'on' if rows[i][column] else 'off'}", "piston"))
    for i in range(run.n):
        now, before = rows[i]["intake_pct"], rows[i - 1]["intake_pct"] if i else 0
        if now != before:
            label = "Intake off" if now == 0 else f"Intake {'in' if now < 0 else 'out'}"
            found.append((i, label, "intake"))
    if run.lift[0] > rec_to_auton.LIFT_MIN_MOVE_DEG:
        found.append((0, f"Lift at {round(run.lift[0])}°", "lift"))
    for start, _, target in run.lift_moves():
        found.append((start, f"Lift → {target}°", "lift"))
    return sorted(found)


def plan(code):
    """Replay steps parsed from the generated code: (kind, text, x, y, angle)."""
    body = code[code.index("{") + 1:code.rindex("}")]
    steps = []
    x = y = 0.0
    for line in body.splitlines():
        text = line.strip()
        if not text or text.startswith("//"):
            continue
        statement = text.split("//")[0].strip()
        point = re.match(r"chassis\.drive_distance\((-?[\d.]+), (-?[\d.]+)\)", statement)
        turn = re.match(r"chassis\.turn_to_angle\((-?[\d.]+)\)", statement)
        if point:
            distance, heading = float(point[1]), math.radians(float(point[2]))
            x += distance * math.sin(heading)
            y += distance * math.cos(heading)
            steps.append({"kind": "point", "text": text, "x": x, "y": y})
        elif turn:
            steps.append({"kind": "turn", "text": text, "angle": float(turn[1])})
        else:
            steps.append({"kind": "other", "text": text})
    return steps


def build(csv_path, tolerance):
    rows = rec_to_auton.load(csv_path)
    run = rec_to_auton.Run(rows)
    code = rec_to_auton.convert(rows, "override_auton", tolerance, csv_path.name)
    # Direction of travel per sample: +1 forward, -1 backward, 0 standing. Judged over 60 ms so
    # encoder steps of a hundredth of an inch do not flicker between the two colors.
    direction = []
    for i in range(run.n):
        a, b = run.index_at(run.t[i] - 30), run.index_at(run.t[i] + 30)
        change = run.travel[b] - run.travel[a]
        direction.append(1 if change > 0.02 else -1 if change < -0.02 else 0)
    # Heading without the 0/360 wrap, for the chart: crossing the start direction is a small turn,
    # not a jump of 360 degrees. Positive = turned right of the start direction, negative = left.
    turned, unwrapped = 0.0, []
    for i, r in enumerate(rows):
        if i:
            turned += rec_to_auton.wrap180(r["heading_deg"] - rows[i - 1]["heading_deg"])
        else:
            turned = rec_to_auton.wrap180(r["heading_deg"])
        unwrapped.append(round(turned, 1))
    samples = [[r["t_ms"], round(r["x_in"], 2), round(r["y_in"], 2), round(r["heading_deg"], 1),
                round(r["lift_deg"], 1), d, u] for r, d, u in zip(rows, direction, unwrapped)]
    distance = sum(math.dist((rows[i - 1]["x_in"], rows[i - 1]["y_in"]), (rows[i]["x_in"], rows[i]["y_in"]))
                   for i in range(1, run.n))
    data = {
        "name": csv_path.name,
        "samples": samples,
        "events": [{"i": i, "label": label, "kind": kind} for i, label, kind in events(run, rows)],
        "plan": plan(code),
        "code": code,
        "robot": ROBOT_SIZE_IN,
        "summary": {"seconds": run.t[-1] / 1000, "distance": distance,
                    "end": [rows[-1]["x_in"], rows[-1]["y_in"], rows[-1]["heading_deg"]]},
    }
    # "</" cannot appear inside the script element that carries the data.
    payload = json.dumps(data, separators=(",", ":")).replace("</", "<\\/")
    return PAGE.replace("__TITLE__", html.escape(csv_path.stem)).replace("__DATA__", payload)


PAGE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__ path</title>
<style>
:root {
  color-scheme: light;
  --page: #f9f9f7; --surface: #fcfcfb; --ink: #0b0b0b; --ink-2: #52514e; --muted: #898781;
  --grid: #e1e0d9; --axis: #c3c2b7; --ring: rgba(11,11,11,0.10);
  --forward: #2a78d6; --backward: #eb6834; --plan: #1baf7a; --robot: #0b0b0b;
}
@media (prefers-color-scheme: dark) {
  :root:where(:not([data-theme="light"])) {
    color-scheme: dark;
    --page: #0d0d0d; --surface: #1a1a19; --ink: #f0efec; --ink-2: #c3c2b7; --muted: #898781;
    --grid: #2c2c2a; --axis: #383835; --ring: rgba(255,255,255,0.10);
    --forward: #3987e5; --backward: #d95926; --plan: #199e70; --robot: #f0efec;
  }
}
:root[data-theme="dark"] {
  color-scheme: dark;
  --page: #0d0d0d; --surface: #1a1a19; --ink: #f0efec; --ink-2: #c3c2b7; --muted: #898781;
  --grid: #2c2c2a; --axis: #383835; --ring: rgba(255,255,255,0.10);
  --forward: #3987e5; --backward: #d95926; --plan: #199e70; --robot: #f0efec;
}
* { box-sizing: border-box; }
body { margin: 0; background: var(--page); color: var(--ink);
  font: 14px/1.45 system-ui, -apple-system, "Segoe UI", sans-serif; }
main { max-width: 1180px; margin: 0 auto; padding: 20px 16px 40px; }
h1 { font-size: 20px; margin: 0 0 4px; font-weight: 600; }
.sub { color: var(--ink-2); margin: 0 0 16px; }
.stats { display: flex; flex-wrap: wrap; gap: 24px; margin-bottom: 16px; }
.stat b { display: block; font-size: 20px; font-weight: 600; }
.stat span { color: var(--ink-2); font-size: 12px; }
.layout { display: grid; grid-template-columns: minmax(0, 1.25fr) minmax(0, 1fr); gap: 16px; }
@media (max-width: 860px) { .layout { grid-template-columns: minmax(0, 1fr); } }  /* minmax: long code lines must not widen the page. */
.card { background: var(--surface); border-radius: 10px; box-shadow: 0 0 0 1px var(--ring); padding: 14px; min-width: 0; }
.card h2 { font-size: 13px; font-weight: 600; margin: 0 0 8px; }
.legend { display: flex; flex-wrap: wrap; gap: 14px; color: var(--ink-2); font-size: 12px; margin-bottom: 6px; }
.legend i { display: inline-block; width: 16px; height: 0; border-top: 2px solid; vertical-align: middle; margin-right: 6px; }
.legend .dot { width: 9px; height: 9px; border: 0; border-radius: 50%; background: var(--plan); }
.legend .tick { width: 0; height: 10px; border-top: 0; border-left: 2px solid var(--ink-2); }
svg { display: block; width: 100%; height: auto; touch-action: none; }
.controls { display: flex; flex-wrap: wrap; align-items: center; gap: 10px; margin: 12px 0 0; }
.controls input { flex: 1 1 160px; min-width: 0; accent-color: var(--forward); }
button { font: inherit; padding: 5px 12px; border-radius: 6px; border: 0; cursor: pointer;
  background: var(--ink); color: var(--surface); }
.readout { font-variant-numeric: tabular-nums; color: var(--ink-2); font-size: 12px; }
.charts .card + .card { margin-top: 16px; }
pre { margin: 0; overflow: auto; font: 12px/1.6 ui-monospace, SFMono-Regular, Menlo, monospace; max-height: 420px; }
pre .line { display: block; padding: 0 6px; border-radius: 4px; }
pre .line.point { cursor: default; }
pre .line.hot { background: color-mix(in srgb, var(--plan) 18%, transparent); }
details { margin-top: 16px; }
summary { cursor: pointer; color: var(--ink-2); }
table { border-collapse: collapse; margin-top: 8px; font-size: 12px; font-variant-numeric: tabular-nums; }
th, td { text-align: left; padding: 4px 14px 4px 0; border-bottom: 1px solid var(--grid); }
th { color: var(--ink-2); font-weight: 600; }
.tip { position: fixed; pointer-events: none; background: var(--surface); color: var(--ink); border-radius: 8px;
  box-shadow: 0 0 0 1px var(--ring), 0 4px 14px rgba(0,0,0,.12); padding: 6px 9px; font-size: 12px; display: none;
  font-variant-numeric: tabular-nums; z-index: 5; max-width: 260px; }
.tip b { font-weight: 600; }
text { fill: var(--ink-2); font: 11px system-ui, -apple-system, "Segoe UI", sans-serif; }
.axis text { fill: var(--muted); font-variant-numeric: tabular-nums; }
</style>
</head>
<body>
<main>
  <h1 id="title"></h1>
  <p class="sub">Seen from above. The start pose is (0, 0), facing up the page; x is to the right, y is forward, in inches. Grid squares are 24 in, one field tile.</p>
  <div class="stats" id="stats"></div>
  <div class="layout">
    <section class="card">
      <h2>Path</h2>
      <div class="legend">
        <span><i style="border-color:var(--forward)"></i>Driving forward</span>
        <span><i style="border-color:var(--backward)"></i>Driving backward</span>
        <span><i class="dot"></i>Replay points (drive_distance, numbered)</span>
        <span><i class="tick"></i>Action</span>
      </div>
      <svg id="map" role="img" aria-label="Map of the recorded path"></svg>
      <div class="controls">
        <button id="play" type="button">Play</button>
        <input id="time" type="range" min="0" step="1" aria-label="Time in the recording">
        <span class="readout" id="readout"></span>
      </div>
    </section>
    <div class="charts">
      <section class="card">
        <h2>Lift angle (degrees)</h2>
        <svg id="lift" role="img" aria-label="Lift angle over time"></svg>
      </section>
      <section class="card">
        <h2>Heading (degrees turned from the start direction; + is right, − is left)</h2>
        <svg id="heading" role="img" aria-label="Heading over time"></svg>
      </section>
      <section class="card">
        <h2>Generated code (tools/rec_to_auton.py)</h2>
        <pre id="code"></pre>
      </section>
    </div>
  </div>
  <details>
    <summary>Actions table</summary>
    <table><thead><tr><th>Time (s)</th><th>Action</th><th>x (in)</th><th>y (in)</th><th>Heading (°)</th></tr></thead>
    <tbody id="events"></tbody></table>
  </details>
</main>
<div class="tip" id="tip"></div>
<script type="application/json" id="data">__DATA__</script>
<script>
"use strict";
const D = JSON.parse(document.getElementById("data").textContent);
const S = D.samples;            // [t_ms, x, y, heading 0-360, lift, direction, heading unwrapped]
const NS = "http://www.w3.org/2000/svg";
const tEnd = S[S.length - 1][0];
const el = (tag, attrs, parent) => {
  const node = document.createElementNS(NS, tag);
  for (const k in attrs) node.setAttribute(k, attrs[k]);
  if (parent) parent.appendChild(node);
  return node;
};
const txt = (parent, x, y, s, anchor) => { const t = el("text", {x, y, "text-anchor": anchor || "start"}, parent); t.textContent = s; return t; };
const fmt = (v, d) => (Math.abs(v) < 0.05 && d <= 1 ? 0 : v).toFixed(d);
const tip = document.getElementById("tip");
function showTip(ev, lines) {
  tip.replaceChildren();
  lines.forEach((l, k) => { const row = document.createElement(k ? "div" : "b"); row.textContent = l; tip.appendChild(row); if (!k) tip.appendChild(document.createElement("br")); });
  tip.style.display = "block";
  const x = Math.min(ev.clientX + 14, innerWidth - tip.offsetWidth - 8);
  tip.style.left = x + "px"; tip.style.top = (ev.clientY + 14) + "px";
}
const hideTip = () => { tip.style.display = "none"; };
const indexAt = t => { let lo = 0, hi = S.length - 1; while (lo < hi) { const m = (lo + hi) >> 1; if (S[m][0] < t) lo = m + 1; else hi = m; } return lo; };

// ---- header ----
document.getElementById("title").textContent = D.name;
const stats = document.getElementById("stats");
[[D.summary.seconds.toFixed(1) + " s", "recorded"], [D.summary.distance.toFixed(1) + " in", "driven"],
 [`(${fmt(D.summary.end[0], 1)}, ${fmt(D.summary.end[1], 1)})`, "end position, in"],
 [fmt(S[S.length - 1][6], 1) + "°", "end heading (+ right, − left)"],
 [String(D.plan.filter(p => p.kind === "point").length), "drive_distance lines"],
 [String(D.events.length), "actions"]].forEach(([v, l]) => {
  const d = document.createElement("div"); d.className = "stat";
  const b = document.createElement("b"); b.textContent = v; const s = document.createElement("span"); s.textContent = l;
  d.append(b, s); stats.appendChild(d);
});

// ---- map ----
const map = document.getElementById("map");
const points = [[0, 0]];
D.plan.forEach(p => { if (p.kind === "point") points.push([p.x, p.y]); });
let xs = S.map(s => s[1]).concat(points.map(p => p[0])), ys = S.map(s => s[2]).concat(points.map(p => p[1]));
const half = D.robot / 2 + 4;
let x0 = Math.min(...xs) - half, x1 = Math.max(...xs) + half, y0 = Math.min(...ys) - half, y1 = Math.max(...ys) + half;
const minSpan = 48;   // Never zoom in closer than two tiles, so a short run still reads at field scale.
if (x1 - x0 < minSpan) { const c = (x0 + x1) / 2; x0 = c - minSpan / 2; x1 = c + minSpan / 2; }
if (y1 - y0 < minSpan) { const c = (y0 + y1) / 2; y0 = c - minSpan / 2; y1 = c + minSpan / 2; }
const W = 640, pad = 34, scale = (W - 2 * pad) / Math.max(x1 - x0, y1 - y0);
const H = Math.round((y1 - y0) * scale + 2 * pad);
const mapW = Math.round((x1 - x0) * scale + 2 * pad);
map.setAttribute("viewBox", `0 0 ${mapW} ${H}`);
const X = x => pad + (x - x0) * scale, Y = y => H - pad - (y - y0) * scale;
const grid = el("g", {class: "axis"}, map);
for (let g = Math.ceil(x0 / 24) * 24; g <= x1; g += 24) {
  el("line", {x1: X(g), x2: X(g), y1: pad, y2: H - pad, stroke: g === 0 ? "var(--axis)" : "var(--grid)", "stroke-width": 1}, grid);
  if (g > x0 + 2 && g < x1 - 2) txt(grid, X(g), H - pad + 16, String(g), "middle");  // Corners stay unlabelled.
}
for (let g = Math.ceil(y0 / 24) * 24; g <= y1; g += 24) {
  el("line", {x1: pad, x2: mapW - pad, y1: Y(g), y2: Y(g), stroke: g === 0 ? "var(--axis)" : "var(--grid)", "stroke-width": 1}, grid);
  if (g > y0 + 2 && g < y1 - 2) txt(grid, pad - 6, Y(g) + 4, String(g), "end");
}
// Recorded path, split into runs of the same direction (standing samples join the run they sit in).
const paths = el("g", {fill: "none", "stroke-width": 2.5, "stroke-linecap": "round", "stroke-linejoin": "round"}, map);
let run = [], runDir = 1;
const flush = () => { if (run.length > 1) el("polyline", {points: run.map(s => `${X(s[1]).toFixed(1)},${Y(s[2]).toFixed(1)}`).join(" "),
  stroke: runDir < 0 ? "var(--backward)" : "var(--forward)"}, paths); };
S.forEach(s => {
  const d = s[5] || runDir;
  if (d !== runDir && run.length) { flush(); run = [run[run.length - 1]]; }
  runDir = d; run.push(s);
});
flush();
// Replay plan: straight legs between the numbered drive_distance targets.
const planG = el("g", {}, map);
el("polyline", {points: points.map(p => `${X(p[0]).toFixed(1)},${Y(p[1]).toFixed(1)}`).join(" "), fill: "none",
  stroke: "var(--plan)", "stroke-width": 1.5, opacity: 0.85}, planG);
const planMarks = [];
let number = 0;
D.plan.forEach((p, k) => {
  if (p.kind !== "point") return;
  number += 1;
  const g = el("g", {tabindex: 0}, planG);
  el("circle", {cx: X(p.x), cy: Y(p.y), r: 12, fill: "transparent"}, g);  // Larger hit area than the mark.
  const dot = el("circle", {cx: X(p.x), cy: Y(p.y), r: 5, fill: "var(--plan)", stroke: "var(--surface)", "stroke-width": 2}, g);
  const label = txt(g, X(p.x) + 8, Y(p.y) - 8, String(number)); label.style.fill = "var(--ink)"; label.style.fontWeight = 600;
  const lines = [`drive_distance #${number}`, `(${p.x.toFixed(1)}, ${p.y.toFixed(1)}) in`];
  const on = ev => { showTip(ev, lines); dot.setAttribute("r", 7); highlight(k, true); };
  const off = () => { hideTip(); dot.setAttribute("r", 5); highlight(k, false); };
  g.addEventListener("pointermove", on); g.addEventListener("pointerleave", off);
  g.addEventListener("focus", () => { const r = dot.getBoundingClientRect(); on({clientX: r.right, clientY: r.bottom}); });
  g.addEventListener("blur", off);
  planMarks.push({k, dot});
});
// Actions: a ring on the path. Actions at (almost) the same spot share one label. Each label takes the
// first of four positions around its ring that is clear of other labels and the numbered replay points;
// when none is, it moves further out and a leader line ties it to its ring.
const actG = el("g", {}, map);
const boxes = [];                               // Occupied rectangles: [x0, y0, x1, y1].
const hits = (b) => boxes.some(o => b[0] < o[2] && b[2] > o[0] && b[1] < o[3] && b[3] > o[1]);
planMarks.forEach(m => { const b = m.dot.closest("g").getBBox(); boxes.push([b.x - 2, b.y - 2, b.x + b.width + 2, b.y + b.height + 2]); });
const groups = [];
D.events.forEach(e => {
  const s = S[e.i], x = X(s[1]), y = Y(s[2]);
  const g = groups.find(g => Math.hypot(g.x - x, g.y - y) < 8);
  if (g) g.events.push(e); else groups.push({x, y, events: [e]});
});
groups.forEach(g => {
  el("circle", {cx: g.x, cy: g.y, r: 4, fill: "var(--surface)", stroke: "var(--ink-2)", "stroke-width": 2}, actG);
  boxes.push([g.x - 6, g.y - 6, g.x + 6, g.y + 6]);
});
groups.forEach(g => {
  const label = g.events.map(e => e.label).join(", ");
  const t = txt(actG, 0, 0, label);
  const w = t.getBBox().width, h = 12;
  const spots = [];
  for (let ring = 0; ring < 6; ring++) {
    const dy = 10 + ring * 14;
    spots.push([g.x + 8, g.y - dy, "start"], [g.x + 8, g.y + dy + 8, "start"], [g.x - 8, g.y - dy, "end"], [g.x - 8, g.y + dy + 8, "end"]);
  }
  let chosen = spots[0];
  for (const spot of spots) {
    const x0 = spot[2] === "start" ? spot[0] : spot[0] - w;
    if (!hits([x0 - 2, spot[1] - h, x0 + w + 2, spot[1] + 3]) && x0 > 0 && x0 + w < mapW && spot[1] > h && spot[1] < H) { chosen = spot; break; }
  }
  const x0 = chosen[2] === "start" ? chosen[0] : chosen[0] - w;
  boxes.push([x0 - 2, chosen[1] - h, x0 + w + 2, chosen[1] + 3]);
  t.setAttribute("x", chosen[0]); t.setAttribute("y", chosen[1]); t.setAttribute("text-anchor", chosen[2]);
  if (Math.abs(chosen[1] - g.y) > 24) {
    el("line", {x1: g.x, y1: g.y, x2: chosen[0], y2: chosen[1] - 4, stroke: "var(--muted)", "stroke-width": 1}, actG).parentNode.insertBefore(actG.lastChild, actG.firstChild);
  }
  const s = S[g.events[0].i];
  const lines = [label, `at ${(s[0] / 1000).toFixed(2)} s`, `(${fmt(s[1], 1)}, ${fmt(s[2], 1)}) in, heading ${fmt(s[6], 1)}°`];
  const hit = el("circle", {cx: g.x, cy: g.y, r: 12, fill: "transparent", tabindex: 0}, actG);
  [hit, t].forEach(n => { n.addEventListener("pointermove", ev => showTip(ev, lines)); n.addEventListener("pointerleave", hideTip); });
  hit.addEventListener("focus", () => { const r = hit.getBoundingClientRect(); showTip({clientX: r.right, clientY: r.bottom}, lines); });
  hit.addEventListener("blur", hideTip);
});
// Robot outline at the start (faint) and at the slider time.
function robot(parent, opacity) {
  const g = el("g", {opacity}, parent);
  const r = D.robot * scale / 2;
  el("rect", {x: -r, y: -r, width: 2 * r, height: 2 * r, rx: 3, fill: "none", stroke: "var(--robot)", "stroke-width": 1.5}, g);
  el("path", {d: `M0 ${-r * 0.75} L${r * 0.32} ${-r * 0.2} L${-r * 0.32} ${-r * 0.2} Z`, fill: "var(--robot)"}, g);
  return g;
}
const place = (g, s) => g.setAttribute("transform", `translate(${X(s[1]).toFixed(1)} ${Y(s[2]).toFixed(1)}) rotate(${s[3]})`);
place(robot(map, 0.25), S[0]);
const bot = robot(map, 1);

// ---- time charts (one measure each, one axis each) ----
const charts = [];
function chart(id, column, fixedTicks) {
  const svg = document.getElementById(id), w = 520, h = 150, l = 40, r = 10, top = 10, bottom = 24;
  svg.setAttribute("viewBox", `0 0 ${w} ${h}`);
  const vals = S.map(s => s[column]);
  let lo = Math.min(...vals), hi = Math.max(...vals);
  if (hi - lo < 10) { const c = (hi + lo) / 2; lo = c - 5; hi = c + 5; }
  const step = [5, 10, 15, 20, 30, 45, 60, 90].find(st => (hi - lo) / st <= 5) || 180;
  lo = Math.floor(lo / step) * step; hi = Math.ceil(hi / step) * step;
  const cx = t => l + (t / (tEnd || 1)) * (w - l - r), cy = v => top + (hi - v) / (hi - lo) * (h - top - bottom);
  const axis = el("g", {class: "axis"}, svg);
  for (let v = lo; v <= hi + 1e-9; v += step) {
    el("line", {x1: l, x2: w - r, y1: cy(v), y2: cy(v), stroke: v === 0 ? "var(--axis)" : "var(--grid)"}, axis);
    txt(axis, l - 6, cy(v) + 4, String(v), "end");
  }
  const tStep = [0.5, 1, 2, 3, 5].find(st => tEnd / 1000 / st <= 8) || 5;
  for (let t = 0; t <= tEnd / 1000 + 1e-9; t += tStep) txt(axis, cx(t * 1000), h - 6, t + " s", "middle");
  D.events.forEach(e => el("line", {x1: cx(S[e.i][0]), x2: cx(S[e.i][0]), y1: h - bottom, y2: h - bottom - 6, stroke: "var(--ink-2)", "stroke-width": 2}, axis));
  el("polyline", {points: S.map(s => `${cx(s[0]).toFixed(1)},${cy(s[column]).toFixed(1)}`).join(" "), fill: "none",
    stroke: "var(--forward)", "stroke-width": 2, "stroke-linejoin": "round"}, svg);
  const hair = el("line", {y1: top, y2: h - bottom, stroke: "var(--ink-2)", "stroke-width": 1}, svg);
  const dot = el("circle", {r: 4, fill: "var(--forward)", stroke: "var(--surface)", "stroke-width": 2}, svg);
  const hit = el("rect", {x: l, y: 0, width: w - l - r, height: h, fill: "transparent"}, svg);
  const toTime = ev => { const b = svg.getBoundingClientRect(); return Math.max(0, Math.min(tEnd, ((ev.clientX - b.left) / b.width * w - l) / (w - l - r) * tEnd)); };
  hit.addEventListener("pointermove", ev => {
    const i = indexAt(toTime(ev)); setTime(S[i][0]);
    showTip(ev, [`${fmt(S[i][column], 1)}°`, `${(S[i][0] / 1000).toFixed(2)} s`]);
  });
  hit.addEventListener("pointerleave", hideTip);
  charts.push(i => { const s = S[i]; hair.setAttribute("x1", cx(s[0])); hair.setAttribute("x2", cx(s[0]));
    dot.setAttribute("cx", cx(s[0])); dot.setAttribute("cy", cy(s[column])); });
}
chart("lift", 4);
chart("heading", 6);

// ---- code ----
const codeEl = document.getElementById("code");
const codeLines = D.code.replace(/\n$/, "").split("\n");
const bodyStart = codeLines.findIndex(l => l.startsWith("void "));
const lineOfStep = [];
codeLines.forEach((line, n) => {
  const span = document.createElement("span"); span.className = "line"; span.textContent = line || " ";
  codeEl.appendChild(span);
  if (n > bodyStart && line.trim() && !line.trim().startsWith("//") && line.trim() !== "}") lineOfStep.push(span);
});
D.plan.forEach((p, k) => {
  const span = lineOfStep[k]; if (!span || p.kind !== "point") return;
  span.classList.add("point");
  const mark = planMarks.find(m => m.k === k);
  span.addEventListener("pointerenter", () => { span.classList.add("hot"); mark.dot.setAttribute("r", 7); });
  span.addEventListener("pointerleave", () => { span.classList.remove("hot"); mark.dot.setAttribute("r", 5); });
});
function highlight(k, on) { const span = lineOfStep[k]; if (span) span.classList.toggle("hot", on); }

// ---- actions table ----
const tbody = document.getElementById("events");
D.events.forEach(e => {
  const s = S[e.i], tr = document.createElement("tr");
  [(s[0] / 1000).toFixed(2), e.label, fmt(s[1], 1), fmt(s[2], 1), fmt(s[3], 1)].forEach(v => {
    const td = document.createElement("td"); td.textContent = v; tr.appendChild(td);
  });
  tbody.appendChild(tr);
});

// ---- time ----
const slider = document.getElementById("time"), readout = document.getElementById("readout");
slider.max = Math.round(tEnd);
function setTime(t) {
  const i = indexAt(t), s = S[i];
  slider.value = Math.round(s[0]);
  place(bot, s);
  charts.forEach(update => update(i));
  readout.textContent = `${(s[0] / 1000).toFixed(2)} s · (${fmt(s[1], 1)}, ${fmt(s[2], 1)}) in · heading ${fmt(s[6], 1)}° · lift ${fmt(s[4], 0)}°`;
}
slider.addEventListener("input", () => { stop(); setTime(+slider.value); });
const playBtn = document.getElementById("play");
let timer = null;
function stop() { if (timer) { cancelAnimationFrame(timer); timer = null; playBtn.textContent = "Play"; } }
playBtn.addEventListener("click", () => {
  if (timer) return stop();
  let t = +slider.value >= tEnd ? 0 : +slider.value, last = performance.now();
  playBtn.textContent = "Pause";
  const frame = now => { t += now - last; last = now; if (t >= tEnd) { setTime(tEnd); return stop(); } setTime(t); timer = requestAnimationFrame(frame); };
  timer = requestAnimationFrame(frame);
});
setTime(0);
</script>
</body>
</html>
"""


def main():
    parser = argparse.ArgumentParser(description="Draw a recorded driver run as a page to open in a browser.")
    parser.add_argument("csv", type=Path, help="rec_NNN.csv (from the SD card or tools/rec_receive.py)")
    parser.add_argument("--out", type=Path, help="page to write (default: next to the CSV, .html)")
    parser.add_argument("--tolerance", type=float, default=1.5,
                        help="same as tools/rec_to_auton.py: how far the replay points may stray (inches)")
    parser.add_argument("--open", action="store_true", help="open the page in the default browser")
    args = parser.parse_args()
    try:
        page = build(args.csv, args.tolerance)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    out = args.out or args.csv.with_suffix(".html")
    out.write_text(page, encoding="utf-8")
    print(f"Wrote {out}")
    if args.open:
        webbrowser.open(out.resolve().as_uri())


if __name__ == "__main__":
    main()
