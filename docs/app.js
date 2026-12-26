const { PLANT, GAINS, step } = Physics;
const $ = (id) => document.getElementById(id);
const COLORS = ["#b34a14", "#0b6e69"],
  INK = "#15232e",
  SOFT = "#4d5d69",
  LINE = "#d3dadf",
  FONT = '"Segoe UI",system-ui,sans-serif';
const name = (i) => `${$("h" + i).textContent}, ${["orange", "green"][i]} cart`;
const say = (text) => {
  $("live").textContent = text;
};
const DT = 0.002,
  WINDOW = 12,
  HALF_DEG = (0.5 * Math.PI) / 180,
  IN_PLACE = 0.004,
  QUIET = 0.7;
const upright = (th) => Math.atan2(Math.sin(th), Math.cos(th)); // a rod that has gone right round hangs straight again
const plant = { ...PLANT };
let carry = 0,
  target,
  clock,
  eventAt,
  rigs,
  trace,
  paused = false,
  lastPush = 0,
  green = { ...GAINS.damped };

function reset() {
  if (rigs && rigs.some((r) => r.lost)) restore();
  restart();
}
function restart() {
  target = 0;
  clock = 0;
  eventAt = null;
  trace = [];
  rigs = [GAINS[$("rival").value], green].map((gains) => ({
    gains,
    z: [0, 0, 0, 0, 0],
    busy: 0,
    peak: 0,
    lost: false,
    told: true,
  }));
}
function begin() {
  eventAt = clock;
  rigs.forEach((r) => {
    r.busy = clock;
    r.told = false;
    r.peak = 0;
  });
}
function moveTarget(to) {
  target = to;
  begin();
}
function restore() {
  green = Object.assign(green, GAINS.damped);
  Object.assign(plant, PLANT);
  drawKnobs();
}

$("move").onclick = () => {
  setPaused(false);
  moveTarget(target > 0.05 ? 0 : 0.2);
  say(`Target moved 20 centimetres ${target ? "right" : "left"}.`);
};
$("push").onclick = () => {
  if (performance.now() - lastPush < 500) return; // one push at a time
  lastPush = performance.now();
  setPaused(false);
  rigs.forEach((r) => (r.z[3] += 2.6));
  begin();
  say("Both rods pushed.");
};
$("reset").onclick = () => {
  setPaused(false);
  reset();
};
$("defaults").onclick = () => {
  restore();
  setPaused(false);
  reset();
};
$("rival").onchange = () => {
  $("h0").textContent = $("k0").textContent = $("rival").selectedOptions[0].textContent;
  reset();
};
$("pause").onclick = () => {
  setPaused(!paused);
  say(paused ? "Paused." : "Playing.");
};
function setPaused(v) {
  paused = v;
  $("pause").textContent = v ? "Play" : "Pause";
}

const KNOBS = [
  ["Kp", "Kp", "Green cart: pull towards the target", 0, 400, 5],
  ["Ki", "Ki", "Green cart: remove leftover error", 0, 150, 5],
  ["Kd", "Kd", "Green cart: brake", 0, 250, 5],
  ["Kth", "Kθ", "Green cart: swing damping", 0, 200, 5],
  ["m", "Rod mass, kg", "Both carts", 0.2, 3, 0.1],
  ["l", "Rod length, m", "Both carts", 0.25, 0.6, 0.01],
];
function drawKnobs() {
  $("knobs").innerHTML = KNOBS.map(([key, name, note, min, max, inc]) => {
    const v = (key in plant ? plant : green)[key];
    return `<div class="knob"><div><label for="k-${key}"><b>${name}</b></label><span id="v-${key}" aria-hidden="true">${v}</span></div>
      <input type="range" id="k-${key}" min="${min}" max="${max}" step="${inc}" value="${v}" aria-describedby="n-${key}"><small id="n-${key}">${note}</small></div>`;
  }).join("");
  for (const [key] of KNOBS)
    $("k-" + key).oninput = (e) => {
      (key in plant ? plant : green)[key] = +e.target.value;
      $("v-" + key).textContent = +e.target.value;
      if (eventAt !== null && rigs.every((r) => r.told)) begin();
    };
  for (const [key] of KNOBS)
    $("k-" + key).onchange = () => {
      setPaused(false);
      if (rigs.some((r) => r.lost)) restart();
      else moveTarget(target > 0.05 ? 0 : 0.2);
    }; // show what the change does
}

function advance(seconds) {
  carry += seconds;
  const steps = Math.floor(carry / DT + 1e-6);
  carry -= steps * DT; // keep the remainder, so time runs true
  for (let n = steps; n > 0; n--) {
    clock += DT;
    if (eventAt === null && clock > 0.7) moveTarget(0.2); // the first move starts by itself
    for (const r of rigs) {
      if (r.lost) continue;
      r.z = step(r.z, r.gains, target, plant, DT);
      r.peak = Math.max(r.peak, Math.abs(upright(r.z[2])));
      if (Math.abs(upright(r.z[2])) > HALF_DEG || Math.abs(r.z[0] - target) > IN_PLACE) r.busy = clock; // the whole job: cart in place, rod still
      if (!r.z.every(Number.isFinite) || Math.abs(r.z[0]) > 0.42) r.lost = true;
    }
  }
  trace.push([clock, ...rigs.map((r) => (r.lost ? NaN : (upright(r.z[2]) * 180) / Math.PI))]);
  while (trace.length && trace[0][0] < clock - WINDOW) trace.shift();
  rigs.forEach((r, i) => {
    if (r.told || !(r.lost || clock - r.busy > QUIET)) return;
    r.told = true;
    say(
      r.lost
        ? `${name(i)}: lost control. Start again restores the tuned values.`
        : `${name(i)}: in place and still after ${(r.busy - eventAt).toFixed(1)} seconds. Largest swing ${((r.peak * 180) / Math.PI).toFixed(1)} degrees.`,
    );
  });
}

function fit(canvas) {
  const d = window.devicePixelRatio || 1,
    w = canvas.clientWidth,
    h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * d) || canvas.height !== Math.round(h * d)) {
    canvas.width = Math.round(w * d);
    canvas.height = Math.round(h * d);
  }
  const g = canvas.getContext("2d");
  g.setTransform(d, 0, 0, d, 0, 0);
  g.clearRect(0, 0, w, h);
  return [g, w, h];
}

function drawRig(i) {
  const [g, w, h] = fit($("c" + i)),
    r = rigs[i],
    S = Math.min(w / 0.92, (h - 62) / Math.max(0.5, plant.l));
  const X = (m) => w / 2 - 0.06 * S + m * S,
    railY = 58,
    [x, , th] = r.z,
    cx = X(x),
    half = Math.min(34, S * 0.085);
  g.lineCap = "round";
  g.lineJoin = "round";
  g.strokeStyle = "#8d9aa5";
  g.lineWidth = 3;
  g.beginPath();
  g.moveTo(X(-0.36), railY);
  g.lineTo(X(0.46), railY);
  g.stroke();
  g.lineWidth = 4;
  g.beginPath();
  g.moveTo(X(-0.36), railY - 38);
  g.lineTo(X(-0.36), railY + 6);
  g.stroke();
  const x0 = X(-0.36);
  if (!r.lost) {
    const x1 = Math.max(x0 + 24, cx - half),
      coils = 9;
    g.strokeStyle = SOFT;
    g.lineWidth = 1.6;
    g.beginPath();
    g.moveTo(x0, railY - 18);
    for (let c = 0; c <= coils * 2; c++)
      g.lineTo(
        x0 + 10 + ((x1 - x0 - 20) * c) / (coils * 2),
        railY - 18 + (c === 0 || c === coils * 2 ? 0 : c % 2 ? -7 : 7),
      );
    g.lineTo(x1, railY - 18);
    g.stroke();
  }
  g.strokeStyle = INK;
  g.lineWidth = 2;
  g.beginPath();
  g.moveTo(X(target), railY + 2);
  g.lineTo(X(target), 5);
  g.stroke();
  g.fillStyle = "#e9a820";
  g.beginPath();
  g.moveTo(X(target), 5);
  g.lineTo(X(target) + 20, 11);
  g.lineTo(X(target), 17);
  g.fill();
  if (r.lost) {
    g.fillStyle = INK;
    g.font = `600 ${w < 260 ? 11 : 15}px ${FONT}`;
    g.textAlign = "center";
    ["Lost control. Start again", "restores the tuned values."].forEach((t, k) =>
      g.fillText(t, w / 2, h / 2 + 10 + k * 22),
    );
  } else {
    g.fillStyle = COLORS[i];
    g.beginPath();
    g.roundRect(cx - half, railY - 32, half * 2, 25, 5);
    g.fill();
    g.fillStyle = INK;
    for (const o of [-0.6, 0.6]) {
      g.beginPath();
      g.arc(cx + o * half, railY - 5, 5, 0, 7);
      g.fill();
    }
    const py = railY - 19,
      ex = cx + plant.l * S * Math.sin(th),
      ey = py + plant.l * S * Math.cos(th);
    g.setLineDash([3, 6]);
    g.strokeStyle = "#aab5bd";
    g.lineWidth = 1.5;
    g.beginPath();
    g.moveTo(cx, railY + 6);
    g.lineTo(cx, py + plant.l * S);
    g.stroke();
    g.setLineDash([]);
    g.strokeStyle = INK;
    g.lineWidth = 5 + 4 * Math.sqrt(plant.m);
    g.beginPath();
    g.moveTo(cx, py);
    g.lineTo(ex, ey);
    g.stroke();
    g.fillStyle = "#fff";
    g.beginPath();
    g.arc(cx, py, 3.5, 0, 7);
    g.fill();
  }
  const calm = clock - r.busy > QUIET;
  $("s" + i).classList.toggle("gone", r.lost);
  $("s" + i).classList.toggle("calm", eventAt !== null && calm && !r.lost);
  $("s" + i).innerHTML =
    eventAt === null
      ? paused
        ? "Paused. Press Play."
        : "Ready"
      : r.lost
        ? "Lost control"
        : calm
          ? `✓ All still after <b>${(r.busy - eventAt).toFixed(1)} s</b>`
          : `${paused ? "Paused at" : "Moving"} <b>${(clock - eventAt).toFixed(1)} s</b>`;
}

function drawPlot() {
  const [g, w, h] = fit($("plot")),
    L = 34,
    B = 20,
    top = 8;
  const peak = Math.max(
      10,
      ...trace
        .flatMap((p) => [p[1], p[2]])
        .filter(Number.isFinite)
        .map(Math.abs),
    ),
    lim = Math.min(90, Math.ceil(peak / 5) * 5);
  const Y = (v) => top + (h - top - B) * (0.5 - Math.max(-lim, Math.min(lim, v)) / (2 * lim)),
    T = (t) => L + (w - L - 6) * (1 - (clock - t) / WINDOW);
  g.font = `12px ${FONT}`;
  g.fillStyle = SOFT;
  g.strokeStyle = LINE;
  g.lineWidth = 1;
  g.textAlign = "right";
  g.textBaseline = "middle";
  for (const v of [-lim, 0, lim]) {
    g.beginPath();
    g.moveTo(L, Y(v));
    g.lineTo(w - 6, Y(v));
    g.stroke();
    g.fillText(String(v).replace("-", "−"), L - 8, Y(v));
  }
  g.textBaseline = "alphabetic";
  g.textAlign = "left";
  g.fillText("12 s ago", L, h - 4);
  g.textAlign = "right";
  g.fillText("now", w - 6, h - 4);
  for (const i of [0, 1]) {
    g.strokeStyle = COLORS[i];
    g.lineWidth = 2.4;
    g.setLineDash(i === 0 ? [7, 5] : []);
    g.beginPath();
    let pen = false;
    for (const p of trace) {
      if (!Number.isFinite(p[i + 1])) {
        pen = false;
        continue;
      }
      pen ? g.lineTo(T(p[0]), Y(p[i + 1])) : g.moveTo(T(p[0]), Y(p[i + 1]));
      pen = true;
    }
    g.stroke();
    g.setLineDash([]);
  }
}

function draw() {
  drawRig(0);
  drawRig(1);
  drawPlot();
}
let last = null;
function frame(now) {
  if (last !== null && !paused) advance(Math.min(0.05, (now - last) / 1000));
  last = now;
  draw();
  requestAnimationFrame(frame);
}
drawKnobs();
reset();
if (matchMedia("(prefers-reduced-motion: reduce)").matches) {
  setPaused(true);
  say("The simulation is paused. Press Play to run it.");
}
requestAnimationFrame(frame);
window.demo = { advance, draw };
