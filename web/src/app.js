// Kinescope viewer: shows recorded decoder output and the per-macroblock record of each frame.
const KINDS = [
  { name: "Skip / direct", color: "rgba(150,150,150,0.45)" },
  { name: "Inter 16x16", color: "rgba(70,160,170,0.45)" },
  { name: "Inter 16x8", color: "rgba(60,110,200,0.45)" },
  { name: "Inter 8x16", color: "rgba(90,90,210,0.45)" },
  { name: "Inter 8x8", color: "rgba(130,80,200,0.5)" },
  { name: "Intra 16x16", color: "rgba(240,190,60,0.5)" },
  { name: "Intra 8x8", color: "rgba(240,130,40,0.55)" },
  { name: "Intra 4x4", color: "rgba(225,60,40,0.55)" },
];
const SCALE = 4;

const $ = (id) => document.getElementById(id);
const screen = $("screen");
const ctx = screen.getContext("2d");
const graph = $("psnr");
const gctx = graph.getContext("2d");
const off = document.createElement("canvas");
const octx = off.getContext("2d");

let streams = [];
let data = null; // analysis JSON
let yuv = null; // Uint8Array of all decoded frames
let frame = 0;
let timer = null;

function clamp8(v) {
  return v < 0 ? 0 : v > 255 ? 255 : v;
}

function drawPicture() {
  const w = data.width, h = data.height;
  const fsize = (w * h * 3) / 2;
  const base = frame * fsize;
  const img = octx.createImageData(w, h);
  for (let y = 0; y < h; y++)
    for (let x = 0; x < w; x++) {
      const Y = yuv[base + y * w + x] - 16;
      const ci = (y >> 1) * (w >> 1) + (x >> 1);
      const U = yuv[base + w * h + ci] - 128;
      const V = yuv[base + w * h + (w * h) / 4 + ci] - 128;
      const o = (y * w + x) * 4;
      img.data[o] = clamp8((298 * Y + 409 * V + 128) >> 8);
      img.data[o + 1] = clamp8((298 * Y - 100 * U - 208 * V + 128) >> 8);
      img.data[o + 2] = clamp8((298 * Y + 516 * U + 128) >> 8);
      img.data[o + 3] = 255;
    }
  octx.putImageData(img, 0, 0);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(off, 0, 0, w * SCALE, h * SCALE);
}

function arrow(x0, y0, x1, y1, color) {
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1, y1);
  ctx.stroke();
  const a = Math.atan2(y1 - y0, x1 - x0);
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - 6 * Math.cos(a - 0.45), y1 - 6 * Math.sin(a - 0.45));
  ctx.lineTo(x1 - 6 * Math.cos(a + 0.45), y1 - 6 * Math.sin(a + 0.45));
  ctx.closePath();
  ctx.fill();
}

function drawOverlays() {
  const f = data.frames[frame];
  const mbw = data.mbw;
  const S = 16 * SCALE;
  const maxBits = Math.max(1, ...f.mb.map((m) => m[2]));
  const qps = f.mb.map((m) => m[1]);
  const qmin = Math.min(...qps), qmax = Math.max(...qps);
  f.mb.forEach((m, i) => {
    const x = (i % mbw) * S, y = Math.floor(i / mbw) * S;
    const kind = m[0];
    if ($("ov-modes").checked) {
      ctx.fillStyle = KINDS[kind].color;
      ctx.fillRect(x, y, S, S);
      ctx.strokeStyle = "rgba(255,255,255,0.5)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      if (kind === 2 || kind === 4) (ctx.moveTo(x, y + S / 2), ctx.lineTo(x + S, y + S / 2));
      if (kind === 3 || kind === 4) (ctx.moveTo(x + S / 2, y), ctx.lineTo(x + S / 2, y + S));
      if (kind === 6 || kind === 7) {
        const step = kind === 6 ? S / 2 : S / 4;
        for (let k = step; k < S; k += step) {
          ctx.moveTo(x + k, y);
          ctx.lineTo(x + k, y + S);
          ctx.moveTo(x, y + k);
          ctx.lineTo(x + S, y + k);
        }
      }
      ctx.stroke();
    }
    if ($("ov-bits").checked) {
      const t = m[2] / maxBits;
      ctx.fillStyle = `rgba(255,${Math.round(220 - 180 * t)},60,${(0.15 + 0.6 * t).toFixed(3)})`;
      ctx.fillRect(x, y, S, S);
    }
    if ($("ov-qp").checked) {
      const t = qmax > qmin ? (m[1] - qmin) / (qmax - qmin) : 0.5;
      ctx.fillStyle = `rgba(${Math.round(60 + 180 * t)},${Math.round(90 + 60 * (1 - t))},${Math.round(220 - 160 * t)},0.45)`;
      ctx.fillRect(x, y, S, S);
      ctx.fillStyle = "#fff";
      ctx.font = `${Math.round(S / 3)}px "Courier New", monospace`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(String(m[1]), x + S / 2, y + S / 2);
    }
    ctx.strokeStyle = "rgba(0,0,0,0.25)";
    ctx.lineWidth = 1;
    ctx.strokeRect(x + 0.5, y + 0.5, S - 1, S - 1);
    if ($("ov-mv").checked && kind <= 4 && m.length >= 20) {
      for (let b = 0; b < 4; b++)
        for (let l = 0; l < 2; l++) {
          const mx = m[4 + b * 4 + l * 2], my = m[5 + b * 4 + l * 2];
          if (!mx && !my) continue;
          const cx = x + ((b & 1) + 0.5) * (S / 2), cy = y + ((b >> 1) + 0.5) * (S / 2);
          // Quarter-pel vectors point at the reference area; drawn exaggerated 2x for visibility.
          arrow(cx, cy, cx + (mx / 4) * SCALE * 2, cy + (my / 4) * SCALE * 2, l === 0 ? "#ffd36b" : "#7fe0ff");
        }
    }
  });
}

function drawGraph() {
  const W = graph.width, H = graph.height, pad = 34;
  gctx.clearRect(0, 0, W, H);
  const ps = data.frames.map((f) => f.psnr ?? 0);
  const lo = Math.floor(Math.min(...ps)) - 1, hi = Math.ceil(Math.max(...ps)) + 1;
  const X = (i) => pad + (i / Math.max(1, ps.length - 1)) * (W - pad - 12);
  const Y = (v) => 12 + ((hi - v) / (hi - lo)) * (H - 40);
  gctx.strokeStyle = "#3a2e1f";
  gctx.fillStyle = "#b9a888";
  gctx.font = '12px "Courier New", monospace';
  gctx.textAlign = "right";
  for (let v = lo; v <= hi; v += Math.max(1, Math.round((hi - lo) / 4))) {
    gctx.beginPath();
    gctx.moveTo(pad, Y(v));
    gctx.lineTo(W - 12, Y(v));
    gctx.stroke();
    gctx.fillText(`${v}`, pad - 4, Y(v) + 4);
  }
  gctx.textAlign = "center";
  gctx.fillText("frame", W / 2, H - 6);
  gctx.strokeStyle = "#c8963e";
  gctx.lineWidth = 2;
  gctx.beginPath();
  ps.forEach((v, i) => (i ? gctx.lineTo(X(i), Y(v)) : gctx.moveTo(X(i), Y(v))));
  gctx.stroke();
  const col = { I: "#e2b04a", P: "#6fa6b8", B: "#b0779a" };
  data.frames.forEach((f, i) => {
    gctx.fillStyle = col[f.type];
    gctx.beginPath();
    gctx.arc(X(i), Y(ps[i]), i === frame ? 6 : 3.5, 0, Math.PI * 2);
    gctx.fill();
  });
  gctx.strokeStyle = "#f6ead0";
  gctx.lineWidth = 1;
  gctx.beginPath();
  gctx.moveTo(X(frame), 8);
  gctx.lineTo(X(frame), H - 24);
  gctx.stroke();
}

function updateStrip() {
  [...$("strip").children].forEach((b, i) => b.setAttribute("aria-current", i === frame ? "true" : "false"));
}

function render() {
  const f = data.frames[frame];
  drawPicture();
  drawOverlays();
  drawGraph();
  updateStrip();
  $("frame").value = String(frame);
  $("r-frame").textContent = `${f.poc + 1} / ${data.frames.length}`;
  $("r-type").textContent = { I: "I (intra)", P: "P (forward)", B: "B (bi)" }[f.type];
  $("r-qp").textContent = String(f.qp);
  $("r-bytes").textContent = `${f.bytes} B`;
  $("r-psnr").textContent = f.psnr != null ? `${f.psnr.toFixed(2)} dB` : "-";
  $("r-ssim").textContent = f.ssim != null ? f.ssim.toFixed(4) : "-";
}

function buildStrip() {
  const strip = $("strip");
  strip.replaceChildren();
  const maxBytes = Math.max(...data.frames.map((f) => f.bytes));
  data.frames.forEach((f, i) => {
    const b = document.createElement("button");
    b.type = "button";
    b.setAttribute("aria-label", `Frame ${i + 1}, ${f.type}-frame, ${f.bytes} bytes`);
    const bar = document.createElement("span");
    bar.className = `bar t-${f.type}`;
    bar.style.height = `${Math.max(3, Math.round((f.bytes / maxBytes) * 46))}px`;
    const lab = document.createElement("span");
    lab.className = "lab";
    lab.textContent = f.type;
    b.append(bar, lab);
    b.addEventListener("click", () => go(i));
    strip.append(b);
  });
}

function go(i) {
  frame = (i + data.frames.length) % data.frames.length;
  render();
}

function stop() {
  if (timer) clearInterval(timer);
  timer = null;
  $("play").textContent = "Play";
  $("play").setAttribute("aria-label", "Play");
}

async function load(id) {
  stop();
  const s = streams.find((x) => x.id === id);
  const [j, buf] = await Promise.all([
    fetch(`data/${id}.json`).then((r) => r.json()),
    fetch(`data/${id}.yuv`).then((r) => r.arrayBuffer()),
  ]);
  data = j;
  yuv = new Uint8Array(buf);
  off.width = data.width;
  off.height = data.height;
  screen.width = data.width * SCALE;
  screen.height = data.height * SCALE;
  $("frame").max = String(data.frames.length - 1);
  $("stream-note").textContent = `${s.note} ${data.frames.length} frames of ${data.width}x${data.height}, ${s.bytes} bytes coded.`;
  frame = 0;
  buildStrip();
  render();
}

async function main() {
  streams = await fetch("data/streams.json").then((r) => r.json());
  const list = $("stream-list");
  streams.forEach((s, i) => {
    const label = document.createElement("label");
    const input = document.createElement("input");
    input.type = "radio";
    input.name = "stream";
    input.value = s.id;
    input.checked = i === 0;
    input.addEventListener("change", () => load(s.id));
    label.append(input, document.createTextNode(s.title));
    list.append(label);
  });
  $("legend").replaceChildren(
    ...[...KINDS, { name: "List 0 vector", color: "#ffd36b" }, { name: "List 1 vector", color: "#7fe0ff" }].map((k) => {
      const li = document.createElement("li");
      const sw = document.createElement("i");
      sw.style.background = k.color;
      li.append(sw, document.createTextNode(k.name));
      return li;
    }),
  );
  $("prev").addEventListener("click", () => (stop(), go(frame - 1)));
  $("next").addEventListener("click", () => (stop(), go(frame + 1)));
  $("frame").addEventListener("input", (e) => (stop(), go(Number(e.target.value))));
  $("play").addEventListener("click", () => {
    if (timer) return stop();
    $("play").textContent = "Pause";
    $("play").setAttribute("aria-label", "Pause");
    timer = setInterval(() => go(frame + 1), 1000 / 8);
  });
  for (const id of ["ov-modes", "ov-mv", "ov-qp", "ov-bits"]) $(id).addEventListener("change", () => render());
  await load(streams[0].id);
  document.body.dataset.ready = "true";
}

main();
