// Builds web/dist: copies the page and records three demo streams with the native decoder
// (the analysis JSON and the decoded frames), because this page does not run the decoder itself.
// Needs build/release/kinescope (run ../build.sh first).
import { execFileSync } from "node:child_process";
import { copyFileSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync, existsSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const bin = join(here, "..", "build", "release", "kinescope");
if (!existsSync(bin)) {
  console.error(`missing ${bin}; run ../build.sh first`);
  process.exit(1);
}
const dist = join(here, "dist");
rmSync(dist, { recursive: true, force: true });
mkdirSync(join(dist, "data"), { recursive: true });
for (const f of ["index.html", "src/style.css", "src/app.js"]) copyFileSync(join(here, f), join(dist, f.replace("src/", "")));

const streams = [
  { id: "orbit", title: "Orbit", note: "Three objects moving at sub-pixel speeds over a still background." },
  { id: "pan", title: "Pan", note: "The camera drifts right and down by 1.25 and 0.375 pixels a frame." },
  { id: "cut", title: "Scene cut", note: "A hard cut halfway: the encoder starts a new I-frame there." },
];
const tmp = mkdtempSync(join(tmpdir(), "kinescope-web-"));
const index = [];
try {
  for (const s of streams) {
    const y4m = join(tmp, `${s.id}.y4m`);
    const ksc = join(dist, "data", `${s.id}.ksc`);
    execFileSync(bin, ["synth", s.id, "160x96", "24", y4m]);
    execFileSync(bin, ["encode", y4m, ksc, "--qp", "30", "--bframes", "2", "--aq"]);
    const json = execFileSync(bin, ["analyze", ksc, "--source", y4m, "--yuv", join(dist, "data", `${s.id}.yuv`)], {
      maxBuffer: 1 << 26,
    });
    writeFileSync(join(dist, "data", `${s.id}.json`), json);
    index.push({ ...s, bytes: readFileSync(ksc).length });
  }
} finally {
  rmSync(tmp, { recursive: true, force: true });
}
writeFileSync(join(dist, "data", "streams.json"), JSON.stringify(index));
console.log(`built ${dist}`);
