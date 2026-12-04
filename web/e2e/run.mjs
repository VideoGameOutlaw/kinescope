// Browser checks of web/dist at phone and desktop widths, with the design fonts replaced by
// Verdana. Usage: npm run build && npm test. Screenshots go to $SHOT_DIR when it is set.
import assert from "node:assert/strict";
import { createServer } from "node:http";
import { readFile } from "node:fs/promises";
import { chromium } from "playwright";

const types = { html: "text/html", css: "text/css", js: "text/javascript", json: "application/json" };
const root = new URL("../dist/", import.meta.url);
const server = createServer(async (q, r) => {
  const path = q.url === "/" ? "index.html" : decodeURIComponent(q.url.slice(1).split("?")[0]);
  try {
    const body = await readFile(new URL(path, root));
    r.writeHead(200, { "content-type": types[path.split(".").pop()] ?? "application/octet-stream" }).end(body);
  } catch {
    r.writeHead(404).end();
  }
});
await new Promise((ok) => server.listen(0, "127.0.0.1", ok));
const url = `http://127.0.0.1:${server.address().port}/`;
const browser = await chromium.launch({ args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"] });

async function screenHash(page) {
  return page.evaluate(() => {
    const c = document.getElementById("screen");
    const d = c.getContext("2d").getImageData(0, 0, c.width, c.height).data;
    let h = 0;
    for (let i = 0; i < d.length; i += 7) h = (h * 31 + d[i]) >>> 0;
    return h;
  });
}

try {
  for (const width of [375, 1024]) {
    const page = await browser.newPage({ viewport: { width, height: 900 } });
    const problems = [];
    page.on("pageerror", (e) => problems.push(String(e)));
    page.on("console", (m) => m.type() === "error" && problems.push(m.text()));
    await page.goto(url);
    await page.addStyleTag({ content: "*{font-family: Verdana !important}" });
    await page.waitForSelector("body[data-ready=true]", { timeout: 30000 });

    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= window.innerWidth), `sideways overflow at ${width}`);
    const clipped = await page.evaluate(() =>
      [...document.querySelectorAll("h1,h2,p,button,label,dt,dd,legend")]
        .filter((e) => e.scrollWidth > e.clientWidth + 1 && getComputedStyle(e).display !== "inline")
        .map((e) => e.textContent.slice(0, 40)),
    );
    assert.deepEqual(clipped, [], `clipped text at ${width}`);
    const outside = await page.evaluate(() =>
      [...document.querySelectorAll("input,button")]
        .filter((e) => {
          const r = e.getBoundingClientRect(), p = e.parentElement.getBoundingClientRect();
          return !e.closest(".strip") && (r.left < p.left - 1 || r.right > p.right + 1);
        })
        .map((e) => e.id || e.textContent),
    );
    assert.deepEqual(outside, [], `controls outside their boxes at ${width}`);

    // The picture is drawn: not a single colour.
    const varied = await page.evaluate(() => {
      const c = document.getElementById("screen");
      const d = c.getContext("2d").getImageData(0, 0, c.width, c.height).data;
      const seen = new Set();
      for (let i = 0; i < d.length; i += 4 * 97) seen.add(d[i]);
      return seen.size;
    });
    assert.ok(varied > 20, "the frame is drawn");

    // Frame controls by role and name.
    assert.equal(await page.locator("#r-frame").textContent(), "1 / 24");
    assert.equal(await page.locator("#r-type").textContent(), "I (intra)");
    await page.getByRole("button", { name: "Next frame" }).click();
    assert.equal(await page.locator("#r-frame").textContent(), "2 / 24");
    assert.equal(await page.locator("#r-type").textContent(), "B (bi)");
    await page.getByRole("slider", { name: "Frame" }).fill("3");
    assert.equal(await page.locator("#r-frame").textContent(), "4 / 24");
    assert.equal(await page.locator("#r-type").textContent(), "P (forward)");
    await page.getByRole("button", { name: "Frame 7, P-frame" }).click();
    assert.equal(await page.locator("#r-frame").textContent(), "7 / 24");

    // Every overlay changes the picture.
    for (const name of ["Macroblock modes", "QP map", "Bits per block", "Motion vectors"]) {
      const before = await screenHash(page);
      await page.getByRole("checkbox", { name }).click();
      assert.notEqual(await screenHash(page), before, `${name} draws something`);
    }

    // Playback advances, and pausing stops it.
    await page.getByRole("button", { name: "Play" }).click();
    await page.waitForFunction(() => document.getElementById("r-frame").textContent !== "7 / 24", null, { timeout: 5000 });
    await page.getByRole("button", { name: "Pause" }).click();

    // The scene-cut stream has an I-frame in the middle.
    await page.getByRole("radio", { name: "Scene cut" }).check();
    await page.waitForFunction(() => document.getElementById("stream-note").textContent.includes("cut"));
    const types = await page.locator(".strip button").evaluateAll((bs) => bs.map((b) => b.getAttribute("aria-label").split(", ")[1]));
    assert.equal(types[0], "I-frame");
    assert.ok(types.slice(1).includes("I-frame"), "a second I-frame at the cut");

    if (process.env.SHOT_DIR) await page.screenshot({ path: `${process.env.SHOT_DIR}/page-${width}.png`, fullPage: true });
    assert.deepEqual(problems, [], `console errors at ${width}`);
    await page.close();
  }
  console.log("browser checks passed at 375 and 1024 px");
} finally {
  await browser.close();
  server.close();
}
