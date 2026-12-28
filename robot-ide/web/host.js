// Browser side of the app: talks to the local arm bridge, reads the gamepad, handles files.
(() => {
  const s = { connected: 0, busy: 0, replies: 0, failures: 0, last: 0, latency: 0, power: 0, deg: [0, 0, 0, 0, 0, 0], error: "" };
  let file = null;
  async function call(body) {
    // start.ps1 fills in the token. Without it, the page comes from a plain web server that has no arm bridge.
    if (window.ARM_TOKEN.startsWith("__")) { s.error = "This web version is a simulation only. Use the Windows app to control a real arm."; return null; }
    const t = performance.now();
    const ctl = new AbortController(), timer = setTimeout(() => ctl.abort(), 2500);
    try {
      const r = await fetch("/arm", { method: "POST", headers: { "X-Arm-Token": window.ARM_TOKEN }, body: JSON.stringify(body), signal: ctl.signal });
      const j = await r.json();
      if (!r.ok || j.error) throw new Error(j.error || r.statusText);
      s.failures = 0; s.last = performance.now(); s.latency = s.last - t; s.replies++;
      if (j.deg) { s.power = j.power; s.deg = j.deg; }
      return j;
    } catch (e) { s.failures++; s.error = e.name === "AbortError" ? "The arm bridge did not answer" : e.message; return null; }
    finally { clearTimeout(timer); }
  }
  async function single(body) { if (s.busy) return; s.busy = 1; try { return await call(body); } finally { s.busy = 0; } }
  window.host = {
    async connect(port) { s.error = ""; const j = await call({ op: "open", port }); s.connected = j ? 1 : 0; },
    async disconnect() { s.connected = 0; await call({ op: "close" }); },
    send(power, deg) { single({ op: "set", power, deg: Array.from(deg) }); },
    stop() { call({ op: "stop" }); },
    state() { single({ op: "stop" }); },
    link() { return new Float64Array([s.connected, s.busy, s.replies, s.failures, performance.now() - s.last, s.latency, s.power, ...s.deg]); },
    linkError() { return s.error; },
    pad() {
      const out = new Float64Array(22);
      const p = [...navigator.getGamepads()].find(g => g && g.connected && g.mapping === "standard");
      if (p) { out[0] = 1; for (let i = 0; i < 17; i++) out[1 + i] = p.buttons[i]?.value ?? 0; for (let i = 0; i < 4; i++) out[18 + i] = p.axes[i] ?? 0; }
      return out;
    },
    // Browsers hide controllers until a button is pressed while the page is in front.
    padHint() {
      const g = [...navigator.getGamepads()].find(g => g && g.connected);
      return g ? "Unsupported controller mode: " + g.id : document.hasFocus() ? "Press a controller button" : "Click here, then press a controller button";
    },
    download(name, text) {
      const a = document.createElement("a");
      a.href = URL.createObjectURL(new Blob([text], { type: "text/plain" })); a.download = name; a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 5000);
    },
    openFile() {
      const i = document.createElement("input"); i.type = "file"; i.accept = ".json";
      i.onchange = async () => { if (i.files[0]) file = await i.files[0].text(); }; i.click();
    },
    takeFile() { const f = file; file = null; return f ?? undefined; },
    store(t) { try { localStorage.setItem("braccio-project", t); } catch {} },
    restore() { try { return localStorage.getItem("braccio-project") ?? undefined; } catch { return undefined; } },
  };
})();
