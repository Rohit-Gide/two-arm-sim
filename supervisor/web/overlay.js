// 3D overlay for the two-arm-sim viewer: zones coloured by who holds their lock, the supervisor's LEDGER of where
// each part is (a ghost box + label, coloured by verified / stale / unverified, red when the auditor disagrees),
// each arm's FSM state, and the supervisor mode. Loaded by the viewer as ?overlay=<this url>.
import { cell } from "./cell.js";
const SUP = new URL("..", import.meta.url).href.replace(/\/$/, "");
const OWNER = { "": "#3ecf8e", a: "#4cc2ff", b: "#ff9d4c", ab: "#c08cff" };
const STATUS = { verified: "#3ecf8e", stale: "#f5b942", unverified: "#ff5a5a" };

export default function overlay({ THREE, scene, S, onState }) {
  const root = new THREE.Group();
  root.name = "supervisor-overlay";
  scene.add(root);
  let sim = null;
  const dressing = cell({ THREE, root });
  onState((st) => { sim = st; drawSceneExtras(st); dressing.onSim(st); });

  // scene extras the stock viewer does not draw: the tray's handle (S4) and the sealant bead laid on it
  const handle = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.08),
    new THREE.MeshStandardMaterial({ color: "#64748b", roughness: 0.4, metalness: 0.8 }));
  handle.visible = false; root.add(handle);
  const beadMat = new THREE.LineBasicMaterial({ color: "#f97316", linewidth: 3 });
  const beads = new THREE.Group(); root.add(beads);
  function drawSceneExtras(st) {
    const tray = st.parts && st.parts.tray;
    if (!tray) { handle.visible = false; return; }
    const M = tray.pose.matrix, m = new THREE.Matrix4();
    m.set(...M[0], ...M[1], ...M[2], ...M[3]);
    handle.position.set(0, 0, 0.055).applyMatrix4(m);
    handle.quaternion.setFromRotationMatrix(m);
    handle.visible = true;
  }
  async function beadTick() {
    try {
      const b = await fetch("/api/bead").then((r) => r.json());
      beads.clear();
      for (const seg of b.segments_world || []) {
        if (seg.length < 2) continue;
        const g = new THREE.BufferGeometry().setFromPoints(seg.map((p) => new THREE.Vector3(p[0], p[1], p[2] + 0.004)));
        beads.add(new THREE.Line(g, beadMat));
      }
    } catch {}
    setTimeout(beadTick, 500);
  }
  beadTick();

  function label(text, color, scale = 0.0016) {
    const c = document.createElement("canvas");
    const g = c.getContext("2d");
    g.font = "600 30px ui-monospace, SFMono-Regular, Menlo, monospace";
    const w = Math.ceil(g.measureText(text).width) + 28;
    c.width = w; c.height = 46;
    g.font = "600 30px ui-monospace, SFMono-Regular, Menlo, monospace";
    g.fillStyle = "rgba(14,18,23,0.86)"; g.strokeStyle = color; g.lineWidth = 3;
    g.beginPath(); g.roundRect(2, 2, w - 4, 42, 9); g.fill(); g.stroke();
    g.fillStyle = color; g.textBaseline = "middle"; g.fillText(text, 14, 24);
    const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false, transparent: true }));
    s.scale.set(w * scale, 46 * scale, 1);
    s.renderOrder = 999;
    return s;
  }
  const cache = {};
  function sprite(key, text, color, pos, scale) {
    const id = text + color;
    let e = cache[key];
    if (!e || e.id !== id) {
      if (e) root.remove(e.s);
      e = cache[key] = { id, s: label(text, color, scale) };
      root.add(e.s);
    }
    e.s.position.set(...pos);
    e.s.visible = true;
    return e.s;
  }

  // zones
  const zoneObjs = {};
  function zone(name, box) {
    if (zoneObjs[name]) return zoneObjs[name];
    const [x0, x1] = box.x, [y0, y1] = box.y, [z0, z1] = box.z;
    const geo = new THREE.BoxGeometry(x1 - x0, y1 - y0, z1 - z0);
    const fill = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color: OWNER[""], transparent: true, opacity: 0.08, depthWrite: false }));
    const edge = new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color: OWNER[""], transparent: true, opacity: 0.8 }));
    const g = new THREE.Group(); g.add(fill, edge);
    g.position.set((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
    root.add(g);
    return (zoneObjs[name] = { g, fill, edge, top: [x0 + 0.05, (y0 + y1) / 2, z1] });
  }

  // ledger ghosts
  const ghosts = {};
  function ghost(part, size) {
    if (ghosts[part]) return ghosts[part];
    const geo = new THREE.BoxGeometry(...size.map((v) => v + 0.012));
    const m = new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color: STATUS.verified, depthTest: false, transparent: true }));
    m.renderOrder = 998;
    root.add(m);
    return (ghosts[part] = m);
  }

  // banner
  const banner = document.createElement("div");
  Object.assign(banner.style, { position: "fixed", top: "10px", left: "50%", transform: "translateX(-50%)", zIndex: 50,
    font: "600 13px ui-monospace, Menlo, monospace", padding: "6px 14px", borderRadius: "8px", background: "rgba(14,18,23,0.9)",
    border: "1px solid #3ecf8e", color: "#3ecf8e", pointerEvents: "none" });
  document.body.appendChild(banner);

  async function tick() {
    try {
      const st = await fetch(SUP + "/sup/state").then((r) => r.json());
      draw(st);
    } catch { banner.textContent = "SUPERVISOR · offline"; banner.style.color = banner.style.borderColor = "#8a94a3"; }
    setTimeout(tick, 200);
  }

  function draw(st) {
    dressing.onSup(st);
    Object.values(cache).forEach((e) => (e.s.visible = false));
    const susp = st.mode !== "AUTO";
    banner.textContent = `SUPERVISOR · ${st.mode}${susp && st.suspend_reason ? " · " + st.suspend_reason.reason : ""} · ${st.recipe.name}`;
    banner.style.color = banner.style.borderColor = susp ? "#ff5a5a" : "#3ecf8e";

    // zones: who holds the lock
    const owner = {};
    for (const [p, toks] of Object.entries(st.places)) {
      const m = /^ZONE_(\w+):(.+)$/.exec(p);
      if (m && toks.length) owner[m[1]] = m[2] === "free" ? "" : m[2];
    }
    for (const z of Object.keys(zoneObjs)) if (!(z in st.recipe.zones)) { root.remove(zoneObjs[z].g); delete zoneObjs[z]; }
    for (const [z, box] of Object.entries(st.recipe.zones)) {
      const o = zone(z, box), who = owner[z] ?? "";
      const col = OWNER[who] || "#c08cff";
      o.fill.material.color.set(col); o.edge.material.color.set(col);
      o.fill.material.opacity = who ? 0.16 : 0.06;
      sprite("zone-" + z, `zone ${z} · ${who ? "locked by " + who.toUpperCase() : "free"}`, col, o.top, 0.0013);
    }

    // FSM per arm, above its base
    for (const [a, f] of Object.entries(st.fsm)) {
      const base = S.arms[a].base.pos;
      const col = f.state === "FAULT" ? "#ff5a5a" : f.state === "PAUSED" ? "#f5b942" : f.state === "IDLE" ? "#8a94a3" : a === "a" ? "#4cc2ff" : "#ff9d4c";
      sprite("fsm-" + a, `${a.toUpperCase()} · ${f.state}${f.skill ? " · " + f.skill : ""}`, col, [base[0], base[1] - 0.45, 1.95], 0.0015);
    }

    // ledger: where the supervisor BELIEVES each part is
    const seen = new Set();
    const tcp = (a) => st.sensors?.[a]?.tcp;
    for (const [place, toks] of Object.entries(st.places)) {
      for (const t of toks) {
        const items = t.kind === "run" ? [] : [t];
        for (const tok of items) {
          if (tok.kind !== "part") continue;
          let pos = tok.pos;
          const h = /^HELD@(\w+)/.exec(place);
          if (h) {
            const ps = h[1].split("").map(tcp).filter(Boolean);
            if (ps.length) pos = [0, 1, 2].map((i) => ps.reduce((s, p) => s + p[i], 0) / ps.length);
            if (ps.length === 1 && tok.grasp?.dx != null) pos = [pos[0] - tok.grasp.dx, pos[1], pos[2]];
          }
          if (!pos) continue;
          const desync = st.audit.current?.[tok.part];
          const col = desync ? "#ff5a5a" : STATUS[tok.status] || "#8a94a3";
          const g = ghost(tok.part, tok.size);
          g.material.color.set(col); g.position.set(...pos); g.visible = true;
          sprite("part-" + tok.part, `${tok.part} · ${place} · ${desync ? "LEDGER≠TRUTH" : tok.status}`, col,
                 [pos[0], pos[1], pos[2] + 0.16], 0.0013);
          seen.add(tok.part);
        }
      }
      // a part inside a running skill: show it where the arm is
      for (const t of toks) {
        if (t.kind !== "run") continue;
        for (const v of Object.values(t.vars || {})) {
          if (v.kind !== "part" || seen.has(v.part)) continue;
          const arms = (st.runs.find((r) => r.id === t.run_id) || {}).arms || [];
          const ps = arms.map(tcp).filter(Boolean);
          if (!ps.length) continue;
          const pos = [0, 1, 2].map((i) => ps.reduce((s, p) => s + p[i], 0) / ps.length);
          sprite("part-" + v.part, `${v.part} · in ${t.transition}`, "#c3cbd6", [pos[0], pos[1], pos[2] + 0.2], 0.0013);
          if (ghosts[v.part]) ghosts[v.part].visible = false;
          seen.add(v.part);
        }
      }
    }
    for (const [p, g] of Object.entries(ghosts)) if (!seen.has(p)) g.visible = false;
  }
  tick();
}
