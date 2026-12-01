// Cell dressing and fitted tools (extension, branch dhawan/testing). Visual only: nothing here reads or changes the
// physics. Everything is placed from the simulator's own state (/api/state tcp poses) and I/O (/api/io: fitted tool,
// slide travel, vacuum, dispensing, rack slots), so the viewer shows what the simulation is doing.
//   tools   the FITTED tool of each arm: jaws only when the jaws are fitted; the suction cup or sealant nozzle on its
//           slide; the cup's rim grey off / amber vacuum without a seal / green sealed; the nozzle tip glows when
//           dispensing. Spare tools are drawn parked in their rack slots.
//   cell    an R-30iB-style controller cabinet with a teach pendant per arm, a guard fence with a gate, and a stack
//           light: from the simulator (red: an arm faulted, green otherwise) unless a supervisor drives it (override).
const TCP_Z = 0.20, CUP_Z0 = 0.14, CUP_R = 0.02, CUP_HALF = 0.01, BODY_FACE = 0.12;

export function cell({ THREE, root, arms }) {
  const mat = (color, rough = 0.5, metal = 0.6, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: rough, metalness: metal, ...extra });
  const along = (geo) => { geo.rotateX(Math.PI / 2); return geo; };          // three's cylinders run along y; tools along z
  const steel = mat("#c9ced6", 0.25, 0.95), rubber = mat("#1d1f22", 0.9, 0.0), dark = mat("#30353b", 0.45, 0.75);

  function cupModel(lipMat) {
    const g = new THREE.Group();
    g.add(new THREE.Mesh(along(new THREE.CylinderGeometry(CUP_R * 0.75, CUP_R, CUP_HALF * 2, 28)), rubber));
    const lip = new THREE.Mesh(new THREE.TorusGeometry(CUP_R, 0.0035, 10, 32), lipMat);
    lip.position.z = CUP_HALF; g.add(lip);
    return g;
  }
  function nozzleModel(tipMat) {
    const g = new THREE.Group();
    g.add(new THREE.Mesh(along(new THREE.CylinderGeometry(0.003, 0.012, 0.03, 20)), mat("#b8bec7", 0.3, 0.9)));
    const tip = new THREE.Mesh(new THREE.SphereGeometry(0.0045, 12, 10), tipMat);
    tip.position.z = 0.016; g.add(tip);
    return g;
  }

  // ------------------------------------------------------------------------------------------------ fitted tools
  const tools = {};
  for (const arm of Object.keys(arms)) {
    const g = new THREE.Group();
    g.matrixAutoUpdate = false;
    const rod = new THREE.Mesh(along(new THREE.CylinderGeometry(0.007, 0.007, 1, 16)), steel);
    const lipMat = mat("#5b6573", 0.6, 0.1, { emissive: "#000000" });
    const tipMat = mat("#3a3f46", 0.4, 0.2, { emissive: "#000000" });
    const cup = cupModel(lipMat), nozzle = nozzleModel(tipMat);
    g.add(rod, cup, nozzle);
    root.add(g);
    tools[arm] = { g, rod, cup, nozzle, lipMat, tipMat };
  }

  // ------------------------------------------------------------------------------------------------ parked tools
  const parked = {};                                                     // slot -> group, rebuilt when its tool changes
  function parkedModel(kind) {
    const g = new THREE.Group();                                         // in the tool frame: z out of the flange, down
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.22, 0.10), dark);
    body.position.z = 0.07 - TCP_Z; g.add(body);
    const plate = new THREE.Mesh(along(new THREE.CylinderGeometry(0.05, 0.05, 0.02, 32)), steel);
    plate.position.z = 0.01 - TCP_Z; g.add(plate);
    if (kind === "jaws" || kind === "pneumatic" || kind === "combo") {
      for (const s of [1, -1]) {
        const f = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.02, 0.10), steel);
        f.position.set(0, s * 0.06, 0.17 - TCP_Z); g.add(f);
      }
    }
    if (kind !== "jaws" && kind !== "pneumatic") {
      const rod = new THREE.Mesh(along(new THREE.CylinderGeometry(0.007, 0.007, 0.04, 16)), steel);
      rod.position.z = BODY_FACE - TCP_Z + 0.02; g.add(rod);
      const end = kind === "dispenser" ? nozzleModel(mat("#3a3f46")) : cupModel(mat("#5b6573", 0.6, 0.1));
      end.position.z = CUP_Z0 - TCP_Z; g.add(end);
    }
    g.rotation.x = Math.PI;                                               // hanging tool-down in its fork
    return g;
  }
  function placeParked(io) {
    const slots = (io.tooling || {}).slots || {}, docks = (io.tooling || {}).docks || {};
    for (const [slot, kind] of Object.entries(slots)) {
      const cur = parked[slot];
      if (cur && cur.kind === kind) continue;
      if (cur) { root.remove(cur.g); delete parked[slot]; }
      if (!kind || !docks[slot]) continue;
      const g = parkedModel(kind);
      g.position.set(...docks[slot]);
      root.add(g);
      parked[slot] = { g, kind };
    }
  }

  function placeTools(sim, io) {
    if (!sim) return;
    const fitted = io && io.tooling && io.tooling.fitted;
    for (const [arm, t] of Object.entries(tools)) {
      const a = sim.arms[arm];
      if (!a) continue;
      const tool = fitted ? fitted[arm] : "jaws";                        // a simulator without tools: the original jaws
      const cat = (io && io.tooling && io.tooling.catalog && io.tooling.catalog[tool]) || { jaws: tool !== null };
      arms[arm].fingers.forEach((f) => (f.visible = !!cat.jaws));
      const slide = !!(cat.cup || cat.nozzle);
      t.g.visible = slide;
      if (!slide || !io) continue;
      const M = a.tcp.world.matrix, m = new THREE.Matrix4();
      m.set(...M[0], ...M[1], ...M[2], ...M[3]);
      t.g.matrix.copy(m);
      const v = io.vacuum[arm];
      const zc = CUP_Z0 + v.cup_travel_m - TCP_Z;                       // slide face centre, relative to the tcp
      const rodTop = BODY_FACE - TCP_Z, rodEnd = zc - CUP_HALF;
      t.rod.scale.set(1, 1, Math.max(0.001, rodEnd - rodTop));
      t.rod.position.z = (rodTop + rodEnd) / 2;
      t.cup.visible = !!cat.cup; t.nozzle.visible = !!cat.nozzle;
      t.cup.position.z = zc; t.nozzle.position.z = zc;
      const sealed = v.vacuum_on && v.pressure_bar <= -0.4;
      t.lipMat.color.set(sealed ? "#22c55e" : v.vacuum_on ? "#f59e0b" : "#5b6573");
      t.lipMat.emissive.set(sealed ? "#0f5132" : v.vacuum_on ? "#5c3a00" : "#000000");
      const d = io.dispense && io.dispense[arm];
      const on = d && d.on && d.pressure_bar > 2.0;
      t.tipMat.color.set(on ? "#f97316" : "#3a3f46");
      t.tipMat.emissive.set(on ? "#9a3412" : "#000000");
    }
  }

  // ------------------------------------------------------------------------------------------------ cell dressing
  function cabinet(x, y, yaw) {
    const g = new THREE.Group(); g.position.set(x, y, 0); g.rotation.z = yaw;
    const box = new THREE.Mesh(new THREE.BoxGeometry(0.50, 0.60, 1.05), mat("#33373c", 0.55, 0.35));
    box.position.z = 0.525 + 0.08; g.add(box);
    const plinth = new THREE.Mesh(new THREE.BoxGeometry(0.52, 0.62, 0.08), mat("#1c1f23", 0.7, 0.2));
    plinth.position.z = 0.04; g.add(plinth);
    const stripe = new THREE.Mesh(new THREE.BoxGeometry(0.505, 0.605, 0.05), mat("#f5c221", 0.45, 0.3));
    stripe.position.z = 1.10; g.add(stripe);
    const panel = new THREE.Mesh(new THREE.BoxGeometry(0.01, 0.36, 0.22), mat("#0f1418", 0.3, 0.2, { emissive: "#0b2530" }));
    panel.position.set(0.255, 0, 0.92); g.add(panel);
    const estop = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.03, 20), mat("#dc2626", 0.4, 0.1));
    estop.rotation.z = Math.PI / 2; estop.position.set(0.27, 0.2, 0.75); g.add(estop);
    const tp = new THREE.Group();
    tp.add(new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.26, 0.34), mat("#2a2d31", 0.6, 0.2)));
    const scr = new THREE.Mesh(new THREE.BoxGeometry(0.005, 0.19, 0.15), mat("#10161b", 0.3, 0.2, { emissive: "#0d2a36" }));
    scr.position.set(0.036, 0, 0.06); tp.add(scr);
    tp.position.set(0.0, 0.34, 0.78); g.add(tp);
    root.add(g);
  }
  cabinet(-2.15, 0.55, 0.0);
  cabinet(2.15, -0.55, Math.PI);

  const postMat = mat("#f5c221", 0.5, 0.3);
  const meshMat = new THREE.MeshBasicMaterial({ color: "#9aa4b2", transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false });
  const gridMat = new THREE.LineBasicMaterial({ color: "#6b7280", transparent: true, opacity: 0.35 });
  const FX = 2.6, FY = 2.25, H = 1.8, GATE = [-0.2, 0.8];
  function panelBetween(x0, y0, x1, y1) {
    const L = Math.hypot(x1 - x0, y1 - y0);
    const p = new THREE.Mesh(new THREE.PlaneGeometry(L, H - 0.15), meshMat);
    p.position.set((x0 + x1) / 2, (y0 + y1) / 2, 0.15 + (H - 0.15) / 2);
    p.rotation.set(Math.PI / 2, 0, Math.atan2(y1 - y0, x1 - x0));
    root.add(p);
    const pts = [];
    for (let s = 0; s <= L + 1e-6; s += 0.1) {
      const x = x0 + (x1 - x0) * s / L, y = y0 + (y1 - y0) * s / L;
      pts.push(new THREE.Vector3(x, y, 0.15), new THREE.Vector3(x, y, H));
    }
    for (let z = 0.15; z <= H + 1e-6; z += 0.1) pts.push(new THREE.Vector3(x0, y0, z), new THREE.Vector3(x1, y1, z));
    root.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(pts), gridMat));
  }
  const corners = [[-FX, -FY], [FX, -FY], [FX, FY], [-FX, FY]];
  for (let i = 0; i < 4; i++) {
    const [x0, y0] = corners[i], [x1, y1] = corners[(i + 1) % 4];
    const n = Math.max(1, Math.round(Math.hypot(x1 - x0, y1 - y0) / 1.3));
    for (let k = 0; k < n; k++) {
      const ax = x0 + (x1 - x0) * k / n, ay = y0 + (y1 - y0) * k / n, bx = x0 + (x1 - x0) * (k + 1) / n, by = y0 + (y1 - y0) * (k + 1) / n;
      const post = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, H), postMat);
      post.position.set(ax, ay, H / 2); root.add(post);
      const inGate = i === 0 && Math.max(ax, bx) > GATE[0] && Math.min(ax, bx) < GATE[1];
      if (!inGate) panelBetween(ax, ay, bx, by);
    }
  }

  const lamps = {};
  const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 1.5, 12), mat("#9aa1aa", 0.3, 0.9));
  pole.rotation.x = Math.PI / 2; pole.position.set(-FX + 0.15, -FY + 0.15, 0.75); root.add(pole);
  [["red", "#ef4444", 1.78], ["amber", "#f59e0b", 1.68], ["green", "#22c55e", 1.58]].forEach(([k, c, z]) => {
    const m = mat("#2b2f34", 0.4, 0.1, { emissive: "#000000" });
    const lamp = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.09, 24), m);
    lamp.rotation.x = Math.PI / 2; lamp.position.set(-FX + 0.15, -FY + 0.15, z); root.add(lamp);
    lamps[k] = { m, c };
  });
  function light(on) {
    for (const [k, l] of Object.entries(lamps)) {
      const lit = k === on;
      l.m.color.set(lit ? l.c : "#2b2f34");
      l.m.emissive.set(lit ? l.c : "#000000");
    }
  }
  let override = 0;

  // ------------------------------------------------------------------------------------------------ part extras
  // composite parts' extra boxes (the S4 tray's handle) and the sealant bead laid on a part (GET /api/bead)
  const handle = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.08), mat("#64748b", 0.4, 0.8));
  handle.visible = false; root.add(handle);
  const beadMat = new THREE.LineBasicMaterial({ color: "#f97316" });
  const beads = new THREE.Group(); root.add(beads);
  function partExtras(sim) {
    const tray = sim.parts && sim.parts.tray;
    if (!tray) { handle.visible = false; return; }
    const M = tray.pose.matrix, m = new THREE.Matrix4();
    m.set(...M[0], ...M[1], ...M[2], ...M[3]);
    handle.position.set(0, 0, 0.055).applyMatrix4(m);
    handle.quaternion.setFromRotationMatrix(m);
    handle.visible = true;
  }
  (async function beadTick() {
    try {
      if (io && io.dispense) {
        const b = await fetch("/api/bead").then((r) => r.json());
        beads.clear();
        for (const seg of b.segments_world || []) {
          if (seg.length < 2) continue;
          beads.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(seg.map((p) => new THREE.Vector3(p[0], p[1], p[2] + 0.004))), beadMat));
        }
      }
    } catch {}
    setTimeout(beadTick, 500);
  })();

  let io = null;
  (async function ioTick() {
    try { io = await fetch("/api/io").then((r) => r.json()); placeParked(io); } catch {}
    setTimeout(ioTick, 100);
  })();
  return {
    onSim(sim) {
      placeTools(sim, io);
      partExtras(sim);
      if (Date.now() > override) light(Object.values(sim.arms).some((a) => a.fault) ? "red" : "green");
    },
    // a supervisor drives the stack light while it runs: "red" | "amber" | "green" (held for 2 s per call)
    stackLight(on) { override = Date.now() + 2000; light(on); },
  };
}
