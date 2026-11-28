// Cell dressing and fitted tools for the two-arm-sim viewer (loaded by overlay.js). Visual only: nothing here reads
// or changes the physics. Tool parts are placed every frame from the simulator's state (/api/state tcp pose) and I/O
// (/api/io: slide travel, vacuum, dispensing), so what you see is what the simulation is doing.
//   tools    the suction cup (or, on arm B in s4_process, the dispensing nozzle) on its pneumatic slide between the
//            jaws; the cup's rim: grey off, amber vacuum on without a seal, green sealed; the nozzle tip glows when
//            dispensing
//   cell     an R-30iB-style controller cabinet with a teach pendant per arm, a guard fence with a gate, and a stack
//            light driven by the supervisor: green AUTO, amber waiting / recovering / paused, red suspended or faulted
const TCP_Z = 0.20, CUP_Z0 = 0.14, CUP_R = 0.02, CUP_HALF = 0.01, BODY_FACE = 0.12;

export function cell({ THREE, root }) {
  const mat = (color, rough = 0.5, metal = 0.6, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: rough, metalness: metal, ...extra });
  const along = (geo) => { geo.rotateX(Math.PI / 2); return geo; };          // three's cylinders run along y; tools along z

  // ------------------------------------------------------------------------------------------------ tools
  const tools = {};
  for (const arm of ["a", "b"]) {
    const g = new THREE.Group();
    g.matrixAutoUpdate = false;
    const rod = new THREE.Mesh(along(new THREE.CylinderGeometry(0.007, 0.007, 1, 16)), mat("#c9ced6", 0.25, 0.95));
    const cup = new THREE.Group();
    const body = new THREE.Mesh(along(new THREE.CylinderGeometry(CUP_R * 0.75, CUP_R, CUP_HALF * 2, 28)), mat("#1d1f22", 0.9, 0.0));
    const lipMat = mat("#5b6573", 0.6, 0.1, { emissive: "#000000" });
    const lip = new THREE.Mesh(new THREE.TorusGeometry(CUP_R, 0.0035, 10, 32), lipMat);
    lip.position.z = CUP_HALF;
    cup.add(body, lip);
    const nozzle = new THREE.Group();
    const cone = new THREE.Mesh(along(new THREE.CylinderGeometry(0.003, 0.012, 0.03, 20)), mat("#b8bec7", 0.3, 0.9));
    cone.position.z = 0.0;
    const tipMat = mat("#3a3f46", 0.4, 0.2, { emissive: "#000000" });
    const tip = new THREE.Mesh(new THREE.SphereGeometry(0.0045, 12, 10), tipMat);
    tip.position.z = 0.016;
    nozzle.add(cone, tip);
    g.add(rod, cup, nozzle);
    root.add(g);
    tools[arm] = { g, rod, cup, nozzle, lipMat, tipMat };
  }

  function placeTools(sim, io) {
    if (!sim || !io) return;
    const scene = io.scene || "default";
    for (const [arm, t] of Object.entries(tools)) {
      const a = sim.arms[arm], v = io.vacuum && io.vacuum[arm];
      if (!a || !v) continue;
      const M = a.tcp.world.matrix, m = new THREE.Matrix4();
      m.set(...M[0], ...M[1], ...M[2], ...M[3]);
      t.g.matrix.copy(m);
      const zc = CUP_Z0 + v.cup_travel_m - TCP_Z;                 // slide face centre, relative to the tcp, along z
      const rodTop = BODY_FACE - TCP_Z, rodEnd = zc - CUP_HALF;
      t.rod.scale.set(1, 1, Math.max(0.001, rodEnd - rodTop));
      t.rod.position.z = (rodTop + rodEnd) / 2;
      const isNozzle = scene === "s4_process" && arm === "b";
      t.nozzle.visible = isNozzle; t.cup.visible = !isNozzle;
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

  // ------------------------------------------------------------------------------------------------ cell
  function cabinet(x, y, yaw, name) {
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
    const tp = new THREE.Group();                                        // teach pendant on its hook
    const tpBody = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.26, 0.34), mat("#2a2d31", 0.6, 0.2));
    const tpScreen = new THREE.Mesh(new THREE.BoxGeometry(0.005, 0.19, 0.15), mat("#10161b", 0.3, 0.2, { emissive: "#0d2a36" }));
    tpScreen.position.set(0.036, 0, 0.06);
    tp.add(tpBody, tpScreen); tp.position.set(0.0, 0.34, 0.78); g.add(tp);
    root.add(g);
    return g;
  }
  cabinet(-2.15, 0.55, 0.0, "A");
  cabinet(2.15, -0.55, Math.PI, "B");

  const postMat = mat("#f5c221", 0.5, 0.3), meshMat = new THREE.MeshBasicMaterial({ color: "#9aa4b2", transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false });
  const gridMat = new THREE.LineBasicMaterial({ color: "#6b7280", transparent: true, opacity: 0.35 });
  const FX = 2.6, FY = 2.25, H = 1.8, GATE = [-0.2, 0.8];               // fence half-extents, height, gate on -y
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
  function post(x, y) {
    const p = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, H), postMat);
    p.position.set(x, y, H / 2); root.add(p);
  }
  const corners = [[-FX, -FY], [FX, -FY], [FX, FY], [-FX, FY]];
  for (let i = 0; i < 4; i++) {
    const [x0, y0] = corners[i], [x1, y1] = corners[(i + 1) % 4];
    const n = Math.max(1, Math.round(Math.hypot(x1 - x0, y1 - y0) / 1.3));
    for (let k = 0; k < n; k++) {
      const ax = x0 + (x1 - x0) * k / n, ay = y0 + (y1 - y0) * k / n, bx = x0 + (x1 - x0) * (k + 1) / n, by = y0 + (y1 - y0) * (k + 1) / n;
      post(ax, ay);
      const inGate = i === 0 && Math.max(ax, bx) > GATE[0] && Math.min(ax, bx) < GATE[1];
      if (!inGate) panelBetween(ax, ay, bx, by);
    }
  }

  // stack light
  const lamps = {};
  const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 1.5, 12), mat("#9aa1aa", 0.3, 0.9));
  pole.rotation.x = Math.PI / 2; pole.position.set(-FX + 0.15, -FY + 0.15, 0.75); root.add(pole);
  [["red", "#ef4444", 1.78], ["amber", "#f59e0b", 1.68], ["green", "#22c55e", 1.58]].forEach(([k, c, z]) => {
    const m = mat("#2b2f34", 0.4, 0.1, { emissive: "#000000", transparent: true, opacity: 0.95 });
    const lamp = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.09, 24), m);
    lamp.rotation.x = Math.PI / 2; lamp.position.set(-FX + 0.15, -FY + 0.15, z); root.add(lamp);
    lamps[k] = { m, c };
  });
  function stackLight(sup) {
    let on = "green";
    if (!sup) on = null;
    else if (sup.mode !== "AUTO" || Object.values(sup.fsm || {}).some((f) => f.state === "FAULT")) on = "red";
    else if (Object.values(sup.fsm || {}).some((f) => ["WAIT_PERMIT", "PAUSED", "RECOVERY"].includes(f.state))) on = "amber";
    for (const [k, l] of Object.entries(lamps)) {
      const lit = k === on;
      l.m.color.set(lit ? l.c : "#2b2f34");
      l.m.emissive.set(lit ? l.c : "#000000");
      l.m.emissiveIntensity = lit ? 0.9 : 0;
    }
  }

  let io = null;
  (async function ioTick() {
    try { io = await fetch("/api/io").then((r) => r.json()); } catch {}
    setTimeout(ioTick, 100);
  })();
  return { onSim: (sim) => placeTools(sim, io), onSup: stackLight };
}
