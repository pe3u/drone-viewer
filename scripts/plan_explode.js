// Plans a collision-free exploded view for the web viewer and writes it into web/app.js (const EXPLODE_PLAN).
// usage: node scripts/plan_explode.js [voxel m, default 0.012]
// PRI (env) lists parts that get first pick of the free paths; the default list leaves no part stuck.
//
// Reads the uncompressed HD model (artifact/raw/drone.glb), voxelises every part's surface at the assembled pose
// and plans each part's way out. A part goes straight along its explode vector if that is clear, otherwise one
// axis at a time, or sideways out through an access-panel bay first and then over its usual exploded spot (the
// exploded layout itself never changes). The fuselage shell and the wing / tail root fairings open like a clam:
// they are planned as a left and a right half that slide apart. Parts leave in waves ("slots"): a part waits for
// any part still in its way, and leaves before any part whose later path would cross where it stands.
//
// Only surfaces the motion runs into count as a clash: sliding along a face (a box off the floor, a wing off its
// joiner tube) does not. Pairs whose surfaces cross where they sit (a wing root sunk into the fuselage skin) are
// modelled overlapping and cannot part without passing through each other, so they are not checked.
const fs = require('fs'), path = require('path');
const ROOT = path.join(__dirname, '..');
const V = +(process.argv[2] || 0.012);
process.env.PRI = process.env.PRI || 'Payload_Computer,Satcom_Modem,Storage_Array,Wing_Structure_L,Tail_Equipment,Tail_Servos';
const SPLIT = ['Fuselage_Shell', 'Wing_Fairings', 'Tail_Fairings', 'Airframe_Structure'];
const HALF = { 1: 'Shell_Half_L', '-1': 'Shell_Half_R' };
const SPLIT_OPEN = 0.3;
const PRI = (process.env.PRI || '').split(',').reverse();     // parts to plan first (tried before everything else)
// exploded offsets (Blender axes) that differ from the model's: the pitot slides forward out of the wing, clear of the spar
const MOVE = { Pitot_Probe: [-0.16, 0, -0.08] };
const SKIP = ['Wiring_Harness'];          // fades out as the parts separate

// ------------------------------------------------------------------ glTF
const glb = fs.readFileSync(path.join(ROOT, 'artifact/raw/drone.glb'));
const jsonLen = glb.readUInt32LE(12);
const gl = JSON.parse(glb.slice(20, 20 + jsonLen));
const bin = glb.slice(20 + jsonLen + 8);
function accessor(i) {
  const a = gl.accessors[i], bv = gl.bufferViews[a.bufferView];
  const n = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4 }[a.type];
  const off = (bv.byteOffset || 0) + (a.byteOffset || 0);
  const T = { 5126: Float32Array, 5125: Uint32Array, 5123: Uint16Array, 5121: Uint8Array }[a.componentType];
  if (bv.byteStride && bv.byteStride !== n * T.BYTES_PER_ELEMENT) throw new Error('strided accessor');
  return new T(bin.buffer.slice(bin.byteOffset + off, bin.byteOffset + off + a.count * n * T.BYTES_PER_ELEMENT));
}
const mul = (a, b) => {
  const o = new Array(16).fill(0);
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) for (let k = 0; k < 4; k++) o[c * 4 + r] += a[k * 4 + r] * b[c * 4 + k];
  return o;
};
function local(n) {
  if (n.matrix) return n.matrix;
  const [x, y, z, w] = n.rotation || [0, 0, 0, 1], [sx, sy, sz] = n.scale || [1, 1, 1], [tx, ty, tz] = n.translation || [0, 0, 0];
  return [
    (1 - 2 * (y * y + z * z)) * sx, 2 * (x * y + z * w) * sx, 2 * (x * z - y * w) * sx, 0,
    2 * (x * y - z * w) * sy, (1 - 2 * (x * x + z * z)) * sy, 2 * (y * z + x * w) * sy, 0,
    2 * (x * z + y * w) * sz, 2 * (y * z - x * w) * sz, (1 - 2 * (x * x + y * y)) * sz, 0,
    tx, ty, tz, 1,
  ];
}
const world = [], parent = [];
(function walk(list, m, p) {
  for (const i of list) {
    world[i] = mul(m, local(gl.nodes[i]));
    parent[i] = p;
    walk(gl.nodes[i].children || [], world[i], i);
  }
})(gl.scenes[gl.scene || 0].nodes, [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], -1);

// parts: labelled nodes; their triangles are their own mesh plus unlabelled direct children's meshes
const parts = [];
gl.nodes.forEach((n, i) => {
  const x = n.extras;
  if (!x || !x.label) return;
  const own = [i, ...(n.children || []).filter((c) => !(gl.nodes[c].extras && gl.nodes[c].extras.label))].filter((k) => gl.nodes[k].mesh !== undefined);
  const e = MOVE[n.name] || x.explode || [0, 0, 0];
  const par = parent[i] >= 0 && gl.nodes[parent[i]].extras && gl.nodes[parent[i]].extras.label ? gl.nodes[parent[i]].name : null;
  parts.push({ name: n.name, order: x.order || 0, explode: [e[0], e[2], -e[1]], parent: par, nodes: own });
});
const byName = Object.fromEntries(parts.map((p) => [p.name, p]));

// ------------------------------------------------------------------ voxels
const K = (x, y, z) => (x + 1024) * 4194304 + (y + 1024) * 2048 + (z + 1024);
function voxelise(nodes, side) {
  const set = new Map(), list = [], nrm = [];
  for (const k of nodes) {
    const m = world[k];
    for (const pr of gl.meshes[gl.nodes[k].mesh].primitives) {
      const pos = accessor(pr.attributes.POSITION), idx = pr.indices !== undefined ? accessor(pr.indices) : null;
      const P = (i) => { const x = pos[i * 3], y = pos[i * 3 + 1], z = pos[i * 3 + 2]; return [m[0] * x + m[4] * y + m[8] * z + m[12], m[1] * x + m[5] * y + m[9] * z + m[13], m[2] * x + m[6] * y + m[10] * z + m[14]]; };
      const n = idx ? idx.length : pos.length / 3;
      for (let t = 0; t < n; t += 3) {
        const A = P(idx ? idx[t] : t), B = P(idx ? idx[t + 1] : t + 1), C = P(idx ? idx[t + 2] : t + 2);
        if (side && (A[2] + B[2] + C[2]) * side < 0) continue;
        const u = [B[0] - A[0], B[1] - A[1], B[2] - A[2]], w = [C[0] - A[0], C[1] - A[1], C[2] - A[2]];
        let N = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
        const l = Math.hypot(...N) || 1; N = N.map((c) => c / l);
        const L = Math.max(Math.hypot(...u), Math.hypot(...w), Math.hypot(B[0] - C[0], B[1] - C[1], B[2] - C[2]));
        const steps = Math.max(1, Math.ceil(L / (V * 0.5)));
        for (let a = 0; a <= steps; a++) for (let b = 0; a + b <= steps; b++) {
          const s = a / steps, r = b / steps;
          const x = Math.round((A[0] + u[0] * s + w[0] * r) / V), y = Math.round((A[1] + u[1] * s + w[1] * r) / V), z = Math.round((A[2] + u[2] * s + w[2] * r) / V);
          const key = K(x, y, z);
          if (!set.has(key)) { set.set(key, list.length / 3); list.push(x, y, z); nrm.push(...N); }
        }
      }
    }
  }
  const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
  for (let i = 0; i < list.length; i += 3) for (let c = 0; c < 3; c++) { lo[c] = Math.min(lo[c], list[i + c]); hi[c] = Math.max(hi[c], list[i + c]); }
  return { set, list: Int16Array.from(list), nrm: Float32Array.from(nrm), lo, hi };
}
const t0 = Date.now();
const movers = parts.filter((p) => !SKIP.includes(p.name) && !SPLIT.includes(p.name));
const halves = [1, -1].map((side) => ({ name: HALF[side], side, order: 3.5, explode: [0, 0, side * SPLIT_OPEN], parent: null, nodes: SPLIT.flatMap((n) => byName[n].nodes) }));
movers.push(...halves);
const vox = {};
for (const p of movers) vox[p.name] = voxelise(p.nodes, p.side);
console.log('voxels', Date.now() - t0, 'ms', Object.values(vox).reduce((a, v) => a + v.list.length / 3, 0));

// ------------------------------------------------------------------ clash tests
// interleaved by design: the servo pushrods run through the tail-cone ducts
const crossCache = { 'Tail_Equipment|Tail_Servos': true };
function embedded(a, b) {
  const key = a < b ? a + '|' + b : b + '|' + a;
  if (key in crossCache) return crossCache[key];
  const va = vox[a], vb = vox[b];
  for (let c = 0; c < 3; c++) if (va.hi[c] < vb.lo[c] || va.lo[c] > vb.hi[c]) return (crossCache[key] = false);
  const small = va.list.length <= vb.list.length, s = small ? va : vb, o = small ? vb : va;
  // stricter against the shell halves: blocks conformed to the hull meet it at an angle along their edges
  const shellPair = /^Shell_Half/.test(a) || /^Shell_Half/.test(b), lim = shellPair ? 40 : 12, cosMax = shellPair ? 0.3 : 0.5;
  let n = 0;
  for (let i = 0; i < s.list.length && n <= lim; i += 3) {
    const j = o.set.get(K(s.list[i], s.list[i + 1], s.list[i + 2]));
    if (j !== undefined && Math.abs(s.nrm[i] * o.nrm[j * 3] + s.nrm[i + 1] * o.nrm[j * 3 + 1] + s.nrm[i + 2] * o.nrm[j * 3 + 2]) < cosMax) n++;
  }
  return (crossCache[key] = n > lim);
}
function hits(a, da, b, db, dir) {
  const va = vox[a], vb = vox[b];
  const r = [Math.round((da[0] - db[0]) / V), Math.round((da[1] - db[1]) / V), Math.round((da[2] - db[2]) / V)];
  for (let c = 0; c < 3; c++) if (va.hi[c] + r[c] < vb.lo[c] || va.lo[c] + r[c] > vb.hi[c]) return false;
  if (Math.max(Math.abs(r[0]), Math.abs(r[1]), Math.abs(r[2])) <= 2) return false;     // still touching where it sat
  if (embedded(a, b)) return false;
  const small = va.list.length <= vb.list.length;
  const L = small ? va.list : vb.list, LN = small ? va.nrm : vb.nrm, o = small ? vb : va, sg = small ? 1 : -1;
  // only the stretch of the list that can overlap the other part's box
  let n = 0;
  for (let i = 0; i < L.length; i += 3) {
    const x = L[i] + sg * r[0], y = L[i + 1] + sg * r[1], z = L[i + 2] + sg * r[2];
    if (x < o.lo[0] || x > o.hi[0] || y < o.lo[1] || y > o.hi[1] || z < o.lo[2] || z > o.hi[2]) continue;
    const j = o.set.get(K(x, y, z));
    if (j === undefined) continue;
    const tn = Math.min(Math.abs(dir[0] * o.nrm[j * 3] + dir[1] * o.nrm[j * 3 + 1] + dir[2] * o.nrm[j * 3 + 2]),
      Math.abs(dir[0] * LN[i] + dir[1] * LN[i + 1] + dir[2] * LN[i + 2]));
    if (tn > 0.4 && ++n > 3) return true;
  }
  return false;
}
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const end = (route) => route[route.length - 1];
function sweepHits(a, route, b, db) {
  for (let i = 1; i < route.length; i++) {
    const s0 = route[i - 1], s1 = route[i], d = [s1[0] - s0[0], s1[1] - s0[1], s1[2] - s0[2]];
    const len = Math.hypot(...d), n = Math.max(1, Math.ceil(len / V)), dir = d.map((c) => c / (len || 1));
    for (let k = i === 1 ? 1 : 0; k <= n; k++) if (hits(a, [s0[0] + d[0] * k / n, s0[1] + d[1] * k / n, s0[2] + d[2] * k / n], b, db, dir)) return true;
  }
  return false;
}

// ------------------------------------------------------------------ routes and waves
const shellLo = Math.min(...halves.map((h) => vox[h.name].lo[2])) * V, shellHi = Math.max(...halves.map((h) => vox[h.name].hi[2])) * V;
function routesFor(p) {
  if (p.side) return [[[0, 0, 0], p.explode]];
  // the planned explode vector first; if its end spot is taken, a little further out, or a little to one side
  const ends = [p.explode, p.explode.map((c) => c * 1.35), p.explode.map((c) => c * 1.7),
    [p.explode[0], p.explode[1], p.explode[2] + 0.22], [p.explode[0], p.explode[1], p.explode[2] - 0.22],
    [p.explode[0], p.explode[1], p.explode[2] + 0.45], [p.explode[0], p.explode[1], p.explode[2] - 0.45]];
  return ends.flatMap((e) => routesTo(p, e));
}
function routesTo(p, e) {
  const out = [[[0, 0, 0], e]];
  for (const ord of [[1, 2, 0], [2, 1, 0], [0, 1, 2], [1, 0, 2], [2, 0, 1], [0, 2, 1]]) {
    const r = [[0, 0, 0]], w = [0, 0, 0];
    for (const a of ord) if (Math.abs(e[a]) > 1e-4) { w[a] = e[a]; r.push(w.slice()); }
    if (r.length > 2 && !out.some((q) => JSON.stringify(q) === JSON.stringify(r))) out.push(r);
  }
  const q = vox[p.name];
  for (const sz of [1, -1]) {
    const dz = sz * ((sz > 0 ? shellHi - q.lo[2] * V : q.hi[2] * V - shellLo) + 0.04);
    for (const lift of [0, 0.02, -0.02]) out.push([[0, 0, 0], [0, lift, 0], [0, lift, dz], [e[0], e[1], dz], e].filter((w, i, a) => i === 0 || JSON.stringify(w) !== JSON.stringify(a[i - 1])));
  }
  return out;
}
const plan = {}, why = {};
const parentOf = (p) => (p.parent ? byName[p.parent] : null);
const offset = (p) => { const par = parentOf(p); return par && plan[par.name] ? end(plan[par.name].route) : [0, 0, 0]; };
const at = (o) => (plan[o.name] ? end(plan[o.name].route) : offset(o));
const zero = (p) => Math.hypot(...p.explode) < 1e-6;
for (const p of movers) if (zero(p)) plan[p.name] = { route: [[0, 0, 0]], slot: -1 };
// order constraints: before.get(a) holds the parts a must have finished moving before they start
const before = new Map();
const edge = (a, b) => { if (!before.has(a)) before.set(a, new Set()); before.get(a).add(b); };
const reaches = (a, b, seen = new Set()) => a === b || [...(before.get(a) || [])].some((c) => !seen.has(c) && (seen.add(c), reaches(c, b, seen)));
let pending = movers.filter((p) => !plan[p.name]).sort((a, b) => (PRI.indexOf(b.name) - PRI.indexOf(a.name)) || Math.hypot(...b.explode) - Math.hypot(...a.explode)), progress = true;
while (pending.length && progress) {
  progress = false;
  for (const p of pending.slice()) {
    const par = parentOf(p);
    if (par && !plan[par.name]) continue;
    const base = offset(p);
    const others = movers.filter((o) => o !== p && o !== par && parentOf(o) !== p);
    let pick = null, edges = null;
    for (const r of routesFor(p)) {
      const route = r.map((w) => add(w, base)), E = [];
      let ok = true;
      for (const o of others) {
        const op = plan[o.name];
        if (!op || op.slot === -1) { if (sweepHits(p.name, route, o.name, op ? [0, 0, 0] : offset(o))) { ok = false; break; } continue; }
        const hitEnd = sweepHits(p.name, route, o.name, end(op.route)), hitStart = sweepHits(p.name, route, o.name, op.route[0]);
        const oCrossesP = sweepHits(o.name, op.route, p.name, end(route));
        if (!hitEnd && !hitStart) { if (oCrossesP) E.push([o.name, p.name]); }
        else if (!hitEnd) E.push([o.name, p.name]);
        else if (!hitStart && !oCrossesP) E.push([p.name, o.name]);
        else { ok = false; break; }
      }
      if (ok && E.every(([x, y]) => !reaches(y, x))) { pick = route; edges = E; break; }
    }
    if (!pick) {
      const r0 = routesFor(p)[0].map((w) => add(w, base));
      why[p.name] = others.filter((o) => sweepHits(p.name, r0, o.name, at(o))).map((o) => o.name + (plan[o.name] ? '*' : ''));
      if (process.env.WHY && p.name === process.env.WHY) for (const r of routesFor(p)) { const route = r.map((w) => add(w, base)); console.log(JSON.stringify(r), others.filter((o) => { const op = plan[o.name]; if (!op || op.slot === -1) return sweepHits(p.name, route, o.name, op ? [0,0,0] : offset(o)); return sweepHits(p.name, route, o.name, end(op.route)) && sweepHits(p.name, route, o.name, op.route[0]); }).map((o) => o.name).join(',')); }
      continue;
    }
    for (const [x, y] of edges) edge(x, y);
    if (par) edge(par.name, p.name);
    plan[p.name] = { route: pick, slot: 0 };
    pending.splice(pending.indexOf(p), 1);
    progress = true;
    break;          // start again from the top, so the parts listed first keep first pick
  }
}
// waves: longest chain of 'before' constraints ending at each part
const memo = {};
const layer = (n) => n in memo ? memo[n] : (memo[n] = Math.max(0, ...[...before.entries()].filter(([, s]) => s.has(n)).map(([a]) => layer(a) + 1)));
for (const k in plan) if (plan[k].slot !== -1) plan[k].slot = layer(k);
const stuck = pending.map((p) => p.name);
let maxSlot = 0;
for (const k in plan) maxSlot = Math.max(maxSlot, plan[k].slot);
for (const p of pending) { const b = offset(p); plan[p.name] = { route: [b, add(b, p.explode)], slot: maxSlot + 1, stuck: true }; }
const out = {};
for (const p of [...parts, ...halves]) {
  const pl = plan[p.name];
  if (!pl || pl.slot < 0) continue;
  const b = pl.route[0];
  out[p.name] = [pl.slot, ...pl.route.slice(1).map((w) => w.map((c, i) => +(c - b[i]).toFixed(3)))];
}
const src = path.join(ROOT, 'web/app.js'), app = fs.readFileSync(src, 'utf8');
if (!/const EXPLODE_PLAN = .*;\n/.test(app)) throw new Error('EXPLODE_PLAN line not found in web/app.js');
fs.writeFileSync(src, app.replace(/const EXPLODE_PLAN = .*;\n/, () => 'const EXPLODE_PLAN = ' + JSON.stringify(out) + ';\n'));
console.log('planned in', Date.now() - t0, 'ms; slots', Math.max(...Object.values(out).map((q) => q[0])) + 1);
console.log('embedded pairs:', Object.keys(crossCache).filter((k) => crossCache[k]).join(' '));
if (stuck.length) { console.log('STUCK (moved straight, last):'); for (const n of stuck) console.log(' ', n, '<-', (why[n] || []).join(', ')); }
for (const [n, [slot, ...r]] of Object.entries(out).sort((a, b) => a[1][0] - b[1][0])) console.log(slot, n, r.length > 1 ? 'route ' + JSON.stringify(r) : '');
