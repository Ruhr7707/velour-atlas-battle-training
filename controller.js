// Velour Atlas — original battle.training Armor controller (Season 3 ready).
// Design: drone spots, scout takes a flank and guards the sky, two MBTs fight
// concentrated: halt to fire (no move dispersion), diagonal-strafe during the
// long reload while keeping frontal armor toward the threat, focus one target.
// Navigation uses BFS distance fields precomputed in hello() over tiles the
// rules say a hull can enter (h.rules.terrainSpeed[class] > 0), so buildings
// (terrain class 8), water, rock and ruins are all routed around on nature,
// city and bridge maps alike. No network, no clock, integer orders only.

const FP = 65536, FULL = 4096;
let R = null, M = null, SIDE = 0, FIELDS = [], SPAWN = null, ESPAWN = null;
let mem = new Map();          // enemy id -> last seen state + velocity estimate
let unitState = new Map();    // own id -> {strafeDir, blockedUntil, role}
let centreIdx = -1, CLEAR = null;

const clamp = (v, a, b) => v < a ? a : v > b ? b : v;
const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angTo = (ax, ay, bx, by) => Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
function angDiff(a, b) { const d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
const tileOf = v => Math.floor(v / FP);

function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= M.width || ty >= M.height) return false;
  return (R.terrainSpeed[M.terrain[ty * M.width + tx]] ?? 0) > 0;
}
// BFS distance field (in tiles) from a target point, 4-connected so hulls
// never try to slip diagonally between two buildings touching at a corner.
function makeField(px, py) {
  const W = M.width, H = M.height, d = new Int32Array(W * H).fill(-1);
  let sx = clamp(tileOf(px), 0, W - 1), sy = clamp(tileOf(py), 0, H - 1);
  if (!passableTile(sx, sy)) {           // snap to nearest open tile
    let found = false;
    for (let r = 1; r < 12 && !found; r++)
      for (let dy = -r; dy <= r && !found; dy++)
        for (let dx = -r; dx <= r; dx++)
          if (passableTile(sx + dx, sy + dy)) { sx += dx; sy += dy; found = true; break; }
    if (!found) return d;
  }
  const q = new Int32Array(W * H); let qh = 0, qt = 0;
  d[sy * W + sx] = 0; q[qt++] = sy * W + sx;
  while (qh < qt) {
    const c = q[qh++], cx = c % W, cy = (c / W) | 0, cd = d[c] + 1;
    if (cx > 0 && d[c - 1] < 0 && passableTile(cx - 1, cy)) { d[c - 1] = cd; q[qt++] = c - 1; }
    if (cx < W - 1 && d[c + 1] < 0 && passableTile(cx + 1, cy)) { d[c + 1] = cd; q[qt++] = c + 1; }
    if (cy > 0 && d[c - W] < 0 && passableTile(cx, cy - 1)) { d[c - W] = cd; q[qt++] = c - W; }
    if (cy < H - 1 && d[c + W] < 0 && passableTile(cx, cy + 1)) { d[c + W] = cd; q[qt++] = c + W; }
  }
  return d;
}
// Walk downhill on a field a few tiles to get a smooth steering waypoint.
function waypoint(field, x, y, steps) {
  const W = M.width;
  let tx = clamp(tileOf(x), 0, W - 1), ty = clamp(tileOf(y), 0, M.height - 1);
  if (field[ty * W + tx] < 0) {          // off-field (e.g. pushed onto a ford edge): scan neighbours
    let best = 1e9;
    for (let dy = -2; dy <= 2; dy++) for (let dx = -2; dx <= 2; dx++) {
      const nx = tx + dx, ny = ty + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= M.height) continue;
      const v = field[ny * W + nx];
      if (v >= 0 && v < best) { best = v; }
    }
    if (best === 1e9) return null;
  }
  for (let s = 0; s < steps; s++) {
    const cur = field[ty * W + tx];
    if (cur <= 0) break;
    let bx = tx, by = ty, bv = cur * 4 - Math.min(CLEAR ? CLEAR[ty * W + tx] : 2, 3);
    const nb = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];
    for (const [dx, dy] of nb) {
      const nx = tx + dx, ny = ty + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= M.height) continue;
      const v = field[ny * W + nx];
      if (v < 0 || v > cur) continue;
      const score = v * 4 - Math.min(CLEAR ? CLEAR[ny * W + nx] : 2, 3);
      if (score >= bv) continue;
      if (dx && dy && (!passableTile(tx + dx, ty) || !passableTile(tx, ty + dy))) continue; // corner rule
      bv = score; bx = nx; by = ny;
    }
    if (bx === tx && by === ty) break;
    tx = bx; ty = by;
  }
  return [tx * FP + FP / 2, ty * FP + FP / 2];
}
// Is the direct-fire lane blocked by a building/ruin tile or a friendly hull?
function laneClear(u, tx, ty, friendlies) {
  const d = dist(u.x, u.y, tx, ty), steps = Math.max(1, Math.floor(d / (FP / 2)));
  for (let i = 2; i < steps - 1; i++) {
    const x = u.x + (tx - u.x) * i / steps, y = u.y + (ty - u.y) * i / steps;
    const gx = tileOf(x), gy = tileOf(y);
    if (gx < 0 || gy < 0 || gx >= M.width || gy >= M.height) return false;
    const cls = M.terrain[gy * M.width + gx];
    if (cls === 8 || cls === 6) return false;   // building / ruin wall
  }
  for (const f of friendlies) {
    if (f.id === u.id || !f.alive || f.kind === "drone") continue;
    const vx = tx - u.x, vy = ty - u.y, len2 = vx * vx + vy * vy || 1;
    const t = ((f.x - u.x) * vx + (f.y - u.y) * vy) / len2;
    if (t <= 0.05 || t >= 0.95) continue;
    const px = u.x + vx * t, py = u.y + vy * t;
    if (dist(f.x, f.y, px, py) < FP * 1.3) return false;  // friendly-fire lane
  }
  return true;
}
function steerToward(order, u, wantAng, throttle) {
  const spec = R.units[u.kind];
  const d = angDiff(u.heading, wantAng);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  order.throttle = Math.abs(d) > 700 ? Math.round(throttle * 0.25) : throttle;
  return d;
}
function driveTo(order, u, field, tx, ty, throttle) {
  const wp = field ? waypoint(field, u.x, u.y, 5) : null;
  const gx = wp ? wp[0] : tx, gy = wp ? wp[1] : ty;
  if (dist(u.x, u.y, tx, ty) < FP * 1.2) { order.throttle = 0; return true; }
  steerToward(order, u, angTo(u.x, u.y, gx, gy), throttle);
  return false;
}

// Pick a heading near the wanted one whose next two tiles are open ground,
// so combat strafing does not grind hulls into buildings.
function safeAngle(u, want) {
  for (const off of [0, 300, -300, 600, -600, 950, -950]) {
    const a = (want + off) & (FULL - 1), rad = a / FULL * 2 * Math.PI;
    const x1 = u.x + Math.cos(rad) * FP * 1.6, y1 = u.y + Math.sin(rad) * FP * 1.6;
    const x2 = u.x + Math.cos(rad) * FP * 2.6, y2 = u.y + Math.sin(rad) * FP * 2.6;
    if (passableTile(tileOf(x1), tileOf(y1)) && passableTile(tileOf(x2), tileOf(y2))) return a;
  }
  return want;
}
const KIND_VALUE = { missile: 55, artillery: 48, mbt: 42, apc: 30, engineer: 26, scout: 20, drone: 14 };

globalThis.controller = {
  draft(h) {
    const d = h.draft; if (!d) return undefined;
    const pick = ["mbt", "mbt", "scout", "drone"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    R = h.rules; M = h.map; SIDE = h.side;
    mem = new Map(); unitState = new Map();
    SPAWN = h.map.spawns[SIDE]; ESPAWN = h.map.spawns[1 - SIDE];
    FIELDS = (h.objectives || []).map(o => makeField(o.x, o.y));
    FIELDS.push(makeField(ESPAWN[0] * FP + FP / 2, ESPAWN[1] * FP + FP / 2)); // enemy spawn
    FIELDS.push(makeField(SPAWN[0] * FP + FP / 2, SPAWN[1] * FP + FP / 2));   // own spawn
    // clearance: distance (tiles, capped) from the nearest impassable tile,
    // so city routes prefer street centres over hugging building corners
    CLEAR = new Int32Array(M.width * M.height).fill(9);
    { const q = []; for (let i = 0; i < M.width * M.height; i++)
        if (!passableTile(i % M.width, (i / M.width) | 0)) { CLEAR[i] = 0; q.push(i); }
      for (let h = 0; h < q.length; h++) { const c = q[h], cx = c % M.width, cy = (c / M.width) | 0;
        for (const [dx, dy] of [[1,0],[-1,0],[0,1],[0,-1]]) { const nx = cx+dx, ny = cy+dy;
          if (nx<0||ny<0||nx>=M.width||ny>=M.height) continue; const n = ny*M.width+nx;
          if (CLEAR[n] > CLEAR[c] + 1 && CLEAR[c] < 4) { CLEAR[n] = CLEAR[c] + 1; q.push(n); } } } }
    centreIdx = -1; let best = 1e18;
    (h.objectives || []).forEach((o, i) => {
      const dd = dist(o.x, o.y, M.width * FP / 2, M.height * FP / 2);
      if (dd < best) { best = dd; centreIdx = i; }
    });
    if (best > FP * 14) centreIdx = -1;
  },

  tick(o) {
    const orders = [];
    if (!o.canMove) return { units: [] };   // startup window: orders would be refused
    try {
      // --- contact memory with velocity estimates ---
      for (const c of o.contacts) {
        const prev = mem.get(c.id);
        let vx = 0, vy = 0;
        if (prev && o.tick > prev.tick) {
          const dt = o.tick - prev.tick;
          vx = (c.x - prev.x) / dt; vy = (c.y - prev.y) / dt;
          if (prev.vx) { vx = vx * 0.6 + prev.vx * 0.4; vy = vy * 0.6 + prev.vy * 0.4; }
        }
        mem.set(c.id, { ...c, vx, vy, tick: o.tick });
      }
      for (const [id, m] of mem) if (o.tick - m.tick > 500) mem.delete(id);

      const mine = o.units.filter(u => u.alive);
      const ground = mine.filter(u => u.kind !== "drone");
      const cx = mine.reduce((s, u) => s + u.x, 0) / Math.max(1, mine.length);
      const cy = mine.reduce((s, u) => s + u.y, 0) / Math.max(1, mine.length);
      const centreOpen = !R.centreOpensAt || o.tick >= R.centreOpensAt - 120;
      const myScore = o.score[SIDE], foeScore = o.score[1 - SIDE];
      const late = o.tick > (R.maxTicks || 4800) - 1100;

      // shared focus target: valuable, wounded, near the squad
      let focus = null, focusScore = -1e9;
      for (const c of o.contacts) {
        if (c.kind === "drone") continue;
        const s = (KIND_VALUE[c.kind] || 20) + (1 - c.hpFrac / FP) * 70 - dist(cx, cy, c.x, c.y) / FP * 0.8;
        if (s > focusScore) { focusScore = s; focus = c; }
      }
      const anyContact = o.contacts.some(c => c.kind !== "drone");

      // objective assignment: scout -> best flank, heavies concentrate on the
      // most valuable reachable point we do not already hold alone.
      const objVal = (ob, i, x, y) => {
        let w = ob.weight;
        if (i === centreIdx && !centreOpen) w *= 0.15;
        if (ob.owner === SIDE && ob.state === "held") w *= 0.25;
        if (ob.owner === 1 - SIDE) w *= 1.5;
        return w / (6 + dist(x, y, ob.x, ob.y) / FP);
      };
      let heavyObj = -1, hv = -1;
      (o.objectives || []).forEach((ob, i) => { const v = objVal(ob, i, cx, cy); if (v > hv) { hv = v; heavyObj = i; } });

      for (const u of mine) {
        const spec = R.units[u.kind], gun = spec.gun || {};
        const order = { id: u.id, throttle: 0, steer: 0 };
        let st = unitState.get(u.id);
        if (!st) { st = { strafe: (u.id % 2 ? 1 : -1), flipAt: 0, backUntil: 0 }; unitState.set(u.id, st); }
        if (u.blocked && o.tick >= st.backUntil) st.backUntil = o.tick + 14;

        // nearest threats / target for this hull
        let near = null, nearD = 1e18, nearAA = null, nearAAD = 1e18;
        for (const c of o.contacts) {
          const d = dist(u.x, u.y, c.x, c.y);
          if (c.kind !== "drone" && d < nearD) { nearD = d; near = c; }
          if ((c.kind === "scout" || c.kind === "apc" || c.kind === "engineer") && d < nearAAD) { nearAAD = d; nearAA = c; }
        }
        // target: focus if in reach, else nearest shootable (drone only for AA guns)
        let tgt = null;
        const canHit = c => c && (c.kind !== "drone" || gun.antiAir || !R.urban);
        if (canHit(focus) && dist(u.x, u.y, focus.x, focus.y) <= (gun.maxRange || 0) * 1.25) tgt = focus;
        else {
          let bd = 1e18;
          for (const c of o.contacts) {
            if (!canHit(c)) continue;
            const d = dist(u.x, u.y, c.x, c.y);
            const prio = d - (KIND_VALUE[c.kind] || 20) * FP * 0.15 - (1 - c.hpFrac / FP) * FP * 8;
            if (prio < bd) { bd = prio; tgt = c; }
          }
        }
        const tgtD = tgt ? dist(u.x, u.y, tgt.x, tgt.y) : 1e18;
        const tm = tgt ? mem.get(tgt.id) : null;
        // led aim point
        let aimX = tgt ? tgt.x : 0, aimY = tgt ? tgt.y : 0;
        if (tgt && tm && gun.shellSpeed) {
          const tof = tgtD / gun.shellSpeed;
          aimX = Math.round(tgt.x + (tm.vx || 0) * tof);
          aimY = Math.round(tgt.y + (tm.vy || 0) * tof);
        }

        // artillery warning: sprint out of the splash
        let danger = null;
        for (const inc of o.incoming || []) if (dist(u.x, u.y, inc.x, inc.y) < FP * 4.5) danger = inc;

        const hpFrac = u.hp / Math.max(1, u.maxHp);
        const wantRange = u.kind === "mbt"
          ? (tgt && (tgt.kind === "missile" || tgt.kind === "artillery") ? FP * 15 : FP * 21)
          : u.kind === "scout" ? FP * 17 : u.kind === "missile" ? FP * 32 : FP * 18;

        if (u.ammo === 0) st.resupply = true;
        if (st.resupply && u.ammo >= 8) st.resupply = false;
        if (!o.canMove) { /* startup: hold */ }
        else if (st.resupply && u.kind !== "drone" && !(near && nearD < FP * 9)) {
          // main gun dry (MBTs carry finite rounds in Season 3): fall back to
          // spawn and park until resupplied instead of sitting useless
          driveTo(order, u, FIELDS[FIELDS.length - 1], SPAWN[0] * FP + FP / 2, SPAWN[1] * FP + FP / 2, FP);
        }
        else if (st.backUntil > o.tick && u.kind !== "drone") {
          order.throttle = -FP; order.steer = st.strafe * FP;
        } else if (danger && u.kind !== "drone") {
          steerToward(order, u, safeAngle(u, angTo(danger.x, danger.y, u.x, u.y) + st.strafe * 500), FP);
        } else if (u.kind === "drone") {
          // spot ahead of the heavies toward the enemy / heavy objective,
          // stay out of AA reach, fall back when hurt
          let gx, gy;
          if (hpFrac < 0.45) { gx = SPAWN[0] * FP; gy = SPAWN[1] * FP; }
          else if (heavyObj >= 0) {
            const ob = o.objectives[heavyObj];
            gx = ob.x + (ESPAWN[0] * FP - ob.x) * 0.22; gy = ob.y + (ESPAWN[1] * FP - ob.y) * 0.22;
          } else { gx = ESPAWN[0] * FP; gy = ESPAWN[1] * FP; }
          if (nearAA && nearAAD < FP * 21) { gx = u.x * 2 - nearAA.x; gy = u.y * 2 - nearAA.y; }
          if (dist(u.x, u.y, gx, gy) > FP * 3) steerToward(order, u, angTo(u.x, u.y, gx, gy), FP);
          else { order.throttle = Math.round(FP * 0.25); order.steer = st.strafe * Math.round(FP * 0.4); }
        } else if (tgt && tgtD <= (gun.maxRange || FP * 30) * 1.15 && u.kind !== "artillery") {
          // ---- combat movement ----
          const toTgt = angTo(u.x, u.y, tgt.x, tgt.y);
          const readySoon = u.reload <= 7;
          if (u.kind === "scout" && tgt.kind === "mbt" && tgtD < FP * 24) {
            // scout does not duel MBTs: break away toward its objective side
            steerToward(order, u, safeAngle(u, toTgt + FULL / 2 + st.strafe * 400), FP);
          } else if (tgtD <= (gun.maxRange || 0) && !laneClear(u, aimX, aimY, mine) && u.kind === "mbt") {
            // no firing lane (building/ruin between): close for line of sight
            // instead of strafing in place under missile/artillery fire
            steerToward(order, u, safeAngle(u, toTgt), FP);
          } else if (readySoon && tgtD <= (gun.maxRange || 0) && laneClear(u, aimX, aimY, mine)) {
            // halt and face the target: zero move dispersion, frontal armor
            order.throttle = 0;
            steerToward(order, u, toTgt, 0);
          } else {
            if (o.tick >= st.flipAt) { st.strafe = -st.strafe; st.flipAt = o.tick + 55 + (u.id * 13) % 30; }
            if (tgtD > wantRange + FP * 2) {
              // close in, slightly diagonal so the lane keeps shifting
              steerToward(order, u, safeAngle(u, toTgt + st.strafe * 260), FP);
            } else if (tgtD < wantRange - FP * 4 && hpFrac < 0.55) {
              order.throttle = -FP;                       // reverse, front to enemy
              steerToward(order, u, toTgt, -FP);
            } else {
              // diagonal strafe at ~50 degrees: still inside the frontal arc
              steerToward(order, u, safeAngle(u, toTgt + st.strafe * 570), FP);
            }
          }
        } else {
          // ---- strategic movement ----
          let field = null, gx = ESPAWN[0] * FP, gy = ESPAWN[1] * FP;
          const ammoOut = u.ammo === 0;
          if (ammoOut) { field = FIELDS[FIELDS.length - 1]; gx = SPAWN[0] * FP; gy = SPAWN[1] * FP; }
          else if (u.kind === "scout") {
            let bi = -1, bv = -1;
            (o.objectives || []).forEach((ob, i) => {
              if (i === centreIdx && !centreOpen) return;
              let v = objVal(ob, i, u.x, u.y);
              if (i === heavyObj) v *= 0.55;              // scout takes the other flank
              if (v > bv) { bv = v; bi = i; }
            });
            if (bi >= 0) { field = FIELDS[bi]; gx = o.objectives[bi].x; gy = o.objectives[bi].y; }
          } else if (heavyObj >= 0 && !(late && myScore > foeScore && o.objectives[heavyObj].owner === SIDE)) {
            field = FIELDS[heavyObj]; gx = o.objectives[heavyObj].x; gy = o.objectives[heavyObj].y;
          }
          // if objectives are ours and a fresh memory exists, hunt it (not when protecting a late lead)
          let fresh = null;
          for (const m of mem.values()) if (m.kind !== "drone" && o.tick - m.tick < 260) { fresh = m; break; }
          const allHeld = (o.objectives || []).every(ob => ob.owner === SIDE);
          if (fresh && (allHeld || (late && myScore < foeScore)) && u.kind === "mbt" && !anyContact) {
            gx = fresh.x; gy = fresh.y; field = null;
            // route via nearest objective field if the straight line crosses walls
            if (!laneClear(u, gx, gy, [])) { field = FIELDS[FIELDS.length - 2]; }
          }
          const arrived = driveTo(order, u, field, gx, gy, FP);
          if (arrived && u.kind === "mbt") {
            // on point: face the likely approach (enemy spawn)
            steerToward(order, u, angTo(u.x, u.y, ESPAWN[0] * FP, ESPAWN[1] * FP), 0);
          }
        }

        // ---- weapons ----
        if (tgt && gun.mode === "direct") {
          order.aimAt = [aimX, aimY];
          const aimed = Math.abs(angDiff(u.turret, angTo(u.x, u.y, aimX, aimY))) <= (gun.aimTolerance || 100) * 0.75;
          const slowEnough = Math.abs(u.speed) < (spec.maxSpeed || FP) * 0.22 || tgtD < FP * 9;
          if (u.reload === 0 && u.ammo !== 0 && aimed && tgtD <= gun.maxRange && slowEnough &&
              laneClear(u, aimX, aimY, mine)) order.fire = true;
        } else if (tgt && gun.mode === "lock") {
          order.target = tgt.id;
          if (u.reload === 0 && tgtD >= (gun.minRange || 0) && tgtD <= gun.maxRange &&
              (u.lockTicks || 0) >= (gun.lockTicks || 40)) order.fire = true;
        } else if (gun.mode === "indirect") {
          const c = focus || tgt;
          if (c && u.reload === 0) {
            const d = dist(u.x, u.y, c.x, c.y);
            if (d >= gun.minRange && d <= gun.maxRange) order.fire = [c.x, c.y];
          }
        }
        if (spec.secondary && gun.mode !== "direct" && u.reload2 === 0 && near && nearD <= spec.secondary.maxRange && !order.fire) order.fire = true;
        orders.push(order);
      }
    } catch (e) {
      // never throw a tick away entirely
      if (!orders.length) for (const u of o.units) if (u.alive) orders.push({ id: u.id, throttle: 0, steer: 0 });
    }
    return { units: orders };
  },
};
