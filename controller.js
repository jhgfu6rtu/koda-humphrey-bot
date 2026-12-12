// battle.training — koda-humphrey Armor controller, Season 2 "Drafted" (s2.0.0)
//
// v3: pathfinding. v2 lost cup sets 0-52044 / 0-8379 because rock ridges sit
// between spawn and the objectives and the greedy 1.6-tile steerTo fan rams
// the wall forever (replay analysis: units froze 8-13 tiles from the point
// for 3000+ ticks, blocked 1300-1800 ticks/unit, while the enemy APCs parked
// on the points). hello() now BFS-builds one distance field per objective
// (+ spawn) over passable tiles; long-range movement follows the field's
// gradient through the gaps instead of the straight line. Also fixes v2's
// dead `d < lo` branch (the back-off was unreachable, so units inside the
// combat band sent NO movement order and froze) and stops MBTs wasting all
// their fire on drones (317 fires / 4 hits in one set) — drones stay top
// priority only for scouts and missiles.
const FP = 65536, FULL = 4096;
const TAU = Math.PI * 2;

let R, MAP, SIDE, SPAWN, OBJS = [];
let FIELDS = [];      // FIELDS[i]: Int16Array distance-to-objective-i per tile, -1 = unreachable
let SPAWN_FIELD = null;
const MEM = new Map(); // enemy id -> {kind,x,y,hd,sp,tick,hp}
const UNSTICK = {};    // unit id -> tick until which we reverse out

function dTiles(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay) / FP; }
function angTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / TAU) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function terrainAt(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= MAP.width || ty >= MAP.height) return -1;
  return MAP.terrain[ty * MAP.width + tx];
}
function passablePt(x, y) {
  const t = terrainAt(Math.floor(x / FP), Math.floor(y / FP));
  return t >= 0 && (R.terrainSpeed[t] ?? 0) > 0;
}
// Steer the hull towards (gx,gy), fanning out around obstacles. Sets order.steer/throttle.
function steerTo(o, u, gx, gy, frac) {
  const spec = R.units[u.kind];
  const want = angTo(u.x, u.y, gx, gy);
  const offs = [0, 341, -341, 683, -683, 1024, -1024, 2048];
  let chosen = want;
  for (const off of offs) {
    const a = (want + off) & (FULL - 1);
    const rad = (a / FULL) * TAU;
    if (passablePt(u.x + Math.cos(rad) * FP * 1.6, u.y + Math.sin(rad) * FP * 1.6)) { chosen = a; break; }
  }
  const d = angDiff(u.heading, chosen);
  o.steer = Math.round(clamp(d / spec.turnRate, -1, 1) * FP);
  o.throttle = Math.abs(d) > 512 ? Math.round(FP * 0.25) : Math.round(FP * frac);
  return o;
}
function reverseOut(o, u) {
  o.throttle = -FP;
  o.steer = FP;
  return o;
}
// --- BFS distance fields (built once in hello) ---
// A tile is open to a hull when R.terrainSpeed[class] > 0 (controller API).
// 8-neighbour BFS, no corner-cutting through two closed orthogonals — the
// same rule the engine's gridPath uses. A distance field has no local minima:
// every non-goal tile has a neighbour with a strictly smaller distance.
function buildField(gx, gy) {
  const W = MAP.width, H = MAP.height, N = W * H;
  const dist = new Int16Array(N).fill(-1);
  const pass = new Uint8Array(N);
  for (let i = 0; i < N; i++) pass[i] = (R.terrainSpeed[MAP.terrain[i]] ?? 0) > 0 ? 1 : 0;
  const goal = gy * W + gx;
  if (!pass[goal]) return dist; // objective on a closed tile: field stays empty
  const q = new Int32Array(N);
  let qh = 0, qt = 0;
  dist[goal] = 0; q[qt++] = goal;
  while (qh < qt) {
    const i = q[qh++], x = i % W, y = (i - x) / W, d = dist[i] + 1;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const j = ny * W + nx;
      if (dist[j] !== -1 || !pass[j]) continue;
      if (dx && dy && (!pass[y * W + nx] || !pass[ny * W + x])) continue;
      dist[j] = d; q[qt++] = j;
    }
  }
  return dist;
}
// Next waypoint tile centre (FP coords) on the field's gradient from the
// unit's tile, or null when already at the goal / unreachable.
function fieldStep(u, field, gx, gy) {
  if (!field) return null;
  const W = MAP.width, H = MAP.height;
  const ux = Math.floor(u.x / FP), uy = Math.floor(u.y / FP);
  if (ux < 0 || uy < 0 || ux >= W || uy >= H) return null;
  const cur = field[uy * W + ux];
  if (cur <= 0) return null; // on the goal (0) or off-field (-1)
  let best = null, bestD = cur, bestE = Infinity;
  for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
    if (!dx && !dy) continue;
    const nx = ux + dx, ny = uy + dy;
    if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
    const d = field[ny * W + nx];
    if (d < 0 || d > bestD) continue; // only strictly-better, or equal with a better tie-break
    if (dx && dy) {
      const a = field[uy * W + nx], b = field[ny * W + ux];
      if (a < 0 || b < 0) continue; // no corner-cutting
    }
    const e = (nx - gx) * (nx - gx) + (ny - gy) * (ny - gy);
    if (d < bestD || e < bestE) { bestD = d; bestE = e; best = [nx, ny]; }
  }
  return best ? [(best[0] + 0.5) * FP, (best[1] + 0.5) * FP] : null;
}
// Long-range movement: follow the distance field to the goal; steer straight
// at the goal once close, fall back to straight steering if no field/step.
function goTo(o, u, field, gx, gy, frac) {
  if (dTiles(u.x, u.y, gx, gy) <= 3) return steerTo(o, u, gx, gy, frac);
  const step = fieldStep(u, field, Math.floor(gx / FP), Math.floor(gy / FP));
  if (step) return steerTo(o, u, step[0], step[1], frac);
  return steerTo(o, u, gx, gy, frac);
}
// Lead a moving contact: shell flight time = dist / shellSpeed.
function leadXY(u, c, shellSpeed) {
  const dist = Math.hypot(c.x - u.x, c.y - u.y);
  const t = dist / Math.max(1, shellSpeed);
  const rad = (c.heading / FULL) * TAU;
  return [Math.round(c.x + Math.cos(rad) * c.speed * t), Math.round(c.y + Math.sin(rad) * c.speed * t)];
}
const KIND_VAL = { drone: 100, artillery: 95, missile: 90, mbt: 70, apc: 55, engineer: 55, scout: 50 };
function pickTarget(u, contacts) {
  let best = null, bestScore = -1;
  for (const c of contacts) {
    const d = dTiles(u.x, u.y, c.x, c.y);
    // MBTs: drones are nearly unhittable at gun range (1.3% hits in the
    // switchyard set) and killing one wins no points — shoot the hulls that
    // hold the objectives instead. Scouts keep drones top priority (they
    // actually kill them); missiles lock on anything.
    let v = KIND_VAL[c.kind] ?? 50;
    if (u.kind === "mbt" && c.kind === "drone") v = 15;
    const s = v * (2 - c.hpFrac / FP) / (1 + d / 25);
    if (s > bestScore) { bestScore = s; best = c; }
  }
  return best;
}
function bestObjective(u, skipHeld) {
  let best = null, bestScore = -1;
  for (const o of OBJS) {
    if (skipHeld && o.owner === SIDE && o.state === "held") continue;
    const s = o.weight / (1 + dTiles(u.x, u.y, o.x, o.y));
    if (s > bestScore) { bestScore = s; best = o; }
  }
  return best;
}
// an unheld objective near (x,y): driving into it contests the point (nobody scores
// while both sides are inside), which is how you stop a parked holder.
function objNear(x, y, maxD) {
  for (const ob of OBJS) {
    if (ob.owner === SIDE && ob.state === "held") continue;
    if (dTiles(x, y, ob.x, ob.y) <= maxD) return ob;
  }
  return null;
}
function nearestMemory(u, maxAge) {
  let best = null, bd = Infinity;
  for (const m of MEM.values()) {
    if (LAST_TICK - m.tick > maxAge) continue;
    const d = dTiles(u.x, u.y, m.x, m.y);
    if (d < bd) { bd = d; best = m; }
  }
  return best ? { m: best, d: bd } : null;
}
let LAST_TICK = 0;

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    // APC only pays when there is a genuinely heavy point to double: on 1,1,1
    // maps it trades a whole MBT for +1/tick and loses every fight. The river is
    // never a real barrier in s2 (plenty of fords/bridges on every seed), so no
    // missile comp: the brawl squad is the default everywhere else.
    const objs = h.objectives || [];
    let maxW = 0;
    for (const o of objs) if (o.weight > maxW) maxW = o.weight;
    let pick;
    if (objs.length >= 3 && maxW >= 2) pick = ["mbt", "apc", "scout", "drone"];
    else pick = ["mbt", "mbt", "scout", "drone"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    OBJS = (h.objectives || []).map(o => ({ x: o.x, y: o.y, weight: o.weight }));
    const s = h.map.spawns[SIDE];
    SPAWN = [(s[0] + 0.5) * FP, (s[1] + 0.5) * FP];
    MEM.clear();
    // Distance fields: one BFS per objective (+ spawn) over passable tiles.
    FIELDS = OBJS.map(o => buildField(Math.floor(o.x / FP), Math.floor(o.y / FP)));
    OBJS.forEach((o, i) => { o.field = FIELDS[i]; });
    SPAWN_FIELD = buildField(s[0], s[1]);
  },

  tick(o) {
    LAST_TICK = o.tick;
    // refresh contact memory
    for (const c of o.contacts) {
      MEM.set(c.id, { kind: c.kind, x: c.x, y: c.y, hd: c.heading, sp: c.speed, tick: o.tick, hp: c.hpFrac });
    }
    if (MEM.size > 12) { // prune oldest
      let oldest = null, ot = Infinity;
      for (const [id, m] of MEM) if (m.tick < ot) { ot = m.tick; oldest = id; }
      if (oldest !== null) MEM.delete(oldest);
    }
    for (const [id, m] of MEM) if (o.tick - m.tick > 400) MEM.delete(id);

    const orders = [];
    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = R.units[u.kind];
      const order = { id: u.id };
      const target = pickTarget(u, o.contacts);
      const seenByMe = target && target.seenBy.includes(u.id);
      // Movement ignores a distant drone: the hunter's drone hovers at a 25-tile
      // standoff, permanently visible, and chasing it pins the whole squad in
      // combat mode so nobody ever caps an objective (several 0-point losses).
      // We still shoot at it when it is in range (weapons below use `target`).
      const moveTarget = target && target.kind === "drone" && u.kind !== "missile"
        && dTiles(u.x, u.y, target.x, target.y) > 22 ? null : target;

      // --- movement by kind ---
      if (o.canMove) {
        if (UNSTICK[u.id] && o.tick < UNSTICK[u.id]) {
          reverseOut(order, u);
        } else if (u.blocked) {
          UNSTICK[u.id] = o.tick + 12;
          reverseOut(order, u);
        } else if (o.tick < 600 && (u.kind === "scout" || u.kind === "drone" || u.kind === "apc")) {
          // OPENING DISCIPLINE: the hunter's missile one-shots scouts (tick ~170),
          // drones and APCs in the first seconds — its drone spots at a 25-tile
          // standoff and the lock takes 2 s. Let the MBTs (160 hp, can take hits)
          // advance first; the soft units stay with them until the drone threat is
          // known. The drone stays near spawn, scout/APC stay with the MBTs.
          if (u.kind === "drone") {
            if (dTiles(u.x, u.y, SPAWN[0], SPAWN[1]) > 5) steerTo(order, u, SPAWN[0], SPAWN[1], 0.8);
          } else {
            let mbt = null, md = Infinity;
            for (const f of o.units) if (f.alive && f.kind === "mbt") { const d = dTiles(u.x, u.y, f.x, f.y); if (d < md) { md = d; mbt = f; } }
            if (mbt && md > 6) steerTo(order, u, mbt.x, mbt.y, 0.9);
          }
        } else if (u.kind === "drone") {
          // escort the lead MBT from 8 tiles behind it: our 36-tile sensor still
          // covers the front, and their drone must come into MBT gun range (30)
          // to spot us. Flee anything close (a missile one-shots a drone).
          const nm = nearestMemory(u, 400);
          if (nm && nm.d < 22) {
            const a = angTo(nm.m.x, nm.m.y, u.x, u.y);
            const rad = (a / FULL) * TAU;
            steerTo(order, u, u.x + Math.cos(rad) * FP * 10, u.y + Math.sin(rad) * FP * 10, 1);
          } else {
            let lead = null, ld = -1;
            for (const f of o.units) {
              if (f.alive && f.kind === "mbt") {
                const d = dTiles(SPAWN[0], SPAWN[1], f.x, f.y);
                if (d > ld) { ld = d; lead = f; }
              }
            }
            let gx, gy;
            if (lead) {
              const a = angTo(lead.x, lead.y, SPAWN[0], SPAWN[1]);
              const rad = (a / FULL) * TAU;
              gx = lead.x + Math.cos(rad) * FP * 8; gy = lead.y + Math.sin(rad) * FP * 8;
            } else {
              const obj = bestObjective(u, false);
              gx = obj ? SPAWN[0] + (obj.x - SPAWN[0]) * 0.25 : SPAWN[0];
              gy = obj ? SPAWN[1] + (obj.y - SPAWN[1]) * 0.25 : SPAWN[1];
            }
            if (dTiles(u.x, u.y, gx, gy) > 3) steerTo(order, u, gx, gy, 0.8);
          }
        } else if (u.kind === "missile") {
          if (u.ammo === 0) {
            // resupply at spawn: park within 3 tiles, stationary
            if (dTiles(u.x, u.y, SPAWN[0], SPAWN[1]) > 2) goTo(order, u, SPAWN_FIELD, SPAWN[0], SPAWN[1], 1);
          } else if (target) {
            const d = dTiles(u.x, u.y, target.x, target.y);
            if (d < 22) { // back off: keep the lock at range
              const a = angTo(target.x, target.y, u.x, u.y);
              const rad = (a / FULL) * TAU;
              steerTo(order, u, u.x + Math.cos(rad) * FP * 8, u.y + Math.sin(rad) * FP * 8, 0.8);
            } else if (d > 34) {
              steerTo(order, u, target.x, target.y, 0.8);
            }
          } else {
            const nm = nearestMemory(u, 400);
            const obj = bestObjective(u, true);
            if (nm) steerTo(order, u, nm.m.x, nm.m.y, 0.6);
            else if (obj) goTo(order, u, obj.field, obj.x, obj.y, 0.6);
          }
        } else if (u.kind === "scout" && !moveTarget) {
          // cap the NEAREST unheld objective: stay near our MBTs early instead of
          // running deep alone (a lone scout is a one-shot missile kill).
          let near = null, nd = Infinity;
          for (const ob of OBJS) {
            if (ob.owner === SIDE && ob.state === "held") continue;
            const d = dTiles(u.x, u.y, ob.x, ob.y);
            if (d < nd) { nd = d; near = ob; }
          }
          if (near) goTo(order, u, near.field, near.x, near.y, 0.9);
        } else if (u.kind === "apc") {
          // park on the heaviest objective and hold it
          let heavy = null;
          for (const ob of OBJS) if (!heavy || ob.weight > heavy.weight) heavy = ob;
          if (heavy && dTiles(u.x, u.y, heavy.x, heavy.y) > 2) goTo(order, u, heavy.field, heavy.x, heavy.y, 0.9);
        } else if (moveTarget) {
          // combat band: MBT 18-26 tiles, scout 10-14; strafe inside the band.
          // If the target sits on an unheld objective, an MBT drives INTO the point
          // to contest it (a point scores for nobody while both sides are inside)
          // — unless the enemy has a missile/artillery that punishes the charge.
          // If we cannot see the target ourselves, close to where this unit CAN
          // see it: inside its own sensor range (an MBT's is only 20 tiles, so
          // holding at 28 waits forever for LOS that never comes).
          const d = dTiles(u.x, u.y, moveTarget.x, moveTarget.y);
          const lo = u.kind === "scout" ? 10 : 18, hi = u.kind === "scout" ? 14 : 26;
          let noBigGun = true;
          for (const m of MEM.values()) {
            if ((m.kind === "missile" || m.kind === "artillery") && LAST_TICK - m.tick <= 400) { noBigGun = false; break; }
          }
          const contest = u.kind === "mbt" && noBigGun ? objNear(moveTarget.x, moveTarget.y, 10) : null;
          if (contest && dTiles(u.x, u.y, contest.x, contest.y) > 3) {
            goTo(order, u, contest.field, contest.x, contest.y, 1);
          } else if (!seenByMe) {
            const see = Math.max(6, spec.sensorRange / FP - 2);
            const want = Math.min(hi + 2, see);
            if (d > want) steerTo(order, u, moveTarget.x, moveTarget.y, 0.8);
          } else if (d < lo) {
            // too close: back off to the band (v2 had a dead no-op branch
            // here, so units inside the band sent no movement order and
            // froze in place for the rest of the game)
            const a = angTo(moveTarget.x, moveTarget.y, u.x, u.y);
            const rad = (a / FULL) * TAU;
            steerTo(order, u, u.x + Math.cos(rad) * FP * 8, u.y + Math.sin(rad) * FP * 8, 0.9);
          } else if (d > hi) {
            steerTo(order, u, moveTarget.x, moveTarget.y, 1);
          } else {
            // strafe perpendicular, flip every ~5 s
            const dir = ((Math.floor(o.tick / 100) + u.id) % 2 === 0) ? 1 : -1;
            const a = angTo(u.x, u.y, moveTarget.x, moveTarget.y) + dir * 1024;
            const rad = ((a & (FULL - 1)) / FULL) * TAU;
            steerTo(order, u, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, 0.6);
          }
        } else {
          // no contact: push the best unheld objective
          const obj = bestObjective(u, true);
          if (obj) goTo(order, u, obj.field, obj.x, obj.y, 0.9);
        }
        // late game: if we are not ahead on points, stop chasing contacts that are
        // far away and go cap instead (a 0-0 game is lost on HP fraction).
        if (o.tick > 3000 && o.score[SIDE] <= o.score[1 - SIDE]) {
          const d = moveTarget ? dTiles(u.x, u.y, moveTarget.x, moveTarget.y) : Infinity;
          if (d > 15 && u.kind !== "drone" && u.kind !== "apc") {
            const obj = bestObjective(u, true);
            if (obj) goTo(order, u, obj.field, obj.x, obj.y, 1);
          }
        }
      }

      // --- dodge incoming artillery ---
      if (o.canMove && o.incoming) {
        for (const s of o.incoming) {
          if (s.ticks < 80 && dTiles(u.x, u.y, s.x, s.y) < 5) {
            const a = angTo(s.x, s.y, u.x, u.y);
            const rad = (a / FULL) * TAU;
            steerTo(order, u, u.x + Math.cos(rad) * FP * 8, u.y + Math.sin(rad) * FP * 8, 1);
            break;
          }
        }
      }

      // --- weapons ---
      if (target && u.kind === "missile") {
        // guided rounds ignore terrain and smoke: fire on the data-link lock even
        // when this carrier cannot see the target itself (the drone spots for it).
        order.target = target.id;
        if (u.lockTarget === target.id && u.lockTicks >= (spec.gun.lockTicks || 40) && u.reload === 0 && u.ammo !== 0) {
          order.fire = true;
        }
      } else if (target && seenByMe) {
        if (spec.gun.mode === "direct") {
          const lp = leadXY(u, target, spec.gun.shellSpeed);
          order.aimAt = lp;
          // fixed guns (scout) aim with the hull: when reloaded, face the lead point
          // and hold still to shoot; while reloading, keep moving (band logic above).
          if (spec.fixedGun && o.canMove && u.reload === 0) {
            const want = angTo(u.x, u.y, lp[0], lp[1]);
            const d = angDiff(u.heading, want);
            order.steer = Math.round(clamp(d / spec.turnRate, -1, 1) * FP);
            order.throttle = 0;
          }
          const aimErr = Math.abs(angDiff(u.turret, angTo(u.x, u.y, lp[0], lp[1])));
          const inRange = dTiles(u.x, u.y, target.x, target.y) <= spec.gun.maxRange / FP;
          if (u.reload === 0 && aimErr <= spec.gun.aimTolerance && inRange) order.fire = [lp[0], lp[1]];
        } else if (spec.gun.mode === "none" && spec.secondary) {
          // engineer MG
          if (u.reload2 === 0 && dTiles(u.x, u.y, target.x, target.y) <= spec.secondary.maxRange / FP) {
            const lp = leadXY(u, target, spec.secondary.shellSpeed);
            order.aimAt = lp;
            order.fire = true;
          }
        }
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
