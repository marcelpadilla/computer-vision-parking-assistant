/* parkcore.js: the model-based instruction layer for parking_helper.
 *
 * Car model, kinematics, collision checks, a minimum-step planner, the two scenarios and
 * the instruction text. The planner receives slot and obstacle geometry from the caller:
 * the simulator's ground truth, or a world model built by perceive.js from sensor frames.
 *
 * A "step" is one discrete driver action: with the car stopped, set the steering wheel,
 * then drive forward or in reverse a given distance and stop. The wheel is never turned
 * while the car moves, so every step is a constant-curvature arc (or a straight line).
 * A new step starts whenever the wheel angle or the gear changes.
 *
 * Classic script: in a browser it defines window.ParkCore; in Node it is module.exports
 * (used by test_parkcore.js).
 *
 * 2D convention: x, y in metres on the ground, th = heading (rad, CCW from +x). The pose
 * reference point is the centre of the rear axle (kinematic bicycle model).
 */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.ParkCore = api;
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const DEG = Math.PI / 180;
  const TAU = 2 * Math.PI;

  // ---------------------------------------------------------------------------------
  // Car dimensions. Nominal compact-hatchback values (VW Golf 8 class); not sourced in
  // sources/, treat as representative. Steering ratio is an assumption.
  // ---------------------------------------------------------------------------------
  function makeCar(spec) {
    const c = Object.assign({}, spec);
    c.length = c.rearOverhang + c.wheelbase + c.frontOverhang;
    if (c.turningCircle) {
      // Kerb-to-kerb turning circle is traced by the outer front wheel:
      // (D/2)^2 = (R + track/2)^2 + L^2, R = rear-axle-centre radius.
      const R = Math.sqrt((c.turningCircle / 2) ** 2 - c.wheelbase ** 2) - c.track / 2;
      c.rMin = R;
      c.maxSteer = Math.atan(c.wheelbase / R);
    } else {
      c.rMin = c.wheelbase / Math.tan(c.maxSteer);
    }
    c.kMax = 1 / c.rMin;
    // Offset from rear axle to the footprint centre, along the heading.
    c.c0 = (c.wheelbase + c.frontOverhang - c.rearOverhang) / 2;
    // Rear camera: height above ground and downward pitch. Cars carry it above the
    // number plate, just under the belt line; a camper van high on the rear wall.
    if (c.camHeight === undefined) c.camHeight = c.height * (c.shape === 'suv' ? 0.6 : 0.655) - 0.08;
    if (c.camPitch === undefined) c.camPitch = 24 * DEG;
    return c;
  }

  // Real car models with their published dimensions (length split into overhangs, wheel
  // radius from the stock tyre size, kerb-to-kerb turning circle). Values are nominal,
  // recalled from manufacturer spec sheets and not archived in sources/; treat them as
  // representative. The steering ratio (15:1) is an assumption for all of them.
  const CAR_MODELS = [
    { name: 'VW Polo (2018)', shape: 'hatch', wheelbase: 2.564, frontOverhang: 0.80, rearOverhang: 0.71, width: 1.751, height: 1.451, wheelRadius: 0.31, turningCircle: 10.6 },
    { name: 'VW Golf 8', shape: 'hatch', wheelbase: 2.636, frontOverhang: 0.878, rearOverhang: 0.770, width: 1.789, height: 1.456, wheelRadius: 0.316, turningCircle: 10.9 },
    { name: 'Renault Clio V', shape: 'hatch', wheelbase: 2.583, frontOverhang: 0.80, rearOverhang: 0.667, width: 1.798, height: 1.440, wheelRadius: 0.31, turningCircle: 10.5 },
    { name: 'Toyota Corolla hatch (2019)', shape: 'hatch', wheelbase: 2.640, frontOverhang: 0.94, rearOverhang: 0.79, width: 1.790, height: 1.435, wheelRadius: 0.316, turningCircle: 10.4 },
    { name: 'Skoda Octavia IV', shape: 'sedan', wheelbase: 2.686, frontOverhang: 0.92, rearOverhang: 1.083, width: 1.829, height: 1.470, wheelRadius: 0.316, turningCircle: 11.0 },
    { name: 'Tesla Model 3', shape: 'sedan', wheelbase: 2.875, frontOverhang: 0.84, rearOverhang: 0.979, width: 1.849, height: 1.443, wheelRadius: 0.335, turningCircle: 11.6 },
    { name: 'BMW 3 Series (G20)', shape: 'sedan', wheelbase: 2.851, frontOverhang: 0.82, rearOverhang: 1.038, width: 1.827, height: 1.442, wheelRadius: 0.33, turningCircle: 11.4 },
    { name: 'VW Tiguan II', shape: 'suv', wheelbase: 2.681, frontOverhang: 0.92, rearOverhang: 0.885, width: 1.839, height: 1.673, wheelRadius: 0.35, turningCircle: 11.5 },
    // Camper van on a Fiat Ducato L3 chassis (body width without mirrors; camera at the
    // top of the rear wall, pitched steeply down).
    { name: 'Camper van (Fiat Ducato L3)', shape: 'van', wheelbase: 4.035, frontOverhang: 0.95, rearOverhang: 1.01, width: 2.05, height: 2.65, wheelRadius: 0.372, turningCircle: 14.0, camHeight: 2.42, camPitch: 42 * DEG },
  ].map(m => makeCar(Object.assign({ track: m.width - 0.24, steeringRatio: 15.0 }, m)));

  const EGO = CAR_MODELS[1];          // default ego car: VW Golf 8
  // Parked cars are drawn from the same catalogue, without the camper van (it does not
  // fit a standard bay).
  const CLASSES = CAR_MODELS.filter(m => m.shape !== 'van');

  // Paint, weighted roughly like a European car park (greys, black and white lead, then
  // blue and red), with enough colour that a row does not read as all grey. fam groups
  // shades that look alike from a distance; metal = metallic paint. spreadPaints then keeps
  // neighbours apart, so the free space is easy to place across the views.
  const PAINTS = [
    { c: '#f2f2ef', w: 6, metal: 0.05, name: 'white', fam: 'white' }, { c: '#e6e3da', w: 2, metal: 0.4, name: 'pearl white', fam: 'white' },
    { c: '#121315', w: 5, metal: 0.55, name: 'black metallic', fam: 'black' }, { c: '#1c1d1f', w: 2, metal: 0.05, name: 'black', fam: 'black' },
    { c: '#50565d', w: 5, metal: 0.7, name: 'dark grey metallic', fam: 'grey' }, { c: '#8a8d8f', w: 2, metal: 0.1, name: 'flat grey', fam: 'grey' },
    { c: '#aeb2b6', w: 5, metal: 0.85, name: 'silver', fam: 'silver' },
    { c: '#1d3a66', w: 5, metal: 0.7, name: 'dark blue metallic', fam: 'blue' }, { c: '#2c6cc0', w: 4, metal: 0.6, name: 'blue metallic', fam: 'blue' },
    { c: '#6f9fd4', w: 2, metal: 0.5, name: 'light blue metallic', fam: 'lightblue' },
    { c: '#a3161c', w: 4, metal: 0.6, name: 'red metallic', fam: 'red' }, { c: '#cc2a20', w: 3, metal: 0.1, name: 'red', fam: 'red' },
    { c: '#9b1c3a', w: 1, metal: 0.6, name: 'crimson metallic', fam: 'crimson' },
    { c: '#2e5a43', w: 2, metal: 0.6, name: 'green metallic', fam: 'green' }, { c: '#6b7d4a', w: 1, metal: 0.4, name: 'olive green', fam: 'olive' },
    { c: '#8fb3a0', w: 1, metal: 0.3, name: 'sage', fam: 'sage' }, { c: '#1c7a74', w: 2, metal: 0.6, name: 'petrol', fam: 'petrol' },
    { c: '#6e4a2f', w: 2, metal: 0.6, name: 'bronze metallic', fam: 'brown' }, { c: '#c9b38f', w: 2, metal: 0.5, name: 'champagne', fam: 'beige' },
    { c: '#e06a1b', w: 1, metal: 0.3, name: 'orange', fam: 'orange' }, { c: '#e8b61c', w: 1, metal: 0.2, name: 'yellow', fam: 'yellow' },
    { c: '#5a2f6e', w: 1, metal: 0.6, name: 'purple metallic', fam: 'purple' },
  ];
  const ACHROMATIC = new Set(['white', 'black', 'grey', 'silver']);
  function pickPaint(rng, avoid) {
    const ok = avoid ? PAINTS.filter(p => !avoid(p)) : PAINTS;
    const total = ok.reduce((a, p) => a + p.w, 0);
    let r = rng() * total;
    for (const p of ok) { r -= p.w; if (r <= 0) return p; }
    return ok[0];
  }
  // Neighbouring parked cars (side by side in bays, nose to tail at the kerb) never share a
  // colour family, and two greys, whites, blacks or silvers never stand together. Its own
  // random stream, so the layout of a seed does not change.
  function spreadPaints(parked, seed) {
    const rng = mulberry32(seed * 2654435761 + 977);
    const near = (a, b) => {
      const dx = b.box.cx - a.box.cx, dy = b.box.cy - a.box.cy, c = Math.cos(a.box.th), s = Math.sin(a.box.th);
      const al = Math.abs(dx * c + dy * s), lat = Math.abs(-dx * s + dy * c);
      return (lat < 3.3 && al < 2) || (lat < 1.4 && al < 7.5);
    };
    for (let i = 0; i < parked.length; i++) {
      const nb = [];
      for (let j = 0; j < i; j++) if (near(parked[i], parked[j])) nb.push(parked[j].color);
      const fams = new Set(nb.map(p => p.fam)), grey = nb.some(p => ACHROMATIC.has(p.fam));
      const bad = p => fams.has(p.fam) || (grey && ACHROMATIC.has(p.fam));
      if (bad(parked[i].color)) parked[i].color = pickPaint(rng, bad);
    }
  }
  function pickModel(rng) { return CAR_MODELS[Math.floor(rng() * CAR_MODELS.length)]; }


  // ---------------------------------------------------------------------------------
  // Small helpers
  // ---------------------------------------------------------------------------------
  function wrap(a) { a = (a + Math.PI) % TAU; if (a < 0) a += TAU; return a - Math.PI; }
  function cross(ax, ay, bx, by) { return ax * by - ay * bx; }
  function mulberry32(seed) {
    let a = seed >>> 0;
    return function () {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  function gauss(rng) {
    const u = Math.max(1e-12, rng()), v = rng();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(TAU * v);
  }

  // ---------------------------------------------------------------------------------
  // Kinematics: constant curvature k over signed arc length s (s < 0 = reverse).
  // ---------------------------------------------------------------------------------
  function advance(p, k, s) {
    const th1 = p.th + k * s;
    if (Math.abs(k) < 1e-9) return { x: p.x + s * Math.cos(p.th), y: p.y + s * Math.sin(p.th), th: p.th };
    return {
      x: p.x + (Math.sin(th1) - Math.sin(p.th)) / k,
      y: p.y - (Math.cos(th1) - Math.cos(p.th)) / k,
      th: th1,
    };
  }

  function poseAlong(start, segs, sTotal) {
    // Pose after travelling |sTotal| metres along the segment list.
    let p = start, left = sTotal;
    for (const sg of segs) {
      const L = Math.abs(sg.s);
      if (left <= L) return advance(p, sg.k, Math.sign(sg.s) * left);
      p = advance(p, sg.k, sg.s); left -= L;
    }
    return p;
  }

  // ---------------------------------------------------------------------------------
  // Collision: oriented boxes {cx, cy, th, hx, hy}, separating-axis test.
  // ---------------------------------------------------------------------------------
  function carBox(p, car) {
    return {
      cx: p.x + car.c0 * Math.cos(p.th), cy: p.y + car.c0 * Math.sin(p.th),
      th: p.th, hx: car.length / 2, hy: car.width / 2,
    };
  }

  function boxesOverlap(A, B, margin) {
    const bx = B.hx + margin, by = B.hy + margin;
    const dx = B.cx - A.cx, dy = B.cy - A.cy;
    const rA = A.r !== undefined ? A.r : Math.sqrt(A.hx * A.hx + A.hy * A.hy);
    const rr = rA + (B.r !== undefined ? B.r : Math.sqrt(B.hx * B.hx + B.hy * B.hy)) + 1.42 * margin;
    if (dx * dx + dy * dy > rr * rr) return false;
    const ca = Math.cos(A.th), sa = Math.sin(A.th), cb = Math.cos(B.th), sb = Math.sin(B.th);
    const axes = [ca, sa, -sa, ca, cb, sb, -sb, cb];
    for (let i = 0; i < 8; i += 2) {
      const ux = axes[i], uy = axes[i + 1];
      const d = Math.abs(dx * ux + dy * uy);
      const ra = A.hx * Math.abs(ca * ux + sa * uy) + A.hy * Math.abs(-sa * ux + ca * uy);
      const rb = bx * Math.abs(cb * ux + sb * uy) + by * Math.abs(-sb * ux + cb * uy);
      if (d > ra + rb) return false;
    }
    return true;
  }

  function withRadius(o) { if (o.r === undefined) o.r = Math.sqrt(o.hx * o.hx + o.hy * o.hy); return o; }

  function poseFree(p, car, obstacles, margin) {
    const A = carBox(p, car);
    A.r = Math.sqrt(A.hx * A.hx + A.hy * A.hy);
    for (const o of obstacles) if (boxesOverlap(A, o, margin)) return false;
    return true;
  }

  // Sampled check along one constant-curvature segment. Obstacles are prefiltered to
  // those the car footprint can reach within this segment (broad phase).
  function segFree(p, sg, car, obstacles, margin, ds) {
    ds = ds || 0.2;
    const L = Math.abs(sg.s);
    const n = Math.max(1, Math.ceil(L / ds));
    const dir = Math.sign(sg.s);
    const cx = p.x + car.c0 * Math.cos(p.th), cy = p.y + car.c0 * Math.sin(p.th);
    const carR = Math.sqrt(car.length * car.length + car.width * car.width) / 2;
    const near = [];
    for (const o of obstacles) {
      withRadius(o);
      const reach = L + 2 * carR + o.r + 1.42 * margin;
      const dx = o.cx - cx, dy = o.cy - cy;
      if (dx * dx + dy * dy <= reach * reach) near.push(o);
    }
    if (!near.length) return true;
    for (let i = 1; i <= n; i++) {
      if (!poseFree(advance(p, sg.k, dir * L * i / n), car, near, margin)) return false;
    }
    return true;
  }

  function pathFree(p, segs, car, obstacles, margin, ds) {
    for (const sg of segs) {
      if (!segFree(p, sg, car, obstacles, margin, ds)) return false;
      p = advance(p, sg.k, sg.s);
    }
    return true;
  }

  // ---------------------------------------------------------------------------------
  // Analytic completions to the goal pose with at most three steps.
  //   CS: arc ending tangent to the goal line, then straight to the goal.
  //   SC: straight along the current heading, then an arc ending exactly at the goal.
  //   S : straight, when already on the goal line with the goal heading.
  //   CCS: two opposite full-lock arcs, then a straight (below); SCC, the straight first,
  //   for kerbside goals.
  // The arc radius is solved in closed form (one linear equation); any radius at or
  // above the car's minimum radius is admissible, so the wheel angle is continuous.
  // ---------------------------------------------------------------------------------
  function csAndSc(p, g, D, dx, dy, kMax, out) {
    const a = Math.sin(g.th) - Math.sin(p.th), b = -(Math.cos(g.th) - Math.cos(p.th));
    // CS
    let den = cross(dx, dy, a, b);
    if (Math.abs(den) > 1e-9) {
      const rho = -cross(dx, dy, p.x - g.x, p.y - g.y) / den;
      if (Math.abs(rho) * kMax >= 1 - 1e-9) {
        const ex = p.x + rho * a, ey = p.y + rho * b;
        out.push([{ k: 1 / rho, s: D * rho }, { k: 0, s: dx * (g.x - ex) + dy * (g.y - ey) }]);
      }
    }
    // SC
    const hx = Math.cos(p.th), hy = Math.sin(p.th);
    den = cross(hx, hy, a, b);
    if (Math.abs(den) > 1e-9) {
      const rho = cross(hx, hy, g.x - p.x, g.y - p.y) / den;
      if (Math.abs(rho) * kMax >= 1 - 1e-9) {
        const qx = g.x - rho * a, qy = g.y - rho * b;
        out.push([{ k: 0, s: hx * (qx - p.x) + hy * (qy - p.y) }, { k: 1 / rho, s: D * rho }]);
      }
    }
  }

  // Good enough, as a driver parks: within 10 cm of the goal line sideways and 2.5 degrees of
  // its heading the car is not straightened further (GOOD_TOL, below, is 12 cm and 2.5 deg).
  const GOAL_TOL = { lineLateral: 0.10, lineHeading: 2.5 * DEG };

  // Full-lock completions, the way people park: the wheel only at full lock or straight (a
  // driver finds both by feel; "1.4 turns" they cannot). With the lateral offset n to the goal
  // line, a straight of length L at relative heading t moves n by L sin t, and a full-lock arc
  // of signed radius r from t0 to t1 by r (cos t0 - cos t1).
  //   SCS: straight, full-lock arc onto the goal heading, straight along the goal line; and,
  //   when the arc alone ends within GOAL_TOL of the line, without the first straight (CS,
  //   "full lock until straight", the off-line residual costing a little: comp.off).
  //   CSC (wide only, the search's first level): full-lock arc to the heading t1, straight,
  //   full-lock arc onto the goal heading, straight (the textbook "45 degrees, straighten,
  //   opposite lock" when t1 is about 45 degrees). t1 is sampled.
  const CSC_ANGLES = [];
  for (let a = 10; a <= 70; a += 5) CSC_ANGLES.push(a * DEG, -a * DEG);
  function fullLock(p, g, kMax, wide, out) {
    const dx = Math.cos(g.th), dy = Math.sin(g.th);
    const c0 = cross(dx, dy, p.x - g.x, p.y - g.y), a = wrap(p.th - g.th);
    const tail = (segs, off) => {
      let q = p;
      for (const sg of segs) q = advance(q, sg.k, sg.s);
      segs.push({ k: 0, s: dx * (g.x - q.x) + dy * (g.y - q.y) });
      if (off) segs.off = off;
      out.push(segs);
    };
    for (const sig of [1, -1]) {
      const r = sig / kMax;
      if (Math.abs(a) > 2 * DEG) {
        const res = c0 + r * (Math.cos(a) - 1);
        if (Math.abs(res) < GOAL_TOL.lineLateral) tail([{ k: 1 / r, s: -a * r }], Math.abs(res));
        if (Math.abs(Math.sin(a)) > 0.05) tail([{ k: 0, s: -res / Math.sin(a) }, { k: 1 / r, s: -a * r }]);
      }
      if (!wide) continue;
      for (const t1 of CSC_ANGLES) for (const r2 of [-r, r]) {
        const L = -(c0 + r * (Math.cos(a) - Math.cos(t1)) + r2 * (Math.cos(t1) - 1)) / Math.sin(t1);
        tail([{ k: 1 / r, s: wrap(t1 - a) * r }, { k: 0, s: L }, { k: 1 / r2, s: -t1 * r2 }]);
      }
    }
  }

  function completions(p, g, kMax, withScc, wide) {
    const out = [];
    const dx = Math.cos(g.th), dy = Math.sin(g.th);
    const D = wrap(g.th - p.th);
    fullLock(p, g, kMax, wide, out);
    // S: already (nearly) on the goal line with the goal heading. The tolerance accepts
    // a residual a parked car can live with instead of forcing a correction manoeuvre.
    const lat = cross(dx, dy, p.x - g.x, p.y - g.y);
    if (Math.abs(lat) < GOAL_TOL.lineLateral && Math.abs(D) < GOAL_TOL.lineHeading) {
      const h = Math.cos(p.th) * dx + Math.sin(p.th) * dy;
      out.push([{ k: 0, s: (dx * (g.x - p.x) + dy * (g.y - p.y)) / h }]);
    }
    if (Math.abs(D) >= 1e-4) {
      csAndSc(p, g, D, dx, dy, kMax, out);
    }
    // CCS: two opposite full-lock arcs, then straight (the textbook "two turns" parallel
    // manoeuvre, a Reeds-Shepp family). With r1 = -r2 the goal-line condition
    //   c0 + r1 (cos(th - thg) - u) + r2 (u - 1) = 0,  u = cos(th1 - thg)
    // is linear in u, so the intermediate heading th1 is closed form.
    out.push(...ccs(p, g, kMax));
    if (withScc) out.push(...scc(p, g, kMax));
    return out;
  }
  // SCC: straight along the current heading, then the two opposite full-lock arcs ending
  // exactly at the goal (pull up, then the S-curve into a kerbside gap). It is CCS from the
  // goal to this pose, driven backwards (the kinematics are reversible). Kerbside only
  // (withScc, a goal with slack): in bays it only cost search time.
  function scc(p, g, kMax) { return ccs(g, p, kMax).map(c => c.slice().reverse().map(sg => ({ k: sg.k, s: -sg.s }))); }
  function ccs(p, g, kMax) {
    const out = [], dx = Math.cos(g.th), dy = Math.sin(g.th);
    const c0 = cross(dx, dy, p.x - g.x, p.y - g.y);
    for (const sig of [1, -1]) {
      const r1 = sig / kMax, r2 = -r1;
      const u = (r2 - c0 - r1 * Math.cos(p.th - g.th)) / (r2 - r1);
      if (Math.abs(u) > 1) continue;
      for (const br of [1, -1]) {
        const th1 = g.th + br * Math.acos(u);
        const s1 = wrap(th1 - p.th) * r1, s2 = wrap(g.th - th1) * r2;
        const p1 = advance(p, 1 / r1, s1), p2 = advance(p1, 1 / r2, s2);
        out.push([{ k: 1 / r1, s: s1 }, { k: 1 / r2, s: s2 }, { k: 0, s: dx * (g.x - p2.x) + dy * (g.y - p2.y) }]);
      }
    }
    return out;
  }

  // Merge consecutive segments on the same wheel: same gear is one driver action; opposite
  // gears on the same arc partly undo each other and are replaced by the net move (the
  // swept area of the net move lies inside that of the pair, so it is collision-free too).
  // Drop negligible ones; return null if any segment is too short to instruct.
  function normalise(segs, minSeg, maxSeg) {
    const out = [];
    for (const sg of segs) {
      if (Math.abs(sg.s) < 0.02) continue;
      const last = out[out.length - 1];
      if (last && Math.abs(last.k - sg.k) < 1e-6) {
        last.s += sg.s;
        if (Math.abs(last.s) < 0.02) out.pop();
      } else out.push({ k: sg.k, s: sg.s });
    }
    for (const sg of out) if (Math.abs(sg.s) < minSeg || Math.abs(sg.s) > maxSeg) return null;
    return out;
  }

  // Entry direction (goal.entry = { dir: +1 nose first | -1 back first, box: the slot }): the
  // step during which the car's footprint centre first moves into the slot must have this
  // gear. Bays fix it through the goal heading already; kerbside it says forward or reverse
  // into the gap. A path that starts inside the slot, or never enters it, is not constrained.
  function entryOk(p, segs, g) {
    const en = g.entry;
    if (!en) return true;
    const b = en.box, c = Math.cos(b.th), s = Math.sin(b.th);
    const inside = q => {
      const cx = q.x + q.c0x, cy = q.y + q.c0y, dx = cx - b.cx, dy = cy - b.cy;
      return Math.abs(dx * c + dy * s) <= b.hx && Math.abs(-dx * s + dy * c) <= b.hy;
    };
    const at = q => ({ x: q.x, y: q.y, c0x: en.c0 * Math.cos(q.th), c0y: en.c0 * Math.sin(q.th) });
    if (inside(at(p))) return true;
    for (const sg of segs) {
      const L = Math.abs(sg.s), n = Math.max(1, Math.ceil(L / 0.15));
      for (let i = 1; i <= n; i++) if (inside(at(advance(p, sg.k, Math.sign(sg.s) * L * i / n)))) return Math.sign(sg.s) === en.dir;
      p = advance(p, sg.k, sg.s);
    }
    return true;
  }
  // Direct parking: the car stays on its own side. g.keepY is the far edge of the aisle or road
  // (the front of the row across); no pose of the path may put the footprint beyond it, so an
  // empty space across the aisle is never used to swing in or to turn around.
  function keepOk(p, segs, g, car) {
    if (g.keepY === undefined) return true;
    const top = q => { const b = carBox(q, car); return b.cy + Math.abs(b.hx * Math.sin(b.th)) + Math.abs(b.hy * Math.cos(b.th)); };
    if (top(p) > g.keepY) return true;   // already past it: not constrained
    for (const sg of segs) {
      const L = Math.abs(sg.s), n = Math.max(1, Math.ceil(L / 0.15));
      for (let i = 1; i <= n; i++) if (top(advance(p, sg.k, Math.sign(sg.s) * L * i / n)) > g.keepY) return false;
      p = advance(p, sg.k, sg.s);
    }
    return true;
  }

  function gearChanges(segs) {
    let n = 0;
    for (let i = 1; i < segs.length; i++) if (Math.sign(segs[i].s) !== Math.sign(segs[i - 1].s)) n++;
    return n;
  }

  // ---------------------------------------------------------------------------------
  // Minimum-step planner.
  //
  // Stage 1, forward search: breadth-first over a prefix of discrete steps (wheel at full
  // lock left, straight, or full lock right, as in Reeds-Shepp; forward or reverse; a set
  // of distances), closing each prefix with the analytic completions above (CS, SC, CCS; SCC kerbside).
  // A prefix of d steps yields plans of d+1 to d+3 steps, so the search stops at the
  // first depth that cannot be beaten.
  //
  // Stage 2, exit fallback for tight slots: from the parked pose, generate the way out
  // (alternating full-lock moves, each as long as the clearance allows: the shuffle a
  // driver does to leave a tight gap), connect the start to every intermediate exit pose
  // with a shallow stage-1 search, and append the exit driven backwards. Kinematics are
  // reversible, so a segment (k, s) undone is (k, -s).
  //
  // Ranking: fewest steps, then clearance, then fewer gear changes, then less steering and
  // fewer very short steps (effort), then shorter path. An arc that is not at full lock costs
  // extra (partialCost, less than a step): a driver cannot set "1.4 turns" by feel, so with
  // the same number of steps full lock wins; a partial turn ("3/4 turn") only where it saves a
  // whole move.
  // ---------------------------------------------------------------------------------
  const DEFAULTS = {
    margin: 0.15, clearanceLevels: [0.45, 0.35, 0.25], minSeg: 0.3, maxSeg: 12, maxDepth: 3,
    steerFracs: [-1, 0, 1],
    lengths: [0.4, 0.8, 1.2, 1.6, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0, 6.0, 7.5],
    maxNodes: 20000, timeBudgetMs: 1500, exitMoves: 6, exitCap: 3.0, exitDepth: 1,
    turnCost: 15, shortCost: 40,      // effort tie-break (see effort())
    partialCost: 600,                 // per arc not at full lock (see above)
    spaceCost: 250,                   // per metre the car reaches past goal.comfortY (spaceUse)
    offRefCost: 40,                   // approach stop not at a reference point (planApproach)
  };
  function isPartial(sg, car) { return Math.abs(sg.k) > 1e-6 && Math.abs(sg.k) < 0.985 * car.kMax; }
  function partials(segs, car) { let n = 0; for (const sg of segs) if (isPartial(sg, car)) n++; return n; }
  // How far (m) the car reaches toward the far side beyond goal.comfortY (its own lane, plus a
  // margin): a driver does not swing out across the aisle or road when the manoeuvre does not
  // need it. Less than a step's cost for a few metres, so it decides between plans with the same
  // number of moves.
  function spaceUse(p, segs, car, g) {
    if (!g || g.comfortY === undefined) return 0;
    const top = q => { const b = carBox(q, car); return b.cy + Math.abs(b.hx * Math.sin(b.th)) + Math.abs(b.hy * Math.cos(b.th)); };
    const m0 = top(p);
    let m = m0;
    for (const sg of segs) {
      const L = Math.abs(sg.s), n = Math.max(1, Math.ceil(L / 0.25));
      for (let i = 1; i <= n; i++) m = Math.max(m, top(advance(p, sg.k, Math.sign(sg.s) * L * i / n)));
      p = advance(p, sg.k, sg.s);
    }
    return Math.max(0, m - Math.max(g.comfortY, m0));
  }
  // Steps a plan counts as when deciding whether a longer one could still beat it (a partial
  // turn costs less than a step, so no longer plan can).
  const effSteps = b => b.steps;

  function now() { return (typeof performance !== 'undefined' ? performance : Date).now(); }

  // Driver effort, a tie-break between plans with the same number of steps: the steering
  // wheel turned between steps (in full turns) and steps too short to drive calmly.
  function effort(segs, car) {
    let turns = 0, short = 0;
    for (let i = 0; i < segs.length; i++) {
      if (i) turns += Math.abs(wheelDegForK(segs[i].k, car) - wheelDegForK(segs[i - 1].k, car)) / 360;
      if (Math.abs(segs[i].s) < 0.6) short++;
    }
    return { turns, short };
  }

  function scorePlan(start, segs, car, obstacles, o) {
    let clearance = o.margin;
    for (const m of o.clearanceLevels) if (pathFree(start, segs, car, obstacles, m)) { clearance = m; break; }
    const length = segs.reduce((acc, sg) => acc + Math.abs(sg.s), 0);
    const gc = gearChanges(segs);
    const ef = effort(segs, car), partial = partials(segs, car), space = spaceUse(start, segs, car, o.goal0);
    const cost = segs.length * 1000 + (o.clearanceLevels[0] - clearance) * 800 + gc * 40 + length + ef.turns * o.turnCost + ef.short * o.shortCost
      + partial * o.partialCost + space * o.spaceCost;
    return { segs, steps: segs.length, cost, clearance, gearChanges: gc, length, turns: ef.turns, short: ef.short, partial, space };
  }

  // Stage-1 search from start to goal; `tail` is appended to every candidate (already
  // collision-checked). Returns the best plan found or null.
  function search(start, goal, tail, obstacles, car, o, maxDepth, deadline, stats) {
    const kMax = car.kMax;
    const goal0 = o.goal0 || goal;      // the parking goal (goal is an exit pose in stage 2)
    const lengths = o.lengths.slice().sort((a, b) => a - b);
    const groups = [];
    for (const f of o.steerFracs) for (const dir of [1, -1]) groups.push({ k: f * kMax, dir });
    let best = null;
    // Kerbside, anywhere along the gap with room at both ends counts as parked (goal.slack, m
    // either way of the centre): a closing straight that would only centre the car is left
    // out, and the S-curve may end off centre. Off centre costs a little, never a step.
    const kerb = goal0.slack !== undefined, slack = tail.length ? 0 : goal0.slack || 0;
    const shifted = d => Object.assign({}, goal, { x: goal.x + d * Math.cos(goal.th), y: goal.y + d * Math.sin(goal.th) });
    // (planned ends stay inside 95 % of the slack: parkedOk is strict at the edge)
    const slackGoals = slack ? [-0.95, -0.5, 0.5, 0.95].map(f => ({ off: Math.abs(f) * slack, g: shifted(f * slack) })) : [];
    // (the shifted S-curves only in the first two levels: deeper they cost much search time
    // and only make plans of five steps or more)
    const closeFrom = (node, depth) => {
      // already good enough where the prefix ends: no closing moves at all
      if (node.segs.length && !tail.length && parkedWell(node.pose, goal)) {
        const e = goalError(node.pose, goal);
        consider(node, [], Math.abs(e.lateral) + Math.abs(e.heading) * 2);
      }
      for (const comp of completions(node.pose, goal, kMax, kerb, depth === 0)) {
        consider(node, comp, comp.off || 0);
        const last = comp[comp.length - 1];
        if (slack && comp.length > 1 && Math.abs(last.k) < 1e-9 && Math.abs(last.s) <= 0.95 * slack) consider(node, comp.slice(0, -1), Math.abs(last.s));
      }
      if (depth < 2) for (const sg of slackGoals) for (const comp of scc(node.pose, sg.g, kMax)) consider(node, comp, sg.off);
    };

    const consider = (node, comp, off) => {
      // Raw completion segments beyond maxSeg are rejected before anything else: merging
      // could shrink them to a short net move, but the collision check runs on the raw arc.
      for (const sg of comp) if (Math.abs(sg.s) > o.maxSeg) return;
      const segs = normalise(node.segs.concat(comp, tail), o.minSeg, o.maxSeg);
      if (!segs || !segs.length) return;
      if (best && segs.length > effSteps(best)) return;
      stats.evaluated++;
      // The completion's own collision check first: it rejects most candidates and looks at
      // the new segments only, while the entry and keep-side rules sample the whole path
      // (same plans, about 1.5x faster than checking the whole path first).
      if (!pathFree(node.pose, comp, car, obstacles, o.margin)) return;
      if (!entryOk(start, segs, goal0) || !keepOk(start, segs, goal0, car)) return;
      const cand = scorePlan(start, segs, car, obstacles, o);
      cand.cost += 200 * off;
      // Search checks sample every 0.2 m; a new best is re-verified at 0.05 m spacing.
      if ((!best || cand.cost < best.cost) && pathFree(start, segs, car, obstacles, o.margin, 0.05)) best = cand;
    };

    const key = p => Math.round(p.x / 0.25) + ',' + Math.round(p.y / 0.25) + ',' + Math.round(wrap(p.th) / (5 * DEG));
    const h = p => Math.hypot(p.x - goal.x, p.y - goal.y) + 2.0 * Math.abs(wrap(p.th - goal.th));
    const visited = new Set([key(start)]);
    let frontier = [{ pose: start, segs: [] }];

    for (let depth = 0; depth <= maxDepth; depth++) {
      for (let i = 0; i < frontier.length; i++) {
        closeFrom(frontier[i], depth);
        if ((i & 255) === 255 && now() > deadline) { stats.timedOut = true; break; }
      }
      if (stats.timedOut) break;
      if (best && effSteps(best) <= depth + 2 + tail.length) break;   // deeper adds >= d+2 steps
      if (depth === maxDepth) break;
      if (now() > deadline) { stats.timedOut = true; break; }

      frontier.sort((A, B) => h(A.pose) - h(B.pose));
      const next = [];
      outer:
      for (const node of frontier) {
        const last = node.segs[node.segs.length - 1];
        for (const gr of groups) {
          if (last && Math.abs(last.k - gr.k) < 1e-9 && Math.sign(last.s) === gr.dir) continue;
          // Lengths ascending: extend incrementally, stop at the first collision.
          let p = node.pose, prevL = 0;
          for (const L of lengths) {
            stats.expanded++;
            const ext = { k: gr.k, s: gr.dir * (L - prevL) };
            if (!segFree(p, ext, car, obstacles, o.margin)) break;
            p = advance(p, ext.k, ext.s); prevL = L;
            const kk = key(p);
            if (visited.has(kk)) continue;
            visited.add(kk);
            next.push({ pose: p, segs: node.segs.concat([{ k: gr.k, s: gr.dir * L }]) });
            if (next.length >= o.maxNodes) break outer;
          }
          if (now() > deadline) { stats.timedOut = true; break outer; }
        }
      }
      frontier = next;
      if (!frontier.length) break;
      stats.depth = Math.max(stats.depth, depth + 1);
    }
    return best;
  }

  // Longest free move (up to cap) with constant curvature k in direction dir.
  function maxMove(p, k, dir, cap, car, obstacles, margin) {
    const step = 0.1;
    let L = 0, q = p;
    while (L + step <= cap + 1e-9) {
      const ext = { k, s: dir * step };
      if (!segFree(q, ext, car, obstacles, margin, step)) break;
      q = advance(q, k, ext.s); L += step;
    }
    return L;
  }

  // Exit shuffles from the parked pose: each intermediate pose comes with the segments
  // that lead from it back to the goal (the exit reversed).
  function exitPoses(goal, obstacles, car, o) {
    const out = [];
    const kM = car.kMax;
    for (const startDir of [1, -1]) for (const side of [1, -1]) for (const pre of [false, true]) {
      let p = goal;
      const segs = [];
      if (pre) {   // first use the room behind (or ahead) with the wheel straight
        const L = maxMove(p, 0, -startDir, 2.0, car, obstacles, o.margin);
        if (L < o.minSeg) continue;
        segs.push({ k: 0, s: -startDir * L }); p = advance(p, 0, -startDir * L);
      }
      for (let m = 0; m < o.exitMoves; m++) {
        const dir = (m % 2 === 0) ? startDir : -startDir;
        const k = side * kM * dir * startDir;   // one lock going one way, the other lock back
        const L = maxMove(p, k, dir, o.exitCap, car, obstacles, o.margin);
        if (L < o.minSeg) break;
        segs.push({ k, s: dir * L }); p = advance(p, k, dir * L);
        const tail = segs.slice().reverse().map(sg => ({ k: sg.k, s: -sg.s }));
        out.push({ pose: p, tail, moves: segs.length });
      }
    }
    out.sort((A, B) => A.moves - B.moves);
    return out;
  }

  function plan(start, goal, obstacles, car, opts) {
    const o = Object.assign({}, DEFAULTS, opts || {}, { goal0: goal });
    const t0 = now();
    const stats = { evaluated: 0, expanded: 0, depth: 0, timedOut: false, usedExit: false };
    if (!poseFree(start, car, obstacles, 0)) {
      return { ok: false, reason: 'start pose collides', ms: now() - t0 };
    }
    if (o.acceptParked !== false && parkedOk(start, goal)) {
      return Object.assign({ ok: true, ms: now() - t0, parked: true }, stats, { segs: [], steps: 0, cost: 0, clearance: o.margin, gearChanges: 0, length: 0 });
    }
    let best = search(start, goal, [], obstacles, car, o, o.maxDepth, t0 + 0.6 * o.timeBudgetMs, stats);

    if (!best || effSteps(best) > 4) {
      stats.timedOut = false;
      const deadline = t0 + o.timeBudgetMs;
      for (const ex of exitPoses(goal, obstacles, car, o)) {
        if (best && ex.moves + 1 >= effSteps(best)) continue;      // cannot beat what we have
        if (now() > deadline) { stats.timedOut = true; break; }
        const sub = { evaluated: 0, expanded: 0, depth: 0, timedOut: false };
        const b = search(start, ex.pose, ex.tail, obstacles, car, o, o.exitDepth, deadline, sub);
        stats.evaluated += sub.evaluated; stats.expanded += sub.expanded;
        if (b && (!best || b.cost < best.cost)) { best = b; stats.usedExit = true; }
      }
    }

    // Last resort from a pinched pose (after a driver error close to a neighbour): plan
    // again with a reduced margin (8 cm, like a careful driver creeping out).
    if (!best && !o.relaxed && o.margin > 0.08) {
      const r = plan(start, goal, obstacles, car, Object.assign({}, opts || {}, { margin: 0.08, clearanceLevels: [0.25, 0.15, 0.08], relaxed: true, timeBudgetMs: 800 }));
      r.ms = now() - t0;
      if (r.ok) r.relaxed = true;
      return r;
    }
    const ms = now() - t0;
    if (!best) return Object.assign({ ok: false, reason: stats.timedOut ? 'time budget exceeded' : 'no plan found', ms }, stats);
    return Object.assign({ ok: true, ms }, stats, best);
  }

  // ---------------------------------------------------------------------------------
  // Instruction text: the output of the instruction layer.
  // ---------------------------------------------------------------------------------
  function wheelDegForK(k, car) { return Math.atan(car.wheelbase * k) / DEG * car.steeringRatio; }
  function kForWheelDeg(w, car) { return Math.tan(w / car.steeringRatio * DEG) / car.wheelbase; }

  // wheel0: the steering-wheel angle (deg) before the first step; the first instruction
  // says "keep" only if the wheel already stands there.
  // The wheel is said the way a driver sets it: full lock (turn until it stops), straight, or,
  // for the rare partial-lock fallback, in quarter turns.
  const QUARTERS = ['', '¼', '½', '¾'];
  function quarterTurns(turns) {
    const q = Math.max(1, Math.round(turns * 4)), w = Math.floor(q / 4), f = QUARTERS[q % 4];
    return (w ? w + (f ? ' ' + f : '') : f) + (q > 4 ? ' turns' : ' turn');
  }
  function describe(segs, car, wheel0) {
    let prevWheel = wheel0 || 0;
    return segs.map((sg, i) => {
      const wheelDeg = wheelDegForK(sg.k, car);
      const turns = Math.abs(wheelDeg) / 360;
      const fullLock = Math.abs(sg.k) >= 0.985 * car.kMax;
      const side = Math.abs(wheelDeg) < 4 ? 'straight' : (wheelDeg > 0 ? 'left' : 'right');
      let steer;
      if (Math.abs(wheelDeg - prevWheel) < 4) steer = side === 'straight' ? 'Wheel straight' : fullLock ? 'Keep full lock ' + side : 'Keep the wheel where it is';
      else if (side === 'straight') steer = 'Straighten the wheel';
      else steer = fullLock ? 'Full lock ' + side : 'Wheel ' + quarterTurns(turns) + ' ' + side;
      prevWheel = wheelDeg;
      const gear = sg.s < 0 ? 'R' : 'D';
      const dist = Math.abs(sg.s);
      const radius = Math.abs(sg.k) < 1e-6 ? Infinity : 1 / Math.abs(sg.k);
      const move = (gear === 'R' ? 'Reverse ' : 'Drive forward ') + dist.toFixed(2) + ' m, then stop';
      return {
        index: i + 1, k: sg.k, s: sg.s, wheelDeg, turns, side, fullLock, gear, dist, radius,
        roadWheelDeg: Math.atan(car.wheelbase * sg.k) / DEG,
        steer, move, text: (i + 1) + '. ' + steer + '. ' + move + '.',
      };
    });
  }

  // ---------------------------------------------------------------------------------
  // Reference points: how a driver knows where a step ends without measuring. Driving
  // schools teach every step as "do this until you see that": until your rear bumper is level
  // with the car's beside the gap, until about 45 degrees, until your front clears the car
  // ahead, until straight. The system still calls the stop from its own
  // measurement; the cue is what the driver watches for meanwhile.
  //
  // Parts of the own car a driver can line up (x from the rear axle along the car). The
  // shoulder is the driver's, about 1.35 m behind the front axle (an assumption for these cars).
  // ---------------------------------------------------------------------------------
  function egoParts(car) {
    return [
      { id: 'rear', name: 'rear bumper', at: -car.rearOverhang },
      { id: 'wheels', name: 'rear wheels', at: 0, plural: true },
      { id: 'shoulder', name: 'shoulder', at: car.wheelbase - 1.35 },
      { id: 'mirror', name: 'mirrors', at: car.wheelbase - 0.3, plural: true },
      { id: 'front', name: 'front bumper', at: car.wheelbase + car.frontOverhang },
    ];
  }
  function paintWord(p) { return p ? p.name.replace(' metallic', '').replace(/^(flat|pearl) /, '') : 'parked'; }
  const LINE_NAMES = { '-2': 'the line two before the space', '-1': 'the line before the space', 0: 'the near line of the space',
    1: 'the far line of the space', 2: 'the next line after the space', 3: 'the second line after the space', 4: 'the third line after the space' };

  // Landmarks along the lane (x; both scenarios run along +x) and next to the space: the ends
  // of the parked cars beside it, and in a car park the painted bay lines. ref: what the camera
  // image highlights.
  function sceneMarks(sc) {
    if (sc._marks) return sc._marks;
    const lane = [], near = [];
    const ends = (pc, i) => {
      const b = pc.box, c = Math.cos(b.th), s = Math.sin(b.th);
      return [{ x: b.cx + b.hx * c, y: b.cy + b.hx * s, end: 'front bumper' }, { x: b.cx - b.hx * c, y: b.cy - b.hx * s, end: 'rear bumper' }]
        .map(e => Object.assign(e, { car: i, name: 'the ' + paintWord(pc.color) + ' car' }));
    };
    sc.parked.forEach((pc, i) => {
      const b = pc.box;
      if (sc.id === 'parallel' ? b.cy < sc.laneP && Math.abs(b.cx - sc.slotX) < 12 : b.cy < 0 && Math.abs(b.cx - sc.slotX) < 1.6 * sc.bayW) near.push(...ends(pc, i));
    });
    if (sc.id === 'parallel') lane.push(...near);
    else for (let n = -2; n <= 4; n++) {
      const i = sc.target + n;
      if (i >= 0 && i <= sc.nBays) lane.push({ x: i * sc.bayW, y: -sc.bayD / 2, name: LINE_NAMES[n], line: i });
    }
    return (sc._marks = { lane, near });
  }

  // Where the car may stop before the manoeuvre so that a part of it lines up with a landmark
  // (the rear-axle x of each pair): the textbook pairs per scenario and way in.
  function refStops(sc, car, nose) {
    const parts = egoParts(car), P = id => parts.find(p => p.id === id).at, out = [];
    const add = (x, ids) => { for (const id of ids) out.push(+(x - P(id)).toFixed(3)); };
    if (sc.id === 'parallel') {
      const row = sc.parked.filter(pc => pc.box.cy < sc.laneP);
      const endOf = (pc, front) => pc.box.cx + (front ? 1 : -1) * pc.box.hx * Math.cos(pc.box.th);
      const aheadCar = row.filter(pc => endOf(pc, false) > sc.gapX + sc.gap - 0.3).sort((a, b) => endOf(a, false) - endOf(b, false))[0];
      const behindCar = row.filter(pc => endOf(pc, true) < sc.gapX + 0.3).sort((a, b) => endOf(b, true) - endOf(a, true))[0];
      if (!nose && aheadCar) add(endOf(aheadCar, false), ['rear', 'wheels', 'shoulder', 'mirror']);
      if (nose && behindCar) { add(endOf(behindCar, true), ['front', 'mirror', 'shoulder']); add(endOf(behindCar, false), ['front', 'mirror']); }
    } else {
      for (let n = nose ? -2 : 1; n <= (nose ? 1 : 4); n++) add((sc.target + n) * sc.bayW, nose ? ['mirror', 'shoulder', 'front'] : ['shoulder', 'mirror', 'rear']);
    }
    return out;
  }

  // The cue of each step from index `from` (the car at `pose` before it): what to watch for
  // until the step ends. Writes until (a phrase), tag (one word for the small tiles) and ref
  // (what the camera image highlights) into desc[i]. sc: the scenario, its goal the one planned to.
  function cues(desc, segs, from, pose, car, sc) {
    const g = sc.goal, kerb = sc.id === 'parallel', parts = egoParts(car), marks = sceneMarks(sc);
    const gx = Math.cos(g.th), gy = Math.sin(g.th);
    const verb = p => p.plural ? 'are' : 'is';
    const markText = (m, part) => m.line !== undefined ? m.name : m.name + "'s" + (m.end === part.name ? '' : ' ' + m.end);
    // the best (part, landmark) pair along an axis (ax, ay) for the end pose E moving in dir
    const align = (E, dir, list, ax, ay, prefer) => {
      const c = Math.cos(E.th), s = Math.sin(E.th);
      const mv = Math.sign((c * ax + s * ay) * dir) || 1;
      let best = null;
      for (const p of parts) {
        const a = (E.x + p.at * c) * ax + (E.y + p.at * s) * ay;
        for (const m of list) {
          const err = (a - (m.x * ax + m.y * ay)) * mv;
          const score = Math.abs(err) + (prefer.includes(p.id) ? 0 : 0.12);
          if (!best || score < best.score) best = { p, m, err, score };
        }
      }
      if (!best || Math.abs(best.err) > 0.7) return null;
      const rel = Math.abs(best.err) <= 0.3 ? 'level with' : best.err > 0 ? 'just past' : 'just before';
      return { until: `until your ${best.p.name} ${verb(best.p)} ${rel} ${markText(best.m, best.p)}`, tag: 'level',
        ref: best.m.line !== undefined ? { line: best.m.line } : { car: best.m.car } };
    };
    const stopCue = { until: 'until the screen says stop', tag: 'stop', ref: null };
    let p = pose;
    for (let i = from; i < segs.length; i++) {
      const sg = segs[i], E = advance(p, sg.k, sg.s), dir = Math.sign(sg.s), last = i === segs.length - 1;
      const relG = Math.abs(wrap(E.th - g.th)) / DEG;
      let lane = Math.abs(wrap(E.th - sc.lane.th)) / DEG;
      if (lane > 90) lane = 180 - lane;
      let cue = null;
      if (Math.abs(sg.k) > 1e-6) {
        if (relG < 4) cue = { until: kerb ? 'until straight with the kerb' : 'until straight in the space', tag: 'straight', ref: null };
        else if (lane < 4) cue = { until: kerb ? 'until straight with the road' : 'until straight with the aisle', tag: 'straight', ref: null };
        else {
          const a = Math.max(5, Math.round(lane / 5) * 5);
          cue = { until: `until the car is at about ${a}° to the ${kerb ? 'kerb' : 'aisle'}`, tag: a + '°', ref: null };
        }
      } else if (last && kerb) {
        cue = { until: 'until there is room at both ends', tag: 'room', ref: null };
      } else if (relG < 10 && (last || !kerb)) {
        const side = marks.near.filter(m => Math.abs(-(m.x - g.x) * gy + (m.y - g.y) * gx) > 1);
        cue = align(E, dir, side, gx, gy, ['front', 'mirror', 'rear']);
      } else if (lane < 10) {
        cue = align(E, dir, marks.lane, Math.cos(sc.lane.th), Math.sin(sc.lane.th), kerb ? (sc.nose ? ['front', 'mirror'] : ['rear', 'mirror']) : ['shoulder', 'mirror']);
      } else if (kerb && dir < 0) {
        // reversing at an angle into the gap: until the front clears the car ahead of it
        const ahead = marks.lane.filter(m => m.end === 'rear bumper' && m.x > sc.gapX + sc.gap - 0.3).sort((a, b) => a.x - b.x)[0];
        if (ahead) {
          const c = Math.cos(E.th), s = Math.sin(E.th), at = car.wheelbase + car.frontOverhang, hw = car.width / 2;
          const err = ahead.x - Math.max(E.x + at * c - hw * s, E.x + at * c + hw * s);
          if (err > -0.1 && err < 0.9) cue = { until: `until your front clears ${ahead.name}`, tag: 'clear', ref: { car: ahead.car } };
        }
      }
      // a straight move at an angle: a part of the car level with a landmark along the aisle or road
      // all the same (a bay line, a parked car's end), or beside the space
      if (!cue && Math.abs(sg.k) < 1e-6) cue = align(E, dir, marks.lane, Math.cos(sc.lane.th), Math.sin(sc.lane.th), ['front', 'mirror', 'rear'])
        || align(E, dir, marks.near.filter(m => Math.abs(-(m.x - g.x) * gy + (m.y - g.y) * gx) > 1), gx, gy, ['front', 'mirror', 'rear']);
      cue = cue || stopCue;
      const d = desc[i];
      Object.assign(d, cue);
      d.move = (d.gear === 'R' ? 'Reverse ' : 'Drive forward ') + cue.until + ' (' + d.dist.toFixed(2) + ' m)';
      d.text = (i + 1) + '. ' + d.steer + '. ' + d.move + '.';
      p = E;
    }
    return desc;
  }

  // ---------------------------------------------------------------------------------
  // Scenarios. Both park on the right-hand side (right-hand traffic).
  // Options (all optional):
  //   target   perpendicular: index of the free bay (0 .. nBays-1)
  //   bayW     perpendicular: bay width in metres
  //   gap      parallel: gap length bumper to bumper
  //   gapX     parallel: x of the rear end of the gap along the kerb
  //   startRel rear-axle x of the start relative to the slot centre, along the lane
  //   startLat offset from the lane centre (m, + = left); startHead heading offset (deg)
  // With seed 0 and no start options the start is the canonical "beside the slot" pose.
  // ---------------------------------------------------------------------------------
  function parkedAt(pose, cls, color) {
    return { pose, car: cls, color, box: carBox(pose, cls) };
  }

  function startPose(opts, rng, seed, lane, slotX, defRel, randRel, latMax) {
    let rel = opts.startRel, lat = opts.startLat || 0, head = opts.startHead || 0, random = false;
    if (rel === undefined || rel === null) {
      if (seed === 0) rel = defRel;
      else { random = true; rel = randRel(); lat = (rng() - 0.5) * 2 * latMax; head = (rng() - 0.5) * 24; }   // skewed, off-centre arrivals
    }
    return { pose: { x: slotX + rel, y: lane.y + lat, th: lane.th + head * DEG }, rel, lat, head, random };
  }

  function perpendicular(seed, opts) {
    const car = opts.car || EGO;
    const rng = mulberry32(seed * 7919 + 13);
    const jit = seed === 0 ? () => 0.5 : rng;
    // Bays scale up for a long or wide vehicle (a camper van needs a deeper, wider bay).
    const bayW = Math.max(opts.bayW || 2.5, car.width + 0.5), bayD = Math.max(5.0, car.length + 0.5), aisle = opts.aisle || AISLE, nBays = 11;
    const target = Math.max(0, Math.min(nBays - 1, opts.target === undefined ? 5 : opts.target | 0));
    const xs = bayW * (target + 0.5);
    const span = nBays * bayW;
    const parked = [], lines = [], curbs = [];
    for (let i = 0; i <= nBays; i++) {
      lines.push({ x1: i * bayW, y1: -bayD, x2: i * bayW, y2: 0, w: 0.12 });
      lines.push({ x1: i * bayW, y1: aisle, x2: i * bayW, y2: aisle + bayD, w: 0.12 });
    }
    lines.push({ x1: 0, y1: -bayD, x2: span, y2: -bayD, w: 0.12 });
    lines.push({ x1: 0, y1: aisle + bayD, x2: span, y2: aisle + bayD, w: 0.12 });
    for (let i = 0; i < nBays; i++) {
      const xc = bayW * (i + 0.5);
      const cls1 = CLASSES[Math.floor(rng() * CLASSES.length)], col1 = pickPaint(rng);
      const j1 = [jit(), jit(), jit()];
      if (i !== target) {
        // Lower row: nose toward the aisle (+y).
        parked.push(parkedAt({
          x: xc + (j1[0] - 0.5) * 0.24,
          y: -bayD + 0.15 + cls1.rearOverhang + j1[1] * 0.25,
          th: Math.PI / 2 + (j1[2] - 0.5) * 4 * DEG,
        }, cls1, col1));
      }
      // Upper row: nose toward the aisle (-y). Random empty bays for realism.
      const cls2 = CLASSES[Math.floor(rng() * CLASSES.length)], col2 = pickPaint(rng);
      const j2 = [jit(), jit(), jit()], empty = rng() < 0.12;
      if (seed !== 0 && empty) continue;
      parked.push(parkedAt({
        x: xc + (j2[0] - 0.5) * 0.24,
        y: aisle + bayD - 0.15 - cls2.rearOverhang - j2[1] * 0.25,
        th: -Math.PI / 2 + (j2[2] - 0.5) * 4 * DEG,
      }, cls2, col2));
    }
    curbs.push({ cx: span / 2, cy: -bayD - 0.45, th: 0, hx: span / 2 + 3, hy: 0.15, h: 0.15 });
    curbs.push({ cx: span / 2, cy: aisle + bayD + 0.45, th: 0, hx: span / 2 + 3, hy: 0.15, h: 0.15 });

    const lane = { y: aisle / 2, th: 0 };
    // Back in: the car ends facing the aisle. Nose in: facing the back line, 20 cm off it.
    const nose = !!opts.nose;
    const goalOf = n => Object.assign(n ? { x: xs, y: -bayD + 0.2 + car.wheelbase + car.frontOverhang, th: -Math.PI / 2 }
      : { x: xs, y: -bayD + 0.2 + car.rearOverhang, th: Math.PI / 2 }, { keepY: aisle + 0.2, comfortY: aisle / 2 + car.width / 2 + COMFORT });   // the noses of the row across stand about there
    // where the car may stop to begin: past the bay to back in, before it to drive in
    const approachOf = n => n ? { xMin: xs - 10, xMax: xs + 3 } : { xMin: xs - 4, xMax: xs + 12 };
    const goal = goalOf(nose);
    const st = startPose(opts, rng, seed, lane, xs, 5.0, () => 1 + rng() * 6, aisle / 2 - car.width / 2 - 0.6);

    const drng = mulberry32(99);   // decor does not change with the seed
    const decor = { trees: [], poles: [], grass: [], buildings: [], dashes: [] };
    decor.grass.push({ cx: span / 2, cy: -bayD - 3.6, w: span + 40, d: 6 });
    decor.grass.push({ cx: span / 2, cy: aisle + bayD + 3.6, w: span + 40, d: 6 });
    for (let x = -12; x <= span + 12; x += 5.2) {
      decor.trees.push({ x: x + (drng() - 0.5), y: -bayD - 2.4 - drng() * 1.5, s: 0.8 + drng() * 0.5 });
      decor.trees.push({ x: x + 2.6 + (drng() - 0.5), y: aisle + bayD + 2.4 + drng() * 1.5, s: 0.8 + drng() * 0.5 });
    }
    decor.poles.push({ x: -1.5, y: -0.6 }, { x: span + 1.5, y: aisle + 0.6 });
    decor.buildings.push({ cx: span / 2, cy: -bayD - 14, w: span + 40, d: 8, h: 9, color: '#8d8a84' });
    decor.buildings.push({ cx: span / 2 + 4, cy: aisle + bayD + 15, w: span, d: 9, h: 13, color: '#9c9890' });

    return finish({
      id: 'perpendicular', nose, title: 'Perpendicular bays, ' + (nose ? 'nose in' : 'back in'),
      blurb: nose ? 'All cars stand side by side facing the aisle. The ego car drives nose first into the free bay.'
        : 'All cars stand side by side facing the aisle. The ego car backs into the free bay so it also ends facing the aisle.',
      seed, car, start: st.pose, startRel: st.rel, startLat: st.lat, startHead: st.head, startRandom: st.random,
      goal, parked, curbs, lines, decor, lane, slotX: xs, target, bayW, nBays, bayD, aisle,
      presets: { enter: -xs - 9, beside: 5.0, past: 13.0 },
      approach: approachOf(nose),
      alt: { nose: !nose, goal: goalOf(!nose), approach: approachOf(!nose) },   // the other way into the same bay
      slot: { cx: xs, cy: -bayD / 2, th: Math.PI / 2, hx: bayD / 2, hy: bayW / 2 },
      ground: { xmin: -40, xmax: span + 40, ymin: -bayD - 22, ymax: aisle + bayD + 22 },
      topView: { xmin: -1.5, xmax: span + 1.5, ymin: -bayD - 1.6, ymax: aisle + bayD + 1.6 },
      orbit: { target: [xs, 0, 0.5] },
    });
  }

  function parallel(seed, opts) {
    const car = opts.car || EGO;
    const rng = mulberry32(seed * 104729 + 7);
    const jit = seed === 0 ? () => 0.5 : rng;
    // Default gap scales with the ego car: length + 2.3 m (random starts: + 1.8 to 3.0 m).
    // Nose first needs more room (the rear wheels cut inside the front ones): + NOSE_EXTRA.
    const nose = !!opts.nose, extra = nose ? NOSE_EXTRA : 0;
    const gap = opts.gap || +(seed === 0 ? car.length + 2.3 + extra : car.length + 1.8 + extra + rng() * 1.2).toFixed(2);
    const gapX = Math.max(-25, Math.min(30, opts.gapX === undefined ? 0 : opts.gapX));
    const laneP = 2.2, laneW = opts.laneW || LANE_W, road = laneP * 2 + laneW * 2;
    const X0 = -50, X1 = 60;
    const parked = [], lines = [], curbs = [];
    const yRow = 0.25;   // kerb clearance of the parked row
    const placeRow = (xFrom, dirSign, xLimit, yBase, heading, oppositeRow) => {
      // Fill a row of cars starting at bumper position xFrom, moving in dirSign.
      let x = xFrom;
      while (dirSign > 0 ? x < xLimit : x > xLimit) {
        const cls = CLASSES[Math.floor(rng() * CLASSES.length)];
        if (oppositeRow && rng() < 0.15) { x += dirSign * (cls.length + 1.5); continue; }
        const L = cls.length;
        const xCenter = x + dirSign * L / 2;
        const thJ = (jit() - 0.5) * 3 * DEG;
        const yC = yBase + (oppositeRow ? -1 : 1) * (cls.width / 2 + (jit() - 0.2) * 0.12);
        // Rear axle from footprint centre: centre - c0 * heading.
        const th = heading + thJ;
        const pose = { x: xCenter - cls.c0 * Math.cos(th), y: yC - cls.c0 * Math.sin(th), th };
        parked.push(parkedAt(pose, cls, pickPaint(rng)));
        x += dirSign * (L + 0.8 + rng() * 0.8);
      }
    };
    // Behind the gap: front bumpers from gapX going -x; ahead: rear bumpers from gapX + gap.
    placeRow(gapX, -1, X0 + 5, yRow, 0, false);
    placeRow(gapX + gap, 1, X1 - 5, yRow, 0, false);
    // Opposite kerb row, facing -x.
    placeRow(X0 + 5, 1, X1 - 5, road - yRow, Math.PI, true);

    const cx = (X0 + X1) / 2, hx = (X1 - X0) / 2;
    curbs.push({ cx, cy: -0.6, th: 0, hx, hy: 0.6, h: 0.14 });
    curbs.push({ cx, cy: road + 0.6, th: 0, hx, hy: 0.6, h: 0.14 });
    // Centre line (dashed) and parking-lane edge lines.
    for (let x = X0; x < X1; x += 6) lines.push({ x1: x, y1: road / 2, x2: x + 3, y2: road / 2, w: 0.12 });
    lines.push({ x1: X0, y1: laneP, x2: X1, y2: laneP, w: 0.1, dim: true });
    lines.push({ x1: X0, y1: road - laneP, x2: X1, y2: road - laneP, w: 0.1, dim: true });

    const slotX = gapX + gap / 2;
    const lane = { y: laneP + laneW / 2, th: 0 };
    const slot = { cx: slotX, cy: yRow + 1.0, th: 0, hx: gap / 2, hy: 1.0 };
    // Into the gap in reverse (back in) or forward (nose in): the step that brings the car
    // into the gap must have that gear (entryOk). keepY: the car keeps to its own side of the
    // road, at most KERB_OVER past the centre line (a nose swinging a little over it, as a
    // driver's does; the whole road up to the far parking lane made plans that pulled across
    // the oncoming lane to save a move).
    const goalOf = n => ({ x: slotX - car.c0, y: yRow + car.width / 2 + 0.05, th: 0,
      entry: { dir: n ? 1 : -1, box: slot, c0: car.c0 }, keepY: road / 2 + KERB_OVER, comfortY: lane.y + car.width / 2 + COMFORT, slack: kerbSlack(gap, car) });
    const approachOf = n => n ? { xMin: slotX - gap / 2 - car.length - 3, xMax: slotX + 1 } : { xMin: slotX - 2, xMax: slotX + gap / 2 + 7 };
    const goal = goalOf(nose);
    const besideRel = gap / 2 + car.rearOverhang + 0.6;
    const st = startPose(opts, rng, seed, lane, slotX, besideRel, () => gap / 2 + car.rearOverhang + (rng() - 0.3) * 2.5, 0.5);

    const drng = mulberry32(77);
    const decor = { trees: [], poles: [], grass: [], buildings: [], dashes: [], arrows: [] };
    decor.sidewalks = [{ cx, cy: -2.6, w: X1 - X0, d: 5.2 }, { cx, cy: road + 2.6, w: X1 - X0, d: 5.2 }];
    for (let x = X0 + 2; x < X1; x += 8) {
      decor.trees.push({ x: x + drng(), y: -2.2, s: 0.75 + drng() * 0.4 });
      decor.trees.push({ x: x + 4 + drng(), y: road + 2.2, s: 0.75 + drng() * 0.4 });
    }
    for (let x = X0 + 6; x < X1; x += 16) decor.poles.push({ x, y: -1.2 }, { x: x + 8, y: road + 1.2 });
    const bcol = ['#a39c90', '#8f969b', '#b0a48f', '#7f878c', '#a8a29a', '#958a7c'];
    for (const side of [-9.5, road + 9.5]) {
      let bx = X0 - 5;
      while (bx < X1 + 5) {
        const w = 8 + drng() * 8;
        decor.buildings.push({ cx: bx + w / 2, cy: side, w: w - 0.3, d: 8, h: 9 + drng() * 9, color: bcol[Math.floor(drng() * bcol.length)] });
        bx += w;
      }
    }

    return finish({
      id: 'parallel', nose, title: 'Parallel kerbside, ' + (nose ? 'nose in' : 'back in'),
      blurb: 'Cars stand nose to tail along the kerb. The ego car ' + (nose ? 'drives forward' : 'reverses') + ' into the gap between two of them. Gap ' + gap.toFixed(2) + ' m bumper to bumper (car ' + car.length.toFixed(2) + ' m).',
      seed, car, gap, gapX, start: st.pose, startRel: st.rel, startLat: st.lat, startHead: st.head, startRandom: st.random,
      goal, parked, curbs, lines, decor, lane, slotX, road, laneP,
      presets: { enter: -26, beside: besideRel, past: gap / 2 + 12 },
      approach: approachOf(nose),
      // the other way into the gap: backing in also fits a gap sized for nose in, not the reverse
      alt: nose ? { nose: false, goal: goalOf(false), approach: approachOf(false) } : null,
      slot,
      ground: { xmin: X0 - 10, xmax: X1 + 10, ymin: -16, ymax: road + 16 },
      topView: { xmin: slotX - 12, xmax: slotX + 14, ymin: -2.2, ymax: road + 1.6 },
      orbit: { target: [slotX, 0, 1.2] },
    });
  }

  function finish(sc) {
    sc.car = sc.car || EGO;
    // Long kerbs are split into short boxes so the bounding-circle broad phase works.
    const kerbBoxes = [];
    for (const c of sc.curbs) {
      const n = Math.max(1, Math.ceil(c.hx / 2));
      const ux = Math.cos(c.th), uy = Math.sin(c.th);
      for (let i = 0; i < n; i++) {
        const off = -c.hx + (2 * i + 1) * c.hx / n;
        kerbBoxes.push({ cx: c.cx + off * ux, cy: c.cy + off * uy, th: c.th, hx: c.hx / n, hy: c.hy });
      }
    }
    // Lamp posts are obstacles too (a 0.4 m square around the 0.2 m base).
    const poleBoxes = ((sc.decor && sc.decor.poles) || []).map(p => ({ cx: p.x, cy: p.y, th: 0, hx: 0.2, hy: 0.2 }));
    sc.obstacles = sc.parked.map(pc => pc.box).concat(kerbBoxes, poleBoxes);
    spreadPaints(sc.parked, sc.seed);
    sc.approach.refs = refStops(sc, sc.car, sc.nose);
    if (sc.alt) sc.alt.approach.refs = refStops(sc, sc.car, sc.alt.nose);
    // A skewed start (random or set by hand) must not touch a parked car: shrink the skew
    // until it is clear.
    for (let i = 0; (sc.startRandom || sc.startLat || sc.startHead) && i < 12 && !poseFree(sc.start, sc.car, sc.obstacles, 0.35); i++) {
      sc.startLat *= 0.7; sc.startHead *= 0.7;
      sc.start = { x: sc.start.x, y: sc.lane.y + sc.startLat, th: sc.lane.th + sc.startHead * DEG };
    }
    return sc;
  }

  // Car park aisle and kerbside driving lane widths (m). 7.0 and 3.5 since 2026-11-29 (were 6.0 and
  // 3.2, the tight end of what car parks and streets have: nose-in bays and kerbside manoeuvres
  // took a shuffle there). perceive.js LOT holds the same values.
  const AISLE = 7.0, LANE_W = 3.5;
  const NOSE_EXTRA = 2.2;    // extra gap a nose-first kerbside entry needs (the rear wheels cut inside)
  const KERB_OVER = 1.0;     // m a kerbside manoeuvre may reach past the centre line
  const COMFORT = 0.8;       // m past the own lane the car may reach before spaceUse counts
  const SCENARIOS = { perpendicular, parallel };
  // Kerbside: how far from the gap's centre the car may end, either way, and still leave
  // KERB_END_CLEAR to both neighbours. Requiring the exact centre instead makes the full-lock
  // S-curve from the lane swing the nose into the car ahead, so most plans would end reverse,
  // reverse, then a forward step of 0.5 to 1.2 m only to centre.
  const KERB_END_CLEAR = 0.35;
  function kerbSlack(gap, car) { return Math.max(0, (gap - car.length) / 2 - KERB_END_CLEAR); }

  function buildScenario(id, seed, opts) { return SCENARIOS[id](seed | 0, opts || {}); }

  // ---------------------------------------------------------------------------------
  // Predicting where to start the manoeuvre. A car arriving in the lane first drives
  // straight along its heading and stops; every stop point in the scenario's approach
  // window is tried (coarse, then refined around the best), each followed by a full
  // plan. The winner has the fewest steps overall (the approach counts as one step),
  // then the usual ranking. Stopping where the car already is counts as a candidate.
  // ---------------------------------------------------------------------------------
  function planApproach(start, goal, obstacles, car, approach, opts) {
    const o = Object.assign({}, DEFAULTS, opts || {}, { goal0: goal });
    const t0 = now();
    const c = Math.cos(start.th);
    const win = approach && Math.abs(c) >= 0.9;
    const s1 = win ? (approach.xMin - start.x) / c : 0, s2 = win ? (approach.xMax - start.x) / c : 0;
    const lo = Math.min(s1, s2), hi = Math.max(s1, s2);
    // Reference points (approach.refs: rear-axle x where a part of the car lines up with a
    // landmark, refStops): a stop there is one the driver can see. Elsewhere it costs a little.
    const refS = win && approach.refs ? approach.refs.map(x => (x - start.x) / c) : [];
    const refCost = s => refS.length && !refS.some(r => Math.abs(r - s) < 0.08) ? o.offRefCost : 0;
    // A direct plan whose first step drives straight ahead is itself an approach: the full-lock
    // completions solve its stop point exactly. skipDirect: the car is moving and cannot stop
    // where it is, so only such a direct plan with its stop inside the window counts.
    const direct = plan(start, goal, obstacles, car, Object.assign({}, o, { timeBudgetMs: 400 }));
    const f0 = direct.ok && direct.segs.length > 1 ? direct.segs[0] : null;
    const ahead = f0 && Math.abs(f0.k) < 1e-6 && f0.s > 0 ? f0.s : 0;
    let best = null;
    if (direct.ok && (!o.skipDirect || (ahead && ahead >= lo - 1e-9 && ahead <= hi + 1e-9))) {
      best = Object.assign({}, direct, { approachS: ahead });
      if (ahead) best.cost += refCost(ahead);
    }
    if (!win) return finishApproach(best, direct, t0, 0);
    const sub = Object.assign({}, o, { timeBudgetMs: 150, maxDepth: 2 });
    // The whole search runs in one frame of the page: when no stop point works (a space too
    // tight for this car, each candidate also retrying with the 8 cm margin), it must give up
    // within a bounded time, not after many seconds.
    const deadline = t0 + (o.approachBudgetMs || 2000);
    let tried = 0;
    const tryS = s => {
      if (Math.abs(s) < o.minSeg || now() > deadline) return;
      const ap = { k: 0, s };
      if (!segFree(start, ap, car, obstacles, o.margin)) return;
      tried++;
      const r = plan(advance(start, 0, s), goal, obstacles, car, sub);
      if (r.ok && !r.segs.length) return;
      if (!r.ok) return;
      // The straight move to the stop point is its own action: a plan that then reverses
      // straight back only undoes it (the direct plan covers that), so it is rejected
      // instead of merged into a net move.
      const f0 = r.segs[0];
      if (f0 && Math.abs(f0.k) < 1e-6 && Math.sign(f0.s) !== Math.sign(s)) return;
      const segs = normalise([ap].concat(r.segs), o.minSeg, 200);
      if (!segs) return;
      const cand = scorePlan(start, segs, car, obstacles, o);
      cand.cost += refCost(s);
      if (!best || cand.cost < best.cost) best = Object.assign(cand, { approachS: s, usedExit: r.usedExit });
    };
    for (const s of refS) if (s >= lo - 1e-9 && s <= hi + 1e-9) tryS(s);
    for (let s = lo; s <= hi + 1e-9; s += 1.0) tryS(s);
    if (best && best.approachS && !refCost(best.approachS)) return finishApproach(best, direct, t0, tried);
    if (best && best.approachS) {
      // refine around the best, inside the window (its near edge can be the braking distance)
      const s0 = best.approachS;
      for (let s = s0 - 0.75; s <= s0 + 0.75 + 1e-9; s += 0.25) if (Math.abs(s - s0) > 1e-9 && s >= lo - 1e-9 && s <= hi + 1e-9) tryS(s);
    }
    return finishApproach(best, direct, t0, tried);
  }

  function finishApproach(best, direct, t0, tried) {
    const ms = now() - t0;
    if (!best) return Object.assign({}, direct, { ok: false, reason: direct.reason || 'no plan found', ms, candidates: tried });
    const r = Object.assign({ ok: true }, best, { ms, candidates: tried });
    r.maneuverStart = r.approachS ? r.segs[0] : null;
    return r;
  }

  // ---------------------------------------------------------------------------------
  // Execution with driver error (used by the tests; the browser animates the same model).
  // The driver sets the wheel by hand, so the wheel error is the human error: sigma times
  // the full-lock wheel angle. The stop is called by the system from measured travel, so
  // the stop error is small and absolute: sigma times 1 m (5% gives 5 cm).
  // ---------------------------------------------------------------------------------
  function perturb(sg, car, sigma, rng) {
    if (!sigma) return { k: sg.k, s: sg.s };
    const fullWheel = car.maxSteer / DEG * car.steeringRatio;
    let w = wheelDegForK(sg.k, car) + gauss(rng) * sigma * fullWheel;
    w = Math.max(-fullWheel, Math.min(fullWheel, w));
    const L = Math.max(0.05, Math.abs(sg.s) + gauss(rng) * sigma * 1.0);
    return { k: kForWheelDeg(w, car), s: Math.sign(sg.s) * L };
  }

  // Monitor during a step: the system watches the car (via the camera) and calls "stop"
  // early when the actual track drifts more than devTol from the planned one, or when the
  // next metre would break the clearance margin. Returns the distance to drive.
  function monitoredLength(pose, planned, exec, car, obstacles, opts) {
    const o = Object.assign({ devTol: 0.3, lookahead: 1.0, margin: 0.10, ds: 0.05 }, opts || {});   // intervene below the 0.15 m planning margin
    const L = Math.abs(exec.s), dir = Math.sign(exec.s);
    for (let d = 0; d < L; d += o.ds) {
      const pa = advance(pose, exec.k, dir * d), pp = advance(pose, planned.k, dir * Math.min(d, Math.abs(planned.s)));
      if (Math.hypot(pa.x - pp.x, pa.y - pp.y) > o.devTol) return { length: d, early: 'drift' };
      const ahead = Math.min(o.lookahead, L - d);
      if (ahead > 0.02 && !segFree(pa, { k: exec.k, s: dir * ahead }, car, obstacles, o.margin, 0.1)) {
        return { length: d, early: 'clearance' };
      }
    }
    return { length: L, early: null };
  }

  // ---------------------------------------------------------------------------------
  // Live adjustment. The driver set the wheel a little differently from the instruction
  // (or the car is slightly off the planned track). Instead of planning from scratch,
  // accept the wheel as it is: the car moves along the arc (k, dir) from `pose`, and we
  // choose where on that arc to stop so that a closed-form completion (CS, SC, CCS) or
  // nothing at all (already comfortably parked) finishes the job in at most maxSteps
  // further steps. Candidates every dd metres up to the free length of the arc; ranked by
  // steps, clearance, closeness to the originally planned stop, final accuracy.
  // Cost: one free-length scan plus a few hundred closed-form evaluations; typically a
  // few milliseconds, so it can run while the car moves.
  // ---------------------------------------------------------------------------------
  function adaptStep(pose, k, dir, goal, obstacles, car, opts) {
    const o = Object.assign({}, DEFAULTS, { maxSteps: 3, dPlanned: null, dMin: 0.1, dMax: 9, dd: 0.1, monitorMargin: 0.10,
      goodPark: GOOD_TOL }, opts || {});
    const t0 = now();
    const free = maxMove(pose, k, dir, o.dMax, car, obstacles, o.monitorMargin);
    const cands = [];
    for (let d = o.dMin; d <= free + 1e-9; d += o.dd) {
      const P = advance(pose, k, dir * d);
      if (parkedOk(P, goal) && entryOk(pose, [{ k, s: dir * d }], goal) && keepOk(pose, [{ k, s: dir * d }], goal, car)) {
        // Stopping here finishes the job. Well centred: best of all; only just inside the
        // tolerance: ranked behind a two-step completion, so a short correction that centres
        // the car wins when one exists.
        const e = goalError(P, goal), G = o.goodPark;
        const good = Math.abs(e.lateral) < G.lateral && Math.abs(e.along) < alongTol(G, goal) && Math.abs(e.heading) < G.heading;
        const err = Math.abs(e.lateral) * 300 + Math.abs(e.along) * 60 + Math.abs(e.heading) / DEG * 20;
        cands.push({ d, segs: [], pre: (good ? 0 : 2500) + err, P });
      }
      for (const comp of completions(P, goal, car.kMax, goal.slack !== undefined)) {
        const segs = normalise(comp, o.minSeg, o.maxSeg);
        if (!segs || !segs.length || segs.length > o.maxSteps) continue;
        // A first completion step with this same wheel and gear is just a later stop.
        if (Math.abs(segs[0].k - k) < 1e-6 && Math.sign(segs[0].s) === dir) continue;
        if (goal.entry && !entryOk(pose, [{ k, s: dir * d }].concat(segs), goal)) continue;
        if (!keepOk(pose, [{ k, s: dir * d }].concat(segs), goal, car)) continue;
        const len = segs.reduce((a, sg) => a + Math.abs(sg.s), 0);
        const dev = o.dPlanned === null ? 0 : Math.abs(d - o.dPlanned);
        cands.push({ d, segs, pre: segs.length * 1000 + dev * 25 + gearChanges(segs) * 40 + len + partials(segs, car) * o.partialCost + 200 * (comp.off || 0), P });
      }
    }
    cands.sort((A, B) => A.pre - B.pre);
    let best = null, checked = 0;
    for (const c of cands) {
      if (best && c.segs.length > best.segs.length) break;
      if (!pathFree(c.P, c.segs, car, obstacles, o.margin)) continue;
      if (!pathFree(c.P, c.segs, car, obstacles, o.margin, 0.05)) continue;
      let clearance = o.margin;
      for (const m of o.clearanceLevels) if (pathFree(c.P, c.segs, car, obstacles, m)) { clearance = m; break; }
      const cost = c.pre + (o.clearanceLevels[0] - clearance) * 800;
      if (!best || cost < best.cost) best = { d: c.d, segs: c.segs, steps: c.segs.length, clearance, cost };
      if (++checked >= 8) break;
    }
    const ms = now() - t0;
    if (!best) return { ok: false, ms, free, candidates: cands.length };
    return Object.assign({ ok: true, ms, free, candidates: cands.length }, best);
  }

  function goalError(p, g) {
    const c = Math.cos(g.th), s = Math.sin(g.th);
    const dx = p.x - g.x, dy = p.y - g.y;
    return { along: dx * c + dy * s, lateral: -dx * s + dy * c, heading: wrap(p.th - g.th) };
  }

  // "Comfortably parked": inside the slot within these tolerances (no exact pose needed).
  // Kerbside the along tolerance is at least the goal's slack (room at both ends, see search).
  const PARKED_TOL = { lateral: 0.25, along: 0.5, heading: 5 * DEG };
  const alongTol = (T, g) => Math.max(T.along, g.slack || 0);
  function parkedOk(p, g) {
    const e = goalError(p, g);
    return Math.abs(e.lateral) < PARKED_TOL.lateral && Math.abs(e.along) < alongTol(PARKED_TOL, g) && Math.abs(e.heading) < PARKED_TOL.heading;
  }
  // "Well parked": good enough to skip the steps that are left (they would only centre it).
  const GOOD_TOL = { lateral: 0.12, along: 0.25, heading: 2.5 * DEG };
  function parkedWell(p, g) {
    const e = goalError(p, g);
    return Math.abs(e.lateral) < GOOD_TOL.lateral && Math.abs(e.along) < alongTol(GOOD_TOL, g) && Math.abs(e.heading) < GOOD_TOL.heading;
  }

  return {
    DEG, EGO, CLASSES, CAR_MODELS, PAINTS, pickPaint, spreadPaints, pickModel, PARKED_TOL, makeCar, advance, poseAlong, carBox, boxesOverlap, poseFree, segFree,
    pathFree, completions, plan, planApproach, describe, cues, egoParts, refStops, sceneMarks, isPartial, quarterTurns, wheelDegForK, kForWheelDeg, buildScenario,
    perturb, monitoredLength, adaptStep, goalError, parkedOk, parkedWell, GOOD_TOL, kerbSlack, KERB_END_CLEAR, mulberry32, wrap, DEFAULTS,
  };
});
