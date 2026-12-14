/* perceive.js: perception for parking_helper. Finds the parking space from what the rear
 * sensors deliver, instead of reading it from the simulator.
 *
 * Two sensors, both mounted where the rear camera sits:
 *   camera  the wide-angle colour image (the image the driver sees, unmirrored). Classic
 *           pipeline: inverse perspective mapping (IPM) to a bird's-eye grid through the
 *           calibrated camera model, then paint and free-space cues.
 *   depth   a depth image (stereo or time-of-flight camera, or a scanning LiDAR) at the
 *           same mount: back-projected to 3D points, ground removed by height, obstacles
 *           as an occupancy grid.
 *
 * Everything is in the car frame at the moment of capture: origin at the rear-axle centre,
 * x forward, y to the left, z up; th = heading CCW from +x. The caller turns the result
 * into world coordinates with the car pose (odometry).
 *
 * Classic script: window.Perceive in a browser, module.exports in Node.
 */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.Perceive = api;
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const DEG = Math.PI / 180;

  // ---------------------------------------------------------------------------------
  // Camera model. A pinhole (vertical field of view, aspect) followed by the same radial
  // barrel distortion the simulator renders: an output pixel at normalised radius r_o
  // samples the pinhole image at r_s = r_o (1 + k r_o^2) / (1 + k r_max^2). Calibration is
  // the one-time anchoring step: height, pitch and lens are known.
  // ---------------------------------------------------------------------------------
  function cameraModel(car, o) {
    o = o || {};
    return {
      H: car.camHeight, pitch: car.camPitch, back: car.rearOverhang + 0.04,
      vfov: (o.vfov || 78) * DEG, aspect: o.aspect || 16 / 9, k: o.k === undefined ? 0.42 : o.k,
      w: o.w || 640, h: o.h || 360,
    };
  }

  // Car-frame point (x, y, z) to camera axes: f forward (along the optical axis), r right
  // in the raw (unmirrored) image, u up. Looking backwards, the image right is the car's left.
  function toCam(cam, x, y, z) {
    const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    const dx = x + cam.back, dy = y, dz = z - cam.H;
    return { f: -dx * cp - dz * sp, r: dy, u: -dx * sp + dz * cp };
  }

  // Normalised radius of the distorted output for a pinhole radius rs (Newton on the cubic).
  function undistortRadius(cam, rs) {
    const C = 1 + cam.k * (0.25 * cam.aspect * cam.aspect + 0.25);
    let r = rs;
    for (let i = 0; i < 8; i++) {
      const g = r * (1 + cam.k * r * r) / C - rs, dg = (1 + 3 * cam.k * r * r) / C;
      r -= g / dg;
    }
    return r;
  }

  // Car-frame point to pixel (column, row from the top) of the distorted image, or null.
  function project(cam, x, y, z) {
    const c = toCam(cam, x, y, z);
    if (c.f < 0.05) return null;
    const t = Math.tan(cam.vfov / 2);
    const nx = c.r / c.f / (t * cam.aspect), ny = c.u / c.f / t;    // pinhole NDC, -1..1
    if (Math.abs(nx) > 1.5 || Math.abs(ny) > 1.5) return null;
    // NDC to the centred, aspect-scaled frame of the lens model (0.5 = half height).
    const sx = nx * 0.5 * cam.aspect, sy = ny * 0.5;
    const rs = Math.hypot(sx, sy);
    const ro = rs > 1e-9 ? undistortRadius(cam, rs) : 0;
    const f = rs > 1e-9 ? ro / rs : 1;
    const ox = sx * f / cam.aspect + 0.5, oy = sy * f + 0.5;        // output uv
    if (ox < 0 || ox >= 1 || oy < 0 || oy >= 1) return null;
    return { px: ox * cam.w, py: (1 - oy) * cam.h };
  }

  // Ray through a pixel (inverse of project), as a unit direction in the car frame.
  function pixelRay(cam, px, py) {
    const ox = px / cam.w - 0.5, oy = 0.5 - py / cam.h;
    const dx = ox * cam.aspect, dy = oy, ro2 = dx * dx + dy * dy;
    const C = 1 + cam.k * (0.25 * cam.aspect * cam.aspect + 0.25);
    const s = (1 + cam.k * ro2) / C;
    const nx = dx * s / (0.5 * cam.aspect), ny = dy * s / 0.5;
    const t = Math.tan(cam.vfov / 2);
    const r = nx * t * cam.aspect, u = ny * t;             // per unit forward
    const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    // camera axes in the car frame: f = (-cp, 0, -sp), r = (0, 1, 0), u = (-sp, 0, cp)
    const vx = -cp - u * sp, vy = r, vz = -sp + u * cp, n = Math.hypot(vx, vy, vz);
    return { x: vx / n, y: vy / n, z: vz / n };
  }

  // ---------------------------------------------------------------------------------
  // Inverse perspective mapping: a bird's-eye grid on the ground behind the car. The
  // lookup table (grid cell -> image pixel) depends only on the calibration, so it is
  // built once; applying it is one memory read per cell.
  // ---------------------------------------------------------------------------------
  function ipmGrid(cam, o) {
    o = o || {};
    const res = o.res || 0.05, x0 = -cam.back - (o.depth || 14), x1 = -cam.back - 0.2;
    const y0 = -(o.side || 8), y1 = o.side || 8;
    const nx = Math.round((x1 - x0) / res), ny = Math.round((y1 - y0) / res);
    const lut = new Int32Array(nx * ny).fill(-1);
    for (let i = 0; i < nx; i++) {
      const x = x1 - (i + 0.5) * res;                  // row i: distance behind the camera grows
      for (let j = 0; j < ny; j++) {
        const y = y1 - (j + 0.5) * res;                // column j: from the car's left to its right
        const p = project(cam, x, y, 0);
        if (p) lut[i * ny + j] = Math.min(cam.h - 1, Math.floor(p.py)) * cam.w + Math.min(cam.w - 1, Math.floor(p.px));
      }
    }
    return { res, x0, x1, y0, y1, nx, ny, lut,
      cell: (x, y) => { const i = Math.floor((x1 - x) / res), j = Math.floor((y1 - y) / res); return i >= 0 && i < nx && j >= 0 && j < ny ? i * ny + j : -1; },
      at: (i, j) => ({ x: x1 - (i + 0.5) * res, y: y1 - (j + 0.5) * res }) };
  }

  // Apply the IPM: per cell r, g, b (0..255) and luminance; NaN where the ground is not imaged.
  function ipmSample(grid, img) {
    const n = grid.nx * grid.ny, rgb = new Float32Array(n * 3), lum = new Float32Array(n);
    for (let c = 0; c < n; c++) {
      const p = grid.lut[c];
      if (p < 0) { lum[c] = NaN; rgb[3 * c] = rgb[3 * c + 1] = rgb[3 * c + 2] = NaN; continue; }
      const r = img.data[4 * p], g = img.data[4 * p + 1], b = img.data[4 * p + 2];
      rgb[3 * c] = r; rgb[3 * c + 1] = g; rgb[3 * c + 2] = b;
      lum[c] = 0.299 * r + 0.587 * g + 0.114 * b;
    }
    return { rgb, lum };
  }


  // ---------------------------------------------------------------------------------
  // Paint: thin bright ridges in the bird's-eye grid. A cell is paint when it is brighter
  // than the cells 20 cm away on both sides, across either grid axis (lines are 10 to
  // 12 cm wide). Returns the car-frame points of the paint cells.
  // ---------------------------------------------------------------------------------
  function paintPoints(grid, lum, o) {
    o = o || {};
    const { nx, ny } = grid, d = o.d || 4, T = o.T || 22, pts = [];
    const mask = new Uint8Array(nx * ny);
    for (let i = d; i < nx - d; i++) for (let j = d; j < ny - d; j++) {
      const c = i * ny + j, L = lum[c];
      if (!(L > 0)) continue;
      const a = lum[c - d], b = lum[c + d], u = lum[c - d * ny], w = lum[c + d * ny];
      const rh = a >= 0 && b >= 0 ? Math.min(L - a, L - b) : -1, rv = u >= 0 && w >= 0 ? Math.min(L - u, L - w) : -1;
      if (Math.max(rh, rv) > T) { mask[c] = 1; pts.push(grid.at(i, j)); }
    }
    return { pts, mask };
  }

  // Straight lines of one family (parallel, unknown spacing) by a projection search: for
  // each direction phi near phi0, project the points across the direction and keep the
  // direction with the sharpest histogram. Peaks are the lines; along each, the points
  // split into segments at gaps over 0.5 m.
  function findLines(pts, phi0, span, o) {
    o = o || {};
    const bin = 0.05, step = 0.5 * DEG, minPts = o.minPts || 24;
    // The direction search counts into a typed array (bins -K..K: |x n_x + y n_y| <= |x| + |y|)
    // and keeps the score, the sum of squared counts, as it fills (a count going from c to c + 1
    // adds 2c + 1). Integers, so the scores are exact: it runs
    // some 40 directions over every paint point of every frame, and the whole camera tracker
    // takes about 45 ms a frame on a laptop (72 ms with a Map).
    const n = pts.length, X = new Float64Array(n), Y = new Float64Array(n), bins = new Int32Array(n);
    let R = 0;
    for (let i = 0; i < n; i++) { X[i] = pts[i].x; Y[i] = pts[i].y; R = Math.max(R, Math.abs(X[i]) + Math.abs(Y[i])); }
    const K = Math.ceil(R / bin) + 2, count = new Int32Array(2 * K + 1);
    let best = null;
    for (let phi = phi0 - span; phi <= phi0 + span + 1e-9; phi += step) {
      const nxv = -Math.sin(phi), nyv = Math.cos(phi);
      let score = 0;
      for (let i = 0; i < n; i++) { const k = Math.round((X[i] * nxv + Y[i] * nyv) / bin) + K; bins[i] = k; score += 2 * count[k] + 1; count[k]++; }
      for (let i = 0; i < n; i++) count[bins[i]] = 0;
      if (!best || score > best.score) best = { phi, score };
    }
    if (!best) return { phi: phi0, lines: [] };
    const phi = best.phi, ux = Math.cos(phi), uy = Math.sin(phi), nxv = -uy, nyv = ux;
    const h = new Map();
    for (const p of pts) { const k = Math.round((p.x * nxv + p.y * nyv) / bin); h.set(k, (h.get(k) || 0) + 1); }
    const sm = k => (h.get(k - 1) || 0) + 2 * (h.get(k) || 0) + (h.get(k + 1) || 0);
    const peaks = [];
    for (const k of h.keys()) {
      const v = sm(k);
      if (v < 2 * minPts) continue;
      let isMax = true;
      for (let q = k - 4; q <= k + 4 && isMax; q++) if (q !== k && (sm(q) > v || (sm(q) === v && q < k))) isMax = false;
      if (isMax) peaks.push(k);
    }
    const lines = [];
    for (const k of peaks) {
      const u0 = k * bin, sel = [];
      for (const p of pts) { const u = p.x * nxv + p.y * nyv; if (Math.abs(u - u0) < 0.1) sel.push({ u, v: p.x * ux + p.y * uy }); }
      if (sel.length < minPts) continue;
      const u = sel.reduce((a, q) => a + q.u, 0) / sel.length;
      sel.sort((A, B) => A.v - B.v);
      const segs = [];
      let s0 = sel[0].v, prev = sel[0].v, n = 1;
      const close = () => { if (prev - s0 >= (o.minLen || 0.6) && n >= minPts) segs.push({ v0: s0, v1: prev, n }); };
      for (let i = 1; i < sel.length; i++) {
        if (sel[i].v - prev > 0.5) { close(); s0 = sel[i].v; n = 0; }
        prev = sel[i].v; n++;
      }
      close();
      for (const sg of segs) lines.push({ u, v0: sg.v0, v1: sg.v1, n: sg.n });
    }
    lines.sort((A, B) => A.u - B.u);
    return { phi, ux, uy, nx: nxv, ny: nyv, lines, score: best.score };
  }


  // ---------------------------------------------------------------------------------
  // Ground consistency between two frames (the classic IPM-difference cue): warp the
  // earlier bird's-eye grid into the current car frame with the odometry and compare.
  // Paint and asphalt lie on the ground and match; anything above the ground (car bodies)
  // is projected differently from the two viewpoints and does not. Returns |dI| per cell.
  // ---------------------------------------------------------------------------------
  // 3 x 3 mean; NaN where any of the nine is NaN (NaN carries through the sum). Unrolled: about
  // three times faster than the plain double loop, with the nine added in the same order.
  function blur3(grid, a) {
    const { nx, ny } = grid, o = new Float32Array(a.length).fill(NaN);
    for (let i = 1; i < nx - 1; i++) {
      const r0 = (i - 1) * ny, r1 = i * ny, r2 = (i + 1) * ny;
      for (let j = 1; j < ny - 1; j++) {
        const s = 0 + a[r0 + j - 1] + a[r0 + j] + a[r0 + j + 1] + a[r1 + j - 1] + a[r1 + j] + a[r1 + j + 1] + a[r2 + j - 1] + a[r2 + j] + a[r2 + j + 1];
        o[r1 + j] = s / 9;
      }
    }
    return o;
  }
  function frameFeatures(grid, ip, pose) {
    const n = grid.nx * grid.ny, ch = new Float32Array(n);
    for (let c = 0; c < n; c++) ch[c] = ip.rgb[3 * c + 2] - ip.rgb[3 * c];
    return { pose: { x: pose.x, y: pose.y, th: pose.th }, L: blur3(grid, ip.lum), C: blur3(grid, ch) };
  }
  function consistency(grid, A, B) {
    const out = new Float32Array(grid.nx * grid.ny).fill(NaN), P = B.pose, Q = A.pose;
    const c1 = Math.cos(P.th), s1 = Math.sin(P.th), c2 = Math.cos(Q.th), s2 = Math.sin(Q.th);
    for (let i = 0; i < grid.nx; i++) for (let j = 0; j < grid.ny; j++) {
      const c = i * grid.ny + j;
      if (!(B.L[c] >= 0)) continue;
      const q = grid.at(i, j), wx = P.x + q.x * c1 - q.y * s1, wy = P.y + q.x * s1 + q.y * c1;
      const k = grid.cell((wx - Q.x) * c2 + (wy - Q.y) * s2, -(wx - Q.x) * s2 + (wy - Q.y) * c2);
      if (k < 0 || !(A.L[k] >= 0)) continue;
      out[c] = Math.abs(B.L[c] - A.L[k]) + Math.abs(B.C[c] - A.C[k]);
    }
    return out;
  }
  const RAISED = 16;      // |dL| + |d(b - r)| above which a cell is not ground

  // ---------------------------------------------------------------------------------
  // World evidence grid (odometry frame, 10 cm): per cell, how much it was observed and
  // how much of that looked raised (camera) or was an obstacle return (depth).
  // ---------------------------------------------------------------------------------
  function evidenceGrid(cx, cy, half, res) {
    res = res || 0.1; half = half || 30;
    const n = Math.round(2 * half / res), obs = new Float32Array(n * n), hit = new Float32Array(n * n);
    const x0 = cx - half, y0 = cy - half;
    const idx = (x, y) => { const i = Math.floor((x - x0) / res), j = Math.floor((y - y0) / res); return i >= 0 && i < n && j >= 0 && j < n ? i * n + j : -1; };
    return {
      res, n, x0, y0, obs, hit, idx,
      add(x, y, raised, w) { const k = idx(x, y); if (k >= 0) { obs[k] += w || 1; if (raised) hit[k] += w || 1; } },
      // raised ratio and coverage over a rectangle given in a frame F (s, t ranges)
      region(F, sA, sB, tA, tB) {
        let o = 0, h = 0, cells = 0, seen = 0;
        for (let s = sA + res / 2; s < sB; s += res) for (let t = tA + res / 2; t < tB; t += res) {
          const k = idx(F.ox + s * F.rx - t * F.ry, F.oy + s * F.ry + t * F.rx);
          cells++;
          if (k < 0 || obs[k] <= 0) continue;
          seen++; o += obs[k]; h += hit[k];
        }
        return { ratio: o ? h / o : NaN, coverage: cells ? seen / cells : 0 };
      },
    };
  }

  // Frame F along the parking row: origin (ox, oy), r = (rx, ry) along the road in the
  // direction of travel, n = (-ry, rx) to its left (from the parking row toward the road).
  // s is the coordinate along r, t along n.
  function frameF(ox, oy, phi) { return { ox, oy, rx: Math.cos(phi), ry: Math.sin(phi), phi }; }
  const toF = (F, x, y) => ({ s: (x - F.ox) * F.rx + (y - F.oy) * F.ry, t: -(x - F.ox) * F.ry + (y - F.oy) * F.rx });
  const fromF = (F, s, t) => ({ x: F.ox + s * F.rx - t * F.ry, y: F.oy + s * F.ry + t * F.rx });
  const carToWorld = (P, x, y) => ({ x: P.x + x * Math.cos(P.th) - y * Math.sin(P.th), y: P.y + x * Math.sin(P.th) + y * Math.cos(P.th) });
  const camS = (F, pose, cam) => toF(F, pose.x - cam.back * Math.cos(pose.th), pose.y - cam.back * Math.sin(pose.th)).s;
  const turnF = (st, phiW) => {
    // the row direction is refined slowly as the lines are seen from more poses
    const d = Math.atan2(Math.sin(phiW - st.F.phi), Math.cos(phiW - st.F.phi));
    if (Math.abs(d) < 5 * DEG) Object.assign(st.F, frameF(st.F.ox, st.F.oy, st.F.phi + d / Math.min(10, st.frames)));
  };

  // Running clusters of scalar observations (line positions and the like).
  function clusterAdd(list, v, tol) {
    let best = null;
    for (const c of list) if (Math.abs(c.v - v) < tol && (!best || Math.abs(c.v - v) < Math.abs(best.v - v))) best = c;
    if (best) { best.v = (best.v * best.n + v) / (best.n + 1); best.n++; }
    else list.push({ v, n: 1 });
  }
  const strongest = list => list.reduce((a, c) => (c.n > a.n ? c : a), { n: 0, v: NaN });
  const median = a => { if (!a.length) return NaN; const s = a.slice().sort((p, q) => p - q); return s[s.length >> 1]; };
  const pct = (a, q) => { if (!a.length) return NaN; const s = a.slice().sort((p, r) => p - r); return s[Math.min(s.length - 1, Math.floor(q * s.length))]; };

  // ---------------------------------------------------------------------------------
  // Camera tracker (classic). Fed one frame at a time with the car pose (odometry).
  //   perpendicular: bay lines and their entrance ends from paint; which bay is free from
  //     the ground-consistency evidence; back line from paint; aisle width from the
  //     opposite row's line ends.
  //   parallel: the parking-lane line from paint, the kerb from the brightness step up to
  //     the pavement, the gap from the consistency evidence along the parking lane, and
  //     its two ends corrected for height by motion stereo across frames.
  // ---------------------------------------------------------------------------------
  // `car` carries the mount the detector assumes (camHeight, camPitch); the caller may pass
  // one that differs from the true mount to test the sensitivity to calibration errors.
  function cameraTracker(kind, car, o) {
    o = o || {};
    const cam = cameraModel(car, { w: o.w, h: o.h });
    const grid = ipmGrid(cam, { res: 0.05, depth: 14, side: 8 });
    const st = { kind, car, cam, grid, base: o.base || 0.5 * car.camHeight, ev: null, F: null, sight: [], near: [], lines: [], ent: [], back: [], opp: [], lane: [], ctr: [], kerb: [],
      frames: 0, result: { ok: false, reason: 'looking' } };
    st.update = (img, pose) => cameraUpdate(st, img, pose);
    // st.target: a world point {x, y} where another system reports the free space (see
    // perpCamera); st.lockOn(det): from now on refine that detection (see refineBay).
    st.lockOn = det => { st.lock = det.kind === 'perpendicular' ? lockBay(det) : null; st.refined = null; };
    return st;
  }

  function cameraUpdate(st, img, pose) {
    const t0 = now();
    const { grid } = st;
    st.frames++;
    const ip = ipmSample(grid, img);
    if (st.lock) {
      // parking: paint only, measured against the locked bay
      const pp = paintPoints(grid, ip.lum);
      st.ip = ip; st.cons = null; st.paint = pp; st.pose = { ...pose };
      st.refined = refineBay(st, pp, pose);
      st.result.ms = now() - t0;
      return st.result;
    }
    const cur = frameFeatures(grid, ip, pose);
    if (!st.ev) st.ev = evidenceGrid(pose.x, pose.y, 30, 0.1);
    // compare with the latest earlier frame at least BASE metres back: parallax grows with
    // the baseline (and shrinks with camera height), and a uniform car panel only shows up
    // once it has shifted visibly
    const BASE = st.base, dist = f => Math.hypot(pose.x - f.pose.x, pose.y - f.pose.y);
    st.hist = (st.hist || []).filter(f => dist(f) < BASE + 1.0);
    let key = null;
    for (const f of st.hist) if (dist(f) >= BASE && (!key || dist(f) < dist(key))) key = f;
    if (!st.hist.length || dist(st.hist[st.hist.length - 1]) >= 0.2) st.hist.push(cur);
    let cons = null;
    if (key) {
      cons = consistency(grid, key, cur);
      const c = Math.cos(pose.th), s = Math.sin(pose.th);
      for (let i = 0; i < grid.nx; i += 2) for (let j = 0; j < grid.ny; j += 2) {
        const v = cons[i * grid.ny + j];
        if (!(v >= 0)) continue;
        const q = grid.at(i, j);
        st.ev.add(pose.x + q.x * c - q.y * s, pose.y + q.x * s + q.y * c, v > RAISED);
      }
    }
    st.ip = ip; st.cons = cons; st.pose = { ...pose };
    const pp = paintPoints(grid, ip.lum);
    st.paint = pp;
    if (st.kind === 'perpendicular') perpCamera(st, pp, pose);
    else parallelCamera(st, pp, pose, cons, ip);
    st.result.ms = now() - t0;
    st.result.frames = st.frames;
    return st.result;
  }

  function perpCamera(st, pp, pose) {
    const { car } = st;
    const fl = findLines(pp.pts, 90 * DEG, 25 * DEG);
    st.fl = fl;
    // lines run along (ux, uy), toward the car's left; v < 0 is the right-hand row
    const right = fl.lines.filter(l => l.v1 < -1.0 && l.v1 - l.v0 > 0.8), left = fl.lines.filter(l => l.v0 > 1.0 && l.v1 - l.v0 > 0.8);
    if (right.length < 2) { if (!st.result.ok) st.result = { ok: false, reason: 'looking for bay lines' }; return; }
    // entrance (aisle edge): the most common position of the right lines' near ends
    let vBest = NaN, nBest = 0;
    for (const a of right) { const n = right.filter(b => Math.abs(b.v1 - a.v1) < 0.25).length; if (n > nBest) { nBest = n; vBest = a.v1; } }
    if (nBest < 2) { if (!st.result.ok) st.result = { ok: false, reason: 'looking for bay lines' }; return; }
    const near = right.filter(b => Math.abs(b.v1 - vBest) < 0.25);
    const vE = near.reduce((a, b) => a + b.v1, 0) / near.length;
    const W = (u, v) => carToWorld(pose, fl.nx * u + fl.ux * v, fl.ny * u + fl.uy * v);
    // F: r along the row in the direction of travel, n toward the aisle
    const phiW = pose.th + Math.atan2(fl.uy, fl.ux) - Math.PI / 2;
    if (!st.F) { const e = W(near[0].u, vE); st.F = frameF(e.x, e.y, phiW); } else turnF(st, phiW);
    const F = st.F;
    for (const l of near) {
      const q = W(l.u, vE), f = toF(F, q.x, q.y);
      clusterAdd(st.lines, f.s, 0.25); clusterAdd(st.ent, f.t, 0.4);
    }
    for (const l of left) { const q = W(l.u, l.v0), f = toF(F, q.x, q.y); clusterAdd(st.opp, f.t, 0.4); }
    const tE = strongest(st.ent).v;
    // Bay lines form a regular grid: fit the spacing and offset to the line observations
    // (weighted by how often each was seen), then keep the grid lines that were observed.
    const obsL = st.lines.filter(c => c.n >= 2);
    let grid = null;
    for (let w = Math.max(2.1, car.width + 0.35); w <= 4.0; w += 0.01) {
      for (const ref of obsL) {
        let score = 0;
        for (const c of obsL) { const k = Math.round((c.v - ref.v) / w), d = Math.abs(c.v - ref.v - k * w); if (d < 0.12) score += c.n * (1 - d / 0.12); }
        if (!grid || score > grid.score) grid = { w, off: ref.v, score };
      }
    }
    const lines = [];
    if (grid) {
      const sMin = Math.min(...obsL.map(c => c.v)), sMax = Math.max(...obsL.map(c => c.v));
      for (let k = Math.floor((sMin - grid.off) / grid.w); grid.off + k * grid.w <= sMax + 0.01; k++) {
        const g = grid.off + k * grid.w, sup = obsL.filter(c => Math.abs(c.v - g) < 0.15);
        if (sup.reduce((a, c) => a + c.n, 0) >= 3) lines.push(sup.reduce((a, c) => a + c.v * c.n, 0) / sup.reduce((a, c) => a + c.n, 0));
      }
    }
    // Which bay is free. A bay comes into view at the edge of the wide-angle image, and in
    // those first frames the camera looks almost straight into it. Then a free bay's deep
    // part (1.6 to 4 m in) is ground in the consistency map, while a parked car is raised
    // there. Later, oblique views mix in the neighbours (their bodies hide the free bay)
    // and the view under the parked cars, so only the first sightings are used.
    const bays = [];
    if (grid && st.cons) {
      const cons = st.cons, g = st.grid, c = Math.cos(pose.th), sn = Math.sin(pose.th), sc0 = camS(F, pose, st.cam);
      const k0 = Math.floor((sc0 - 14 - grid.off) / grid.w), k1 = Math.floor((sc0 + 1 - grid.off) / grid.w);
      const stat = new Map();
      for (let i = 0; i < g.nx; i++) for (let j = 0; j < g.ny; j++) {
        const v = cons[i * g.ny + j];
        if (!(v >= 0)) continue;
        const q = g.at(i, j), f = toF(F, pose.x + q.x * c - q.y * sn, pose.y + q.x * sn + q.y * c);
        if (f.t > tE - 1.6 || f.t < tE - 4.0) continue;
        const k = Math.floor((f.s - grid.off) / grid.w), u = f.s - grid.off - k * grid.w;
        if (k < k0 || k > k1 || u < 0.35 || u > grid.w - 0.35) continue;
        const e = stat.get(k) || { n: 0, r: 0 }; e.n++; if (v > RAISED) e.r++; stat.set(k, e);
      }
      for (const [k, e] of stat) {
        if (e.n < 150) continue;
        const sMid = grid.off + (k + 0.5) * grid.w;
        let rec = st.sight.find(q => Math.abs(q.s - sMid) < 0.5);
        if (!rec) st.sight.push(rec = { s: sMid, r: [] });
        rec.s = sMid; rec.r.push(e.r / e.n);
      }
    }
    for (let i = 0; i + 1 < lines.length; i++) {
      const a = lines[i], b = lines[i + 1], w = b - a;
      if (w < Math.max(2.1, car.width + 0.35) || w > 4.0) continue;
      const rec = st.sight.find(q => Math.abs(q.s - (a + b) / 2) < 0.5);
      const first = rec ? rec.r.slice(0, 3) : [];
      // a low camera gets one clean look (later views are oblique and hidden by the
      // neighbours); a high one looks down into the bay and must see it clean three times
      const clean = car.camHeight > 1.5 ? 3 : 1;
      bays.push({ s0: a, s1: b, w, first, free: first.length >= Math.max(2, clean) && first.slice(0, clean).every(v => v <= 0.01), score: first.reduce((x, v) => x + v, 0) });
    }
    st.bays = bays;
    const sc = camS(F, pose, st.cam);
    // Reported space (another system says where the free bay is, roughly): the painted bay
    // around that point, once the camera is 2.5 m past its centre and sees both its lines;
    // the occupancy test above is not needed. Otherwise the best bay the test calls free.
    let free;
    if (st.target) {
      const q = toF(F, st.target.x, st.target.y);
      free = bays.filter(b => q.s > b.s0 && q.s < b.s1 && (b.s0 + b.s1) / 2 < sc - 2.5);
    } else free = bays.filter(b => b.free && (b.s0 + b.s1) / 2 < sc + 1.0).sort((A, B) => A.score - B.score);
    // the painted bay at a given world point, whatever the occupancy test says (used when
    // another sensor has found the space first)
    st.bayAt = (x, y) => {
      const q = toF(F, x, y), b = bays.find(bb => q.s > bb.s0 && q.s < bb.s1);
      if (!b) return null;
      const backC = strongest(st.back), tBackLine = backC.n ? backC.v : tE - Math.max(5.0, car.length + 0.5);
      const oppC = strongest(st.opp.filter(c => c.v > tE + 4));
      return { ok: true, kind: 'perpendicular', F: { ...F }, s0: b.s0 + 0.06, s1: b.s1 - 0.06, tFront: tE, tKerb: tBackLine - 0.3, tGoal: tBackLine + 0.2,
        backSeen: !!backC.n, tOpp: oppC.n ? oppC.v : tE + LOT.aisle, oppSeen: !!oppC.n };
    };
    if (!free.length) { if (!st.result.ok) st.result = { ok: false, reason: st.target ? 'reported bay not in view yet' : 'no free bay yet', F: { ...F } }; return; }
    const bay = free[0];
    // back line: paint running along the row across the chosen bay, at least a car length
    // (and 4.5 m) deep, at most 7.5 m; it
    // must cover most of the bay's width (a stray bright edge on a car does not)
    const h = new Map();
    for (const p of pp.pts) {
      const q = carToWorld(pose, p.x, p.y), f = toF(F, q.x, q.y);
      if (f.s > bay.s0 + 0.3 && f.s < bay.s1 - 0.3 && f.t < tE - Math.max(4.5, car.length) && f.t > tE - 7.5) {
        const k = Math.round(f.t / 0.1);
        if (!h.has(k)) h.set(k, new Set());
        h.get(k).add(Math.floor(f.s / 0.1));
      }
    }
    let bk = null;
    for (const [k, set] of h) if (!bk || set.size > bk[1]) bk = [k, set.size];
    if (bk && bk[1] >= 0.6 * (bay.s1 - bay.s0 - 0.6) / 0.1) clusterAdd(st.back, bk[0] * 0.1, 0.3);
    const backC = strongest(st.back), tBackLine = backC.n ? backC.v : tE - Math.max(5.0, car.length + 0.5);
    const oppC = strongest(st.opp.filter(c => c.v > tE + 4));
    st.result = {
      ok: true, kind: 'perpendicular', F: { ...F }, s0: bay.s0 + 0.06, s1: bay.s1 - 0.06, tFront: tE,
      tKerb: tBackLine - 0.3, tGoal: tBackLine + 0.2, backSeen: !!backC.n,
      tOpp: oppC.n ? oppC.v : tE + LOT.aisle, oppSeen: !!oppC.n, bays, lines, reported: !!st.target,
    };
  }

  function parallelCamera(st, pp, pose, cons, ip) {
    const { car, cam, grid } = st;
    const fl = findLines(pp.pts, 0, 20 * DEG, { minLen: 1.0 });
    st.fl = fl;
    // parking-lane line: the long line nearest the car on its right; centre line on its left
    const right = fl.lines.filter(l => l.u < -0.9 && l.u > -3.5 && l.v1 - l.v0 > 2).sort((a, b) => b.u - a.u);
    const left = fl.lines.filter(l => l.u > 0.9 && l.u < 3.5).sort((a, b) => a.u - b.u);
    if (!right.length && !st.F) { st.result = { ok: false, reason: 'looking for the lane line' }; return; }
    const W = (u, v) => carToWorld(pose, fl.nx * u + fl.ux * v, fl.ny * u + fl.uy * v);
    if (right.length) {
      const lane = right[0], phiW = pose.th + Math.atan2(fl.uy, fl.ux);
      if (!st.F) { const e = W(lane.u, 0); st.F = frameF(e.x, e.y, phiW); } else turnF(st, phiW);
      const q = W(lane.u, 0); clusterAdd(st.lane, toF(st.F, q.x, q.y).t, 0.3);
    }
    const F = st.F;
    if (left.length) { const q = W(left[0].u, 0); clusterAdd(st.ctr, toF(F, q.x, q.y).t, 0.3); }
    const tLane = strongest(st.lane).v, ctrC = strongest(st.ctr);
    const c = Math.cos(pose.th), s = Math.sin(pose.th);
    // Kerb: in cells that stayed consistent (ground), the brightness steps up from the
    // asphalt to the pavement. Profile across the row, beyond the lane line.
    if (cons) {
      const bins = new Map();
      for (let i = 0; i < grid.nx; i++) for (let j = 0; j < grid.ny; j++) {
        const k = i * grid.ny + j, v = cons[k];
        if (!(v >= 0) || v > 12) continue;
        const q = grid.at(i, j), f = toF(F, pose.x + q.x * c - q.y * s, pose.y + q.x * s + q.y * c);
        const dt = tLane - f.t;
        if (dt < 0.3 || dt > 3.4) continue;
        const b = Math.round(dt / 0.05);
        if (!bins.has(b)) bins.set(b, []);
        bins.get(b).push(ip.lum[k]);
      }
      const prof = [];
      for (let b = 6; b <= 68; b++) { const a = bins.get(b); prof.push(a && a.length >= 8 ? median(a) : NaN); }
      const asph = median(prof.slice(0, 16).filter(v => v >= 0)), hi = asph * 1.3 + 8;
      for (let i = 18; i + 6 < prof.length; i++) {
        if (prof.slice(i, i + 6).every(v => v > hi) && prof[i - 1] >= 0 && prof[i - 1] < hi) { clusterAdd(st.kerb, tLane - (0.3 + i * 0.05), 0.25); break; }
      }
    }
    const kerbC = strongest(st.kerb), tKerb = kerbC.n >= 2 ? kerbC.v : tLane - 2.2;
    // along the parking lane, per 10 cm: free or raised in the accumulated evidence. The
    // band is the outer 0.6 m of the lane, next to the line: there the parked cars' edges
    // project close to their true position, while deeper toward the kerb the car you are
    // passing hides more and more of the gap.
    const tA = tLane - 0.75, tB = tLane - 0.15, sc = camS(F, pose, cam);
    const prof = [];
    for (let sv = sc - 16; sv <= sc + 2; sv += 0.1) { const r = st.ev.region(F, sv, sv + 0.1, tA, tB); prof.push({ s: sv, ratio: r.ratio, cov: r.coverage }); }
    const state = q => (q.cov < 0.3 || !(q.ratio >= 0)) ? 'unknown' : q.ratio < 0.15 ? 'free' : q.ratio > 0.3 ? 'raised' : 'mixed';
    // free runs along the lane; the gap is one bounded by raised on both sides, and a run
    // bounded on the far side only is still sampled for its far end
    let best = null, cand = null;
    for (let i = 0; i < prof.length; i++) {
      if (state(prof[i]) !== 'free') continue;
      let j = i, holes = 0;
      while (j + 1 < prof.length && state(prof[j + 1]) !== 'raised' && (state(prof[j + 1]) === 'free' || holes < 2)) { j++; holes = state(prof[j]) === 'free' ? 0 : holes + 1; }
      while (j > i && state(prof[j]) !== 'free') j--;
      // bounded: past at most 1 m of mixed bins, the evidence turns raised
      const bounded = (k, d) => { for (let q = 0; q < 10; q++, k += d) { if (k < 0 || k >= prof.length) return false; const z = state(prof[k]); if (z === 'raised') return true; if (z !== 'mixed') return false; } return false; };
      const loB = bounded(i - 1, -1), hiB = bounded(j + 1, 1);
      const run = { lo: prof[i].s, hi: prof[j].s + 0.1, len: prof[j].s + 0.1 - prof[i].s, hiB };
      // a reported space: only the run around the reported point
      const tq = st.target ? toF(F, st.target.x, st.target.y).s : NaN, here = !st.target || (tq > run.lo - 0.5 && tq < run.hi + 0.5);
      if (here && loB && run.len > 2 && (!cand || run.len > cand.len)) cand = run;
      if (here && loB && hiB && run.len > 2 && (!best || run.len > best.len)) best = run;
      i = j;
    }
    st.prof = prof;
    if (!best) { if (!st.result.ok) st.result = { ok: false, reason: cand ? 'gap end not in view yet' : 'looking for a gap', F: { ...F }, raw: cand }; return; }
    // The far end: from the lane the camera looks under the front bumper of the car behind
    // the gap (bottom edge about 25 cm up), seeing ground up to d h / (H - h) beyond the
    // bumper at distance d, but never past the front wheel. The bumper is put that far
    // beyond the evidence edge (for d = 6 m, capped at 1.2 m: overhangs are 0.8 to 0.95 m).
    const s0 = best.lo + Math.min(1.2, 6 * 0.25 / Math.max(0.3, cam.H - 0.25));
    // The near end: the car being passed hides more of the gap the further the camera has
    // moved past it, linearly with that distance: b = x (1 + a) - a c for camera position
    // c. Each frame measures b on its own; a line fit over the frames gives x.
    if (cons) {
      const seen = new Map(), raised = new Map();
      for (let i = 0; i < grid.nx; i++) for (let j = 0; j < grid.ny; j++) {
        const v = cons[i * grid.ny + j];
        if (!(v >= 0)) continue;
        const q = grid.at(i, j), f = toF(F, pose.x + q.x * c - q.y * s, pose.y + q.x * s + q.y * c);
        if (f.t < tA || f.t > tB || f.s < best.lo || f.s > best.hi + 3) continue;
        const k = Math.floor(f.s / 0.1);
        seen.set(k, (seen.get(k) || 0) + 1);
        if (v > RAISED) raised.set(k, (raised.get(k) || 0) + 1);
      }
      const st0 = k => (seen.get(k) || 0) < 6 ? '?' : (raised.get(k) || 0) / seen.get(k) > 0.3 ? '#' : '.';
      let k = Math.floor((best.lo + 1.0) / 0.1);
      while (st0(k) === '.' && k * 0.1 < best.hi + 3) k++;
      if (st0(k) === '#' && st0(k - 1) === '.' && st0(k - 2) === '.') st.near.push({ c: sc, b: k * 0.1 });
    }
    let s1 = best.hi, nearFit = null;
    const smp = st.near.filter(q => Math.abs(q.b - best.hi) < 2.5);
    if (smp.length >= 4) {
      const cs = smp.map(q => q.c), spread = Math.max(...cs) - Math.min(...cs);
      if (spread >= 1.0) {
        const n = smp.length, mc = cs.reduce((x, v) => x + v, 0) / n, mb = smp.reduce((x, q) => x + q.b, 0) / n;
        let sxx = 0, sxy = 0; for (const q of smp) { sxx += (q.c - mc) ** 2; sxy += (q.c - mc) * (q.b - mb); }
        const al = -sxy / sxx;
        if (al >= 0 && al <= 3) {
          const x = (mb + al * mc) / (1 + al);
          nearFit = { x, alpha: al, n, spread };
          // the fit overshoots by up to half a metre in tests, so it moves the edge by at
          // most 0.5 m (measured edges were 0.56 to 1.24 m short of the car)
          s1 = Math.min(best.hi + 0.5, Math.max(best.hi, x));
        }
      }
    }
    const ok = (s1 - s0) >= car.length + 0.8;
    const res = {
      ok, reason: ok ? '' : 'gap too short', kind: 'parallel', F: { ...F },
      s0, s1, raw: best, nearFit, tFront: tLane - 0.05, tKerb, kerbSeen: kerbC.n >= 2, tGoal: tKerb + 0.3 + car.width / 2,
      tOpp: ctrC.n ? ctrC.v + LOT.lane - 0.2 : tLane + 2 * LOT.lane - 0.2, oppSeen: !!ctrC.n,
    };
    if (ok || !st.result.ok) st.result = res;
  }

  // ---------------------------------------------------------------------------------
  // Refinement while parking (bays). Once the plan is made the camera keeps looking while
  // the car reverses toward the bay and into it, so the bay's painted side lines and back
  // line come closer and closer. A ground point's range error grows with the square of its
  // distance (a pitch error e moves a point d away by about d^2 e / H), so a bay measured
  // from the aisle, 6 to 9 m away and seen obliquely, can be 20 to 30 cm off for half a
  // degree of pitch, while from 2 m it is a few centimetres. Each frame measures the lines
  // where the model expects them; every parameter is the average of its measurements,
  // weighted by 1 / sigma(d)^2, so the close views take over as the car comes in.
  // Parameters (frame F of the detection): the side lines' positions cL, cR at the bay's
  // mouth, the back line's depth tB, and the bay's tilt a against F.
  // ---------------------------------------------------------------------------------
  const LINE_HALF = 0.06;            // half the width of a painted line
  function lockBay(det) {
    const est = (v, sd) => ({ v, w: 1 / (sd * sd), wz: v / (sd * sd), n: 0 });
    return { det, cL: est(det.s0 - LINE_HALF, 0.2), cR: est(det.s1 + LINE_HALF, 0.2),
      tB: est(det.tKerb + 0.3, det.backSeen ? 0.3 : 0.6), a: est(0, 1.5 * DEG), frames: 0 };
  }
  function refineBay(st, pp, pose) {
    const L = st.lock, d0 = L.det, F = d0.F, cam = st.cam, tE = d0.tFront;
    L.frames++;
    const c = Math.cos(pose.th), sn = Math.sin(pose.th), cx = pose.x - cam.back * c, cy = pose.y - cam.back * sn;
    const pts = [];
    for (const p of pp.pts) {
      const w = carToWorld(pose, p.x, p.y), d = Math.hypot(w.x - cx, w.y - cy);
      if (d < 7) { const f = toF(F, w.x, w.y); pts.push({ s: f.s, t: f.t, d }); }
    }
    const get = e => e.wz / e.w, sd = e => 1 / Math.sqrt(e.w);
    const a = get(L.a), cL = get(L.cL), cR = get(L.cR), tB = get(L.tB), mid = (cL + cR) / 2;
    // sigma of a measurement from paint at distance d: 2 cm, plus the range error of a
    // 0.3 deg pitch error (lateral positions get half of it)
    const sig = (d, f) => 0.02 + f * d * d * 0.3 * DEG / cam.H;
    const fuse = (e, z, s) => { e.w += 1 / (s * s); e.wz += z / (s * s); e.n++; };
    // paint near a predicted line: offsets from the line, re-centred once on their median
    const pick = (cand, off, gate) => {
      let sel = cand.filter(q => Math.abs(off(q)) < gate);
      if (sel.length < 20) return null;
      const m = median(sel.map(off));
      sel = sel.filter(q => Math.abs(off(q) - m) < 0.1);
      return sel.length >= 20 ? { sel, m: median(sel.map(off)), d: median(sel.map(q => q.d)) } : null;
    };
    const used = [];
    // side lines: s = cX - a (t - tE), between the mouth and the back line
    const slopes = [];
    for (const [key, cX] of [['cL', cL], ['cR', cR]]) {
      const m = pick(pts.filter(q => q.t < tE + 0.2 && q.t > tB + 0.3), q => q.s - (cX - a * (q.t - tE)), Math.max(0.3, 3 * sd(L[key])));
      if (!m) continue;
      const ts = m.sel.map(q => q.t), span = Math.max(...ts) - Math.min(...ts);
      if (span < 0.8) continue;
      fuse(L[key], cX + m.m, sig(m.d, 0.5)); used.push(key);
      // the tilt from the line's slope (least squares over the selected paint)
      const mt = ts.reduce((x, v) => x + v, 0) / ts.length, ms = m.sel.reduce((x, q) => x + q.s, 0) / m.sel.length;
      let stt = 0, sts = 0; for (const q of m.sel) { stt += (q.t - mt) ** 2; sts += (q.t - mt) * (q.s - ms); }
      if (span > 1.5) slopes.push({ a: -sts / stt, s: 0.4 * DEG + 0.03 / span + sig(m.d, 0.5) / span });
    }
    for (const q of slopes) fuse(L.a, q.a, q.s);
    // back line: t = tB + a (s - mid), across most of the bay
    const mb = pick(pts.filter(q => q.s > cL + 0.25 && q.s < cR - 0.25), q => q.t - (tB + a * (q.s - mid)), Math.max(0.3, 3 * sd(L.tB)));
    if (mb) {
      const ss = mb.sel.map(q => q.s);
      if (Math.max(...ss) - Math.min(...ss) > 0.5 * (cR - cL)) { fuse(L.tB, tB + mb.m, sig(mb.d, 1)); used.push('tB'); }
    }
    if (used.length) L.used = (L.used || 0) + 1;
    const nB = get(L.tB);
    return Object.assign({}, d0, {
      s0: get(L.cL) + LINE_HALF, s1: get(L.cR) - LINE_HALF, tKerb: nB - 0.3, tGoal: nB + 0.2, alpha: get(L.a),
      backSeen: d0.backSeen || L.tB.n > 0, refined: { frames: L.frames, used: L.used || 0, n: { cL: L.cL.n, cR: L.cR.n, tB: L.tB.n, a: L.a.n }, last: used },
    });
  }

  // ---------------------------------------------------------------------------------
  // Depth tracker: a depth image (pinhole, metric range per pixel) from the camera mount,
  // as from a stereo or time-of-flight depth camera. Points more than about 8 cm above the
  // ground are obstacles, the rest is ground; both go into the world grid. The parking row
  // is the line of nearest obstacles on the right, the gap is where that line falls back,
  // and the gap's ends, back and the far side come straight from the points.
  // Noise model (stereo-like): sigma = 1% of range + 0.3% of range squared.
  // o.lidar: a scanning LiDAR at the same mount instead: 32 scan lines across the image
  // height, a point every 2 pixels along each, 2 cm range noise, 25 m range. Not a sourced
  // sensor model; a generic solid-state LiDAR for comparison.
  // ---------------------------------------------------------------------------------
  function depthTracker(kind, car, o) {
    o = o || {};
    const cam = cameraModel(car, { k: 0 });
    const lidar = !!o.lidar;
    const st = { kind, car, cam, ev: null, frames: 0, result: { ok: false, reason: 'looking' }, rng: o.rng || Math.random,
      noise: o.noise === undefined ? 1 : o.noise, maxRange: o.maxRange || (lidar ? 25 : 12), lidar,
      sigma: lidar ? () => 0.02 : d => 0.01 * d + 0.003 * d * d, cloud: null };
    st.update = (frame, pose) => depthUpdate(st, frame, pose);
    return st;
  }

  function gauss(rng) { let u = 0, v = 0; while (u === 0) u = rng(); while (v === 0) v = rng(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }

  function depthUpdate(st, fr, pose) {
    const t0 = now(), { cam, car } = st;
    st.frames++;
    if (!st.ev) st.ev = evidenceGrid(pose.x, pose.y, 30, 0.1);
    const t = Math.tan(fr.vfov / 2), cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    const c = Math.cos(pose.th), s = Math.sin(pose.th);
    // the points of this frame in world coordinates (x, y, height), for display
    const cloud = [], rowStep = st.lidar ? fr.h / 32 : 1, colStep = st.lidar ? 2 : 1;
    for (let ry = 0; ry < fr.h; ry += rowStep) for (let px = 0; px < fr.w; px += colStep) {
      const py = Math.floor(ry);
      let d = fr.range[py * fr.w + px];
      if (!(d > 0.2) || d > st.maxRange) continue;
      if (st.noise) d += st.sigma(d) * gauss(st.rng) * st.noise;
      const r = (2 * (px + 0.5) / fr.w - 1) * t * fr.aspect, u = (1 - 2 * (py + 0.5) / fr.h) * t;
      const vx = -cp - u * sp, vy = r, vz = -sp + u * cp, n = Math.hypot(vx, vy, vz);
      const x = -cam.back + vx / n * d, y = vy / n * d, z = cam.H + vz / n * d;
      const thr = 0.08 + 0.006 * d;
      if (z > 2.6) continue;
      if (x > -car.rearOverhang - 0.15 && Math.abs(y) < car.width / 2 + 0.15) continue;   // own bumper
      const wx = pose.x + x * c - y * s, wy = pose.y + x * s + y * c;
      st.ev.add(wx, wy, z > thr, z > thr ? 1 : 0.25);
      if (st.lidar || (px % 3 === 0 && py % 3 === 0)) cloud.push(wx, wy, z);
    }
    st.cloud = cloud;
    st.pose = { ...pose };
    depthEstimate(st, pose);
    st.result.ms = now() - t0;
    st.result.frames = st.frames;
    return st.result;
  }

  function depthEstimate(st, pose) {
    const { ev } = st, n = ev.n, res = ev.res, perp = st.kind === 'perpendicular';
    const c = Math.cos(pose.th), s = Math.sin(pose.th), pts = [];
    for (let i = 0; i < n; i++) {
      const x = ev.x0 + (i + 0.5) * res;
      if (Math.abs(x - pose.x) > 17) continue;
      for (let j = 0; j < n; j++) {
        const k = i * n + j;
        if (ev.hit[k] < 2 || ev.hit[k] < 0.5 * ev.obs[k]) continue;
        const y = ev.y0 + (j + 0.5) * res;
        const lx = (x - pose.x) * c + (y - pose.y) * s, ly = -(x - pose.x) * s + (y - pose.y) * c;
        if (lx > 4 || lx < -17 || Math.abs(ly) > 10) continue;
        pts.push({ x, y, ly });
      }
    }
    st.occ = pts;
    const right = pts.filter(p => p.ly < -1.0);
    const keep = r => { if (r.ok || !st.result.ok) st.result = r; };
    // enough of the row must have been seen before a gap in it means anything
    if (right.length < 300) { keep({ ok: false, reason: 'nothing seen yet' }); return; }
    // All retained cells have |lx| <= 17 and |ly| <= 10, so their projected bins
    // are within 200 of the pose's bin, regardless of the world origin.
    const radius = 200, bins = new Uint32Array(2 * radius + 1);
    let best = null;
    for (let a = -15; a <= 15; a += 0.5) {
      const phi = pose.th + a * DEG, nx = -Math.sin(phi), ny = Math.cos(phi);
      const offset = Math.round((pose.x * nx + pose.y * ny) / 0.1) - radius;
      bins.fill(0);
      let sc = 0;
      for (const p of right) {
        const i = Math.round((p.x * nx + p.y * ny) / 0.1) - offset;
        sc += 2 * bins[i]++ + 1; // increase in the squared bin count
      }
      if (!best || sc > best.sc) best = { phi, sc };
    }
    // per 20 cm along the row: the obstacle nearest to the road
    const profile = F => {
      const bins = new Map();
      for (const p of right) {
        const f = toF(F, p.x, p.y), b = Math.floor(f.s / 0.2);
        if (!bins.has(b)) bins.set(b, []);
        bins.get(b).push(f);
      }
      const out = [];
      for (const [b, a] of bins) out.push({ b, s: b * 0.2, top: Math.max(...a.map(q => q.t)), pts: a });
      return out.sort((A, B) => A.b - B.b);
    };
    // the row front is a line through those, refined by a least-squares fit
    let F = frameF(pose.x, pose.y, best.phi), prof = profile(F);
    for (let it = 0; it < 2; it++) {
      const t70 = pct(prof.map(q => q.top), 0.7), sel = prof.filter(q => Math.abs(q.top - t70) < 0.4);
      if (sel.length < 8) break;
      const ms = sel.reduce((a, q) => a + q.s, 0) / sel.length, mt = sel.reduce((a, q) => a + q.top, 0) / sel.length;
      let sxx = 0, sxy = 0; for (const q of sel) { sxx += (q.s - ms) ** 2; sxy += (q.s - ms) * (q.top - mt); }
      if (sxx < 1) break;
      F = frameF(pose.x, pose.y, F.phi + Math.atan(sxy / sxx)); prof = profile(F);
    }
    let r = depthGap(st, pose, F, prof, pts);
    // Bays: the neighbours' side faces bound the space and give its axis more precisely than
    // the row of noses. Turn the frame to make them square to the row, and measure again.
    if (r.ok && perp && r.tilt !== undefined && Math.abs(r.tilt) > 0.2 * DEG) {
      F = frameF(pose.x, pose.y, F.phi - r.tilt); prof = profile(F);
      const r2 = depthGap(st, pose, F, prof, pts);
      if (r2.ok) r = r2;
    }
    st.prof = prof; st.F = F;
    keep(r);
  }

  function depthGap(st, pose, F, prof, pts) {
    const { ev, car, cam } = st, perp = st.kind === 'perpendicular';
    const tFront = pct(prof.map(q => q.top), 0.7);
    if (prof.filter(q => Math.abs(q.top - tFront) < 0.5).length < 20) return { ok: false, reason: 'row not seen yet', F };
    const D = perp ? 2.0 : 1.0;
    // free bins: no obstacle in [tFront - D, tFront] and ground seen there
    const sc = camS(F, pose, cam), gb = [];
    for (let b = Math.floor((sc - 14) / 0.2); b <= Math.floor((sc + 3) / 0.2); b++) {
      const q = prof.find(p => p.b === b), blocked = !!q && q.top > tFront - D;
      const r = ev.region(F, b * 0.2, b * 0.2 + 0.2, tFront - D, tFront);
      gb.push({ s: b * 0.2, free: !blocked && r.coverage > 0.3, blocked });
    }
    // the gap: a free run with at least 0.8 m of row on both sides
    const rowAt = (i, d) => { let k = 0; for (let j = i; j >= 0 && j < gb.length && gb[j].blocked; j += d) k++; return k * 0.2; };
    let gap = null;
    for (let i = 0; i < gb.length; i++) {
      if (!gb[i].free) continue;
      let j = i; while (j + 1 < gb.length && gb[j + 1].free) j++;
      const len = gb[j].s + 0.2 - gb[i].s;
      if (rowAt(i - 1, -1) >= 0.8 && rowAt(j + 1, 1) >= 0.8 && (!gap || len > gap.len)) gap = { lo: gb[i].s, hi: gb[j].s + 0.2, len };
      i = j;
    }
    if (!gap) return { ok: false, reason: 'looking for a gap', F };
    // exact ends from the obstacle points next to the gap
    const all = prof.flatMap(q => q.pts), near = all.filter(q => q.t > tFront - D && q.t < tFront + 0.3);
    const edgeLo = near.filter(q => q.s < gap.lo + 0.05 && q.s >= gap.lo - 1.2), edgeHi = near.filter(q => q.s > gap.hi - 0.05 && q.s < gap.hi + 1.2);
    const s0 = edgeLo.length >= 3 ? pct(edgeLo.map(q => q.s), 0.95) + 0.05 : gap.lo;
    const s1 = edgeHi.length >= 3 ? pct(edgeHi.map(q => q.s), 0.05) - 0.05 : gap.hi;
    // side faces of the neighbours (bays): s = a + b t; the tilt is atan(b)
    let tilt;
    if (perp) {
      const side = (sel, far) => {
        const tb = new Map();
        for (const q of sel) { const k = Math.floor(q.t / 0.2), v = tb.get(k); if (v === undefined || (far ? q.s > v : q.s < v)) tb.set(k, q.s); }
        const a = [...tb].map(([k, v]) => ({ t: k * 0.2, s: v }));
        if (a.length < 8) return null;
        const mt = a.reduce((x, q) => x + q.t, 0) / a.length, ms = a.reduce((x, q) => x + q.s, 0) / a.length;
        let stt = 0, sts = 0; for (const q of a) { stt += (q.t - mt) ** 2; sts += (q.t - mt) * (q.s - ms); }
        return stt > 0.5 ? Math.atan(sts / stt) : null;
      };
      const deep = all.filter(q => q.t < tFront - 0.5 && q.t > tFront - 4.0);
      const tl = [side(deep.filter(q => q.s < s0 + 0.1 && q.s > s0 - 1.0), true), side(deep.filter(q => q.s > s1 - 0.1 && q.s < s1 + 1.0), false)].filter(v => v !== null);
      if (tl.length) tilt = tl.reduce((x, v) => x + v, 0) / tl.length;
    }
    // back of the space: obstacles inside the gap, below the row front (kerb or wall)
    // (for a bay it must run across most of the gap, not be a neighbour's leaning side)
    const inner = prof.filter(q => q.s > s0 + 0.3 && q.s < s1 - 0.3).flatMap(q => q.pts).filter(q => q.t < tFront - D);
    let backT = !perp && inner.length >= 4 ? pct(inner.map(q => q.t), 0.9) : NaN;
    const need = 0.5 * (s1 - s0 - 0.6) / 0.1, tb = new Map();
    if (perp)
    for (const q of inner) { const k = Math.round(q.t / 0.1); if (!tb.has(k)) tb.set(k, new Set()); tb.get(k).add(Math.floor(q.s / 0.1)); }
    if (perp) for (const k of [...tb.keys()].sort((x, y) => y - x)) {
      const cover = new Set([...(tb.get(k) || []), ...(tb.get(k - 1) || [])]);
      if (cover.size >= need) { backT = k * 0.1; break; }
    }
    // the neighbours' most protruding points within 5 m of the gap (for the row blocks)
    const nb = prof.filter(q => (q.s < s0 && q.s > s0 - 5) || (q.s > s1 && q.s < s1 + 5)).map(q => q.top);
    const leftT = pts.filter(p => p.ly > 1.0).map(p => toF(F, p.x, p.y).t);
    const tOpp = leftT.length >= 20 ? pct(leftT, 0.05) : NaN;
    const backSeen = backT >= -1e9;
    const tKerb = backSeen ? backT : tFront - (perp ? Math.max(5.0, car.length + 0.5) + 0.3 : 2.0);
    // the space itself must be seen free, as deep as the car needs
    const depthNeed = perp ? Math.min(car.length - 0.5, tFront - tKerb - 0.5) : 1.5;
    const inside = ev.region(F, s0 + 0.3, s1 - 0.3, tFront - depthNeed, tFront - 0.3);
    if (!(inside.ratio < 0.08) || inside.coverage < 0.3) return { ok: false, reason: 'space not seen free', F, inside };
    const ok = s1 - s0 >= (perp ? car.width + 0.5 : car.length + 0.8);
    return {
      ok, reason: ok ? '' : 'gap too small', kind: st.kind, F, s0, s1, tFront: nb.length ? Math.max(...nb) : tFront, tKerb, backSeen, tilt,
      tGoal: perp ? tKerb + 0.5 : tKerb + 0.3 + car.width / 2, tOpp: tOpp >= -1e9 ? tOpp : tFront + (perp ? LOT.aisle : 2 * LOT.lane - 0.2), oppSeen: tOpp >= -1e9,
    };
  }


  // ---------------------------------------------------------------------------------
  // Ultrasonic sensors (40 kHz parking sensors). Each reports the distance of the first
  // echo inside its beam, or nothing. Layout: the usual four in the rear bumper (0.2 to
  // 2.5 m, about 90 deg wide, as in aftermarket kits) and the same four in the front bumper
  // (they watch the nose swinging past the car ahead while reversing into a kerbside gap),
  // plus one at each rear corner looking sideways (0.2 to 4.5 m, 40 deg wide), the kind
  // factory systems put in the front wings to measure a space while driving past it. Kerbs
  // and other low objects only echo within 1 m. Noise: 1 cm + 0.5% of the range.
  // ---------------------------------------------------------------------------------
  function ultrasonicLayout(car) {
    const x = -car.rearOverhang, xf = car.wheelbase + car.frontOverhang, w = car.width, out = [];
    // f: position across the bumper (- = right), a: yaw outward (the corner sensors 20 deg)
    [[-0.38, -20], [-0.13, -5], [0.13, 5], [0.38, 20]].forEach(([f, a], i) => {
      out.push({ id: 'rear' + i, x, y: f * w, th: Math.PI - a * DEG, half: 45 * DEG, max: 2.5, rear: true });
      out.push({ id: 'front' + i, x: xf, y: f * w, th: a * DEG, half: 45 * DEG, max: 2.5, front: true });
    });
    out.push({ id: 'sideR', x: x + 0.15, y: -w / 2, th: -Math.PI / 2, half: 20 * DEG, max: 4.5, side: -1 });
    out.push({ id: 'sideL', x: x + 0.15, y: w / 2, th: Math.PI / 2, half: 20 * DEG, max: 4.5, side: 1 });
    return out;
  }

  // Reflect a left-side observation into the right-side detector's world coordinates.
  function reflectPose(pose) { return { x: pose.x, y: -pose.y, th: -pose.th }; }
  function reflectSideEcho(q) { return { x: q.x, y: -q.y, ux: q.ux, uy: -q.uy, r: q.r }; }

  // Closest point of segment AB to S inside the wedge (S, axis, half angle < 90 deg).
  function wedgeDist(S, ux, uy, half, A, B) {
    const ca = Math.cos(half), sa = Math.sin(half);
    // the two boundary rays and their normals pointing into the wedge
    const r1 = { x: ux * ca - uy * sa, y: ux * sa + uy * ca }, r2 = { x: ux * ca + uy * sa, y: -ux * sa + uy * ca };
    const m1 = { x: r1.y, y: -r1.x }, m2 = { x: -r2.y, y: r2.x };     // point into the wedge
    let t0 = 0, t1 = 1;
    const dx = B.x - A.x, dy = B.y - A.y;
    for (const m of [m1, m2]) {
      const c0 = m.x * (A.x - S.x) + m.y * (A.y - S.y), c1 = m.x * dx + m.y * dy;   // c0 + c1 t >= 0
      if (Math.abs(c1) < 1e-12) { if (c0 < 0) return Infinity; continue; }
      const t = -c0 / c1;
      if (c1 > 0) t0 = Math.max(t0, t); else t1 = Math.min(t1, t);
    }
    if (t0 > t1) return Infinity;
    const L2 = dx * dx + dy * dy;
    let t = L2 > 0 ? ((S.x - A.x) * dx + (S.y - A.y) * dy) / L2 : 0;
    t = Math.max(t0, Math.min(t1, t));
    const px = A.x + t * dx, py = A.y + t * dy;
    if ((px - S.x) * ux + (py - S.y) * uy <= 0) return Infinity;
    return Math.hypot(px - S.x, py - S.y);
  }

  // One reading of every sensor at the car pose, against boxes {cx, cy, th, hx, hy}; the
  // first nHigh are tall (cars), the rest low (kerbs).
  function ultrasonicEcho(layout, pose, boxes, nHigh, rng, noise) {
    const c = Math.cos(pose.th), s = Math.sin(pose.th), out = [];
    for (const sn of layout) {
      const S = { x: pose.x + sn.x * c - sn.y * s, y: pose.y + sn.x * s + sn.y * c }, th = pose.th + sn.th;
      const ux = Math.cos(th), uy = Math.sin(th);
      let best = Infinity;
      boxes.forEach((b, i) => {
        const lim = i < nHigh ? sn.max : Math.min(1.0, sn.max);
        const rad = Math.hypot(b.hx, b.hy);
        if (Math.hypot(b.cx - S.x, b.cy - S.y) - rad > lim) return;
        const bc = Math.cos(b.th), bs = Math.sin(b.th);
        const P = (u, v) => ({ x: b.cx + u * bc - v * bs, y: b.cy + u * bs + v * bc });
        const K = [P(-b.hx, -b.hy), P(b.hx, -b.hy), P(b.hx, b.hy), P(-b.hx, b.hy)];
        for (let k = 0; k < 4; k++) {
          const d = wedgeDist(S, ux, uy, sn.half, K[k], K[(k + 1) % 4]);
          if (d <= lim && d < best) best = d;
        }
      });
      let r = best < Infinity && best >= 0.2 ? best : null;
      if (r !== null && noise) r += (0.01 + 0.005 * r) * gauss(rng);
      out.push({ id: sn.id, x: S.x, y: S.y, ux, uy, r, max: sn.max, rear: !!sn.rear, front: !!sn.front, side: sn.side || 0 });
    }
    return out;
  }

  // ---------------------------------------------------------------------------------
  // Ultrasonic tracker: the side sensor on the parking side is sampled every 8 cm while
  // driving past. Echoes on the beam axis trace the near faces of the parked row (car
  // sides, or car noses for bays); the space is a stretch without such an echo. Its ends
  // are the corners of the neighbours, located from the slant range while the corner is
  // still inside the beam: past a corner at lateral distance y, the echo comes from the
  // corner itself, r = sqrt(ds^2 + y^2), so ds = sqrt(r^2 - y^2).
  // ---------------------------------------------------------------------------------
  function ultrasonicTracker(kind, car) {
    const st = { kind, car, samples: [], left: [], result: { ok: false, reason: 'looking' }, frames: 0 };
    st.update = (readings, pose) => ultrasonicUpdate(st, readings, pose);
    return st;
  }

  function ultrasonicUpdate(st, readings, pose) {
    const t0 = now();
    st.frames++;
    const R = readings.find(q => q.id === 'sideR'), Lf = readings.find(q => q.id === 'sideL');
    if (R) st.samples.push({ x: R.x, y: R.y, ux: R.ux, uy: R.uy, r: R.r });
    if (Lf && Lf.r !== null) st.left.push({ x: Lf.x + Lf.ux * Lf.r, y: Lf.y + Lf.uy * Lf.r });
    st.pose = { ...pose };
    ultrasonicEstimate(st, pose);
    st.result.ms = now() - t0;
    st.result.frames = st.frames;
    return st.result;
  }

  function ultrasonicEstimate(st, pose) {
    const { car } = st, perp = st.kind === 'perpendicular';
    const keep = r => { if (r.ok || !st.result.ok) st.result = r; };
    const sm = st.samples.filter(q => Math.hypot(q.x - pose.x, q.y - pose.y) < 25);
    const hits = sm.filter(q => q.r !== null).map(q => ({ x: q.x + q.ux * q.r, y: q.y + q.uy * q.r, r: q.r }));
    if (hits.length < 15) { keep({ ok: false, reason: 'nothing seen yet' }); return; }
    // row direction: a line through the echo points (robust: refit on the inliers)
    let phi = pose.th, F = null, y0 = NaN;
    for (let it = 0; it < 3; it++) {
      F = frameF(pose.x, pose.y, phi);
      const pts = hits.map(h => toF(F, h.x, h.y)), tTop = pct(pts.map(p => p.t), 0.8);
      const sel = pts.filter(p => Math.abs(p.t - tTop) < 0.3);
      if (sel.length < 8) break;
      const ms = sel.reduce((a, p) => a + p.s, 0) / sel.length, mt = sel.reduce((a, p) => a + p.t, 0) / sel.length;
      let sxx = 0, sxy = 0; for (const p of sel) { sxx += (p.s - ms) ** 2; sxy += (p.s - ms) * (p.t - mt); }
      if (sxx < 1) break;
      phi += Math.atan(sxy / sxx);
    }
    if (perp) {
      // bays: parked cars differ in length, so their noses are a poor line; the aisle
      // direction is the direction just driven (the last 8 m of sensor positions)
      const path = sm.filter(q => Math.hypot(q.x - pose.x, q.y - pose.y) < 8);
      if (path.length >= 20) { const a = path[0], z = path[path.length - 1]; phi = Math.atan2(z.y - a.y, z.x - a.x); }
    }
    F = frameF(pose.x, pose.y, phi);
    // b: the beam axis turned toward the direction of travel (the car's heading against the row)
    const P = sm.map(q => { const f = toF(F, q.x, q.y); return { s: f.s, t: f.t, r: q.r, b: Math.atan2(q.ux * F.rx + q.uy * F.ry, q.ux * F.ry - q.uy * F.rx) }; }).sort((a, b) => a.s - b.s);
    const faceT = pct(hits.map(h => toF(F, h.x, h.y).t), 0.8);       // near face of the row
    const D = perp ? 1.5 : 0.8;
    // y: lateral distance from the sensor path to the face; a sample "sees the row" when
    // its echo is within D of it
    const sensT = median(P.map(p => p.t)), y = sensT - faceT;
    if (!(y > 0.3)) { keep({ ok: false, reason: 'too close to the row', F }); return; }
    const near = p => p.r !== null && p.r < y + D;
    // runs of samples without a row echo (a reported space: the run around that point)
    const tq = st.target ? toF(F, st.target.x, st.target.y).s : NaN;
    let gap = null;
    for (let i = 0; i < P.length; i++) {
      if (near(P[i])) continue;
      let j = i; while (j + 1 < P.length && !near(P[j + 1])) j++;
      if (i > 0 && j + 1 < P.length && (!st.target || (tq > P[i].s - 0.5 && tq < P[j].s + 0.5))) {
        const len = P[j].s - P[i].s;
        if (!gap || len > gap.len) gap = { i, j, len };
      }
      i = j;
    }
    if (!gap) { keep({ ok: false, reason: 'looking for a gap', F }); return; }
    // the near end needs the next car's face seen for a while (its distance is the reference)
    if (P[P.length - 1].s - P[gap.j + 1].s < (y + D) * Math.sin(20 * DEG) + 0.7) { keep({ ok: false, reason: 'measuring the gap', F }); return; }
    // Corners from the slant ranges next to the run. Past a neighbour's corner by ds, at
    // lateral distance y, the nearest echo inside the beam comes first from the corner
    // itself, r = sqrt(ds^2 + y^2), while ds < y tan h; then from the neighbour's end face
    // where the beam's edge meets it, r = ds / sin h. Here h is the half angle H on the side
    // of the corner, less the beam's turn toward it (the car is rarely square to the row).
    // Each sample past the corner gives ds, and the corner is the median of s - ds. (Taking
    // the last echo as the corner leaving the beam ignored the end face, which stays in view
    // for another 20 to 30 cm: the gap ends were off by up to 0.33 m, sd 16 cm.) Each
    // neighbour's own face (its samples 0.3 to 1.5 m further on) is the reference, since
    // parked cars stand at different distances and the car wanders.
    const H = 20 * DEG, tanH = Math.tan(H), dsMax = (y + D) * Math.sin(H);   // the run starts about dsMax past the corner
    const corner = (b, dir) => {
      const sb = P[b].s, zone = [], flat = [];
      for (let k = b; k >= 0 && k < P.length; k -= dir) {
        const d = (sb - P[k].s) * dir;
        if (d > dsMax + 1.5) break;
        if (P[k].r === null) continue;
        if (d <= dsMax + 0.1) zone.push(P[k]); else if (d >= dsMax + 0.3) flat.push(P[k].t - P[k].r);
      }
      const face = flat.length >= 3 ? median(flat) : NaN;
      const est = [];
      for (const p of zone) {
        const yl = face >= -1e9 ? p.t - face : y, h = H - dir * p.b;
        if (p.r - yl < 0.04 || !(h > 5 * DEG)) continue;
        est.push(p.s - dir * (p.r < yl / Math.cos(h) ? Math.sqrt(p.r * p.r - yl * yl) : p.r * Math.sin(h)));
      }
      return { s: est.length >= 2 ? median(est) : sb - dir * Math.max(y * tanH, P[b].r * Math.sin(H)), n: est.length };
    };
    const c0 = corner(gap.i - 1, 1), c1 = corner(gap.j + 1, -1);
    const s0 = c0.s, s1 = c1.s, est0 = { length: c0.n }, est1 = { length: c1.n };
    st.ends = { s0, s1, F, n0: est0.length, n1: est1.length };
    const need = perp ? car.width + 0.5 : car.length + 0.8;
    if (s1 - s0 < need) { keep({ ok: false, reason: 'gap too small', F, s0, s1 }); return; }
    // what ultrasound cannot see: the kerb behind a bay and, for kerbside parking, the kerb
    // itself (too low at this range); both come from typical dimensions
    const leftT = st.left.map(q => toF(F, q.x, q.y).t).filter(t => t > sensT + 0.5);
    const tOpp = leftT.length >= 10 ? pct(leftT, 0.1) : faceT + (perp ? LOT.aisle + 0.5 : 2 * LOT.lane - 0.2);
    let tFront, tKerb, tGoal;
    if (perp) {
      // the bay's back from typical parked cars: the most protruding noses (the face) stand
      // about 4.9 m in front of it (calibrated on the simulated lots: cars 4.05 to 4.71 m,
      // 15 to 40 cm from the back line)
      tFront = faceT + 0.5;
      const back = faceT - 4.9;
      tKerb = back - 0.3; tGoal = back + 0.2;
    } else {
      tFront = faceT; tKerb = faceT - 2.05; tGoal = tKerb + 0.3 + car.width / 2;
    }
    // bays: the most protruding nose within 5 m of the space (two neighbours each side), for
    // the row's front in the world model (see worldModel: tRow)
    const nb = hits.map(h => toF(F, h.x, h.y)).filter(q => (q.s > s0 - 5 && q.s < s0 - 0.2) || (q.s > s1 + 0.2 && q.s < s1 + 5)).map(q => q.t);
    const rowT = perp && nb.length >= 6 ? Math.max(...nb) : NaN;
    // bays: the noses measured, per half metre for 8 m either side of the space (the face of each
    // stretch, from its echoes within 1.5 m of the row front; none: the sensor passed it and met
    // nothing, the stretch is free), in world coordinates, so the world model can leave the room
    // in front of a short car or beside the space instead of blocking every bay to the most
    // protruding nose. Stretches the sensor has not passed are not listed.
    const noses = [];
    if (perp) {
      const fh = hits.map(h => toF(F, h.x, h.y)).filter(q => q.t > faceT - 1.5), sLast = P[P.length - 1].s, sFirst = P[0].s;
      for (const [a0, a1] of [[s0 - 8, s0], [s1, s1 + 8]]) for (let a = a0; a < a1 - 1e-6; a += 0.5) {
        if (a < sFirst || a + 0.5 > sLast) continue;
        const in_ = fh.filter(q => q.s >= a && q.s < a + 0.5), t = in_.length ? Math.max(...in_.map(q => q.t)) : null;
        noses.push({ p0: fromF(F, a, t === null ? faceT : t), p1: fromF(F, a + 0.5, t === null ? faceT : t), free: t === null });
      }
    }
    keep({ ok: true, kind: st.kind, F, s0, s1, tFront, tKerb, tGoal, tOpp, oppSeen: leftT.length >= 10, backSeen: false, ends: st.ends, y, rowT, noses });
  }

  // ---------------------------------------------------------------------------------
  // From a detection (frame F, gap [s0, s1], row front, kerb, goal depth, far side) to
  // what the planner needs, in world coordinates: the slot, the goal pose, obstacle boxes
  // (the row on both sides of the gap, the kerb or back wall, the far side) and the window
  // for the manoeuvre start. Everything not seen is assumed blocked behind these lines.
  // ---------------------------------------------------------------------------------
  const ECHO_END_BUFFER = 0.15;
  const NOSE_BUFFER = 0.05;
  function worldModel(det, car, o) {
    const F = det.F, perp = det.kind === 'perpendicular', obstacles = [];
    const box = (sA, sB, tA, tB) => { const c = fromF(F, (sA + sB) / 2, (tA + tB) / 2); return { cx: c.x, cy: c.y, th: F.phi, hx: Math.abs(sB - sA) / 2, hy: Math.abs(tB - tA) / 2 }; };
    // long boxes are split so the planner's bounding-circle broad phase stays effective
    const add = b => { const k = Math.max(1, Math.ceil(b.hx / 2)); for (let i = 0; i < k; i++) { const off = -b.hx + (2 * i + 1) * b.hx / k; obstacles.push({ cx: b.cx + off * Math.cos(b.th), cy: b.cy + off * Math.sin(b.th), th: b.th, hx: b.hx / k, hy: b.hy }); } };
    const L = 16, mid = (det.s0 + det.s1) / 2, wGap = det.s1 - det.s0;
    // Kerbside gap ends measured from echo slant ranges: within 2 cm in the simulator, whose
    // cars echo like boxes; real bumpers are rounded and echo less cleanly (the earlier
    // estimator, off by up to 0.3 m, gave contacts here). The car ahead's end is the risky
    // one: while counter-steering the nose swings past its rear corner, beside the front
    // bumper where no parking sensor looks (the rear end is watched by the rear sensors).
    // Its box is moved 15 cm into the gap. o.noBuffer: the measured ends as they are (the
    // caller's fallback when a tight gap has no plan with the buffer).
    const aheadBuf = !perp && (det.ends || det.fused) && !(o && o.noBuffer) ? ECHO_END_BUFFER : 0;
    // the neighbours reach the row front: the bays' painted line ends, or for bays where the
    // parking sensors measured the parked cars' noses (det.tRow), those
    const tRow = det.tRow >= -1e9 ? det.tRow : det.tFront;
    if (perp && det.noses && det.noses.length) {
      // bays with the noses measured (ultrasonicEstimate): each half metre within 8 m of the space
      // blocked to its own nose (plus NOSE_BUFFER: the echo already stands about 10 cm in front of the
      // nose, the beam being 40 deg wide; the planner keeps its own 15 cm margin), unmeasured ones and
      // the rest of the row to tRow
      const nz = det.noses.map(n => { const a = toF(F, n.p0.x, n.p0.y), b = toF(F, n.p1.x, n.p1.y); return { lo: Math.min(a.s, b.s), hi: Math.max(a.s, b.s), t: Math.max(a.t, b.t), free: n.free }; });
      add(box(det.s0 - L, det.s0 - 8, det.tKerb, tRow)); add(box(det.s1 + 8, det.s1 + L, det.tKerb, tRow));
      for (const [a0, a1] of [[det.s0 - 8, det.s0], [det.s1, det.s1 + 8]]) for (let a = a0; a < a1 - 1e-6; a += 0.5) {
        // a stretch the sensor met nothing in is left free when its neighbours on both sides are
        // free or measured (a single silent half metre between two noses is a gap between cars)
        const m = nz.filter(n => n.hi > a + 0.1 && n.lo < a + 0.4);
        if (!m.length) { obstacles.push(box(a, Math.min(a + 0.5, a1), det.tKerb, tRow)); continue; }
        const echo = m.filter(n => !n.free);
        if (!echo.length) continue;
        obstacles.push(box(a, Math.min(a + 0.5, a1), det.tKerb, Math.min(tRow, Math.max(...echo.map(n => n.t)) + NOSE_BUFFER)));
      }
    } else {
      add(box(det.s0 - L, det.s0, det.tKerb, tRow));
      add(box(det.s1 - aheadBuf, det.s1 + L, det.tKerb, tRow));
    }
    add(box(det.s0 - L, det.s1 + L, det.tKerb - 1.0, det.tKerb));
    add(box(mid - 24, mid + 24, det.tOpp, det.tOpp + 3));
    // o.nose: the goal for driving in nose first (as parkcore's scenarios: bays, the front 0.2 m
    // off the back line; kerbside the same pose, entered forward), else backing in
    const nose = !!(o && o.nose);
    let goal, slot, approach;
    if (perp) {
      // the bay's axis runs from the middle of its mouth into the bay, tilted by det.alpha
      // against F (a refined bay, see refineBay)
      const a = det.alpha || 0, along = D => fromF(F, mid + D * Math.sin(a), det.tFront - D * Math.cos(a));
      const g = along(det.tFront - det.tGoal - (nose ? car.wheelbase + car.frontOverhang : car.rearOverhang));
      goal = { x: g.x, y: g.y, th: F.phi + (nose ? -1 : 1) * Math.PI / 2 + a };
      const back = det.tGoal - 0.2, depth = det.tFront - back, c = along(depth / 2);
      slot = { cx: c.x, cy: c.y, th: F.phi + Math.PI / 2 + a, hx: depth / 2, hy: wGap / 2 };
      approach = nose ? { xMin: fromF(F, mid - 10, 0).x, xMax: fromF(F, mid + 3, 0).x } : { xMin: fromF(F, mid - 4, 0).x, xMax: fromF(F, mid + 12, 0).x };
    } else {
      const g = fromF(F, mid - car.c0, det.tGoal);
      const c = fromF(F, mid, det.tKerb + 1.25);
      slot = { cx: c.x, cy: c.y, th: F.phi, hx: wGap / 2, hy: 1.0 };
      // slack as parkcore's kerbSlack (0.35 m to both ends), on the gap left by the buffer; the
      // step that enters the gap has the gear of the way in (parkcore's entryOk)
      goal = { x: g.x, y: g.y, th: F.phi, slack: Math.max(0, (wGap - aheadBuf - car.length) / 2 - 0.35), entry: { dir: nose ? 1 : -1, box: slot, c0: car.c0 } };
      approach = nose ? { xMin: fromF(F, mid - wGap / 2 - car.length - 3, 0).x, xMax: fromF(F, mid + 1, 0).x } : { xMin: fromF(F, mid - 2, 0).x, xMax: fromF(F, mid + wGap / 2 + 7, 0).x };
    }
    if (approach.xMin > approach.xMax) approach = { xMin: approach.xMax, xMax: approach.xMin };
    return { goal, slot, obstacles, approach, det, buffered: aheadBuf > 0 };
  }

  // ---------------------------------------------------------------------------------
  // Mirror camera tracker (the demo: the surround camera under the right mirror). The rear
  // camera sees a space only obliquely and after passing it, and from oblique views the
  // neighbours' bodies are projected into a free space, so the two-frame test cannot tell it
  // free. The mirror camera looks into the row square, as the car passes (measured against the
  // simulator's true spaces when it was built).
  //   Each frame (every 25 cm): its bird's-eye grid (laid out in the camera's heading) goes into
  //   one map of the street: paint (thin bright ridges) and brightness at 5 cm, and at 10 cm the
  //   two-frame ground-consistency evidence, all views (E, a raised sighting moved back along its
  //   ray to bumper height, where the nearest raised point on that ray is) and near-square views
  //   only (Q, the ray within 45 deg of square to the row).
  //   Every metre, bays: the bay lines and their entrance from paint, the back line from paint,
  //   and the camera's own judgement of each bay's floor (1 to 3 m in): free when it has little
  //   raised evidence in square views, under 0.2 and under half its neighbours'. That judgement
  //   is shown, but a plain black car can pass it (its body barely changes between two views),
  //   so the side ultrasonic sensor decides which bay is free (app.js fuse) and this tracker
  //   gives that bay's geometry (bayAt). Kerbside, once: the lane line from paint, the kerb from
  //   the brightness step to the pavement, the gap as the longest free run along the parking
  //   lane bounded by raised evidence, at least a car length + 0.8 m; the first gap is kept
  //   (later, oblique views of it only add noise). Its ends come out within 5 cm outside to
  //   0.4 m inside the true gap (30 tests); the side ultrasonic sensor measures them exactly.
  // m: the camera's mount { x, y (car frame), H, pitch, vfov (rad), k, aspect, yaw }.
  // ---------------------------------------------------------------------------------
  function mirrorTracker(kind, car, m, o) {
    o = o || {};
    const cam = Object.assign({ w: o.w || 640, h: o.h || 360, aspect: 16 / 9, k: 0 }, m);
    const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw), cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    const proj = (x, y) => {                                        // a ground point (car frame) to a pixel, or null
      const dx = x - cam.x, dy = y - cam.y, a = dx * cy + dy * sy, b = -dx * sy + dy * cy, dz = -cam.H;
      const f = a * cp - dz * sp, r = -b, u = a * sp + dz * cp;
      if (f < 0.05) return null;
      const t = Math.tan(cam.vfov / 2), nx = r / f / (t * cam.aspect), ny = u / f / t;
      if (Math.abs(nx) > 1.5 || Math.abs(ny) > 1.5) return null;
      const sx = nx * 0.5 * cam.aspect, syy = ny * 0.5, rs = Math.hypot(sx, syy);
      const g = rs > 1e-9 && cam.k ? undistortRadius(cam, rs) / rs : 1, ox = sx * g / cam.aspect + 0.5, oy = syy * g + 0.5;
      return ox < 0 || ox >= 1 || oy < 0 || oy >= 1 ? null : { px: ox * cam.w, py: (1 - oy) * cam.h };
    };
    // the bird's-eye grid: rows a (out from the camera, far to near), columns b (across)
    const res = 0.05, depth = o.depth || 11, side = o.side || 8, nx = Math.round((depth - 0.2) / res), ny = Math.round(2 * side / res);
    const at = (i, j) => { const a = depth - (i + 0.5) * res, b = side - (j + 0.5) * res; return { x: cam.x + a * cy - b * sy, y: cam.y + a * sy + b * cy }; };
    const lut = new Int32Array(nx * ny).fill(-1), dist = new Float32Array(nx * ny);
    for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) {
      const q = at(i, j), p = proj(q.x, q.y);
      dist[i * ny + j] = Math.hypot(depth - (i + 0.5) * res, side - (j + 0.5) * res);
      if (p) lut[i * ny + j] = Math.min(cam.h - 1, Math.floor(p.py)) * cam.w + Math.min(cam.w - 1, Math.floor(p.px));
    }
    const grid = { res, nx, ny, lut, dist, at,
      cell: (x, y) => { const dx = x - cam.x, dy = y - cam.y, a = dx * cy + dy * sy, b = -dx * sy + dy * cy, i = Math.floor((depth - a) / res), j = Math.floor((side - b) / res); return i >= 0 && i < nx && j >= 0 && j < ny ? i * ny + j : -1; } };
    const st = { kind, car, cam, grid, frames: 0, hist: [], result: { ok: false, reason: 'looking' }, view: null };
    const SQ = Math.tan(45 * DEG), f0 = (cam.H - 0.25) / cam.H, BASE = 0.5;
    st.update = (img, pose) => {
      const t0 = now();
      if (!st.F) {
        // the street frame and the map: along the street from the first pose, 10 m back and 50 m
        // on (the demo starts 13 to 24 m before the space), 14 m to each side
        st.F = frameF(pose.x, pose.y, pose.th);
        const corners = [[-10, -14], [50, -14], [50, 14], [-10, 14]].map(([s, t]) => fromF(st.F, s, t));
        const x0 = Math.min(...corners.map(p => p.x)), x1 = Math.max(...corners.map(p => p.x)), y0 = Math.min(...corners.map(p => p.y)), y1 = Math.max(...corners.map(p => p.y));
        const NX = Math.ceil((x1 - x0) / 0.05), NY = Math.ceil((y1 - y0) / 0.05), n = NX * NY;
        st.M = { NX, NY, x0, y0, ph: new Uint16Array(n), po: new Uint16Array(n), lum: new Float32Array(n), lw: new Float32Array(n),
          idx: (x, y) => { const i = Math.floor((x - x0) / 0.05), j = Math.floor((y - y0) / 0.05); return i >= 0 && i < NX && j >= 0 && j < NY ? i * NY + j : -1; },
          xy: k => ({ x: x0 + (Math.floor(k / NY) + 0.5) * 0.05, y: y0 + (k % NY + 0.5) * 0.05 }) };
        const half = Math.max(x1 - x0, y1 - y0) / 2 + 1;
        st.E = evidenceGrid((x0 + x1) / 2, (y0 + y1) / 2, half, 0.1); st.Q = evidenceGrid((x0 + x1) / 2, (y0 + y1) / 2, half, 0.1);
      }
      st.frames++;
      const ip = ipmSample(grid, img), cur = frameFeatures(grid, ip, pose), d = f => Math.hypot(pose.x - f.pose.x, pose.y - f.pose.y);
      st.hist = st.hist.filter(f => d(f) < BASE + 1.0);
      let key = null;
      for (const f of st.hist) if (d(f) >= BASE && (!key || d(f) < d(key))) key = f;
      if (!st.hist.length || d(st.hist[st.hist.length - 1]) >= 0.2) st.hist.push(cur);
      const cons = key ? consistency(grid, key, cur) : null, pp = paintPoints(grid, ip.lum), M = st.M;
      const c = Math.cos(pose.th), s = Math.sin(pose.th), W = (x, y) => ({ x: pose.x + x * c - y * s, y: pose.y + x * s + y * c });
      for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) {
        const g = i * ny + j, L = ip.lum[g];
        if (!(L >= 0)) continue;
        const q = at(i, j), w = W(q.x, q.y), k = M.idx(w.x, w.y);
        if (k < 0) continue;
        const wt = 1 / (1 + dist[g] * dist[g]);
        M.lum[k] += L * wt; M.lw[k] += wt; if (M.po[k] < 65535) { M.po[k]++; if (pp.mask[g]) M.ph[k]++; }
        if (!cons || (i & 1) || (j & 1)) continue;
        const v = cons[g];
        if (!(v >= 0)) continue;
        if (Math.abs(q.x - cam.x) < SQ * Math.abs(q.y - cam.y)) st.Q.add(w.x, w.y, v > RAISED);
        if (v > RAISED) { const r = W(cam.x + (q.x - cam.x) * f0, cam.y + (q.y - cam.y) * f0); st.E.add(r.x, r.y, true); }
        else st.E.add(w.x, w.y, false);
      }
      st.ip = ip; st.cons = cons; st.paint = pp; st.pose = { ...pose };
      const cw = W(cam.x, cam.y);
      st.camS = toF(st.F, cw.x, cw.y).s;
      if (st.camS0 === undefined) st.camS0 = st.camS;
      if ((!st.result.ok || kind === 'perpendicular') && st.frames % 4 === 0) {
        const r = kind === 'perpendicular' ? mirrorBays(st) : mirrorGap(st, -8, st.camS + 6);
        if (r.det) st.result = Object.assign(r.det, { frames: st.frames });
        else st.result = { ok: false, reason: r.reason, frames: st.frames };
      }
      st.result.ms = now() - t0;
      return st.result;
    };
    return st;
  }
  // The map's cells inside a window of the street frame (s from sA to sB, t from tA to tB):
  // fn(k, s, t) for each. Only the cells of the window's bounding box are visited, not the whole
  // map (a scan of all of it every metre cost up to 0.1 s).
  function mirrorCells(st, sA, sB, tA, tB, fn) {
    const M = st.M, F = st.F, cs = [[sA, tA], [sB, tA], [sB, tB], [sA, tB]].map(([s, t]) => fromF(F, s, t));
    const i0 = Math.max(0, Math.floor((Math.min(...cs.map(p => p.x)) - M.x0) / 0.05)), i1 = Math.min(M.NX - 1, Math.floor((Math.max(...cs.map(p => p.x)) - M.x0) / 0.05));
    const j0 = Math.max(0, Math.floor((Math.min(...cs.map(p => p.y)) - M.y0) / 0.05)), j1 = Math.min(M.NY - 1, Math.floor((Math.max(...cs.map(p => p.y)) - M.y0) / 0.05));
    for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) {
      const x = M.x0 + (i + 0.5) * 0.05, y = M.y0 + (j + 0.5) * 0.05, f = toF(F, x, y);
      if (f.s >= sA && f.s <= sB && f.t >= tA && f.t <= tB) fn(i * M.NY + j, f.s, f.t, x, y);
    }
  }
  // The paint cells of the map in a window, as points in the street frame (x = s along, y = t to the left).
  function mirrorPaint(st, sA, sB, tA, tB) {
    const M = st.M, pts = [];
    mirrorCells(st, sA, sB, tA, tB, (k, s, t) => { if (M.po[k] >= 2 && M.ph[k] >= 0.5 * M.po[k]) pts.push({ x: s, y: t }); });
    return pts;
  }
  function mirrorBays(st) {
    // the bays from 25 m behind the camera to 8 m ahead; the row across the aisle for its line ends
    const car = st.car, F = st.F, pts = mirrorPaint(st, st.camS - 25, st.camS + 8, -10, 8);
    if (pts.length < 50) return { reason: 'looking for bay lines' };
    const fl = findLines(pts, 90 * DEG, 10 * DEG, { minPts: 20 });
    const P = (l, v) => ({ s: fl.nx * l.u + fl.ux * v, t: fl.ny * l.u + fl.uy * v });
    const right = fl.lines.filter(l => l.v1 < -1.0 && l.v1 - l.v0 > 0.8), left = fl.lines.filter(l => l.v0 > 1.0 && l.v1 - l.v0 > 0.8);
    let vBest = NaN, nBest = 0;
    for (const a of right) { const n = right.filter(b => Math.abs(b.v1 - a.v1) < 0.25).length; if (n > nBest) { nBest = n; vBest = a.v1; } }
    if (nBest < 2) return { reason: 'looking for bay lines' };
    const near = right.filter(b => Math.abs(b.v1 - vBest) < 0.25), tE = median(near.map(l => P(l, l.v1).t));
    const lines = [];
    for (const s of near.map(l => P(l, l.v1).s).sort((a, b) => a - b)) if (!lines.length || s - lines[lines.length - 1] > 0.5) lines.push(s);
    const bays = [];
    for (let i = 0; i + 1 < lines.length; i++) {
      const s0 = lines[i], s1 = lines[i + 1];
      if (s1 - s0 < Math.max(2.1, car.width + 0.35) || s1 - s0 > 4.0) continue;
      // judged only once the camera has swept past it from before it, to 0.5 m past its middle
      // (from beside, at the start, it gets no square views of the floor before the oblique ones;
      // judged earlier, an occupied bay came out at 0.19 once)
      const e = st.Q.region(F, s0 + 0.35, s1 - 0.35, tE - 3.0, tE - 1.0), swept = st.camS0 < s0 - 1.0 && st.camS >= (s0 + s1) / 2 + 0.5;
      bays.push({ s0, s1, raised: e.ratio, seen: e.coverage, free: swept && e.coverage >= 0.3 && e.ratio < 0.2, swept });
    }
    // and clearly less raised evidence than its neighbours seen (under half the lower one; a side
    // line hidden by a car can leave it only one). In the tests free bays came out at 0.3 to 0.45
    // of their neighbours, most parked cars above 0.5, a plain black one at 0.44
    for (let i = 0; i < bays.length; i++) {
      const b = bays[i], nb = [bays[i - 1], bays[i + 1]].filter(q => q && q.seen >= 0.3 && (Math.abs(q.s0 - b.s1) < 0.6 || Math.abs(q.s1 - b.s0) < 0.6));
      b.free = b.free && nb.length >= 1 && b.raised < 0.5 * Math.min(...nb.map(q => q.raised));
    }
    st.view = { kind: 'perpendicular', F: { ...F }, tE, bays };
    // the painted bay at a world point, whatever the camera thinks of its floor (the side sensor
    // says which bay is free: see app.js fuse)
    st.bayAt = (x, y) => { const q = toF(F, x, y), b = bays.find(bb => q.s > bb.s0 && q.s < bb.s1); return b ? bayDet(st, b, pts, tE, left, P) : null; };
    const free = bays.filter(b => b.free).sort((a, b) => a.raised - b.raised);
    if (!free.length) return { reason: bays.length ? 'no free bay yet' : 'looking for bay lines' };
    return { det: bayDet(st, free[0], pts, tE, left, P) };
  }
  // A detection for one painted bay: its lines, its entrance, its back line from paint.
  function bayDet(st, bay, pts, tE, left, P) {
    const car = st.car, F = st.F, h = new Map();
    // the back line: paint across the bay 4.5 to 7.5 m in, over most of its width
    for (const p of pts) if (p.x > bay.s0 + 0.3 && p.x < bay.s1 - 0.3 && p.y < tE - Math.max(4.5, car.length) && p.y > tE - 7.5) {
      const k = Math.round(p.y / 0.1); if (!h.has(k)) h.set(k, new Set()); h.get(k).add(Math.floor(p.x / 0.1));
    }
    let bk = null;
    for (const [k, set] of h) if (!bk || set.size > bk[1]) bk = [k, set.size];
    const backSeen = !!bk && bk[1] >= 0.6 * (bay.s1 - bay.s0 - 0.6) / 0.1, tBack = backSeen ? bk[0] * 0.1 : tE - Math.max(5.0, car.length + 0.5);
    const opp = left.map(l => P(l, l.v0).t).filter(t => t > tE + 4);
    return { ok: true, kind: 'perpendicular', F: { ...F }, s0: bay.s0 + 0.06, s1: bay.s1 - 0.06, tFront: tE, tKerb: tBack - 0.3, tGoal: tBack + 0.2,
      backSeen, tOpp: opp.length ? Math.min(...opp) : tE + LOT.aisle, oppSeen: !!opp.length, camera: 'mirror', camFree: !!bay.free };
  }
  function mirrorGap(st, sMin, sMax) {
    sMin = Math.max(sMin, sMax - 30);
    const car = st.car, F = st.F, M = st.M, E = st.E, pts = mirrorPaint(st, sMin, sMax, -5, 1);
    const fl = findLines(pts, 0, 8 * DEG, { minLen: 1.0, minPts: 20 });
    const right = fl.lines.filter(l => l.u < -0.9 && l.u > -3.5 && l.v1 - l.v0 > 2).sort((a, b) => b.u - a.u);
    if (!right.length) return { reason: 'looking for the lane line' };
    const tLane = right[0].u, bins = new Map();
    // the kerb: across the parking lane, in cells seen as ground, the brightness steps up to the pavement
    mirrorCells(st, sMin, sMax, tLane - 3.4, tLane - 0.3, (k, s, t, x, y) => {
      if (!(M.lw[k] > 0)) return;
      const e = E.idx(x, y);
      if (e < 0 || E.obs[e] < 1 || E.hit[e] > 0.15 * E.obs[e]) return;
      const b = Math.round((tLane - t) / 0.05);
      if (!bins.has(b)) bins.set(b, []);
      bins.get(b).push(M.lum[k] / M.lw[k]);
    });
    const prof = [];
    for (let b = 6; b <= 68; b++) { const a = bins.get(b); prof.push(a && a.length >= 8 ? median(a) : NaN); }
    const asph = median(prof.slice(0, 16).filter(v => v >= 0)), hi = asph * 1.3 + 8;
    let tKerb = NaN;
    for (let i = 18; i + 6 < prof.length; i++) if (prof.slice(i, i + 6).every(v => v > hi) && prof[i - 1] >= 0 && prof[i - 1] < hi) { tKerb = tLane - (0.3 + i * 0.05); break; }
    const kerbSeen = tKerb >= -1e9;
    if (!kerbSeen) tKerb = tLane - 2.2;
    // along the outer 0.6 m of the parking lane, per 10 cm: free, raised, mixed or not seen
    // (square views only: oblique ones smear the car behind into the gap)
    const tA = tLane - 0.75, tB = tLane - 0.15, along = [];
    for (let s = sMin; s <= sMax; s += 0.1) { const r = st.Q.region(F, s, s + 0.1, tA, tB); along.push({ s, ratio: r.ratio, cov: r.coverage }); }
    const state = q => (q.cov < 0.3 || !(q.ratio >= 0)) ? 'unknown' : q.ratio < 0.15 ? 'free' : q.ratio > 0.3 ? 'raised' : 'mixed';
    const bounded = (k, dd) => { for (let q = 0; q < 10; q++, k += dd) { if (k < 0 || k >= along.length) return false; const z = state(along[k]); if (z === 'raised') return true; if (z !== 'mixed') return false; } return false; };
    let best = null;
    const raised = [];
    for (let i = 0; i < along.length; i++) {
      if (state(along[i]) === 'raised') { const r0 = along[i].s; while (i + 1 < along.length && state(along[i + 1]) !== 'free' && state(along[i + 1]) !== 'unknown') i++; raised.push({ s0: r0, s1: along[i].s + 0.1 }); continue; }
      if (state(along[i]) !== 'free') continue;
      let j = i, holes = 0;
      while (j + 1 < along.length && state(along[j + 1]) !== 'raised' && (state(along[j + 1]) === 'free' || holes < 2)) { j++; holes = state(along[j]) === 'free' ? 0 : holes + 1; }
      while (j > i && state(along[j]) !== 'free') j--;
      // The near end reaches back through up to 2 m of mixed evidence (with free cells among it)
      // to the car behind: the car's own shadow, beside it, moves with the camera, so on the road
      // it does not match between two frames, and as the camera passes from that car into the
      // gap it leaves mixed evidence there (gaps were missed with it). The far end stays where
      // the free run ends.
      let a = i;
      while (a > 0 && i - a < 20 && (state(along[a - 1]) === 'mixed' || state(along[a - 1]) === 'free')) a--;
      const nearRaised = a < i && a > 0 && state(along[a - 1]) === 'raised';
      const run = { lo: along[nearRaised ? a : i].s, hi: along[j].s + 0.1 };
      run.len = run.hi - run.lo;
      if ((nearRaised || bounded(i - 1, -1)) && bounded(j + 1, 1) && run.len >= car.length + 0.8 && (!best || run.len > best.len)) best = run;
      i = j;
    }
    st.view = { kind: 'parallel', F: { ...F }, tLane, tKerb, raised, gap: best };
    if (!best) return { reason: 'looking for a gap' };
    // the far end 25 cm in: measured, it lies up to 0.2 m inside the car ahead. Measured with the
    // car's own shadow in view (30 seeds): the near end 5 cm outside to 36 cm inside the gap
    // (median 17), the far end 4 cm outside to 39 cm inside (median 9)
    return { det: { ok: true, kind: 'parallel', F: { ...F }, s0: best.lo, s1: best.hi - 0.25, tFront: tLane - 0.05, tKerb, kerbSeen, tGoal: tKerb + 0.3 + car.width / 2,
      tOpp: tLane + 2 * LOT.lane - 0.2, oppSeen: false, camera: 'mirror' } };
  }

  // The lot's typical widths, for the far side when no sensor has seen it: the car park aisle and
  // the kerbside driving lane (parkcore's AISLE and LANE_W; set by the caller, PV.LOT).
  const LOT = { aisle: 7.0, lane: 3.5 };

  function now() { return (typeof performance !== 'undefined' ? performance : Date).now(); }

  return {
    LOT,
    mirrorTracker,
    DEG, cameraModel, toCam, project, pixelRay, undistortRadius, ipmGrid, ipmSample, paintPoints, findLines,
    blur3, frameFeatures, consistency, evidenceGrid, frameF, toF, fromF, cameraTracker, depthTracker, worldModel,
    ultrasonicLayout, ultrasonicEcho, ultrasonicTracker, reflectPose, reflectSideEcho,
  };
});
