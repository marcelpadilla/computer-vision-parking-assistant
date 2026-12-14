// test_perceive.js: the ultrasonic side sensor against the simulator's geometry, without a
// browser (no images needed). Usage: node test_perceive.js [nSeeds]
// For each seed the car drives past the space along the lane, wandering a little (+-20 cm,
// as the demo's driver does), with a reading every 8 cm. Reported: how far the measured gap
// ends are from the true ones (kerbside: the neighbours' bumpers; bays: the neighbours'
// sides at their noses), and for bays the measured row front against the nearest true nose.
// Once with the sensor searching, once with the space reported (0.6 m off along the row).
'use strict';
const PC = require('./parkcore.js');
const PV = require('./perceive.js');
const assert = require('node:assert/strict');

{
  const car = PC.buildScenario('perpendicular', 0).car, layout = PV.ultrasonicLayout(car);
  const pose = { x: 1.5, y: 2.8, th: 0.35 }, c = Math.cos(pose.th), s = Math.sin(pose.th);
  for (const distance of [3, 12]) {
    const box = { cx: pose.x - distance * s, cy: pose.y + distance * c, th: pose.th, hx: 2, hy: 0.8 };
    const mirrorBox = { ...box, cy: -box.cy, th: -box.th };
    const left = PV.ultrasonicEcho(layout, pose, [box], 1, null, 0).find(q => q.id === 'sideL');
    const right = PV.ultrasonicEcho(layout, PV.reflectPose(pose), [mirrorBox], 1, null, 0).find(q => q.id === 'sideR');
    const reflected = PV.reflectSideEcho(left);
    for (const k of ['x', 'y', 'ux', 'uy']) assert.ok(Math.abs(reflected[k] - right[k]) < 1e-10, k);
    assert.equal(reflected.r === null, right.r === null);
    if (distance === 3) {
      assert.notEqual(reflected.r, null);
      assert.ok(Math.abs(reflected.r - right.r) < 1e-10);
    } else assert.equal(reflected.r, null);
  }
  console.log('Mirrored side-sensor readings: hit and out-of-range checks passed');
}

const nSeeds = +(process.argv[2] || 40);
const stats = a => {
  if (!a.length) return 'none';
  const m = a.reduce((x, v) => x + v, 0) / a.length, sd = Math.sqrt(a.reduce((x, v) => x + (v - m) ** 2, 0) / a.length);
  return `mean ${(100 * m).toFixed(1)} cm, sd ${(100 * sd).toFixed(1)}, range ${(100 * Math.min(...a)).toFixed(1)} to ${(100 * Math.max(...a)).toFixed(1)}`;
};

for (const id of ['parallel', 'perpendicular']) {
  for (const reported of [false, true]) {
    const e0 = [], e1 = [], eRow = [], miss = [];
    for (let seed = 0; seed < nSeeds; seed++) {
      const base = PC.buildScenario(id, seed);
      const sc = PC.buildScenario(id, seed, { startRel: base.presets.enter, gap: base.gap, gapX: base.gapX, target: base.target });
      const us = PV.ultrasonicTracker(id, sc.car), layout = PV.ultrasonicLayout(sc.car), rng = PC.mulberry32(23 + seed);
      if (reported) us.target = { x: sc.slot.cx + 0.6 * (seed % 2 ? 1 : -1), y: sc.slot.cy };
      const y0 = sc.start.y;
      for (let x = sc.start.x; x < sc.slotX + 12; x += 0.08) {
        const y = y0 + 0.2 * Math.sin(0.25 * x + seed), th = Math.atan(0.05 * Math.cos(0.25 * x + seed));
        us.update(PV.ultrasonicEcho(layout, { x, y, th }, sc.obstacles, sc.parked.length, rng, 1), { x, y, th });
      }
      const r = us.result;
      if (!r.ok) { miss.push(seed + ':' + r.reason); continue; }
      const a = PV.fromF(r.F, r.s0, r.tFront), b = PV.fromF(r.F, r.s1, r.tFront);
      if (id === 'parallel') { e0.push(a.x - sc.gapX); e1.push(b.x - sc.gapX - sc.gap); continue; }
      // bays: the true neighbours of the free bay (the row on the right) and their noses (toward the aisle, +y)
      const boxes = sc.obstacles.slice(0, sc.parked.length).filter(o => o.cy < sc.lane.y).map(o => {
        const c = Math.cos(o.th), s = Math.sin(o.th), xs = [], ys = [];
        for (const [u, v] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) { xs.push(o.cx + u * o.hx * c - v * o.hy * s); ys.push(o.cy + u * o.hx * s + v * o.hy * c); }
        return { x0: Math.min(...xs), x1: Math.max(...xs), yTop: Math.max(...ys) };
      });
      const left = boxes.filter(q => q.x1 < sc.slotX).sort((p, q) => q.x1 - p.x1)[0], right = boxes.filter(q => q.x0 > sc.slotX).sort((p, q) => p.x0 - q.x0)[0];
      if (left) e0.push(a.x - left.x1);
      if (right) e1.push(b.x - right.x0);
      if (r.rowT >= -1e9) {
        const near = boxes.filter(q => q.x1 > a.x - 5 && q.x0 < b.x + 5).map(q => q.yTop);
        eRow.push(PV.fromF(r.F, (r.s0 + r.s1) / 2, r.rowT).y - Math.max(...near));
      }
    }
    console.log(`${id.padEnd(13)} ${reported ? 'reported' : 'search  '}  found ${nSeeds - miss.length}/${nSeeds}`);
    console.log(`   near end (s0): ${stats(e0)}`);
    console.log(`   far end (s1):  ${stats(e1)}`);
    if (eRow.length) console.log(`   row front (measured - nearest true nose, + = toward the aisle, safe): ${stats(eRow)}`);
    if (miss.length) console.log('   not found: ' + miss.slice(0, 10).join(', '));
  }
}
