// test_nose.js: back in and nose in, bays and kerbside, from the demo's start (the space
// known, the car arriving along the lane). For each car and seed: the stop point and the
// chain (PC.planApproach, as the demo plans it when the space is known), driven without
// error; checked for contact with the real scene, the final pose, and that the car stays on
// its own side (never beyond goal.keepY, the far edge of the aisle or road).
// Usage: node test_nose.js [nSeeds] [--no-keep]   (--no-keep: without the side rule, to compare)
'use strict';
const PC = require('./parkcore.js');
const nSeeds = +(process.argv[2] || 4), noKeep = process.argv.includes('--no-keep');
const cars = PC.CAR_MODELS.filter(c => c.shape !== 'van');

for (const id of ['perpendicular', 'parallel']) for (const nose of [false, true]) {
  let ok = 0, n = 0, steps = 0, msMax = 0;
  const fails = [], hist = {};
  cars.forEach((car, ci) => {
    for (let s = 0; s < nSeeds; s++) {
      const seed = 1 + ci * 97 + s * 13;
      const sc = PC.buildScenario(id, seed, { car, nose, startRel: id === 'parallel' ? -12 : -13, startLat: 0, startHead: 0 });
      n++;
      const keepY = sc.goal.keepY;
      if (noKeep) delete sc.goal.keepY;   // the planner unconstrained, for comparison
      const t0 = Date.now();
      const p = PC.planApproach(sc.start, sc.goal, sc.obstacles, car, sc.approach);
      msMax = Math.max(msMax, Date.now() - t0);
      if (!p.ok) { fails.push(`${car.name} s${seed}: ${p.reason}`); continue; }
      if (!PC.pathFree(sc.start, p.segs, car, sc.obstacles, 0, 0.05)) { fails.push(`${car.name} s${seed}: contact`); continue; }
      let q = sc.start;
      for (const sg of p.segs) q = PC.advance(q, sg.k, sg.s);
      if (!PC.parkedOk(q, sc.goal)) { fails.push(`${car.name} s${seed}: final pose off`); continue; }
      // direct parking: the footprint never goes beyond the far edge of the aisle or road
      let top = -Infinity; q = sc.start;
      for (const sg of p.segs) for (let i = 1; i <= 40; i++) {
        const b = PC.carBox(PC.advance(q, sg.k, sg.s * i / 40), car);
        top = Math.max(top, b.cy + Math.abs(b.hx * Math.sin(b.th)) + Math.abs(b.hy * Math.cos(b.th)));
        if (i === 40) q = PC.advance(q, sg.k, sg.s);
      }
      if (top > keepY + 0.02) { fails.push(`${car.name} s${seed}: crossed to the other side (${top.toFixed(2)} m)`); continue; }
      ok++; steps += p.segs.length;
      const key = p.segs.map(sg => sg.s < 0 ? 'R' : 'D').join('');
      hist[key] = (hist[key] || 0) + 1;
    }
  });
  console.log(`${id} ${nose ? 'nose in' : 'back in'}: ${ok}/${n} parked, ${(steps / Math.max(1, ok)).toFixed(1)} moves incl. the approach, worst plan ${msMax} ms; gears ${JSON.stringify(hist)}`);
  for (const f of fails.slice(0, 6)) console.log('  ' + f);
}
