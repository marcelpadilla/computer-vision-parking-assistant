// test_adapt.js: live adjustment vs. replanning under driver error.
// Usage: node test_adapt.js [nSeeds] [car index | "all" | "undefined"] [policies, default replan,adapt2]
// Policy "replan": after every step a full plan from the actual pose (the old behaviour).
// Policy "adapt": the driver's wheel error is accepted; the system moves the stop point
// along the arc actually driven and re-closes with a short completion (adaptStep), allowing
// one more step than planned. A full plan is made only when no adjustment exists.
// Policy "adapt2" (used by dashboard.html): as "adapt", but first with the same number of
// steps; one more step only if carrying on is predicted to drift or get too close.
'use strict';
const PC = require('./parkcore.js');
const nSeeds = +(process.argv[2] || 40);
const carArg = process.argv[3];

function gauss(rng) { const u = Math.max(1e-12, rng()), v = rng(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }

function episode(sc, sigma, seed, policy) {
  const rng = PC.mulberry32(seed + 99);
  let pose = sc.start, full = 0, adapts = 0, steps = 0, adaptMs = 0, planMs = 0;
  let relaxed = false;
  const fullPlan = () => { const p = PC.plan(pose, sc.goal, sc.obstacles, sc.car); full++; planMs = Math.max(planMs, p.ms); relaxed = !!p.relaxed; return p.ok ? p.segs.slice() : null; };
  let segs = fullPlan();
  if (!segs) return { ok: false, why: 'first plan' };
  for (let iter = 0; iter < 25; iter++) {
    if (!segs.length) {
      if (PC.parkedOk(pose, sc.goal)) break;
      segs = fullPlan(); if (!segs) return { ok: false, why: 'replan failed' };
      if (!segs.length) break;
    }
    const sg = segs[0], dir = Math.sign(sg.s);
    const ex = PC.perturb(sg, sc.car, sigma, rng);
    let run, rest;
    if (policy !== 'replan' && sigma > 0) {
      const after = segs.length - 1;
      let a;
      if (policy === 'adapt') a = PC.adaptStep(pose, ex.k, dir, sc.goal, sc.obstacles, sc.car, { maxSteps: Math.min(3, Math.max(2, segs.length)), dPlanned: Math.abs(sg.s) });
      else {
        // adapt2: same step count first; one more step only if carrying on is predicted to fail.
        a = PC.adaptStep(pose, ex.k, dir, sc.goal, sc.obstacles, sc.car, { maxSteps: Math.max(0, Math.min(3, after)), dPlanned: Math.abs(sg.s) });
        if (!a.ok && PC.monitoredLength(pose, sg, ex, sc.car, sc.obstacles, { margin: relaxed ? 0.05 : 0.10 }).early)
          a = PC.adaptStep(pose, ex.k, dir, sc.goal, sc.obstacles, sc.car, { maxSteps: Math.min(3, Math.max(1, after + 1)), dPlanned: Math.abs(sg.s) });
      }
      adaptMs = Math.max(adaptMs, a.ms);
      if (a.ok) {
        adapts++;
        const d = Math.max(0.05, a.d + gauss(rng) * sigma * 0.5);   // stop called by the system: small error
        run = { k: ex.k, s: dir * d }; rest = a.segs.map(s => ({ ...s }));
      }
    }
    if (!run) {
      const mon = PC.monitoredLength(pose, sg, ex, sc.car, sc.obstacles, { margin: relaxed ? 0.05 : 0.10 });
      run = { k: ex.k, s: dir * mon.length };
      rest = null;    // replan after this step
    }
    if (!PC.segFree(pose, run, sc.car, sc.obstacles, 0, 0.05)) return { ok: false, why: 'contact' };
    pose = PC.advance(pose, run.k, run.s); steps++;
    if (rest) segs = rest;
    else if (sigma === 0) segs = segs.slice(1);
    else { if (PC.parkedOk(pose, sc.goal)) break; segs = fullPlan(); if (!segs) return { ok: false, why: 'replan failed' }; }
  }
  const ok = PC.parkedOk(pose, sc.goal);
  return { ok, why: ok ? '' : 'final off', full, adapts, steps, adaptMs, planMs, err: PC.goalError(pose, sc.goal) };
}

const cars = carArg === undefined || carArg === 'undefined' ? [null] : carArg === 'all' ? PC.CAR_MODELS : [PC.CAR_MODELS[+carArg]];
for (const car of cars) {
  for (const id of ['perpendicular', 'parallel']) {
    for (const sigma of [0, 0.05, 0.1]) {
      const line = [];
      for (const policy of (process.argv[4] || 'replan,adapt2').split(',')) {
        let ok = 0, full = 0, ad = 0, st = 0, aMs = 0, pMs = 0, lat = 0; const why = {};
        for (let seed = 0; seed < nSeeds; seed++) {
          const sc = PC.buildScenario(id, seed, car ? { car } : {});
          const r = episode(sc, sigma, seed, policy);
          if (r.ok) { ok++; full += r.full; ad += r.adapts; st += r.steps; lat += Math.abs(r.err.lateral); } else why[r.why] = (why[r.why] || 0) + 1;
          aMs = Math.max(aMs, r.adaptMs || 0); pMs = Math.max(pMs, r.planMs || 0);
        }
        const n = Math.max(1, ok);
        line.push(`${policy} ${ok}/${nSeeds} steps ${(st / n).toFixed(1)} fullPlans ${(full / n).toFixed(1)} adjusts ${(ad / n).toFixed(1)} lat ${(lat / n * 100).toFixed(0)}cm` +
          ` worst plan ${pMs.toFixed(0)}ms adjust ${aMs.toFixed(0)}ms` + (Object.keys(why).length ? ' fails ' + JSON.stringify(why) : ''));
      }
      console.log(`${(car ? car.name : 'default Golf').padEnd(28)} ${id.padEnd(13)} s=${sigma.toFixed(2)} | ` + line.join(' | '));
    }
  }
}
