// test_parkcore.js: closed-loop check of the instruction layer in both scenarios.
// Usage: node test_parkcore.js [nSeeds] [sigma]
// For each seed: plan from the start, execute step by step (optionally with driver
// error sigma), replan after every step, and check the final pose and collisions.
'use strict';
const PC = require('./parkcore.js');

const nSeeds = +(process.argv[2] || 60);
const sigmas = process.argv[3] !== undefined ? [+process.argv[3]] : [0, 0.05, 0.1];

function runEpisode(sc, sigma, seed) {
  const rng = PC.mulberry32(seed + 99);
  let pose = sc.start, executed = 0, replans = 0, firstPlan = null, worstMs = 0, earlyStops = 0;
  for (let iter = 0; iter < 20; iter++) {
    if (iter > 0 && PC.parkedOk(pose, sc.goal)) break;
    const p = PC.plan(pose, sc.goal, sc.obstacles, sc.car);
    worstMs = Math.max(worstMs, p.ms);
    if (!p.ok) return { ok: false, why: 'plan: ' + p.reason, firstPlan, executed, worstMs };
    if (!firstPlan) firstPlan = p;
    if (iter > 0) replans++;
    // Execute the first step only, then replan (identical plan when sigma = 0).
    const sg = PC.perturb(p.segs[0], sc.car, sigma, rng);
    // The system monitors the step and may call stop early (drift or clearance).
    const mon = PC.monitoredLength(pose, p.segs[0], sg, sc.car, sc.obstacles, { margin: p.relaxed ? 0.05 : 0.10 });
    const run = { k: sg.k, s: Math.sign(sg.s) * mon.length };
    if (!PC.segFree(pose, run, sc.car, sc.obstacles, 0, 0.05)) return { ok: false, why: 'contact', firstPlan, executed, worstMs };
    pose = PC.advance(pose, run.k, run.s);
    if (mon.early) earlyStops++;
    executed++;
    if (sigma === 0 && p.segs.length === 1) break;
  }
  const ok = PC.parkedOk(pose, sc.goal);
  return { ok, why: ok ? '' : 'final pose off', firstPlan, executed, worstMs, earlyStops, err: PC.goalError(pose, sc.goal) };
}

for (const id of ['perpendicular', 'parallel']) {
  for (const sigma of sigmas) {
    const hist = {}, fails = [];
    let okN = 0, msSum = 0, msMax = 0, exSum = 0;
    for (let seed = 0; seed < nSeeds; seed++) {
      const sc = PC.buildScenario(id, seed);
      const r = runEpisode(sc, sigma, seed);
      if (r.firstPlan) {
        hist[r.firstPlan.steps] = (hist[r.firstPlan.steps] || 0) + 1;
        msSum += r.firstPlan.ms;
      }
      msMax = Math.max(msMax, r.worstMs);
      if (r.ok) { okN++; exSum += r.executed; } else fails.push(seed + ':' + r.why);
    }
    console.log(`${id.padEnd(13)} sigma=${sigma.toFixed(2)}  success ${okN}/${nSeeds}` +
      `  first-plan steps ${JSON.stringify(hist)}  mean plan ${(msSum / nSeeds).toFixed(0)} ms` +
      `  worst ${msMax.toFixed(0)} ms  executed steps (ok) ${(exSum / Math.max(1, okN)).toFixed(2)}`);
    if (fails.length) console.log('   failures: ' + fails.slice(0, 12).join(', '));
  }
}

// Predicted manoeuvre start: the car enters the street/aisle far before the slot.
for (const id of ['perpendicular', 'parallel']) {
  const hist = {}, fails = []; let ms = 0, worst = 0;
  for (let seed = 0; seed < nSeeds; seed++) {
    const base = PC.buildScenario(id, seed);
    const sc = PC.buildScenario(id, seed, { startRel: base.presets.enter, gap: base.gap, gapX: base.gapX, target: base.target });
    const r = PC.planApproach(sc.start, sc.goal, sc.obstacles, sc.car, sc.approach);
    ms += r.ms; worst = Math.max(worst, r.ms);
    if (!r.ok || !r.approachS) { fails.push(seed); continue; }
    hist[r.steps] = (hist[r.steps] || 0) + 1;
  }
  console.log(`${id.padEnd(13)} entering: start predicted ${nSeeds - fails.length}/${nSeeds}  steps incl. approach ${JSON.stringify(hist)}  mean ${(ms / nSeeds).toFixed(0)} ms  worst ${worst.toFixed(0)} ms` + (fails.length ? '  failed seeds ' + fails.join(',') : ''));
}

// The canonical start (seed 0) as instruction text.
for (const id of ['perpendicular', 'parallel']) {
  const sc = PC.buildScenario(id, 0);
  const p = PC.plan(sc.start, sc.goal, sc.obstacles, sc.car);
  console.log(`\n${sc.title} (seed 0): ${p.ok ? p.steps + ' steps, ' + p.length.toFixed(2) + ' m, clearance ' + p.clearance + ' m' + (p.usedExit ? ', exit-shuffle fallback' : '') : p.reason}`);
  if (p.ok) for (const d of PC.describe(p.segs, sc.car)) console.log('  ' + d.text);
}
