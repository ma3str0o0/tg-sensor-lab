// Юнит-тесты ядра стенда на синтетических данных.
// Запуск: node --test tests/
// Ядро берётся прямо из index.html (блок <script id="core">), чтобы тестировался
// ровно тот код, который работает на телефоне.
'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const html = fs.readFileSync(path.join(__dirname, '..', 'index.html'), 'utf8');
const m = /<script id="core">([\s\S]*?)<\/script>/.exec(html);
assert.ok(m, 'блок <script id="core"> не найден в index.html');
const ctx = { module: { exports: {} } };
ctx.globalThis = ctx;
vm.runInNewContext(m[1], ctx);
const C = ctx.module.exports;
const G = C.G;

// ---------- генераторы синтетики ----------
/** Постоянная угловая скорость w (°/с) по оси axis в течение durMs с шагом stepMs. */
function constGyro(w, axis, durMs, stepMs, t0 = 0) {
  const out = [];
  for (let t = t0; t <= t0 + durMs + 1e-9; t += stepMs) {
    out.push({ t, x: 0, y: 0, z: 0, [axis]: w });
  }
  return out;
}
/** Псевдослучайный, но детерминированный генератор. */
function rng(seed) { let s = seed >>> 0; return () => ((s = (s * 1664525 + 1013904223) >>> 0) / 2 ** 32); }
/** Акселерометр: покой (9.81 по z) → полёт (|a|≈airMag) → удар → покой. */
function throwAcc({ restMs = 1000, flightMs = 500, airMag = 0.4, stepMs = 10, noise = 0.15, seed = 1 } = {}) {
  const r = rng(seed), out = [];
  const n = () => (r() - 0.5) * 2 * noise;
  let t = 0;
  for (; t < restMs; t += stepMs) out.push({ t, x: n(), y: n(), z: G + n() });
  const tf = t;
  for (; t < tf + flightMs; t += stepMs) out.push({ t, x: airMag + n(), y: n(), z: n() });
  for (let k = 0; k < 5; k++, t += stepMs) out.push({ t, x: 3, y: 4, z: 25 }); // удар/поимка
  const tl = t;
  for (; t < tl + 1000; t += stepMs) out.push({ t, x: n(), y: n(), z: G + n() });
  return { acc: out, tStart: tf, tEnd: tf + flightMs };
}

// ================= ИНТЕГРИРОВАНИЕ УГЛА =================
test('интегрирование: 720 °/с × 0.5 с = 360°', () => {
  const r = C.integrateGyro(constGyro(720, 'z', 500, 20));
  assert.ok(Math.abs(r.z - 360) < 1e-9, `получили ${r.z}`);
  assert.equal(r.x, 0); assert.equal(r.y, 0);
  assert.ok(Math.abs(r.path - 360) < 1e-9);
});

test('интегрирование по реальному dt: неравномерные интервалы (джиттер) не искажают угол', () => {
  const r = rng(7), s = [];
  let t = 0;
  while (t < 500) { s.push({ t, x: 720, y: 0, z: 0 }); t += 8 + r() * 30; } // 8..38 мс
  s.push({ t: 500, x: 720, y: 0, z: 0 });
  const res = C.integrateGyro(s);
  assert.ok(Math.abs(res.x - 360) < 1e-6, `получили ${res.x}`);
});

test('интегрирование: окно [t0,t1] не на сэмплах — края интерполируются', () => {
  // сэмплы каждые 20 мс на 0..1000, окно 105..605 мс = ровно 0.5 с
  const res = C.integrateGyro(constGyro(720, 'y', 1000, 20), { t0: 105, t1: 605 });
  assert.ok(Math.abs(res.y - 360) < 1e-9, `получили ${res.y}`);
  assert.equal(res.n, 25); // сэмплы 120..600
});

test('интегрирование: линейно растущая скорость считается точно (трапеции)', () => {
  // ω(t) = 1440·t (°/с), t∈[0, 1] с → ∫ = 720°
  const s = [];
  for (let t = 0; t <= 1000; t += 25) s.push({ t, x: 0, y: 0, z: 1.44 * t });
  assert.ok(Math.abs(C.integrateGyro(s).z - 720) < 1e-9);
});

test('интегрирование: смещение гироскопа вычитается', () => {
  const s = constGyro(720 + 1.5, 'z', 500, 20).map(p => ({ ...p, x: 1.5, y: -0.5 }));
  const res = C.integrateGyro(s, { bias: { x: 1.5, y: -0.5, z: 1.5 } });
  assert.ok(Math.abs(res.z - 360) < 1e-9);
  assert.ok(Math.abs(res.x) < 1e-12 && Math.abs(res.y) < 1e-12);
});

test('интегрирование: отрицательное вращение и счёт дыр в данных', () => {
  const s = constGyro(-360, 'x', 1000, 20).filter(p => p.t < 400 || p.t > 700); // дыра 300 мс
  const res = C.integrateGyro(s);
  assert.ok(Math.abs(res.x + 360) < 1e-9);
  assert.equal(res.gaps, 1);
});

test('интегрирование: 2 оборота при 60 Гц', () => {
  const res = C.integrateGyro(constGyro(1440, 'x', 500, 1000 / 60));
  assert.ok(Math.abs(res.x - 720) < 1e-6, `получили ${res.x}`);
});

// ================= ДЕТЕКТОР ПОЛЁТА =================
test('полёт (гравитация включена): находит 500 мс полёта, граница ±1 шаг', () => {
  const { acc, tStart, tEnd } = throwAcc({});
  const f = C.detectFlights(acc, { gravity: 'with', threshold: 3 });
  assert.equal(f.length, 1);
  assert.ok(Math.abs(f[0].t0 - tStart) <= 10, `t0=${f[0].t0} ожидали ${tStart}`);
  assert.ok(Math.abs(f[0].t1 - tEnd) <= 10, `t1=${f[0].t1} ожидали ${tEnd}`);
  assert.ok(Math.abs(f[0].durationMs - 500) <= 10);
  assert.ok(f[0].minMag < 1);
});

test('полёт: высота по h = g·t²/8 (0.5 с → ~30.6 см)', () => {
  assert.ok(Math.abs(C.heightFromFlight(500) - G * 0.25 / 8) < 1e-12);
  assert.ok(Math.abs(C.heightFromFlight(500) * 100 - 30.6) < 0.1);
});

test('полёт: одиночный шумный сэмпл не начинает и не обрывает полёт (debounce)', () => {
  const { acc } = throwAcc({});
  acc[30] = { ...acc[30], x: 0, y: 0, z: 0.1 };          // одиночный провал на земле
  const mid = acc.findIndex(p => p.t >= 1250);
  acc[mid] = { ...acc[mid], z: 8 };                          // одиночный всплеск в полёте
  const f = C.detectFlights(acc, { gravity: 'with', threshold: 3 });
  assert.equal(f.length, 1);
  assert.ok(Math.abs(f[0].durationMs - 500) <= 10);
});

test('полёт: короткий провал (< minDuration) не считается броском', () => {
  const { acc } = throwAcc({ flightMs: 60 });
  assert.equal(C.detectFlights(acc, { gravity: 'with', minDurationMs: 100 }).length, 0);
});

test('полёт: центростремительное ускорение от вращения (|a|≈4) пропускается при пороге 3 и ловится при 5', () => {
  const { acc } = throwAcc({ airMag: 4, noise: 0.1 });
  assert.equal(C.detectFlights(acc, { gravity: 'with', threshold: 3 }).length, 0);
  assert.equal(C.detectFlights(acc, { gravity: 'with', threshold: 5 }).length, 1);
});

test('полёт (без гравитации): полёт = |a| ≈ 9.8', () => {
  const r = rng(3), acc = [];
  for (let t = 0; t < 2500; t += 10) {
    const air = t >= 1000 && t < 1400;
    const n = (r() - 0.5) * 0.3;
    acc.push(air ? { t, x: 0, y: 0, z: -G + n } : { t, x: n, y: n, z: n });
  }
  const f = C.detectFlights(acc, { gravity: 'without', tolerance: 3 });
  assert.equal(f.length, 1);
  assert.ok(Math.abs(f[0].durationMs - 400) <= 10);
});

test('полёт: незавершённый полёт в конце буфера помечается open', () => {
  const { acc } = throwAcc({});
  const cut = acc.filter(p => p.t < 1300);
  const f = C.detectFlights(cut, { gravity: 'with' });
  assert.equal(f.length, 1); assert.equal(f[0].open, true); assert.equal(f[0].t1, null);
});

test('полёт: две подряд серии бросков', () => {
  const a = throwAcc({ seed: 1 }).acc, last = a[a.length - 1].t;
  const b = throwAcc({ seed: 2, flightMs: 300 }).acc.map(p => ({ ...p, t: p.t + last + 10 }));
  const f = C.detectFlights(a.concat(b), { gravity: 'with' });
  assert.equal(f.length, 2);
  assert.ok(Math.abs(f[1].durationMs - 300) <= 10);
});

// ================= ДЕТЕКТОР НАСЫЩЕНИЯ =================
function sine(amp, freqHz, durMs, stepMs, clip = Infinity) {
  const v = [];
  for (let t = 0; t <= durMs; t += stepMs) v.push(Math.max(-clip, Math.min(clip, amp * Math.sin(2 * Math.PI * freqHz * t / 1000))));
  return v;
}

test('насыщение: синус 3000 °/с, обрезанный на 2000, даёт потолок 2000', () => {
  const r = C.detectSaturation(sine(3000, 2, 2000, 1000 / 60, 2000));
  assert.equal(r.saturated, true);
  assert.equal(r.ceiling, 2000);
  assert.ok(r.longestRun >= 3);
});

test('насыщение: необрезанный синус 1800 °/с — потолка нет', () => {
  const r = C.detectSaturation(sine(1800, 2, 2000, 1000 / 60));
  assert.equal(r.saturated, false);
  assert.equal(r.ceiling, null);
  assert.ok(Math.abs(r.peak - 1800) < 20);
});

test('насыщение: обрезка только в минус тоже ловится', () => {
  const v = sine(2500, 1.5, 2000, 1000 / 60).map(x => Math.max(-1000, x));
  const r = C.detectSaturation(v);
  assert.equal(r.saturated, true); assert.equal(r.ceiling, 1000);
});

test('насыщение: покой (плоский ноль) — не насыщение', () => {
  assert.equal(C.detectSaturation(new Array(300).fill(0.1)).saturated, false);
});

test('насыщение: два касания максимума по одному сэмплу — не насыщение', () => {
  const v = sine(1000, 1, 3000, 1000 / 60);
  assert.equal(C.detectSaturation(v, { minRun: 3 }).saturated, false);
});

// ================= ПРОЧЕЕ =================
test('частота: 50 Гц с одним пропуском', () => {
  const t = []; for (let i = 0; i <= 500; i++) if (i !== 200) t.push(i * 20);
  const s = C.intervalStats(t);
  assert.equal(s.medianMs, 20); assert.equal(s.maxMs, 40); assert.equal(s.gaps, 0); // 40 = ровно 2×медиана — не пропуск
  const t2 = t.filter((x, i) => i !== 300 && i !== 301);
  assert.equal(C.intervalStats(t2).gaps, 1);
  assert.equal(C.gradeRate(s), 'PASS');
  assert.equal(C.gradeRate({ samples: 10, medianMs: 33, p95Ms: 40 }), 'WARN');
  assert.equal(C.gradeRate({ samples: 10, medianMs: 60, p95Ms: 70 }), 'FAIL');
});

test('гравитация: 9.8 → with, 1.0 → g-единицы, 0.05 → without', () => {
  assert.equal(C.classifyGravity(9.79).mode, 'with');
  const g = C.classifyGravity(1.0); assert.equal(g.mode, 'with'); assert.equal(g.units, 'g');
  assert.equal(C.classifyGravity(0.05).mode, 'without');
  assert.equal(C.classifyGravity(5).mode, 'unknown');
});

test('единицы гироскопа: 360·57.3 и 360/57.3 распознаются как путаница рад/град', () => {
  assert.ok(Math.abs(C.gyroScaleHint(360 * C.RAD2DEG, 360) - 1 / C.RAD2DEG) < 1e-12);
  assert.ok(Math.abs(C.gyroScaleHint(2 * Math.PI, 360) - C.RAD2DEG) < 1e-12);
  assert.equal(C.gyroScaleHint(350, 360), 1);
});

test('TC4: оценка поворота', () => {
  assert.equal(C.gradeTurn({ x: 5, y: -10, z: 370 }, 'z'), 'PASS');
  assert.equal(C.gradeTurn({ x: 5, y: -10, z: -340 }, 'z'), 'WARN');
  assert.equal(C.gradeTurn({ x: 360, y: 0, z: 20 }, 'z'), 'FAIL');
});

test('TC6: распознавание и критерий броска', () => {
  const ok = C.evaluateThrow({ x: 395, y: 30, z: -20 }, { axis: 'x', revs: 1 }, 20);
  assert.equal(ok.pass, true); assert.equal(ok.recognized.revs, 1); assert.equal(ok.recognized.axis, 'x');
  assert.equal(C.evaluateThrow({ x: 395, y: 0, z: 0 }, { axis: 'x', revs: 1 }, 12).pass, false); // мало сэмплов
  assert.equal(C.evaluateThrow({ x: 420, y: 0, z: 0 }, { axis: 'x', revs: 1 }, 20).pass, false); // ошибка 60°
  assert.equal(C.evaluateThrow({ x: 640, y: 0, z: 0 }, { axis: 'x', revs: 2 }, 30).pass, true);  // 80° ≤ 90°
  assert.equal(C.evaluateThrow({ x: 10, y: 0, z: 360 }, { axis: 'x', revs: 1 }, 30).pass, false); // не та ось
  assert.equal(C.recognizeThrow({ x: 0, y: -530, z: 0 }).revs, 1.5);
});

test('TC6 → TC7: сквозной сценарий бросок → угол → вердикт', () => {
  // полёт 450 мс, в полёте вращение 800 °/с по X → 360°
  const { acc, tStart, tEnd } = throwAcc({ flightMs: 450, stepMs: 1000 / 60 });
  const gyro = [];
  for (let t = 0; t < 3000; t += 1000 / 60) gyro.push({ t, x: (t >= tStart && t < tEnd) ? 800 : 0, y: 0, z: 0 });
  const [f] = C.detectFlights(acc, { gravity: 'with' });
  const ang = C.integrateGyro(gyro, { t0: f.t0, t1: f.t1 });
  const ev = C.evaluateThrow(ang, { axis: 'x', revs: 1 }, ang.n);
  assert.ok(Math.abs(ang.x - 360) < 25, `угол ${ang.x}`);
  assert.ok(ang.n >= 15, `сэмплов ${ang.n}`); assert.equal(ev.pass, true);
  assert.equal(ev.recognized.revs, 1);
});

test('TC7: рекомендация однозначна', () => {
  const base = s => ({ available: true, tc2: { status: 'PASS', medianMs: 16.7, p95Ms: 20, hz: 60 }, tc4: { n: 3, passes: 3, meanErr: 8 }, tc6: { n: 10, passes: 9, meanSamples: 25, meanErr: 20 }, ...s });
  assert.equal(C.recommend(base({}), base({ tc6: { n: 10, passes: 4, meanSamples: 25 } })).choice, 'A');
  assert.equal(C.recommend(base({ tc2: { status: 'WARN', medianMs: 40, p95Ms: 60, hz: 25 } }), base({})).choice, 'B');
  assert.equal(C.recommend(base({}), { available: false }).choice, 'A');
  assert.equal(C.recommend(base({}), base({})).choice, 'B'); // при равенстве — детерминированный выбор
  assert.equal(C.recommend({ available: false }, { available: false }).choice, null);
});

test('CSV: экранирование', () => {
  const csv = C.toCSV(['a', 'b'], [[1, 'x,y'], [2.5, 'q"q']]);
  assert.equal(csv, 'a,b\n1,"x,y"\n2.5000,"q""q"');
});

// ================= ВРАЩАЮЩИЙСЯ ПОЛЁТ (механика твёрдого тела) =================
// Телефон — твёрдое тело, датчик смещён от центра масс на r. В полёте акселерометр
// видит f = ω×(ω×r) + ω̇×r. Гироскоп и акселерометр опрашиваются в РАЗНЫЕ моменты
// (как отдельные события Telegram), чтобы проверить интерполяцию.
const D2R = Math.PI / 180;
const crs = (a, b) => ({ x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x });
function spinThrow({ axis = 'x', wDeg = 800, r = { x: 0.01, y: 0.04, z: 0.004 }, flightMs = 450, accStep = 20, gyroStep = 20, handSpinDeg = 0, t0 = 0 } = {}) {
  const T1 = t0 + 1000, T2 = T1 + flightMs, end = T2 + 1000;
  const omega = t => {                       // °/с
    const v = { x: 0, y: 0, z: 0 };
    if (t >= T1 - 120 && t < T1) v[axis] = wDeg * (t - (T1 - 120)) / 120;   // раскрутка в руке
    else if (t >= T1 && t < T2) { v[axis] = wDeg; v[axis === 'x' ? 'y' : 'x'] = 15; } // полёт (+ лёгкая прецессия)
    else if (t < T1 - 120) v[axis] = handSpinDeg;
    return v;
  };
  const force = t => {                       // удельная сила в осях устройства
    if (t >= T1 && t < T2) { const w = omega(t), wr = { x: w.x * D2R, y: w.y * D2R, z: w.z * D2R }; return crs(wr, crs(wr, r)); }
    if (t >= T1 - 120 && t < T1) return { x: 1, y: 6, z: 22 };              // бросок: рука толкает вверх
    if (t >= T2 && t < T2 + 60) return { x: 5, y: 8, z: 28 };               // поимка
    const w = omega(t), wr = { x: w.x * D2R, y: w.y * D2R, z: w.z * D2R }, c = crs(wr, crs(wr, r));
    return { x: c.x, y: c.y, z: G + c.z };                                   // в руке: гравитация (+ вращение, если крутим)
  };
  const acc = [], gyro = [];
  for (let t = t0; t < end; t += accStep) acc.push({ t, ...force(t) });
  for (let t = t0 + 7; t < end; t += gyroStep) gyro.push({ t, ...omega(t) });
  return { acc, gyro, tStart: T1, tEnd: T2, r };
}

test('закрутка: 1 оборот за 0.45 с при плече 4 см — старый детектор «|a|<3» полёт НЕ видит', () => {
  const { acc } = spinThrow({});
  const minA = Math.min(...acc.filter(s => s.t > 1030 && s.t < 1420).map(C.mag));
  assert.ok(minA > 6, `|a| в полёте ${minA.toFixed(1)} — центростремительное ускорение`);
  assert.equal(C.detectFlights(acc, { gravity: 'with', threshold: 3 }).length, 0);
});

test('закрутка: адаптивный порог 3 + ω²·5 см ловит этот полёт', () => {
  const { acc, gyro, tStart, tEnd } = spinThrow({});
  const f = C.detectFlights(acc, { gravity: 'with', threshold: 3, gyro, leverMax: 0.05 });
  assert.equal(f.length, 1);
  assert.ok(Math.abs(f[0].t0 - tStart) <= 20 && Math.abs(f[0].t1 - tEnd) <= 20, `${f[0].t0}..${f[0].t1}`);
});

test('плечо r: подгонка по одному полёту вокруг X восстанавливает r⊥X, остаток падает до ~0', () => {
  const { acc, gyro, tStart, tEnd, r } = spinThrow({});
  const fit = C.fitLeverArm(acc, gyro, tStart, tEnd);
  assert.ok(Math.abs(fit.r.y - r.y) < 0.003 && Math.abs(fit.r.z - r.z) < 0.003, JSON.stringify(fit.r));
  assert.ok(fit.rmsRaw > 6 && fit.rms < 0.6, `до ${fit.rmsRaw.toFixed(2)}, после ${fit.rms.toFixed(2)}`);
});

test('плечо r: компонента вдоль оси вращения не наблюдаема, броски вокруг X и Z вместе дают все три', () => {
  const ne = C.emptyNE();
  const a = spinThrow({ axis: 'x' });
  const b = spinThrow({ axis: 'z', wDeg: 700, t0: 5000 });
  C.accumulateNE(ne, a.acc, a.gyro, a.tStart, a.tEnd);
  const onlyX = C.solveNE(ne);
  assert.ok(Math.abs(onlyX.x - a.r.x) > 0.005, 'по одному X-броску r.x определить нельзя');
  C.accumulateNE(ne, b.acc, b.gyro, b.tStart, b.tEnd);
  const both = C.solveNE(ne);
  for (const k of ['x', 'y', 'z']) assert.ok(Math.abs(both[k] - a.r[k]) < 0.003, `${k}: ${both[k]} vs ${a.r[k]}`);
});

test('детектор с плечом r: 2 оборота (|a| в полёте ≈ 20 м/с²) ловятся при пороге 3', () => {
  const { acc, gyro, tStart, tEnd, r } = spinThrow({ wDeg: 1310, flightMs: 550 });
  assert.equal(C.detectFlights(acc, { gravity: 'with', threshold: 3 }).length, 0);
  const f = C.detectFlights(acc, { gravity: 'with', threshold: 3, gyro, lever: r });
  assert.equal(f.length, 1);
  assert.ok(Math.abs(f[0].durationMs - 550) <= 25, `длительность ${f[0].durationMs}`);
  const ang = C.integrateGyro(gyro, { t0: f[0].t0, t1: f[0].t1 });
  assert.equal(C.evaluateThrow(ang, { axis: 'x', revs: 2 }, ang.n).recognized.revs, 2);
});

test('детектор с плечом r: быстрое кручение В РУКЕ полётом не считается (остаток ≈ g)', () => {
  const { acc, gyro, r } = spinThrow({ handSpinDeg: 1000 });
  const f = C.detectFlights(acc, { gravity: 'with', threshold: 3, gyro, lever: r });
  assert.equal(f.length, 1, 'только настоящий полёт');
  assert.ok(f[0].t0 >= 990, 'кручение в руке до броска не попало в полёт');
});
