/* Movement analysis over MediaPipe Pose frames.
   frames: [{t, lm:[{x,y,v}]|null (px), wl:[{x,y,z}]|null}]
   Each criterion: source, the camera views it is valid in, measurement error per view.
   Score = 100 − Σ penalties. Uncertainty: P(fault) = Φ((value−threshold)/error). */
(function (G) {
const D2R = 180 / Math.PI;
const ang = (a, b, c) => { const v1 = Math.atan2(a.y - b.y, a.x - b.x), v2 = Math.atan2(c.y - b.y, c.x - b.x); let d = Math.abs(v1 - v2) * D2R; return d > 180 ? 360 - d : d; };
const ang3 = (a, b, c) => { const u = [a.x - b.x, a.y - b.y, a.z - b.z], v = [c.x - b.x, c.y - b.y, c.z - b.z]; const n = Math.hypot(...u) * Math.hypot(...v) || 1; return Math.acos(Math.max(-1, Math.min(1, (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]) / n))) * D2R; };
const srt = a => [...a].sort((x, y) => x - y);
const med = a => { const s = srt(a); return s.length ? s[Math.floor(s.length / 2)] : 0; };
const pct = (a, q) => { const s = srt(a); return s.length ? s[Math.min(s.length - 1, Math.floor(q * s.length))] : 0; };
const mean = a => a.length ? a.reduce((s, x) => s + x, 0) / a.length : 0;
const smooth = (a, r = 2) => a.map((_, i) => { let s = 0, c = 0; for (let j = i - r; j <= i + r; j++) if (a[j] != null) { s += a[j]; c++; } return s / c; });
const amax = (A, f) => A.reduce((b, x) => f(x) > f(b) ? x : b);
const amin = (A, f) => A.reduce((b, x) => f(x) < f(b) ? x : b);
const r0 = Math.round, abs = Math.abs;
const mid = (a, b) => ({ x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 });
const erf = x => { const s = Math.sign(x); x = abs(x); const t = 1 / (1 + .3275911 * x); return s * (1 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - .284496736) * t + .254829592) * t * Math.exp(-x * x)); };
const Phi = z => .5 * (1 + erf(z / Math.SQRT2));
const VIEW = { side: 'צד', front: 'חזית', oblique: 'אלכסון' }, NEED = { side: 'מהצד', front: 'מלפנים' };

/* criterion catalogue: views → base measurement error. Errors: single-camera pose estimation
   joint angles ≈9–10° MAE in sports movements; frontal-plane 2D angles validate poorly, so
   frontal knee alignment uses the knee:ankle separation ratio (KASR). */
const CAT = {
  squat: [
    { id: 'depth', name: 'עומק: ירך לפחות מקבילה', src: 'BSA', views: { side: 3, front: 4, oblique: 4 } },
    { id: 'trunk', name: 'גו מקביל לשוק', src: 'BSA', views: { side: 8 } },
    { id: 'heel', name: 'עקבים על הקרקע', src: 'BSA', views: { side: 2.5 } },
    { id: 'kasr', name: 'ברכיים בקו עם כפות הרגליים', src: 'BSA · KASR', views: { front: .1 } },
    { id: 'hips', name: 'אגן ישר, בלי הסטה לצד', src: 'BSA', views: { front: 2.5 } },
    { id: 'tempo', name: 'ירידה איטית פי 2 מהעלייה', src: 'BSA', views: { side: .3, front: .3, oblique: .3 } },
    { id: 'bar', name: 'מוט מעל אמצע כף הרגל', src: 'הנחיית אימון', views: { side: 3 } }
  ],
  ohp: [
    { id: 'lock', name: 'נעילת מרפקים למעלה', src: 'NSCA', views: { side: 10, front: 12 } },
    { id: 'top', name: 'מוט מסיים מעל אמצע כף הרגל', src: 'NSCA', views: { side: 3 } },
    { id: 'back', name: 'בלי הקשתה מותנית', src: 'NSCA', views: { side: 8 } },
    { id: 'level', name: 'מוט מאוזן', src: 'הנחיית אימון', views: { front: 2.5 } },
    { id: 'lat', name: 'גו בלי הטיה לצד', src: 'הנחיית אימון', views: { front: 4 } },
    { id: 'path', name: 'מסלול מוט ישר', src: 'הנחיית אימון', views: { side: 3 } }
  ],
  dl: [
    { id: 'lock', name: 'נעילת אגן מלאה', src: 'NSCA', views: { side: 8 } },
    { id: 'hyper', name: 'בלי הטיה לאחור בנעילה', src: 'NSCA', views: { side: 8 } },
    { id: 'bar', name: 'מוט צמוד לגוף', src: 'NSCA', views: { side: 3 } },
    { id: 'hips', name: 'אגן וכתפיים עולים יחד', src: 'NSCA', views: { side: 8 } },
    { id: 'kasr', name: 'ברכיים בקו עם כפות הרגליים', src: 'הנחיית אימון · KASR', views: { front: .1 } },
    { id: 'shift', name: 'בלי הסטה לצד', src: 'הנחיית אימון', views: { front: 2.5 } }
  ],
  jump: [
    { id: 'kIC', name: 'ברך מכופפת מעל 30° במגע', src: 'LESS', views: { side: 8, front: 16 } },
    { id: 'kDisp', name: 'כיפוף ברך של 45°+ אחרי המגע', src: 'LESS', views: { side: 8, front: 16 } },
    { id: 'tIC', name: 'גו נוטה קדימה במגע', src: 'LESS', views: { side: 8 } },
    { id: 'tDisp', name: 'הגו ממשיך להתכופף אחרי המגע', src: 'LESS', views: { side: 8 } },
    { id: 'sym', name: 'שתי הרגליים נוחתות יחד', src: 'LESS', views: { front: 10 } },
    { id: 'latT', name: 'גו זקוף בצד במגע', src: 'LESS', views: { front: 4 } },
    { id: 'mkIC', name: 'ברך לא פנימה מאמצע כף הרגל במגע', src: 'LESS', views: { front: 2 } },
    { id: 'mkMax', name: 'בלי קריסת ברכיים פנימה בספיגה', src: 'LESS · KASR', views: { front: .1 } },
    { id: 'wide', name: 'רוחב עמידה לא רחב מהכתפיים', src: 'LESS', views: { front: .15 } },
    { id: 'narrow', name: 'רוחב עמידה לא צר מהכתפיים', src: 'LESS', views: { front: .15 } },
    { id: 'asym', name: 'ספיגה סימטרית בין הרגליים', src: 'LESS', views: { front: 10 } },
    { id: 'shift', name: 'נחיתה במקום, בלי בריחה לצד', src: 'לא חלק מ-LESS', views: { front: 2.5 } }
  ]
};
const NAME = {}; for (const ex in CAT) for (const c of CAT[ex]) NAME[ex + c.id] = c;
let OPT = {};
/* bodyweight squat: no bar, so the bar-over-midfoot check does not apply */
const catOf = ex => CAT[ex].filter(c => !(ex === 'squat' && OPT.noBar && c.id === 'bar'));

/* ---------- per-frame features ---------- */
const SEG = [[11, 23], [23, 25], [25, 27], [11, 13], [13, 15]]; /* trunk, thigh, shin, upper arm, forearm (left; +1 = right) */
function prep(frames, height) {
  const D = [], V = frames.map((f, i) => f.lm ? i : -1).filter(i => i >= 0), VI = {}; V.forEach((i, k) => VI[i] = k);
  /* 5-frame median per landmark: a joint that jumps for one or two frames is ignored */
  const SM = V.map((i, k) => frames[i].lm.map((p, j) => {
    const W = V.slice(Math.max(0, k - 2), k + 3).map(q => frames[q].lm[j]);
    return { x: med(W.map(q => q.x)), y: med(W.map(q => q.y)), v: p.v };
  }));
  frames.forEach((f, i) => {
    if (!f.lm) return; const L = SM[VI[i]];
    const sh = mid(L[11], L[12]), hp = mid(L[23], L[24]), an = mid(L[27], L[28]), kn = mid(L[25], L[26]), wr = mid(L[15], L[16]);
    const torso = Math.hypot(sh.x - hp.x, sh.y - hp.y) || 1;
    D.push({
      i, t: f.t, L, W: f.wl, sh, hp, an, kn, wr, torso,
      r: (abs(L[11].x - L[12].x) + abs(L[23].x - L[24].x)) / 2 / torso,
      sa: Math.hypot(sh.x - an.x, sh.y - an.y), leg: an.y - hp.y, tall: an.y - sh.y,
      visL: mean([11, 13, 15, 23, 25, 27].map(j => L[j].v)), visR: mean([12, 14, 16, 24, 26, 28].map(j => L[j].v))
    });
  });
  const rmax = (key, w) => { let a = 0; return D.map((d, k) => { while (D[a].t < d.t - w) a++; let m = 0; for (let j = a; j < D.length && D[j].t <= d.t + w; j++) m = Math.max(m, D[j][key]); return m || 1; }); };
  const saM = rmax('sa', 2), legM = rmax('leg', 2), tallM = rmax('tall', 2);
  /* limb-length check: a bone that suddenly looks 15%+ longer or shorter than usual means a misplaced joint */
  const lenOf = (L, a, b) => Math.hypot(L[a].x - L[b].x, L[a].y - L[b].y);
  const medLen = [0, 1].map(o => SEG.map(([a, b]) => med(D.map(d => lenOf(d.L, a + o, b + o))) || 1));
  D.forEach(d => { d.bone = [0, 1].map(o => Math.max(...SEG.map(([a, b], k) => abs(lenOf(d.L, a + o, b + o) / medLen[o][k] - 1)))); });
  D.forEach((d, k) => { d.cm = .78 * height / saM[k]; d.legM = legM[k]; d.tallM = tallM[k]; d.view = d.r < .3 ? 'side' : d.r > .5 ? 'front' : 'oblique'; d.vis = Math.max(d.visL, d.visR); });
  return D;
}
function side(d, o, dir) {
  const L = d.L, g = j => L[j + o];
  const p = { sh: g(11), el: g(13), wr: g(15), hp: g(23), kn: g(25), an: g(27), he: g(29), ft: g(31) };
  return {
    p, mf: (p.he.x + p.ft.x) / 2,
    lean: Math.atan2((p.sh.x - p.hp.x) * dir, p.hp.y - p.sh.y) * D2R,
    shin: Math.atan2((p.kn.x - p.an.x) * dir, p.an.y - p.kn.y) * D2R,
    elb: ang(p.sh, p.el, p.wr), knee: ang(p.hp, p.kn, p.an), hip: ang(p.sh, p.hp, p.kn), heelToe: p.ft.y - p.he.y
  };
}
function front(d) {
  const L = d.L, ankW = abs(L[27].x - L[28].x) || 1;
  const medial = s => { const fm = (L[29 + s].x + L[31 + s].x) / 2; return (L[25 + s].x - fm) * Math.sign(L[24 - s].x - L[23 + s].x); };
  const flex = s => 180 - (d.W ? ang3(d.W[23 + s], d.W[25 + s], d.W[27 + s]) : ang(L[23 + s], L[25 + s], L[27 + s]));
  return {
    kasr: abs(L[25].x - L[26].x) / ankW, lat: Math.atan2(d.sh.x - d.hp.x, d.hp.y - d.sh.y) * D2R,
    shift: d.hp.x - d.an.x, wrDiff: L[15].y - L[16].y, elbL: ang(L[11], L[13], L[15]), elbR: ang(L[12], L[14], L[16]),
    medL: medial(0), medR: medial(1), stance: ankW / (abs(L[11].x - L[12].x) || 1), kL: flex(0), kR: flex(1)
  };
}

/* rep context: view, side, tracking quality */
function context(frames, D, R) {
  const views = { side: 0, front: 0, oblique: 0 }; R.forEach(d => views[d.view]++);
  const view = Object.keys(views).reduce((a, b) => views[b] > views[a] ? b : a);
  const o = mean(R.map(d => d.visL)) >= mean(R.map(d => d.visR)) ? 0 : 1;
  const dir = Math.sign(med(R.map(d => d.L[31 + o].x - d.L[29 + o].x))) || 1;
  const ts = R[0].t, te = R[R.length - 1].t;
  const tot = frames.filter(f => f.t >= ts - 1e-6 && f.t <= te + 1e-6).length || 1;
  const det = Math.min(1, R.length / tot), vis = mean(R.map(d => d.vis));
  const tor = med(R.map(d => d.torso)) || 1, kx = R.map(d => d.hp.x), ky = R.map(d => d.hp.y), sx = smooth(kx), sy = smooth(ky);
  const jit = mean(kx.map((x, i) => Math.hypot(x - sx[i], ky[i] - sy[i]))) / tor;
  const why = [];
  let mult = 1;
  if (vis < .75) { mult += (.75 - vis) * 2; why.push('המודל לא בטוח במיקום המפרקים (' + r0(vis * 100) + '%)'); }
  if (jit > .02) { mult += Math.min(1, jit * 10); why.push('הנקודות רועדות בין פריימים'); }
  if (det < .9) why.push('הגוף לא זוהה ב-' + r0(100 * (1 - det)) + '% מהפריימים');
  if (view === 'oblique') why.push('צילום באלכסון: נבדקו רק מדדים שלא תלויים בזווית');
  return { view, o, dir, det, vis, mult, why, D };
}

/* criteria engine */
function judge(ex, ctx) {
  const out = [], skipped = [];
  return {
    add(id, val, thr, kind, cap, sevScale, t, disp, em = 1) {
      const c = NAME[ex + id], e0 = c.views[ctx.view];
      if (e0 == null || val == null || isNaN(val)) return;
      let flag = '';
      if (ctx.D && t != null) {
        const f = ctx.D.reduce((b, x) => abs(x.t - t) < abs(b.t - t) ? x : b, ctx.D[0]);
        const J = ctx.view === 'side' ? [11, 23, 25, 27].map(j => j + ctx.o) : [11, 12, 23, 24, 25, 26, 27, 28];
        const v = Math.min(...J.map(j => f.L[j].v)), bone = ctx.view === 'side' ? f.bone[ctx.o] : 0;
        if (v < .8) em *= 1 + (.8 - v) * 2.5;
        if (bone > .15) { em *= 1 + (bone - .1) * 6; flag = 'השלד לא יציב ברגע הזה'; }
        else if (v < .6) flag = 'המודל לא בטוח במיקום המפרקים ברגע הזה';
      }
      const err = Math.max(1e-6, e0 * ctx.mult * em);
      const z = (kind === 'gt' ? val - thr : thr - val) / err, bad = kind === 'gt' ? val > thr : val < thr;
      const p = e0 === 0 ? (bad ? 1 : 0) : Phi(z);
      const pen = cap * Math.min(1, Math.max(.25, abs(val - thr) / sevScale));
      out.push({ id, name: c.name, src: c.src, disp, flag, bad, pen: bad ? pen : 0, vr: (bad ? pen : cap * .25) ** 2 * p * (1 - p), cert: abs(2 * p - 1), t });
    },
    done() { for (const c of catOf(ex)) if (!out.some(x => x.id === c.id)) skipped.push({ id: c.id, name: c.name, need: Object.keys(c.views).filter(v => v !== 'oblique').map(v => NEED[v]).join(' או ') }); return { crit: out, skipped }; }
  };
}
function finish(n, R, ctx, J, kv, extra) {
  const { crit, skipped } = J.done();
  const pen = crit.reduce((s, c) => s + c.pen, 0), sd = Math.sqrt(crit.reduce((s, c) => s + c.vr, 0));
  const conf = crit.length ? 100 * mean(crit.map(c => c.cert)) * ctx.det : 0;
  crit.sort((a, b) => b.bad - a.bad || b.pen - a.pen);
  return Object.assign({ n, ts: R[0].t, te: R[R.length - 1].t, view: ctx.view, o: ctx.o, dir: ctx.dir, score: Math.max(0, r0(100 - pen)), sd, conf: r0(conf), lvl: lvl(conf), why: ctx.why, crit, skipped, kv }, extra);
}
const lvl = c => c >= 70 ? 'גבוה' : c >= 40 ? 'בינוני' : 'נמוך';

function analyse(frames, ex, height, opt) {
  OPT = opt || {};
  const D = prep(frames, height);
  if (D.length < 15) return { err: 'לא זוהה גוף ברוב הסרטון. ודאו שכל הגוף בפריים.' };
  const fps = frames.length > 1 ? (frames.length - 1) / ((frames[frames.length - 1].t - frames[0].t) || 1) : 30;
  return ex === 'jump' ? jump(frames, D, fps) : lift(frames, D, ex, fps);
}

/* ---------- lifts ---------- */
function lift(frames, D, ex, fps) {
  const sig = smooth(D.map(d => ex === 'ohp' ? (d.sh.y - d.wr.y) / d.torso : ex === 'squat' ? 1 - d.leg / d.legM : d.tall / d.tallM), Math.max(1, r0(fps / 10)));
  const lo = pct(sig, .08), hi = pct(sig, .92), rng = hi - lo, minR = ex === 'ohp' ? .5 : .15;
  const segs = [];
  if (rng >= minR) {
    const tH = lo + .65 * rng, tL = lo + .35 * rng; let st = 'low', from = 0, pk = -1;
    for (let k = 0; k < sig.length; k++) {
      if (st === 'low' && sig[k] > tH) { st = 'high'; pk = k; }
      else if (st === 'high') {
        if (sig[k] > sig[pk]) pk = k;
        if (sig[k] < tL) {
          let s = pk; for (let j = pk; j >= from; j--) if (sig[j] < sig[s]) s = j;
          let e = k; while (e + 1 < sig.length && sig[e + 1] <= sig[e] && sig[e + 1] < tH) e++;
          if (D[e].t - D[s].t >= .4) segs.push({ s, pk, e });
          from = e; st = 'low';
        }
      }
    }
  }
  const reps = segs.map((g, n) => liftRep(frames, D, ex, g, n, fps));
  return { ex, D, sig, reps, fps };
}

function liftRep(frames, D, ex, { s, pk, e }, n, fps) {
  const R = D.slice(s, e + 1), B = D[pk], ctx = context(frames, D, R), J = judge(ex, ctx);
  const con = ex === 'squat' ? D.slice(pk, e + 1) : D.slice(s, pk + 1), ecc = ex === 'squat' ? D.slice(s, pk + 1) : D.slice(pk, e + 1);
  const tCon = con[con.length - 1].t - con[0].t, tEcc = ecc[ecc.length - 1].t - ecc[0].t;
  const barY = d => (ex === 'squat' ? d.sh.y : d.wr.y);
  const vy = con.slice(1).map((d, k) => (barY(con[k]) - barY(d)) * d.cm / ((d.t - con[k].t) || 1 / fps));
  const vPeak = Math.max(0, ...smooth(vy, 1)), vMean = tCon > 0 ? abs(barY(con[0]) - barY(con[con.length - 1])) * B.cm / tCon : 0;
  const S = d => side(d, ctx.o, ctx.dir), F = front, cm = B.cm;
  const kv = [['זווית צילום', VIEW[ctx.view]], ['מהירות ממוצעת בעלייה', r0(vMean) + ' ס"מ/ש\''], ['מהירות שיא', r0(vPeak) + ' ס"מ/ש\''], ['ירידה / עלייה', tEcc.toFixed(1) + ' / ' + tCon.toFixed(1) + ' ש\'']];
  if (ex === 'squat') {
    const depth = (B.hp.y - B.kn.y) * cm;
    J.add('depth', depth, 0, 'lt', 25, 15, B.t, 'אגן ' + r0(abs(depth)) + ' ס"מ ' + (depth >= 0 ? 'מתחת' : 'מעל') + ' לברך');
    const sb = S(B); J.add('trunk', sb.lean - sb.shin, 15, 'gt', 15, 20, B.t, 'הגו נוטה ' + r0(sb.lean - sb.shin) + '° יותר מהשוק');
    /* heel lift = heel AND ankle rise, measured against the toe (cancels camera shake);
       a heel point that drifts alone (occluded by the calf in deep flexion) no longer counts */
    const P0 = R.slice(0, 3).map(d => S(d).p), y0 = k => med(P0.map(p => p[k].y));
    const he0 = y0('he'), an0 = y0('an'), ft0 = y0('ft');
    const rs = R.map(d => { const p = S(d).p; return (Math.min(he0 - p.he.y, an0 - p.an.y) - (ft0 - p.ft.y)) * cm; });
    const rm = rs.map((_, i) => med(rs.slice(Math.max(0, i - 2), i + 3)));
    let hk = 0; rm.forEach((v, i) => { if (v > rm[hk]) hk = i; });
    const heV = S(R[hk]).p.he.v, rise = Math.max(0, rm[hk]);
    J.add('heel', rise, 2, 'gt', 15, 5, R[hk].t, 'עליית עקב ' + r0(rise) + ' ס"מ' + (heV < .6 ? ' (נקודת העקב מוסתרת)' : ''), heV < .6 ? 2 : 1);
    const K = amin(R, d => F(d).kasr); J.add('kasr', F(K).kasr, .9, 'lt', 20, .3, K.t, 'יחס ברכיים/קרסוליים ' + F(K).kasr.toFixed(2));
    const s0 = F(R[0]).shift, SH = amax(R, d => abs(F(d).shift - s0)); J.add('hips', abs(F(SH).shift - s0) * cm, 5, 'gt', 10, 10, SH.t, 'הסטת אגן ' + r0(abs(F(SH).shift - s0) * cm) + ' ס"מ');
    J.add('tempo', tEcc / (tCon || 1), 2, 'lt', 5, 1, B.t, 'יחס ירידה/עלייה ' + (tEcc / (tCon || 1)).toFixed(1));
    if (!OPT.noBar) { const BO = amax(R, d => abs((S(d).p.sh.x - S(d).mf) * cm)); J.add('bar', abs((S(BO).p.sh.x - S(BO).mf) * cm), 8, 'gt', 8, 10, BO.t, 'מוט ' + r0(abs((S(BO).p.sh.x - S(BO).mf) * cm)) + ' ס"מ מאמצע כף הרגל'); }
  } else if (ex === 'ohp') {
    const top = B;
    if (ctx.view === 'front') { const L = amax(R, d => Math.min(F(d).elbL, F(d).elbR)), v = Math.min(F(L).elbL, F(L).elbR); J.add('lock', v, 170, 'lt', 15, 20, L.t, 'מרפק ' + r0(v) + '° בנעילה'); }
    else { const L = amax(R, d => S(d).elb); J.add('lock', S(L).elb, 170, 'lt', 15, 20, L.t, 'מרפק ' + r0(S(L).elb) + '° בנעילה'); }
    const off = (S(top).p.wr.x - S(top).mf) * ctx.dir * cm; J.add('top', abs(off), 5, 'gt', 10, 10, top.t, 'מוט ' + r0(abs(off)) + ' ס"מ ' + (off > 0 ? 'לפני' : 'מאחורי') + ' אמצע כף הרגל');
    const BK = amin(R, d => S(d).lean); J.add('back', -S(BK).lean, 10, 'gt', 15, 15, BK.t, 'הטיית גו לאחור ' + r0(Math.max(0, -S(BK).lean)) + '°');
    const LV = amax(R.filter(d => d.t >= top.t - .3 && d.t <= top.t + .3), d => abs(F(d).wrDiff)); J.add('level', abs(F(LV).wrDiff) * cm, 4, 'gt', 10, 8, LV.t, 'הפרש גובה ידיים ' + r0(abs(F(LV).wrDiff) * cm) + ' ס"מ');
    const LT = amax(R, d => abs(F(d).lat)); J.add('lat', abs(F(LT).lat), 5, 'gt', 8, 10, LT.t, 'הטיה לצד ' + r0(abs(F(LT).lat)) + '°');
    const xs = R.map(d => S(d).p.wr.x * cm), px = Math.max(...xs) - Math.min(...xs); J.add('path', px, 12, 'gt', 5, 10, top.t, 'סטייה אופקית ' + r0(px) + ' ס"מ');
  } else {
    const st = S(B); J.add('lock', st.hip, 165, 'lt', 15, 20, B.t, 'זווית ירך ' + r0(st.hip) + '° בנעילה');
    J.add('hyper', -st.lean, 10, 'gt', 10, 15, B.t, 'הטיה לאחור ' + r0(Math.max(0, -st.lean)) + '°');
    const BO = amax(con, d => abs(S(d).p.wr.x - S(d).mf)), bo = abs(S(BO).p.wr.x - S(BO).mf) * cm; J.add('bar', bo, 8, 'gt', 15, 10, BO.t, 'מוט ' + r0(bo) + ' ס"מ מאמצע כף הרגל');
    const c40 = con[Math.floor(con.length * .4)] || con[0], hu = S(c40).lean - S(con[0]).lean; J.add('hips', hu, 8, 'gt', 15, 15, c40.t, 'הגו נשכב ' + r0(Math.max(0, hu)) + '° בתחילת המשיכה');
    const K = amin(con.slice(0, Math.max(1, Math.floor(con.length * .5))), d => F(d).kasr); J.add('kasr', F(K).kasr, .9, 'lt', 10, .3, K.t, 'יחס ברכיים/קרסוליים ' + F(K).kasr.toFixed(2));
    const s0 = F(R[0]).shift, SH = amax(R, d => abs(F(d).shift - s0)); J.add('shift', abs(F(SH).shift - s0) * cm, 5, 'gt', 10, 10, SH.t, 'הסטה ' + r0(abs(F(SH).shift - s0) * cm) + ' ס"מ');
  }
  return finish(n + 1, R, ctx, J, kv, { vMean, tk: B.t });
}

/* ---------- vertical jump ---------- */
function jump(frames, D, fps) {
  const fy = (d, s) => Math.max(d.L[29 + s].y, d.L[31 + s].y);
  const gL = med(D.map(d => fy(d, 0))), gR = med(D.map(d => fy(d, 1))), gH = med(D.map(d => d.hp.y));
  D.forEach(d => { d.lL = (gL - fy(d, 0)) * d.cm; d.lR = (gR - fy(d, 1)) * d.cm; d.hh = (gH - d.hp.y) * d.cm; });
  const sig = D.map(d => d.hh), THR = 3, air = D.map(d => d.lL > THR && d.lR > THR), runs = [];
  for (let k = 0; k < D.length; k++) if (air[k]) { let b = k; while (b + 1 < D.length && air[b + 1]) b++; if (D[b].t - D[k].t >= .08) runs.push([k, b]); k = b; }
  const lerpT = (k0, k1, f) => { if (k0 < 0 || k1 >= D.length) return D[Math.max(0, Math.min(D.length - 1, k0 < 0 ? k1 : k0))].t; const v0 = f(D[k0]), v1 = f(D[k1]); const q = v1 === v0 ? 0 : Math.max(0, Math.min(1, (THR - v0) / (v1 - v0))); return D[k0].t + q * (D[k1].t - D[k0].t); };
  const fT = 3.4 * 120 / fps / 1000; /* flight-time technical error, scaled from 3.4 ms at 120 Hz */
  const reps = runs.map(([a, b], n) => {
    const tTO = lerpT(a - 1, a, d => Math.min(d.lL, d.lR)), tLL = lerpT(b, b + 1, d => d.lL), tLR = lerpT(b, b + 1, d => d.lR), tLand = Math.min(tLL, tLR);
    const flight = Math.max(0, tLand - tTO), hFT = 981 * flight * flight / 8, hErr = 981 * flight * fT / 4;
    const k0 = Math.max(0, a - 1), PK = amax(D.slice(a, b + 1), d => d.hh), hHip = Math.max(0, PK.hh - (D[k0].hh + (D[a].hh - D[k0].hh) * ((tTO - D[k0].t) / ((D[a].t - D[k0].t) || 1))));
    const next = runs[n + 1] ? runs[n + 1][0] : D.length, Wn = D.slice(b + 1, next).filter(d => d.t <= tLand + .5);
    const R = D.filter(d => d.t >= tTO - .6 && d.t <= tLand + .5), ctx = context(frames, D, Wn.length >= 3 ? Wn : R), J = judge('jump', ctx);
    const dtF = tLR - tLL;
    const kv = [['גובה (זמן ריחוף)', hFT.toFixed(1) + ' ± ' + hErr.toFixed(1) + ' ס"מ'], ['גובה (תזוזת אגן)', hHip.toFixed(1) + ' ס"מ'], ['זמן ריחוף', r0(flight * 1000) + ' ms'], ['זווית צילום', VIEW[ctx.view]]];
    if (abs(hFT - hHip) > .25 * Math.max(hFT, hHip, 1)) ctx.why.push('שתי שיטות הגובה לא מסכימות');
    if (Wn.length >= 3) {
      const IC = Wn[0];
      J.add('sym', abs(dtF) * 1000, 1000 / fps, 'gt', 5, 1000 / fps, tLand, abs(dtF) * 1000 < 1000 / fps ? 'הפרש ' + r0(abs(dtF) * 1000) + ' ms, פחות מפריים אחד' : (dtF > 0 ? 'שמאל' : 'ימין') + ' נחתה ראשונה, ב-' + r0(abs(dtF) * 1000) + ' ms');
      if (ctx.view === 'side') {
        const S = d => side(d, ctx.o, ctx.dir), kf = d => 180 - S(d).knee, hf = d => 180 - S(d).hip;
        const PKf = amax(Wn, kf), TL = amax(Wn, d => S(d).lean);
        J.add('kIC', kf(IC), 30, 'lt', 10, 20, IC.t, 'כיפוף ברך במגע ' + r0(kf(IC)) + '°');
        J.add('kDisp', kf(PKf) - kf(IC), 45, 'lt', 15, 30, PKf.t, 'כיפוף נוסף אחרי המגע ' + r0(kf(PKf) - kf(IC)) + '°');
        J.add('tIC', S(IC).lean, 5, 'lt', 5, 10, IC.t, 'גו ' + r0(S(IC).lean) + '° קדימה במגע');
        J.add('tDisp', S(TL).lean - S(IC).lean, 5, 'lt', 5, 10, TL.t, 'הגו מתכופף עוד ' + r0(S(TL).lean - S(IC).lean) + '°');
        kv.push(['כיפוף ברך במגע / שיא', r0(kf(IC)) + '° / ' + r0(kf(PKf)) + '°'], ['כיפוף ירך שיא', r0(hf(amax(Wn, hf))) + '°']);
      } else if (ctx.view === 'front') {
        const F = front, PL = amax(Wn, d => F(d).kL), PR = amax(Wn, d => F(d).kR), f0 = F(IC);
        const icF = (f0.kL + f0.kR) / 2, disp = ((F(PL).kL - f0.kL) + (F(PR).kR - f0.kR)) / 2;
        J.add('kIC', icF, 30, 'lt', 10, 20, IC.t, 'כיפוף ברך במגע ' + r0(icF) + '° (הערכה תלת־ממדית)');
        J.add('kDisp', disp, 45, 'lt', 15, 30, PL.t, 'כיפוף נוסף אחרי המגע ' + r0(disp) + '° (הערכה תלת־ממדית)');
        J.add('latT', abs(f0.lat), 5, 'gt', 5, 10, IC.t, 'הטיית גו לצד ' + r0(abs(f0.lat)) + '°');
        const mk = Math.max(f0.medL, f0.medR) * IC.cm; J.add('mkIC', mk, 0, 'gt', 10, 5, IC.t, mk > 0 ? 'ברך ' + (f0.medL > f0.medR ? 'שמאל' : 'ימין') + ' ' + r0(mk) + ' ס"מ פנימה מכף הרגל' : 'ברכיים מעל כפות הרגליים');
        const K = amin(Wn, d => F(d).kasr); J.add('mkMax', F(K).kasr, .9, 'lt', 10, .3, K.t, 'יחס ברכיים/קרסוליים ' + F(K).kasr.toFixed(2));
        J.add('wide', f0.stance, 1.2, 'gt', 5, .4, IC.t, 'רוחב עמידה ' + f0.stance.toFixed(2) + ' מרוחב הכתפיים');
        J.add('narrow', f0.stance, .8, 'lt', 5, .4, IC.t, 'רוחב עמידה ' + f0.stance.toFixed(2) + ' מרוחב הכתפיים');
        const as = F(PL).kL - F(PR).kR; J.add('asym', abs(as), 10, 'gt', 5, 15, as > 0 ? PL.t : PR.t, 'ברך ' + (as > 0 ? 'שמאל' : 'ימין') + ' מתכופפת ' + r0(abs(as)) + '° יותר');
        const x0 = D[k0].hp.x, SH = amax(Wn, d => abs(d.hp.x - x0)), sh = abs(SH.hp.x - x0) * SH.cm, toR = (SH.hp.x - x0) * Math.sign(IC.L[24].x - IC.L[23].x) > 0;
        J.add('shift', sh, 5, 'gt', 5, 10, SH.t, 'תזוזה ל' + (toR ? 'ימין' : 'שמאל') + ' ' + r0(sh) + ' ס"מ');
      }
    } else ctx.why.push('אין מספיק פריימים אחרי הנחיתה');
    const r = finish(n + 1, R.length > 2 ? R : D.slice(a, b + 1), ctx, J, kv, { hFT, hErr, hHip, tk: tLand });
    r.ts = Math.max(D[0].t, tTO - .6); r.te = Math.min(D[D.length - 1].t, tLand + .5);
    return r;
  });
  return { ex: 'jump', D, sig, reps, fps, ground: (gL + gR) / 2 };
}

/* ---------- merge clips (several angles / sets) into one report ---------- */
function combine(results, ex, opt) {
  OPT = opt || {};
  const reps = results.filter(r => r && !r.err).flatMap(r => r.reps);
  const byId = {};
  reps.forEach(rp => rp.crit.forEach(c => (byId[c.id] = byId[c.id] || []).push(c)));
  const crit = catOf(ex).map(c => {
    const L = byId[c.id] || [];
    return { id: c.id, name: c.name, src: c.src, n: L.length, bad: L.filter(x => x.bad).length, pen: L.length ? mean(L.map(x => x.pen)) : 0, vr: L.length ? L.reduce((s, x) => s + x.vr, 0) / L.length ** 2 : 0, cert: L.length ? mean(L.map(x => x.cert)) : 0, need: Object.keys(c.views).filter(v => v !== 'oblique').map(v => NEED[v]).join(' או ') };
  });
  const meas = crit.filter(c => c.n), cover = meas.length / crit.length;
  const score = Math.max(0, r0(100 - meas.reduce((s, c) => s + c.pen, 0))), sd = Math.sqrt(meas.reduce((s, c) => s + c.vr, 0));
  const repConf = reps.length ? mean(reps.map(r => r.conf)) : 0;
  const conf = r0(repConf * (.5 + .5 * cover) * Math.min(1, Math.sqrt(reps.length / 3)));
  const less = ex === 'jump' ? { errs: meas.filter(c => c.src.startsWith('LESS') && c.bad / c.n >= .5).length, of: meas.filter(c => c.src.startsWith('LESS')).length } : null;
  const bsa = ex === 'squat' ? { ok: meas.filter(c => c.src.startsWith('BSA') && c.bad / c.n < .5).length, of: meas.filter(c => c.src.startsWith('BSA')).length } : null;
  const vl = results.filter(r => r && !r.err && r.ex !== 'jump' && r.reps.length > 1).map(r => r.reps[0].vMean > 0 ? r0(100 * (1 - r.reps[r.reps.length - 1].vMean / r.reps[0].vMean)) : null).filter(x => x != null);
  return { n: reps.length, score, sd, conf, lvl: lvl(conf), cover, crit, less, bsa, vl };
}

function readout(res, d) {
  const f = x => r0(x) + '°';
  if (d.view === 'front' || (res.ex === 'jump' && d.view !== 'side')) {
    const F = front(d);
    if (res.ex === 'jump') return [['ברך שמאל', f(F.kL)], ['ברך ימין', f(F.kR)], ['ברכיים/קרסוליים', F.kasr.toFixed(2)], ['גובה אגן', r0(d.hh || 0) + ' ס"מ']];
    if (res.ex === 'ohp') return [['מרפק ש/י', f(F.elbL) + '/' + f(F.elbR)], ['הטיה לצד', f(F.lat)], ['הפרש ידיים', r0(abs(F.wrDiff) * d.cm) + ' ס"מ']];
    return [['ברכיים/קרסוליים', F.kasr.toFixed(2)], ['הטיה לצד', f(F.lat)], ['אגן מול קרסוליים', r0(F.shift * d.cm) + ' ס"מ']];
  }
  const o = d.visL >= d.visR ? 0 : 1, dir = Math.sign(d.L[31 + o].x - d.L[29 + o].x) || 1, S = side(d, o, dir);
  if (res.ex === 'ohp') return [['מרפק', f(S.elb)], ['גו', f(S.lean)], ['מוט מול אמצע כף רגל', r0((S.p.wr.x - S.mf) * dir * d.cm) + ' ס"מ']];
  if (res.ex === 'squat') return [['ברך', f(S.knee)], ['ירך', f(S.hip)], ['גו', f(S.lean)], ['שוק', f(S.shin)]];
  if (res.ex === 'dl') return [['ירך', f(S.hip)], ['ברך', f(S.knee)], ['גו', f(S.lean)], ['מוט מאמצע כף רגל', r0(abs(S.p.wr.x - S.mf) * d.cm) + ' ס"מ']];
  return [['ברך (כיפוף)', f(180 - S.knee)], ['ירך (כיפוף)', f(180 - S.hip)], ['גו', f(S.lean)], ['גובה אגן', r0(d.hh || 0) + ' ס"מ']];
}

G.PA = { analyse, combine, readout, CAT, VIEW };
})(typeof window !== 'undefined' ? window : globalThis);
