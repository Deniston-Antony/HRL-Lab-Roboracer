/* Charts and diagrams of the December report (report.html). Needs assets/site.js (window.Charts)
   and data/report-data.js (window.REPORT). One function per kind of picture, the page's pictures at the end. */
{
  const R = window.REPORT, { lineChart, columnChart, fmt } = window.Charts;
  const { el, text, niceTicks, tooltip, placeTip, legend, tableView, watch } = window.Charts.kit;
  const BLUE = 'var(--s1)', ORANGE = 'var(--s2)', AQUA = 'var(--s3)', INK = 'var(--ink)', MUTE = 'var(--mute)', CRIT = 'var(--crit)', GREY = 'var(--box)', BACK = 'var(--panel)';
  const $ = id => document.getElementById(id);
  const at = (id, draw) => { const h = $(id); if (h) draw(h); };
  const sum = a => a.reduce((x, y) => x + y, 0);

  // A mark that answers to mouse and keyboard with a few lines of text, the first one bold
  function hover(node, host, lines) {
    const tip = tooltip(host);
    node.setAttribute('tabindex', 0);
    node.setAttribute('aria-label', lines.join(', '));
    const show = () => {
      tip.textContent = '';
      lines.forEach((line, k) => { const d = document.createElement(k ? 'div' : 'b'); d.textContent = line; tip.appendChild(d); if (!k) tip.appendChild(document.createElement('br')); });
      const h = host.getBoundingClientRect(), b = node.getBoundingClientRect();
      placeTip(tip, host, b.left - h.left + b.width / 2, b.top - h.top - 6);
    };
    const hide = () => (tip.style.display = 'none');
    node.addEventListener('pointerenter', show); node.addEventListener('pointerleave', hide);
    node.addEventListener('focus', show); node.addEventListener('blur', hide);
  }
  const start = (host, W, H, aria) => { host.innerHTML = ''; return el('svg', { viewBox: `0 0 ${W} ${H}`, height: H, role: 'img', 'aria-label': aria || '' }, host); };
  const cross = (svg, x, y, r = 4.5) => el('path', { d: `M${x - r} ${y - r}L${x + r} ${y + r}M${x - r} ${y + r}L${x + r} ${y - r}`, stroke: CRIT, 'stroke-width': 2.2, 'stroke-linecap': 'round', fill: 'none' }, svg);
  const line = (xs, ys, X, Y) => xs.map((x, i) => `${i ? 'L' : 'M'}${X(x).toFixed(1)} ${Y(ys[i]).toFixed(1)}`).join('');

  /* Rows with a name on the left and a number axis below. On a narrow screen the name goes above its row, in two lines if it is long. */
  function rows(host, cfg, paint) {
    watch(host, () => {
      const W = host.clientWidth || 600, wide = W > 620, l = wide ? cfg.left || 250 : 8, r = cfg.right || 70, top = cfg.top || 8, foot = cfg.xLabel ? 44 : 6;
      const more = !wide && cfg.rows.some(q => q.sub && (q.label + q.sub).length * 6.6 > W - l - (cfg.meanText ? 75 : 0)) ? 15 : 0, h = (cfg.row || 44) + (wide ? 0 : 20 + more);
      const H = top + h * cfg.rows.length + foot, svg = start(host, W, H, cfg.aria);
      const X = v => l + (v - cfg.x[0]) / (cfg.x[1] - cfg.x[0]) * (W - l - r);
      for (const v of cfg.ticks || niceTicks(cfg.x[0], cfg.x[1], Math.max(3, Math.floor((W - l - r) / 90)))) {
        el('line', { x1: X(v), x2: X(v), y1: top, y2: H - foot + 4, class: v === cfg.x[0] ? 'ax' : 'gl' }, svg);
        text(svg, X(v), H - 24, (cfg.fmt || (x => x))(v), { 'text-anchor': 'middle' });
      }
      text(svg, wide ? (l + W - r) / 2 : W / 2, H - 6, cfg.xLabel || '', { 'text-anchor': 'middle' });
      cfg.rows.forEach((row, i) => {
        const y = top + h * i + (wide ? h / 2 : (h + more) / 2 + 11), name = top + h * i + 15;
        if (wide) {
          text(svg, l - 14, y + (row.sub ? -2 : 4), row.label, { 'text-anchor': 'end', class: 'lab' });
          if (row.sub) text(svg, l - 14, y + 14, row.sub, { 'text-anchor': 'end' });
        } else {
          text(svg, l + 5, name, row.label + (row.sub && !more ? ', ' + row.sub : ''), { class: 'lab' });
          if (row.sub && more) text(svg, l + 5, name + 15, row.sub);
        }
        paint(svg, row, X, y, W, wide ? null : name);
      });
    });
    if (cfg.table) tableView(host, cfg.table.head, cfg.table.rows);
  }

  // before -> after, in percent
  function dumbbell(host, cfg) {
    legend(host, [['before', MUTE, 'box'], ['now', BLUE, 'box']]);
    rows(host, { x: [0, 100], fmt: v => v + ' %', right: 96, left: 292, ...cfg }, (svg, row, X, y) => {
      const p = ([a, n]) => 100 * a / n, x0 = X(p(row.a)), x1 = X(p(row.b));
      el('line', { x1: x0, x2: x1, y1: y, y2: y, stroke: 'var(--axis)', 'stroke-width': 3 }, svg);
      const a = el('circle', { cx: x0, cy: y, r: 6, fill: MUTE, stroke: BACK, 'stroke-width': 2 }, svg), b = el('circle', { cx: x1, cy: y, r: 7, fill: BLUE, stroke: BACK, 'stroke-width': 2 }, svg);
      const near = x0 - X(0) < 62;
      text(svg, near ? x0 + 11 : x0 - 11, near ? y - 9 : y + 4, `${row.a[0]} of ${row.a[1]}`, { 'text-anchor': near ? 'start' : 'end' });
      text(svg, x1 + 12, y + 4, `${row.b[0]} of ${row.b[1]}`, { class: 'lab' });
      hover(a, host, [`${row.a[0]} of ${row.a[1]} before`, row.label]); hover(b, host, [`${row.b[0]} of ${row.b[1]} now`, row.label]);
    });
  }

  // Bars from 0, one or more parts after each other: row.parts = [[value, colour, name], ...]
  function hbars(host, cfg) {
    if (cfg.legend) legend(host, cfg.legend.map(([n, c]) => [n, c, 'box']));
    rows(host, { row: 34, ...cfg }, (svg, row, X, y) => {
      if (row.bars) {
        row.bars.forEach(([v, colour, name], k) => {
          const yy = y + (k - (row.bars.length - 1) / 2) * 20, x1 = Math.max(X(v), X(0) + 1), r = Math.min(4, x1 - X(0));
          hover(el('path', { d: `M${X(0)} ${yy - 8}H${x1 - r}Q${x1} ${yy - 8} ${x1} ${yy - 8 + r}V${yy + 8 - r}Q${x1} ${yy + 8} ${x1 - r} ${yy + 8}H${X(0)}Z`, fill: colour }, svg), host, [`${Math.round(v)} % ${name}`, row.label]);
          text(svg, x1 + 9, yy + 4, Math.round(v) + ' %', { class: 'lab' });
        });
        return;
      }
      let from = 0;
      const last = row.parts.filter(p => p[0] > 0).length - 1;
      row.parts.filter(p => p[0] > 0).forEach(([v, colour, name], k) => {
        const x0 = X(from) + (k ? 2 : 0), x1 = Math.max(X(from + v), x0 + 1), r = k === last ? Math.min(4, x1 - x0) : 0;
        const bar = el('path', { d: `M${x0} ${y - 8}H${x1 - r}Q${x1} ${y - 8} ${x1} ${y - 8 + r}V${y + 8 - r}Q${x1} ${y + 8} ${x1 - r} ${y + 8}H${x0}Z`, fill: colour }, svg);
        hover(bar, host, [`${(cfg.fmt || fmt)(v)} ${name}`, ...(row.tip || [row.label])]);
        from += v;
      });
      text(svg, X(from) + 9, y + 4, row.tag, { class: 'lab' });
    });
  }

  // One dot per run. pts = [{v, tip: [lines]}], bad = [[lines], ...] runs without a value, mean = number
  function strips(host, cfg) {
    if (cfg.legend) legend(host, cfg.legend);
    rows(host, { row: 46, ...cfg }, (svg, row, X, y, W, above) => {
      row.pts.forEach((p, i) => {
        const dot = el('circle', { cx: X(p.v), cy: y + (row.pts.length > 4 ? [0, -7, 7, -3.5, 3.5][i % 5] : 0), r: 5, fill: row.colour || BLUE, 'fill-opacity': .75, stroke: BACK, 'stroke-width': 1.5 }, svg);
        hover(dot, host, p.tip);
      });
      if (row.mean != null) {
        el('line', { x1: X(row.mean), x2: X(row.mean), y1: y - 14, y2: y + 14, stroke: INK, 'stroke-width': 2.5 }, svg);
        if (cfg.meanText && above) text(svg, W, above, 'mean ' + cfg.meanText(row.mean), { 'text-anchor': 'end' });      // no room above the line on a phone
        else if (cfg.meanText) text(svg, X(row.mean), y - 18, cfg.meanText(row.mean), { 'text-anchor': 'middle', class: 'lab' });
      }
      (row.bad || []).forEach((lines, i) => { const g = el('g', {}, svg); el('rect', { x: W - (cfg.right || 70) + 6 + 15 * i, y: y - 8, width: 15, height: 16, fill: 'transparent' }, g); cross(g, W - (cfg.right || 70) + 13 + 15 * i, y); hover(g, host, lines); });
    });
  }

  // The trials of a study: score over x. Failed ones are crosses at the top edge
  function trials(host, cfg) {
    legend(host, [['trial without a failed run', BLUE, 'box'], ['trial with a failed run', CRIT, 'box'], ...(cfg.best ? [['best so far', INK, 'line']] : []), ...(cfg.hand ? [['set by hand', MUTE, 'dash']] : [])]);
    watch(host, () => {
      const W = host.clientWidth || 600, H = (host.closest('.idea') && document.documentElement.classList.contains('print') ? 185 : cfg.height || 300), m = { l: 48, r: 66, t: 46, b: 42 }, svg = start(host, W, H, cfg.aria);
      const X = v => m.l + (v - cfg.x[0]) / (cfg.x[1] - cfg.x[0]) * (W - m.l - m.r), Y = v => H - m.b - (Math.min(v, cfg.y[1]) - cfg.y[0]) / (cfg.y[1] - cfg.y[0]) * (H - m.t - m.b);
      for (const v of niceTicks(cfg.y[0], cfg.y[1], 5)) { el('line', { x1: m.l, x2: W - m.r, y1: Y(v), y2: Y(v), class: 'gl' }, svg); text(svg, m.l - 8, Y(v) + 4, v, { 'text-anchor': 'end' }); }
      for (const v of niceTicks(cfg.x[0], cfg.x[1], Math.max(3, Math.floor(W / 110)))) text(svg, X(v), H - m.b + 18, v, { 'text-anchor': 'middle' });
      el('line', { x1: m.l, x2: W - m.r, y1: H - m.b, y2: H - m.b, class: 'ax' }, svg);
      text(svg, (m.l + W - m.r) / 2, H - 6, cfg.xLabel, { 'text-anchor': 'middle' });
      text(svg, 4, 12, 'score J [s], lower is better'); text(svg, W - m.r + 8, 31, 'failed');
      if (cfg.hand) { el('path', { d: `M${m.l} ${Y(cfg.hand)}H${W - m.r}`, class: 'ref' }, svg); text(svg, W - m.r + 8, Y(cfg.hand) + 4, fmt(cfg.hand)); }
      if (cfg.best) {
        let b = Infinity, d = '';
        cfg.trials.forEach(t => { if (!t.f && t.J < b) { d += d ? `H${X(t.n)}V${Y(t.J)}` : `M${X(t.n)} ${Y(t.J)}`; b = t.J; } });
        el('path', { d: d + `H${W - m.r}`, fill: 'none', stroke: INK, 'stroke-width': 2 }, svg); text(svg, W - m.r + 8, Y(b) + 4, fmt(b), { class: 'lab' });
      }
      cfg.trials.forEach((t, i) => {
        const v = cfg.get(t);
        if (v < cfg.x[0] || v > cfg.x[1]) return;
        const lines = [t.f ? `Trial ${t.n}: a run failed (${t.why})` : `Trial ${t.n}: J = ${fmt(t.J)} s`, ...Object.entries(t.p).filter(([k]) => k !== 'v_max').map(([k, x]) => `${k} ${x}`)];
        const g = el('g', {}, svg), y = t.f ? 27 + (i % 3 - 1) * 5 : Y(t.J);
        el('circle', { cx: X(v), cy: y, r: 9, fill: 'transparent' }, g);
        if (t.f) cross(g, X(v), y, 4); else el('circle', { cx: X(v), cy: y, r: 5, fill: BLUE, 'fill-opacity': .75, stroke: BACK, 'stroke-width': 1.5 }, g);
        hover(g, host, lines);
      });
      (cfg.marks || []).forEach(([n, label]) => { const t = cfg.trials[n], x = X(cfg.get(t)), y = Y(t.J); el('circle', { cx: x, cy: y, r: 9, fill: 'none', stroke: INK, 'stroke-width': 2 }, svg); text(svg, x + 13, y - 9, label, { class: 'lab' }); });
    });
    if (cfg.table) tableView(host, cfg.table.head, cfg.table.rows);
  }

  /* A piece of a map in metres. layers: {xs, ys, colour, width, dash} | {poly: [[x, y], ...], fill} | {dot: [x, y], fill, r} | {label, x, y, dx, dy, anchor, strong} */
  function scene(host, cfg) {
    if (cfg.legend) legend(host, cfg.legend);
    watch(host, () => {
      const M = R.maps[cfg.map], [x0, x1, y0, y1] = cfg.view, W = host.clientWidth || 600, k = W / (x1 - x0), H = Math.round((y1 - y0) * k);
      const svg = start(host, W, H, cfg.aria), X = v => (v - x0) * k, Y = v => H - (v - y0) * k, id = 'c' + host.id;
      el('rect', { width: W, height: H, rx: 8 }, el('clipPath', { id }, el('defs', {}, svg)));
      const g = el('g', { 'clip-path': `url(#${id})` }, svg);
      if (M) {
        el('rect', { width: W, height: H, fill: 'var(--floor)' }, g);
        let d = '';
        for (const w of M.walls) { for (let i = 0; i < w.length; i += 2) d += `${i ? 'L' : 'M'}${X(w[i]).toFixed(1)} ${Y(w[i + 1]).toFixed(1)}`; d += 'Z'; }
        el('path', { d, fill: 'var(--wall)', 'fill-rule': 'evenodd', stroke: 'var(--wall)', 'stroke-width': 1.5 }, g);
        if (!cfg.noline) el('path', { d: line([...M.x, M.x[0]], [...M.y, M.y[0]], X, Y), fill: 'none', stroke: MUTE, 'stroke-width': 1.2, 'stroke-dasharray': '5 5' }, g);
      }
      for (const q of cfg.layers) {
        let node;
        if (q.xs) node = el('path', { d: line(q.xs, q.ys, X, Y), fill: 'none', stroke: q.colour, 'stroke-width': q.width || 2.5, 'stroke-dasharray': q.dash || 'none', 'stroke-linecap': 'round', 'stroke-linejoin': 'round', opacity: q.opacity || 1 }, g);
        else if (q.poly) node = el('path', { d: line(q.poly.map(p => p[0]), q.poly.map(p => p[1]), X, Y) + 'Z', fill: q.fill, 'fill-opacity': q.opacity || 1, stroke: q.stroke || BACK, 'stroke-width': 1.5 }, g);
        else if (q.dot) node = el('circle', { cx: X(q.dot[0]), cy: Y(q.dot[1]), r: q.r || 4, fill: q.fill, stroke: q.ring === false ? 'none' : BACK, 'stroke-width': 1.5 }, g);
        else node = text(g, X(q.x) + (q.dx || 0), Y(q.y) + (q.dy || 0), q.label, { 'text-anchor': q.anchor || 'start', class: q.soft ? '' : 'lab', style: `paint-order:stroke;stroke:var(--floor);stroke-width:4px;${q.size ? `font-size:${q.size}px` : ''}` });
        if (q.tip) hover(node, host, q.tip);
      }
    });
  }
  const car = (x, y, yaw, back = -0.145, front = 0.435, w = 0.2) => [[back, w / 2], [back, -w / 2], [front, -w / 2], [front, w / 2]].map(([u, v]) => [x + Math.cos(yaw) * u - Math.sin(yaw) * v, y + Math.sin(yaw) * u + Math.cos(yaw) * v]);
  // A point s metres along the raceline and d metres to the left of it
  function onMap(map, s, d) {
    const M = R.maps[map], n = M.s.length;
    s = ((s % M.length) + M.length) % M.length;
    let i = M.s.findLastIndex(v => v <= s);
    const j = (i + 1) % n, len = (j ? M.s[j] : M.length) - M.s[i], f = (s - M.s[i]) / len, mix = a => a[i] + f * (a[j] - a[i]);
    return [mix(M.x) + d * mix(M.nx), mix(M.y) + d * mix(M.ny), Math.atan2(M.y[j] - M.y[i], M.x[j] - M.x[i])];
  }
  const path = (map, s, d) => { const p = s.map((v, i) => onMap(map, v, d[i])); return { xs: p.map(q => q[0]), ys: p.map(q => q[1]) }; };

  /* Boxes and arrows. nodes: {id, x, y, w, h, t: title, l: [lines], o: owner, k: kind}; edges: {a: 'id.side', b: 'id.side', label, lx, ly, dash, via: [[x, y], ...]}
     side: t r b l, with a share along it, for example b.3 */
  function diagram(host, cfg) {
    const svg = el('svg', { viewBox: `0 0 ${cfg.w} ${cfg.h}`, class: 'flow', role: 'img', 'aria-label': cfg.aria }, host), mark = 'ar' + host.id;
    if (cfg.min) svg.style.minWidth = cfg.min + 'px';
    const m = el('marker', { id: mark, viewBox: '0 0 10 10', refX: 9, refY: 5, markerWidth: 7, markerHeight: 7, orient: 'auto-start-reverse' }, el('defs', {}, svg));
    el('path', { d: 'M0 0L10 5L0 10z', class: 'head' }, m);
    for (const z of cfg.zones || []) { el('rect', { x: z.x, y: z.y, width: z.w, height: z.h, rx: 14, class: 'zone' }, svg); text(svg, z.x + 14, z.y + 21, z.t, { class: 'zt' }); }
    const by = Object.fromEntries(cfg.nodes.map(n => [n.id, n]));
    const end = ref => {
      const [id, side, share] = ref.split('.'), n = by[id], f = share ? +('0.' + share) : .5;
      return side === 't' ? [n.x + n.w * f, n.y] : side === 'b' ? [n.x + n.w * f, n.y + n.h] : side === 'l' ? [n.x, n.y + n.h * f] : [n.x + n.w, n.y + n.h * f];
    };
    for (const e of cfg.edges) {
      const pts = [end(e.a), ...(e.via || []), end(e.b)];
      el('path', { d: 'M' + pts.map(p => p.join(' ')).join('L'), class: 'ln' + (e.dash ? ' dash' : '') + (e.k ? ' ' + e.k : ''), 'marker-end': `url(#${mark})`, ...(e.both ? { 'marker-start': `url(#${mark})` } : {}) }, svg);
      if (e.label) e.label.split('\n').forEach((s, i) => text(svg, e.lx ?? (pts[0][0] + pts[1][0]) / 2, (e.ly ?? (pts[0][1] + pts[1][1]) / 2 - 7) + 17 * i, s, { class: 'el', style: `text-anchor:${e.anchor || 'middle'}` }));
    }
    for (const n of cfg.nodes) {
      el('rect', { x: n.x, y: n.y, width: n.w, height: n.h, rx: 10, class: 'n ' + (n.k || '') }, svg);
      const lines = [[n.t, 'b'], ...(n.l || []).map(s => [s, '']), ...(n.o ? [[n.o, 'o']] : [])], step = 17, y0 = n.y + n.h / 2 - (lines.length - 1) * step / 2 + 5;
      lines.forEach(([s, c], i) => text(svg, n.x + n.w / 2, y0 + i * step, s, { class: c }));
    }
  }

  // ====================================================================== the pictures of the page
  const race = Object.fromEntries(R.races.map(r => [r.name, r]));
  const pair = r => [r.ok, r.n];

  at('c-before', h => {
    const rows = [
      { label: 'Race of 10 laps', sub: 'opponent and two boxes', a: [2, 5], b: [30, 30] },
      { label: 'Fallback alone, 2 m/s', sub: 'two boxes, 2 laps', a: [79, 120], b: pair(race['ftg boxes 2.0']) },
      { label: 'Fallback alone, 2 m/s', sub: 'two boxes and an opponent, 2 laps', a: [45, 120], b: pair(race['ftg opponent 2.0']) },
      { label: 'Localization stops while it drives', sub: 'car stays off the walls', a: [0, 6], b: [15, 15] },
      { label: 'MPC fails and gets the car back', sub: 'two boxes, 2 laps', a: [57, 60], b: pair(race['fail boxes 0.7']) }];
    dumbbell(h, { rows, xLabel: 'share of runs that end well', aria: 'Share of runs that end well, before and after the changes: ' + rows.map(r => `${r.label} (${r.sub}) ${r.a.join(' of ')}, now ${r.b.join(' of ')}`).join('; '),
      table: { head: ['Test', 'before', 'now'], rows: rows.map(r => [`${r.label}, ${r.sub}`, r.a.join(' of '), r.b.join(' of ')]) } });
  });

  // ---------- architecture ----------
  at('d-arch', h => diagram(h, {
    w: 1080, h: 590, min: 900,
    aria: 'Architecture. On the car: the LiDAR scan goes to the detector, the tracker, the planner and the MPC. The controller node lets either the MPC or the follow-the-gap fallback drive and sends speed and steering through the mux to the car. The health monitor watches scan, pose, tracker, planner and controller, and asks for the fallback or brakes. Offline: car model, autotuner, tests, recording and report.',
    zones: [{ x: 8, y: 6, w: 1064, h: 372, t: 'On the car, and the same in the simulator' }, { x: 8, y: 392, w: 1064, h: 190, t: 'On the laptop' }],
    nodes: [
      { id: 'lidar', x: 28, y: 146, w: 104, h: 74, t: 'LiDAR', l: ['/scan, 40 Hz'] },
      { id: 'loc', x: 28, y: 42, w: 234, h: 66, t: 'Localization (stack)', l: ['pose and speed, 40 Hz'] },
      { id: 'line', x: 292, y: 42, w: 200, h: 66, t: 'Raceline (stack)', l: ['x, y, speed, curvature'] },
      { id: 'det', x: 168, y: 146, w: 124, h: 74, t: 'Detector', l: ['scan → boxes'], o: 'Shan', k: 'team' },
      { id: 'trk', x: 328, y: 146, w: 124, h: 74, t: 'Tracker', l: ['speed, id'], o: 'Shan', k: 'team' },
      { id: 'plan', x: 488, y: 146, w: 134, h: 74, t: 'Planner', l: ['path around'], o: 'Shan + Deniston', k: 'both' },
      { id: 'mpc', x: 664, y: 146, w: 124, h: 74, t: 'MPC', l: ['60 Hz'], o: 'Riyaz', k: 'team' },
      { id: 'ftg', x: 488, y: 284, w: 300, h: 70, t: 'Fallback: follow the gap', l: ['scan only, no map, no pose, 0.7 m/s'], o: 'Shan + Deniston', k: 'both' },
      { id: 'ctl', x: 828, y: 146, w: 112, h: 208, t: 'Controller', l: ['node: who', 'drives now?', 'hand-over', 'in 1 tick'], o: 'Deniston', k: 'both' },
      { id: 'car', x: 972, y: 146, w: 88, h: 74, t: 'Car', l: ['mux, VESC,', 'servo'] },
      { id: 'mon', x: 168, y: 284, w: 284, h: 70, t: 'Health monitor', l: ['does the scan fit the map? who is silent?'], o: 'Deniston', k: 'me' },
      { id: 'model', x: 28, y: 432, w: 184, h: 128, t: 'Car model', l: ['makes the simulator', 'react like the car', 'fit_car: from a recording'], o: 'Deniston', k: 'me' },
      { id: 'tune', x: 246, y: 432, w: 184, h: 128, t: 'Autotuner', l: ['6 simulators, 60 trials,', 'every run another car'], o: 'Deniston', k: 'me' },
      { id: 'test', x: 464, y: 432, w: 184, h: 128, t: 'Tests', l: ['quick_race, race_test,', 'failure_test,', 'unit tests'], o: 'Deniston', k: 'me' },
      { id: 'rec', x: 682, y: 432, w: 184, h: 128, t: 'Record and report', l: ['bag → laps, solver,', 'tracker error, PDF'], o: 'Deniston', k: 'me' },
      { id: 'tools', x: 900, y: 432, w: 160, h: 128, t: 'Car tools', l: ['launch, checklist,', 'measure, speed,', 'deploy'], o: 'Deniston', k: 'me' }],
    edges: [
      { a: 'lidar.r', b: 'det.l' }, { a: 'det.r', b: 'trk.l' }, { a: 'trk.r', b: 'plan.l' }, { a: 'plan.r', b: 'mpc.l' }, { a: 'mpc.r', b: 'ctl.l.18' }, { a: 'ctl.r.18', b: 'car.l' },
      { a: 'loc.b.9162', b: 'det.t.6' },
      { a: 'line.r', b: 'mpc.t', via: [[726, 75]], label: 'pose and raceline go to all of them', lx: 610, ly: 66 },
      { a: 'lidar.b', b: 'ftg.b.2', via: [[80, 368], [548, 368]] },
      { a: 'ftg.r', b: 'ctl.l.83' },
      { a: 'mon.r', b: 'ctl.b', via: [[470, 319], [470, 372], [884, 372]], dash: 1, label: 'asks for the fallback', lx: 700, ly: 366 },
      { a: 'trk.b', b: 'mon.t.78', dash: 1 }, { a: 'lidar.b.8', b: 'mon.l', via: [[111, 319]], dash: 1 },
      { a: 'model.r', b: 'tune.l' }, { a: 'tune.t', b: 'ctl.b.3', via: [[338, 400], [861.6, 400]], dash: 1, label: 'parameters', lx: 520, ly: 415 }, { a: 'test.l', b: 'tune.r' }]
  }));

  // ---------- Frenet ----------
  at('c-frenet', h => {
    const s = 5.4, d = 0.45, S = Array.from({ length: 28 }, (_, i) => 0.0 + i * 0.2), [x, y, yaw] = onMap('lab_ws26', s, d), foot = onMap('lab_ws26', s, 0), p0 = onMap('lab_ws26', 0, 0);
    const mid = onMap('lab_ws26', 2.6, 0), nx = -Math.sin(yaw), ny = Math.cos(yaw);
    scene(h, { map: 'lab_ws26', view: [-6.9, 4.5, -4.2, 1.5], aria: 'The lab track with the raceline. s is the way along the raceline from the start to the foot point of the car, d is the distance from there to the car.',
      layers: [{ ...path('lab_ws26', S, S.map(() => 0)), colour: BLUE, width: 5 }, { xs: [foot[0], x], ys: [foot[1], y], colour: ORANGE, width: 4 },
        { poly: car(x, y, yaw + .12), fill: 'var(--acc)' }, { dot: [p0[0], p0[1]], fill: INK, r: 6 }, { label: 'start, s = 0', x: p0[0], y: p0[1], dx: 12, dy: 16 },
        { dot: [foot[0], foot[1]], fill: INK, r: 4 }, { label: 's = 5.4 m', x: mid[0], y: mid[1], dx: -9, dy: 4, anchor: 'end' }, { label: 'd = +0.45 m', x: (x + foot[0]) / 2, y: (y + foot[1]) / 2, dx: 14, dy: 6 }] });
  });

  // ---------- MPC horizon in a race ----------
  at('c-horizon', h => {
    const r = R.scene.rows[0], [x, y, yaw] = r.car;
    scene(h, { map: 'lab_ws26', view: [-3.2, 2.6, -3.35, -0.75], aria: 'A moment of a race: the path of the planner leads past a box and the opponent, the prediction of the MPC follows it for one second.',
      legend: [['path of the planner', INK, 'line'], ['prediction of the MPC, 1 s', BLUE, 'line'], ['opponent', ORANGE, 'box'], ['box', GREY, 'box']],
      layers: [...R.scene.boxes.map(b => ({ poly: b, fill: GREY })), { xs: r.path[0], ys: r.path[1], colour: INK, width: 3 }, { poly: car(...r.opp, -.29, .29), fill: ORANGE },
        ...r.plan[0].map((v, i) => ({ dot: [v, r.plan[1][i]], fill: BLUE, r: 5 })), { poly: car(x, y, yaw), fill: BLUE }] });
  });

  // ---------- elastic band ----------
  at('c-band', h => {
    const b = R.band, [s0, s1, lo, hi] = b.box;
    lineChart(h, { x: [0, 8.9], y: [-0.8, 0.8], xLabel: 'distance along the track [m]', yLabel: 'd, distance to the raceline [m]', xName: 'at', xFmt: v => v.toFixed(1) + (Number.isInteger(v) ? '' : ' m'), tipFmt: v => v.toFixed(2) + ' m', height: 280,
      aria: 'The elastic band around a box for three bend lengths. The longer the bend length, the earlier the car moves aside.',
      series: [{ name: 'bend length 0.2 m: late and sharp', colour: ORANGE, x: b.s, y: b['ell 0.2'] }, { name: '0.45 m, used at 1.5 m/s', colour: BLUE, x: b.s, y: b['ell 0.45'] }, { name: '0.9 m: early and gentle', colour: AQUA, x: b.s, y: b['ell 0.9'] }],
      after: f => { el('rect', { x: f.X(s0), y: f.Y(hi), width: f.X(s1) - f.X(s0), height: f.Y(lo) - f.Y(hi), rx: 3, fill: GREY }, f.svg); text(f.svg, f.X(s1) + 8, f.Y(hi) + 10, 'box', { class: 'lab' }); },
      table: { head: ['s [m]', '0.2 m', '0.45 m', '0.9 m'], rows: b.s.filter((_, i) => i % 5 === 0).map((s, i) => [s, b['ell 0.2'][5 * i], b['ell 0.45'][5 * i], b['ell 0.9'][5 * i]]) } });
  });

  // ---------- the car in the simulator ----------
  const compare = (id, key, label, unit, y) => at(id, h => {
    const c = R.car;
    lineChart(h, { x: [0, 12], y, xLabel: 'time [s]', yLabel: `${label} [${unit}]`, xName: 't =', xFmt: v => (+v.toFixed(1)) + ' s', tipFmt: v => v.toFixed(2) + ' ' + unit, height: 250,
      aria: `${label} of the real car, of the simulator alone and of the simulator with the car model for the same recorded commands`,
      series: [{ name: 'simulator alone', colour: MUTE, dash: 1, x: c.t, y: c[key + '_alone'] }, { name: 'real car', colour: ORANGE, x: c.t, y: c[key] }, { name: 'simulator with car_model', colour: BLUE, x: c.t, y: c[key + '_model'] }],
      table: { head: ['t [s]', 'real car', 'simulator alone', 'with car_model'], rows: c.t.filter((_, i) => i % 15 === 0).map((t, i) => [t.toFixed(1), c[key][15 * i], c[key + '_alone'][15 * i], c[key + '_model'][15 * i]]) } });
  });
  compare('c-yaw', 'w', 'yaw rate', 'rad/s', [-1, 3]);
  compare('c-speed', 'v', 'speed', 'm/s', [1.2, 2.4]);

  at('c-worlds', h => {
    const w = R.worlds, unit = { delay: 's', steer_rate: 'rad/s', steer_gain: '', steer_offset: 'rad', speed_gain: '', accel: 'm/s²', brake: 'm/s²', pos_noise_std: 'm', yaw_noise_std: 'rad', vel_noise_std: 'm/s' };
    const say = { delay: 'dead time', steer_rate: 'servo speed', steer_gain: 'steering, 1 = as commanded', steer_offset: 'pulls to one side', speed_gain: 'speed, 1 = as commanded', accel: 'speeding up', brake: 'braking', pos_noise_std: 'noise of the position', yaw_noise_std: 'noise of the heading', vel_noise_std: 'noise of the speed' };
    const list = w.names.map((n, i) => { const k = n.split('.').pop(), [a, b] = w.ranges[i]; return { label: say[k], sub: `${a} to ${b} ${unit[k]}`.trim(), k, a, b, m: w.measured[i], pts: w.drawn[i], u: unit[k] }; });
    legend(h, [['one drawn car', BLUE, 'box'], ['measured on Schumacher', INK, 'line']]);
    rows(h, { rows: list, x: [0, 1], ticks: [], row: document.documentElement.classList.contains('print') ? 27 : 34, right: 12, left: 200, aria: '60 drawn cars: every value lies between its lowest and highest limit' }, (svg, r, X, y) => {
      const f = v => X((v - r.a) / (r.b - r.a));
      el('line', { x1: X(0), x2: X(1), y1: y, y2: y, stroke: 'var(--grid)', 'stroke-width': 6, 'stroke-linecap': 'round' }, svg);
      r.pts.forEach(v => hover(el('circle', { cx: f(v), cy: y, r: 4, fill: BLUE, 'fill-opacity': .45 }, svg), h, [`${+v.toPrecision(3)} ${r.u}`, r.label]));
      if (r.m != null) el('line', { x1: f(r.m), x2: f(r.m), y1: y - 12, y2: y + 12, stroke: INK, 'stroke-width': 3 }, svg);
    });
    tableView(h, ['Value', 'lowest', 'highest', 'measured'], list.map(r => [`${r.label}${r.u ? ` [${r.u}]` : ''}`, r.a, r.b, r.m ?? '–']));
  });

  at('c-raceline', h => {
    const L = R.laps;
    lineChart(h, { x: [0, 24], y: [0, 9], xLabel: 's, way along the raceline of avz2 [m]', yLabel: 'speed of the raceline [m/s]', xName: 's =', xFmt: v => (+v.toFixed(1)) + ' m', tipFmt: v => v.toFixed(2) + ' m/s', height: 440,
      aria: 'Speed along the raceline of avz2: planned with 12 m/s² braking up to 8.2 m/s, planned with the measured 4 m/s² up to 4.8 m/s',
      series: [{ name: 'planner of the stack, brakes with 12 m/s²: 5.10 s', colour: MUTE, dash: 1, x: L.s, y: L.stack }, { name: 'with the measured 4 m/s²: 8.84 s', colour: BLUE, x: L.s, y: L.line }],
      table: { head: ['s [m]', '12 m/s²', '4 m/s²'], rows: L.s.filter((_, i) => i % 6 === 0).map((s, i) => [s, L.stack[6 * i], L.line[6 * i]]) } });
  });

  // ---------- autotuner ----------
  at('d-tune', h => diagram(h, {
    w: 1000, h: 300, min: 820, aria: 'Loop of the autotuner: suggest parameters, set them, drive six runs with six different cars, score, and suggest again. Six trials run at the same time. After 60 trials the best five and the values set by hand drive in new worlds.',
    nodes: [
      { id: 'yaml', x: 10, y: 44, w: 150, h: 84, t: 'autotune.yaml', l: ['node, ranges,', 'values set by hand'] },
      { id: 'sug', x: 210, y: 44, w: 160, h: 84, t: '1 Suggest', l: ['TPE looks at all', 'trials so far'], k: 'me' },
      { id: 'drive', x: 420, y: 44, w: 190, h: 84, t: '2 Drive 6 runs', l: ['2 laps each, every run', 'with another car'], k: 'me' },
      { id: 'score', x: 660, y: 44, w: 150, h: 84, t: '3 Score J', l: ['lap time, spread,', 'distance, steering'], k: 'me' },
      { id: 'world', x: 420, y: 196, w: 190, h: 76, t: 'worlds.yaml', l: ['delay, servo, braking,', 'noise: drawn at random'] },
      { id: 'check', x: 838, y: 184, w: 152, h: 100, t: '4 Final check', l: ['best five and the', 'hand values in', '10 new worlds'], k: 'me' },
      { id: 'best', x: 640, y: 196, w: 160, h: 76, t: 'Winner', l: ['_best.yaml, table,', 'figures'] }],
    edges: [{ a: 'yaml.r', b: 'sug.l' }, { a: 'sug.r', b: 'drive.l' }, { a: 'drive.r', b: 'score.l' }, { a: 'world.t', b: 'drive.b' },
      { a: 'score.t', b: 'sug.t', via: [[735, 24], [290, 24]], label: '60 trials, 6 at the same time', lx: 512, ly: 17 }, { a: 'score.r', b: 'check.t', via: [[914, 86]] }, { a: 'check.l', b: 'best.r' }]
  }));

  const T = R.tuning, handJ = T.pp.trials[1].J;
  const ppTable = { head: ['Trial', 'J [s]', 'lap [s]', 'speed_scale', 'l1_m', 'l1_q', 'result'], rows: T.pp.trials.map(t => [t.n, fmt(t.J), t.lap ?? '–', t.p.speed_scale, t.p.l1_m, t.p.l1_q, t.f ? t.why : 'ok']) };
  at('c-converge', h => trials(h, { trials: T.pp.trials, get: t => t.n, x: [0, 60], y: [7.4, 10], xLabel: 'trial', best: 1, hand: handJ, height: 310, table: ppTable,
    aria: 'Score of the 60 trials of pure pursuit. The best score falls from 8.60 to 7.69 seconds, 28 trials had a failed run.' }));
  at('c-idea', h => trials(h, { trials: T.pp.trials, get: t => t.p.speed_scale, x: [0.6, 1.6], y: [7.4, 13], xLabel: 'speed_scale, share of the raceline speed', height: 300, marks: [[43, 'chosen']],
    aria: 'Score over the speed scale: from 0.6 to 1.25 the score falls, above about 1.3 almost every trial fails' }));
  at('c-share', h => {
    const s = T.pp.share, names = ['speed_scale', 'l1_m', 'l1_q'];
    hbars(h, { legend: [['decides the score', BLUE], ['decides if a run fails', ORANGE]], x: [0, 100], fmt: v => v + ' %', left: 130, row: 62, xLabel: 'share of the differences',
      aria: 'Importance of the parameters of pure pursuit', rows: names.map(n => ({ label: n, bars: [[s.score[n], BLUE, 'of the score'], [s.fail[n], ORANGE, 'of the failures']] })),
      table: { head: ['Parameter', 'score', 'failure'], rows: names.map(n => [n, Math.round(s.score[n]) + ' %', Math.round(s.fail[n]) + ' %']) } });
  });
  const lapRow = (c, label, sub, colour) => ({ label, sub, colour, mean: c.lap, pts: c.laps.map((v, i) => ({ v, i })).filter(p => p.v != null).map(p => ({ v: p.v, tip: [`${fmt(p.v)} s per lap`, `${label}, car ${p.i + 1}`] })),
    bad: c.laps.map((v, i) => [v, i]).filter(([v]) => v == null).map(([, i]) => [`Car ${i + 1} failed`, label]) });
  // an axis that holds every dot
  const around = rows => { const v = rows.flatMap(r => r.pts.map(p => p.v)), step = Math.max(...v) - Math.min(...v) > 2 ? .5 : .2; return [Math.floor((Math.min(...v) - .03) / step) * step, Math.ceil((Math.max(...v) + .03) / step) * step].map(x => +x.toFixed(2)); };
  const lapStrip = (id, rows, aria) => at(id, h => strips(h, { rows, x: around(rows), aria, right: 78, left: 210, top: 22, meanText: v => fmt(v), xLabel: 'mean lap time of one car [s], cross: this car failed',
    table: { head: ['Values', 'mean lap [s]', 'cars', 'failed'], rows: rows.map(r => [r.label + (r.sub ? ', ' + r.sub : ''), fmt(r.mean), r.pts.length + r.bad.length, r.bad.length]) } }));
  lapStrip('c-check', T.pp.check.slice(1).map(c => lapRow(c, c.trial === 1 ? 'set by hand' : `trial ${c.trial}`, c.trial === 43 ? 'chosen: no failure' : `${c.failed} of ${c.n} failed`, c.trial === 1 ? ORANGE : BLUE)),
    'Final check of pure pursuit: the three fastest trials failed with one or two of ten new cars, trial 43 with none');
  lapStrip('c-new', [lapRow(T.pp.avz2_30[1], 'avz2, by hand', '30 new cars', ORANGE), lapRow(T.pp.avz2_30[2], 'avz2, autotuned', '30 new cars', BLUE), lapRow(T.pp.lab_ws26[0], 'lab_ws26, by hand', 'not tuned here, 10 cars', ORANGE), lapRow(T.pp.lab_ws26[1], 'lab_ws26, autotuned', 'not tuned here, 10 cars', BLUE)],
    'Lap times with new cars, by hand and autotuned, on both maps');
  at('c-lap', h => {
    const L = R.laps;
    lineChart(h, { x: [0, 24], y: [0, 7], xLabel: 's, way along the raceline of avz2 [m]', yLabel: 'speed of the car [m/s]', xName: 's =', xFmt: v => (+v.toFixed(1)) + ' m', tipFmt: v => v.toFixed(2) + ' m/s', height: 260,
      aria: 'Speed along one lap of avz2 with the values set by hand and with the autotuned ones',
      series: [{ name: 'set by hand: 8.50 s', colour: ORANGE, x: L.s, y: L.hand.v }, { name: 'autotuned: 7.83 s', colour: BLUE, x: L.s, y: L.auto.v }],
      table: { head: ['s [m]', 'by hand', 'autotuned'], rows: L.s.filter((_, i) => i % 6 === 0).map((s, i) => [s, L.hand.v[6 * i], L.auto.v[6 * i]]) } });
  });
  const mpcRows = T.mpc.check.map(c => lapRow(c, c.trial === 0 ? 'Riyaz’s values' : `trial ${c.trial}`, `${c.failed} of ${c.n} failed`, c.trial === 0 ? ORANGE : BLUE));
  at('c-mpc', h => strips(h, { rows: mpcRows, x: around(mpcRows), right: 78, left: 190, top: 22, meanText: v => fmt(v),
    xLabel: 'mean lap time of one car [s], cross: this car failed', aria: 'Final check of the MPC: four faster trials failed with 2 of 10 cars, trial 23 is 0.1 s faster and never failed',
    table: { head: ['Values', 'mean lap [s]', 'failed'], rows: T.mpc.check.map(c => [c.trial === 0 ? 'Riyaz' : `trial ${c.trial}`, fmt(c.lap), `${c.failed} of ${c.n}`]) } }));

  // ---------- planner ----------
  const P = R.planner, names = { left: 'left', right: 'right', behind: 'stay behind' };
  at('c-ways', h => {
    const s0 = P.ego[0], opp = P.obstacles.find(o => !o.is_static), box = P.obstacles.find(o => o.is_static), S = P.u.map(u => s0 + u);
    const corners = o => [[o.s_start, o.d_left], [o.s_end, o.d_left], [o.s_end, o.d_right], [o.s_start, o.d_right]].map(([s, d]) => onMap('lab_ws26', s, d).slice(0, 2));
    const show = P.ways.filter(w => w.ok), best = P.ways[P.best], n = P.u.findIndex(u => u > 5.6);
    scene(h, { map: 'lab_ws26', view: [-2.7, 3.7, -3.4, -0.55], aria: 'The four possible ways past the opponent and the box, the chosen one is on the right of both',
      legend: [['chosen: right of both', INK, 'line'], ['other possible ways', AQUA, 'line'], ['opponent', ORANGE, 'box'], ['box', GREY, 'box'], ['our car', BLUE, 'box']],
      layers: [...show.filter(w => w !== best).map(w => ({ ...path('lab_ws26', S.slice(0, n), w.d.slice(0, n)), colour: AQUA, width: 2, tip: [`Opponent: ${names[w.sides[0]]}, box: ${names[w.sides[1]]}`, `cost ${w.cost}`] })),
        { ...path('lab_ws26', S.slice(0, n), best.d.slice(0, n)), colour: INK, width: 3.5, tip: ['Chosen: right of both', `cost ${best.cost}, nothing stays in front of us`] },
        { poly: corners(opp), fill: ORANGE, tip: ['Opponent', `${fmt(opp.vs, 2)} m/s`] }, { poly: corners(box), fill: GREY, tip: ['Box', 'stands still'] }, { poly: car(...P.car.slice(0, 3)), fill: BLUE, tip: ['Our car', `${P.car[3].toFixed(2)} m/s`] }] });
  });
  at('c-corridor', h => {
    const best = P.ways[P.best], to = 7, k = P.u.findIndex(u => u > to), u = P.u.slice(0, k), name = z => z.moving ? 'opponent' : 'box';
    lineChart(h, { x: [0, to], y: [-1.2, 1.2], xLabel: 'way ahead of our rear axle [m]', yLabel: 'd, distance to the raceline [m], left is up', xName: 'in', xFmt: v => (+v.toFixed(1)) + ' m', tipFmt: v => v.toFixed(2) + ' m', height: 320,
      aria: 'The corridor that the chosen combination leaves and the smoothest line through it',
      series: [{ name: 'limits of the corridor', colour: MUTE, dash: 1, x: u, y: P.hi.slice(0, k).map(v => Math.min(v, 1.2)) }, { name: 'path', colour: INK, x: u, y: best.d.slice(0, k) }, { name: 'lower limit', quiet: 1, colour: MUTE, dash: 1, x: u, y: P.lo.slice(0, k).map(v => Math.max(v, -1.2)) }],
      after: f => {
        const shade = (ys, edge) => el('path', { d: `M${f.X(u[0])} ${f.Y(edge)}` + u.map((x, i) => `L${f.X(x)} ${f.Y(Math.max(-1.2, Math.min(1.2, ys[i])))}`).join('') + `L${f.X(u[k - 1])} ${f.Y(edge)}Z`, fill: 'var(--tint)', 'pointer-events': 'none' });
        const first = f.svg.querySelector('path');
        f.svg.insertBefore(shade(P.hi.slice(0, k), 1.2), first); f.svg.insertBefore(shade(P.lo.slice(0, k), -1.2), first);
        for (const z of P.zones) {
          el('rect', { x: f.X(z.frm), y: f.Y(z.hi), width: f.X(Math.min(z.to, to)) - f.X(z.frm), height: f.Y(z.lo) - f.Y(z.hi), rx: 3, fill: z.moving ? ORANGE : GREY, 'fill-opacity': .9, 'pointer-events': 'none' }, f.svg);
          text(f.svg, f.X(z.frm) + (z.moving ? 6 : 14), f.Y(z.moving ? z.hi : z.lo) + (z.moving ? -6 : 16), z.moving ? 'where we pass the opponent' : 'where we pass the box', { class: 'lab' });
        }
      },
      table: { head: ['way ahead [m]', 'lower limit', 'path', 'upper limit'], rows: u.filter((_, i) => i % 5 === 0).map((x, i) => [x, P.lo[5 * i], best.d[5 * i], P.hi[5 * i]]) } });
  });
  at('c-closest', h => {
    const a = race.lab_ws26.closest.map((n, i) => n + race.avz2.closest[i]), n = sum(a), top = a.slice(0, 20);
    columnChart(h, { y: [0, 120], yLabel: 'races', height: 280, legend: [['races, by the smallest distance to the opponent', BLUE]], aria: 'Smallest distance to the opponent in 420 quick races, in steps of 5 cm',
      bars: top.map((v, i) => ({ label: i % 2 ? '' : (i * .05).toFixed(1), value: v, colour: BLUE, tag: v ? v : '', text: `${v} of ${n} races\nclosest ${(i * 5)} to ${i * 5 + 5} cm` })),
      table: { head: ['Smallest distance [m]', 'races'], rows: a.map((v, i) => [i < 20 ? `${(i * .05).toFixed(2)} to ${((i + 1) * .05).toFixed(2)}` : 'more than 1.00', v]) } });
  });

  // ---------- hand-over ----------
  at('d-hand', h => diagram(h, {
    w: 1040, h: 400, min: 860, aria: 'States of the controller node: MPC drives; the fallback drives; trial plan; fallback until RB is pressed again; car stops.',
    nodes: [
      { id: 'mpc', x: 20, y: 150, w: 190, h: 92, t: 'MPC drives', l: ['60 commands', 'per second'], k: 'team' },
      { id: 'ftg', x: 430, y: 150, w: 200, h: 92, t: 'Fallback drives', l: ['follow the gap,', '0.7 m/s'], k: 'me' },
      { id: 'try', x: 410, y: 24, w: 240, h: 70, t: 'Trial plan of the MPC', l: ['does it lead past everything?'], k: 'me' },
      { id: 'lock', x: 830, y: 40, w: 190, h: 82, t: 'Fallback stays', l: ['until RB is', 'pressed again'], k: 'me' },
      { id: 'stop', x: 830, y: 262, w: 190, h: 82, t: 'Speed 0', l: ['the car stands'], k: 'stop' },
      { id: 'mon', x: 210, y: 304, w: 260, h: 78, t: 'Health monitor', l: ['pose does not fit, tracker or', 'planner silent, car stands'], k: 'me' }],
    edges: [
      { a: 'mpc.r.35', b: 'ftg.l.35', label: 'exception, NaN,\n3 slow solves, old pose:\nnext tick (17 ms)', lx: 320, ly: 139 },
      { a: 'ftg.t', b: 'try.b', label: 'after 3 s', lx: 540, ly: 127, anchor: 'start' },
      { a: 'try.l', b: 'mpc.t', via: [[115, 59]], label: 'yes: it gets the car back', lx: 262, ly: 51 },
      { a: 'try.r', b: 'ftg.r.2', via: [[700, 59], [700, 168.4]], label: 'no: ask again\nin 0.1 s', lx: 708, ly: 94, anchor: 'start' },
      { a: 'ftg.r.45', b: 'lock.b', via: [[925, 191.4]], label: '4 failures in a row', lx: 800, ly: 184 },
      { a: 'ftg.r.8', b: 'stop.l', via: [[730, 223.6], [730, 303]], label: 'fallback fails too', lx: 738, ly: 250, anchor: 'start' },
      { a: 'mon.r', b: 'ftg.b', via: [[530, 343]], dash: 1, label: 'asks for it, as long as it lasts', lx: 540, ly: 330, anchor: 'start' },
      { a: 'mpc.b', b: 'mon.l', via: [[115, 343]], dash: 1, label: 'watches', lx: 122, ly: 300, anchor: 'start' },
      { a: 'mon.b', b: 'stop.b', via: [[340, 394], [925, 394]], dash: 1, label: 'controller node silent for 0.1 s: brake', lx: 640, ly: 388 }]
  }));
  at('c-hand', h => {
    const say = { exception: ['MPC: exception', 'its code crashes'], nan: ['MPC: NaN command', ''], deactivate: ['MPC gives up', 'no solution'], timeout: ['MPC too slow', 'after 3 slow solves'], state_jump: ['pose jumps', 'by more than 0.3 m'], nan_state: ['pose is NaN', ''], state_dead: ['no more poses', 'after 0.3 s'], state_frozen: ['same pose again and again', 'after 0.3 s'], blind: ['tracker dead', 'after 0.5 s'], no_plan: ['planner dead', 'after 0.5 s'] };
    const list = Object.keys(say).map(k => { const f = R.tests.fail.find(x => x.fault === k); return { label: say[k][0], sub: say[k][1], pts: [...f.alone.map(v => ({ v, tip: [`${v} ms`, say[k][0], 'alone on the track'] })), ...f.race.map(v => ({ v, tip: [`${v} ms`, say[k][0], 'race with two boxes'] }))] }; });
    strips(h, { rows: list, x: [0, 600], left: 230, right: 24, row: 38, xLabel: 'time from the fault until the fallback drives [ms]', aria: 'Time from each fault until the fallback drives',
      table: { head: ['Fault', 'runs', 'fastest [ms]', 'slowest [ms]'], rows: list.map(r => [r.label, r.pts.length, Math.min(...r.pts.map(p => p.v)), Math.max(...r.pts.map(p => p.v))]) } });
  });

  // ---------- follow the gap: one scan in four steps ----------
  at('c-scan', h => {
    const F = R.ftg, L = 0.27, pol = (a, r) => [L + r * Math.cos(a), r * Math.sin(a)];
    const draw = [
      ['1 The scan', 'Dots: where the beams end. The box is close on the left.', g => { }],
      ['2 Gaps the car does not fit through disappear', 'Every near edge is widened by half a car. The nearest point is blocked.', (g, X, Y) => shape(g, X, Y, F.ang.map((a, i) => pol(a, F.fin[i])), AQUA, .28)],
      ['3 The best gap, and a point to aim at', 'Wide, deep and straight ahead wins. Here only a gap far to the left is deep enough.', (g, X, Y) => {
        const on = F.ang.map((a, i) => [a, F.fin[i]]).filter(([a]) => a >= F.gap[0] && a <= F.gap[1]);
        shape(g, X, Y, [[L, 0], ...on.map(([a, r]) => pol(a, r))], AQUA, .38);
        const [x, y] = pol(...F.target); el('line', { x1: X(L, 0)[0], y1: X(L, 0)[1], x2: X(x, y)[0], y2: X(x, y)[1], stroke: INK, 'stroke-width': 1.5, 'stroke-dasharray': '4 4' }, g); el('circle', { cx: X(x, y)[0], cy: X(x, y)[1], r: 6, fill: ORANGE, stroke: BACK, 'stroke-width': 2 }, g);
      }],
      ['4 How far can the whole car drive?', 'On the wanted arc (orange) the car would hit the box after 0.39 m. It takes the nearest free one (blue).', (g, X) => {
        F.arc.angles.forEach((s, i) => { if (i % 2 === 0) arc(g, X, s, Math.min(F.arc.ways[i], 2.6), MUTE, 1); });
        arc(g, X, F.arc.steer, Math.min(F.arc.free, 2.6), BLUE, 4);
      }, (g, X) => {              // on top of the car: the wanted arc, and the car at its end
        const k = Math.tan(F.arc.wanted) / 0.37, s = .389;
        el('path', { d: 'M' + car(Math.sin(k * s) / k, (1 - Math.cos(k * s)) / k, k * s).map(p => X(...p).map(v => v.toFixed(1)).join(' ')).join('L') + 'Z', fill: ORANGE, 'fill-opacity': .18, stroke: ORANGE, 'stroke-width': 2, 'stroke-dasharray': '5 4' }, g);
        arc(g, X, F.arc.wanted, s, ORANGE, 4);
      }]];
    const shape = (g, X, Y, pts, fill, o) => el('path', { d: 'M' + pts.map(p => X(...p).map(v => v.toFixed(1)).join(' ')).join('L') + 'Z', fill, 'fill-opacity': o }, g);
    const arc = (g, X, steer, way, colour, width) => { const k = Math.tan(steer) / 0.37, p = []; for (let j = 0; j <= 24; j++) { const s = way * j / 24; p.push(X(Math.abs(k) < 1e-4 ? s : Math.sin(k * s) / k, Math.abs(k) < 1e-4 ? 0 : (1 - Math.cos(k * s)) / k)); } el('path', { d: 'M' + p.map(q => q.map(v => v.toFixed(1)).join(' ')).join('L'), fill: 'none', stroke: colour, 'stroke-width': width, 'stroke-linecap': 'round' }, g); };
    draw.forEach(([title, sub, paint, onTop], i) => {
      const box = document.createElement('div'); h.appendChild(box);
      const t = document.createElement('p'), b = document.createElement('b'); b.textContent = title + (title.endsWith('?') ? ' ' : '. '); t.append(b, sub);
      const pic = document.createElement('div'); pic.id = 'scan' + i; box.append(pic, t);
      watch(pic, () => {
        const W = pic.clientWidth || 260, x0 = -.45, x1 = 2.75, y0 = -1.5, y1 = 1.5, k = W / (y1 - y0), H = (x1 - x0) * k, svg = start(pic, W, H, title + '. ' + sub);
        const X = (x, y) => [W - (y - y0) * k, H - (x - x0) * k];          // the car looks up, left is left
        el('rect', { width: W, height: H, rx: 8 }, el('clipPath', { id: 'cs' + i }, el('defs', {}, svg)));
        const g = el('g', { 'clip-path': `url(#cs${i})` }, svg);
        el('rect', { width: W, height: H, fill: 'var(--floor)' }, g);
        paint(g, X);
        F.ang.forEach((a, j) => { const [x, y] = X(...pol(a, F.raw[j])); el('circle', { cx: x, cy: y, r: 1.7, fill: INK }, g); });
        shape(g, X, null, car(0, 0, 0), BLUE, onTop ? .45 : 1);
        if (onTop) onTop(g, X);
      });
    });
  });
  at('c-slow', h => {
    const v = [0.7, 1.0, 1.4, 2.0], p = k => v.map(x => { const r = race[`fail ${k} ${x.toFixed(1)}`]; return r ? +(100 * r.ok / r.n).toFixed(1) : null; });
    const ys = [p('boxes'), p('opponent')], va = [1.0, 2.0], ya = va.map(x => { const r = race[`ftg opponent ${x.toFixed(1)}`]; return +(100 * r.ok / r.n).toFixed(1); });
    lineChart(h, { x: [0.5, 2.2], y: [60, 100], xTicksAt: v, xLabel: 'speed of the fallback [m/s]', yLabel: 'races that end well [%]', xName: 'at', xFmt: x => (+x.toFixed(2)) + ' m/s', tipFmt: y => y.toFixed(1) + ' %', height: 280,
      aria: 'Share of races that end well over the speed of the fallback: with the MPC failing every 2 to 8 seconds, and with the fallback alone',
      series: [{ name: 'MPC fails, boxes', colour: BLUE, x: v, y: ys[0], marks: 1 }, { name: 'MPC fails, boxes and opponent', colour: ORANGE, x: v, y: ys[1], marks: 1 }, { name: 'fallback alone, boxes and opponent', colour: AQUA, x: va, y: ya, marks: 1 }],
      table: { head: ['Fallback speed', 'MPC fails, boxes', 'MPC fails, boxes and opponent', 'fallback alone, boxes', 'fallback alone, boxes and opponent'], rows: v.map(x => [x.toFixed(1) + ' m/s', ...['fail boxes', 'fail opponent', 'ftg boxes', 'ftg opponent'].map(k => { const r = race[`${k} ${x.toFixed(1)}`]; return r ? `${r.ok} of ${r.n}` : '–'; })]) } });
  });

  // ---------- tests ----------
  at('d-tests', h => diagram(h, {
    w: 1040, h: 210, min: 860, aria: 'Four levels of tests: unit tests in seconds, quick races in one minute, failure tests and races in the simulator with all nodes in 20 minutes, and the real car',
    nodes: [
      { id: 'u', x: 10, y: 40, w: 210, h: 130, t: 'Unit tests', l: ['single functions', '60 tests', '20 seconds'], k: 'me' },
      { id: 'q', x: 280, y: 40, w: 210, h: 130, t: 'quick_race', l: ['real MPC, tracker, planner,', 'no ROS, every race another car', '60 races per minute'], k: 'me' },
      { id: 'r', x: 550, y: 40, w: 210, h: 130, t: 'race_test, failure_test', l: ['all nodes, real scans of', 'the simulator, 10 laps', '20 minutes'], k: 'me' },
      { id: 'c', x: 820, y: 40, w: 210, h: 130, t: 'The real car', l: ['50 % speed first,', 'then +10 % steps', 'still open'], k: 'open' }],
    edges: [{ a: 'u.r', b: 'q.l' }, { a: 'q.r', b: 'r.l' }, { a: 'r.r', b: 'c.l', dash: 1 }]
  }));
  at('c-races', h => {
    const say = { lab_ws26: 'lab_ws26', avz2: 'avz2', 'twice the noise': 'lab_ws26, twice the noise', 'width of the real car': 'cars 0.30 m wide', 'width of the real car, half speed': '… at half speed', 'box behind the hairpin': 'a box right behind the hairpin',
      'fail boxes 0.7': 'MPC fails, two boxes', 'fail opponent 0.7': 'MPC fails, boxes and opponent', 'ftg boxes 0.7': 'fallback alone 0.7 m/s, boxes', 'ftg boxes 1.0': 'fallback alone 1 m/s, boxes', 'ftg boxes 2.0': 'fallback alone 2 m/s, boxes', 'ftg opponent 1.0': '… 1 m/s, boxes and opponent', 'ftg opponent 2.0': '… 2 m/s, boxes and opponent' };
    const list = Object.keys(say).filter(k => race[k]).map(k => race[k]), pct = (a, n) => 100 * a / n;
    hbars(h, { legend: [['touched something', CRIT], ['stuck or too slow', MUTE]], x: [0, 30], left: 262, right: 110, row: 32, fmt: v => (+v.toFixed(1)) + ' %', xLabel: 'races that did not end well',
      aria: 'Share of quick races that did not end well: ' + list.map(r => `${say[r.name]} ${r.n - r.ok} of ${r.n}`).join(', '),
      rows: list.map(r => ({ label: say[r.name], parts: [[pct(r.car + r.box + r.wall, r.n), CRIT, 'touched something'], [pct(r.stuck + r.slow, r.n), MUTE, 'stuck or too slow']], tag: `${r.n - r.ok} of ${r.n}`, tip: [say[r.name], `opponent ${r.car}, box ${r.box}, wall ${r.wall}, stuck ${r.stuck + r.slow}`] })),
      table: { head: ['Races', 'number', 'ok', 'touched opponent', 'box', 'wall', 'stuck', 'overtakes', 'mean lap [s]'], rows: list.map(r => [say[r.name], r.n, r.ok, r.car, r.box, r.wall, r.stuck + r.slow, r.passed, r.lap ?? '–']) } });
  });
  at('t-races', h => {
    const body = h.querySelector('tbody'), head = [...h.tHead.rows[0].cells].map(c => c.textContent);
    for (const r of R.tests.race) {
      const tr = body.insertRow();
      [`${r.seed}.${r.race}`, `${Math.round(100 * r.opp)} %, ${r.side > 0 ? 'left' : 'right'}`, r.boxes.replaceAll(' ', ', '), r.lap.map(v => v.toFixed(1)).join(' / '), r.passed.join(' / '), r.gap.map(v => v.toFixed(2)).join(' / '), sum(r.touched)].forEach((v, i) => { const c = tr.insertCell(); c.textContent = v; c.dataset.l = head[i]; if (i > 2) c.className = 'num'; });
    }
  });

  // ---------- track day ----------
  at('d-day', h => diagram(h, {
    w: 1040, h: 236, min: 860, aria: 'A day at the track in six steps: deploy, start and check, measure, laptop, drive at 50 percent, look at it',
    nodes: [
      { id: 'a', x: 10, y: 60, w: 148, h: 116, t: '1 Deploy', l: ['rc.sh deploy', 'copies and builds'], k: 'me' },
      { id: 'b', x: 184, y: 60, w: 148, h: 116, t: '2 Check', l: ['car_check:', 'all lines OK,', 'wheels in the air'], k: 'me' },
      { id: 'c', x: 358, y: 60, w: 148, h: 116, t: '3 Measure', l: ['circle, delay,', 'brake; 1 minute', 'of driving'], k: 'me' },
      { id: 'd', x: 532, y: 60, w: 148, h: 116, t: '4 Laptop', l: ['fit_car, ftg_view,', 'then tune and', 'test again'], k: 'me' },
      { id: 'e', x: 706, y: 60, w: 148, h: 116, t: '5 Drive', l: ['50 % speed,', '+10 % after', '3 clean laps'], k: 'me' },
      { id: 'f', x: 880, y: 60, w: 148, h: 116, t: '6 Report', l: ['record, report:', 'laps, solver,', 'tracker'], k: 'me' }],
    edges: [{ a: 'a.r', b: 'b.l' }, { a: 'b.r', b: 'c.l' }, { a: 'c.r', b: 'd.l' }, { a: 'd.r', b: 'e.l' }, { a: 'e.r', b: 'f.l' }, { a: 'f.t', b: 'e.t', via: [[954, 30], [780, 30]], label: 'next speed step', lx: 867, ly: 22 }, { a: 'd.b', b: 'a.b', via: [[606, 206], [84, 206]], label: 'new values for our car', lx: 345, ly: 224 }]
  }));

  // ---------- size of the change ----------
  at('c-lines', h => {
    const list = [['real_car', 'new package', 4273, 609], ['avoidance_planner', 'new path part', 764, 235], ['controller', 'hand-over, FTG, MPC', 530, 116], ['core', 'raceline, settings', 243, 4], ['obstacle_perception', 'tracker, detector', 217, 51]];
    hbars(h, { legend: [['lines added', BLUE], ['lines removed', ORANGE]], x: [0, 5000], left: 210, right: 110, fmt: v => v, xLabel: 'lines', aria: 'Lines added and removed per package',
      rows: list.map(([n, s, a, b]) => ({ label: n, sub: '', parts: [[a, BLUE, 'lines added'], [b, ORANGE, 'lines removed']], tag: `+${a} −${b}`, tip: [n, s] })), table: { head: ['Package', 'added', 'removed'], rows: list.map(([n, s, a, b]) => [`${n} (${s})`, a, b]) } });
  });
}
