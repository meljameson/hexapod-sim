// Small canvas line charts with a shared cursor, hover tooltip and click-to-seek.
// Colours come from CSS custom properties so light/dark themes swap in one place.

const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

function nearest(xs, x) {
  let lo = 0, hi = xs.length - 1;
  if (xs[hi] < xs[lo]) return 0;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (xs[m] < x) lo = m; else hi = m; }
  return Math.abs(xs[lo] - x) <= Math.abs(xs[hi] - x) ? lo : hi;
}

export function createPlot(host, opts) {
  const el = document.createElement('div');
  el.className = 'plot';
  el.innerHTML = `<h3>${opts.title}</h3><p class="sub">${opts.sub ?? ''}</p><div class="legend"></div>
    <div style="position:relative"><canvas class="base"></canvas><canvas class="over" style="position:absolute;inset:0"></canvas></div>`;
  host.appendChild(el);
  const base = el.querySelector('.base'), over = el.querySelector('.over');
  const legend = el.querySelector('.legend');
  const tip = document.getElementById('tooltip');
  let data = null, view = null, cursorX = null;
  const pad = { l: 46, r: 10, t: 18, b: 36 };

  function setData(d) {
    data = d;
    legend.innerHTML = d.series.length > 1 || d.refs?.length
      ? d.series.map((s) => `<span><i class="swatch" style="background:var(${s.color})"></i>${s.name}</span>`).join('')
        + (d.refs ?? []).filter((r) => r.label).map((r) => `<span><i class="swatch" style="background:none;border-top:2px dashed var(--text-muted);height:0;border-radius:0"></i>${r.label}</span>`).join('')
      : '';
    draw();
  }

  function size(c) {
    const r = c.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
    c.width = Math.max(1, Math.round(r.width * dpr)); c.height = Math.max(1, Math.round(r.height * dpr));
    const ctx = c.getContext('2d'); ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w: r.width, h: r.height };
  }

  function draw() {
    if (!data) return;
    const { ctx, w, h } = size(base);
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    for (const s of data.series) {
      const xs = s.x ?? data.x;
      for (let i = 0; i < xs.length; i++) {
        const y = s.y[i]; if (!Number.isFinite(y)) continue;
        x0 = Math.min(x0, xs[i]); x1 = Math.max(x1, xs[i]); y0 = Math.min(y0, y); y1 = Math.max(y1, y);
      }
    }
    for (const r of data.refs ?? []) { y0 = Math.min(y0, r.y); y1 = Math.max(y1, r.y); }
    // Windowed plots follow the cursor; the y range stays global so the scale doesn't jump.
    if (data.window && cursorX !== null) {
      const lo = x0, hi = Math.max(x0, x1 - data.window);
      x0 = Math.min(Math.max(cursorX - data.window / 2, lo), hi);
      x1 = x0 + data.window;
    }
    if (data.yMin !== undefined) y0 = Math.min(y0, data.yMin);
    if (data.yMax !== undefined) y1 = Math.max(y1, data.yMax);
    const span = (y1 - y0) || 1; y0 -= span * 0.06; y1 += span * 0.06;
    const X = (x) => pad.l + (x - x0) / (x1 - x0 || 1) * (w - pad.l - pad.r);
    const Y = (y) => pad.t + (1 - (y - y0) / (y1 - y0)) * (h - pad.t - pad.b);
    view = { x0, x1, X, Y, w, h };

    ctx.clearRect(0, 0, w, h);
    ctx.font = '11px system-ui, sans-serif';
    ctx.fillStyle = css('--text-muted'); ctx.strokeStyle = css('--grid'); ctx.lineWidth = 1;
    for (const t of ticks(y0, y1, 4)) {
      const py = Math.round(Y(t)) + 0.5;
      ctx.beginPath(); ctx.moveTo(pad.l, py); ctx.lineTo(w - pad.r, py); ctx.stroke();
      ctx.textAlign = 'right'; ctx.textBaseline = 'middle'; ctx.fillText(fmt(t), pad.l - 6, py);
    }
    ctx.textAlign = 'center'; ctx.textBaseline = 'top';
    for (const t of ticks(x0, x1, 6)) ctx.fillText(fmt(t), X(t), h - pad.b + 5);
    ctx.textAlign = 'right'; ctx.fillText(data.xLabel ?? '', w - pad.r, h - 14);
    ctx.textAlign = 'left'; ctx.fillText(data.yLabel ?? '', 4, 2);

    ctx.setLineDash([4, 4]); ctx.strokeStyle = css('--text-muted');
    for (const r of data.refs ?? []) {
      ctx.beginPath(); ctx.moveTo(pad.l, Y(r.y)); ctx.lineTo(w - pad.r, Y(r.y)); ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.lineWidth = 2; ctx.lineJoin = 'round';
    for (const s of data.series) {
      const xs = s.x ?? data.x;
      ctx.strokeStyle = css(s.color);
      ctx.setLineDash(s.dash ?? []);
      ctx.beginPath();
      let pen = false;
      const iA = Math.max(0, nearest(xs, x0) - 1), iB = Math.min(xs.length - 1, nearest(xs, x1) + 1);
      for (let i = iA; i <= iB; i++) {
        const y = s.y[i];
        if (!Number.isFinite(y)) { pen = false; continue; }
        if (pen) ctx.lineTo(X(xs[i]), Y(y)); else { ctx.moveTo(X(xs[i]), Y(y)); pen = true; }
      }
      ctx.stroke();
    }
    ctx.setLineDash([]);
    drawCursor();
  }

  function drawCursor(hoverX = null) {
    const { ctx, w, h } = size(over);
    ctx.clearRect(0, 0, w, h);
    if (!view) return;
    const mark = (x, color, dash) => {
      if (x === null || x < view.x0 || x > view.x1) return;
      ctx.strokeStyle = color; ctx.lineWidth = 1; ctx.setLineDash(dash);
      const px = Math.round(view.X(x)) + 0.5;
      ctx.beginPath(); ctx.moveTo(px, pad.t); ctx.lineTo(px, h - pad.b); ctx.stroke();
      ctx.setLineDash([]);
    };
    mark(cursorX, css('--text-primary'), []);
    mark(hoverX, css('--text-muted'), [2, 3]);
    const pts = data.cursorPoints?.(cursorX) ?? [];
    for (const p of pts) {
      ctx.fillStyle = css(p.color); ctx.strokeStyle = css('--surface-1'); ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(view.X(p.x), view.Y(p.y), 5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    }
  }

  // Pointer input. Mouse: hover shows the readout, click or drag seeks. Touch and pen: a tap seeks,
  // a sideways drag scrubs with the readout above the finger, and a vertical swipe scrolls the page
  // (touch-action: pan-y in the CSS hands vertical pans to the browser, which then cancels ours).
  const xAt = (e, v = view) => {
    const r = over.getBoundingClientRect();
    const x = v.x0 + (e.clientX - r.left - pad.l) / (v.w - pad.l - pad.r) * (v.x1 - v.x0);
    return Math.min(v.x1, Math.max(v.x0, x));
  };
  function readout(e, x) {
    const rows = data.series.map((s) => {
      const xs = s.x ?? data.x;
      const i = nearest(xs, x);
      return `<div class="row"><span><i class="swatch" style="background:var(${s.color})"></i>${s.name}</span><b>${fmt(s.y[i])}${data.unit ?? ''}</b></div>`;
    });
    tip.innerHTML = `<div style="color:var(--text-secondary)">${data.xLabel}: ${fmt(x)}</div>${rows.join('')}`;
    tip.dataset.owner = 'plot';
    tip.hidden = false;
    const mouse = e.pointerType === 'mouse';
    const tx = Math.max(8, Math.min(e.clientX + (mouse ? 14 : -tip.offsetWidth / 2), window.innerWidth - tip.offsetWidth - 8));
    const ty = mouse ? e.clientY + 14 : Math.max(8, e.clientY - tip.offsetHeight - 28);   // above the finger
    tip.style.left = `${tx}px`; tip.style.top = `${ty}px`;
  }
  function clearReadout() { if (tip.dataset.owner === 'plot') tip.hidden = true; drawCursor(); }

  let press = null;   // { id, x0px, view, dragging }
  let hideTimer = 0;
  over.addEventListener('pointerdown', (e) => {
    if (!view || (e.pointerType === 'mouse' && e.button !== 0)) return;
    clearTimeout(hideTimer);
    press = { id: e.pointerId, x0px: e.clientX, view: { ...view }, dragging: e.pointerType === 'mouse' };
    if (press.dragging) { over.setPointerCapture(e.pointerId); opts.onSeek?.(xAt(e, press.view)); }
  });
  over.addEventListener('pointermove', (e) => {
    if (!view) return;
    if (press && press.id === e.pointerId) {
      if (!press.dragging && Math.abs(e.clientX - press.x0px) > 6) {
        press.dragging = true; over.setPointerCapture(e.pointerId);
      }
      if (press.dragging) {
        // Map with the view from the start of the drag, so a window that follows the cursor doesn't run away.
        const x = xAt(e, press.view);
        opts.onSeek?.(x); drawCursor(x); readout(e, x);
        return;
      }
    }
    if (e.pointerType === 'mouse') { const x = xAt(e); drawCursor(x); readout(e, x); }
  });
  over.addEventListener('pointerup', (e) => {
    if (!press || press.id !== e.pointerId) return;
    const touch = e.pointerType !== 'mouse';
    if (touch && !press.dragging) { const x = xAt(e, press.view); opts.onSeek?.(x); drawCursor(x); readout(e, x); }   // a tap
    press = null;
    if (touch) hideTimer = setTimeout(clearReadout, 2500);
  });
  over.addEventListener('pointercancel', () => { press = null; clearReadout(); });
  over.addEventListener('pointerleave', (e) => { if (e.pointerType === 'mouse' && !press) clearReadout(); });
  new ResizeObserver(() => draw()).observe(base);
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => draw());

  return { setData, setCursor(x) { cursorX = x; if (data?.window) draw(); else drawCursor(); }, redraw: draw };
}

function ticks(a, b, n) {
  const step0 = (b - a) / n, mag = 10 ** Math.floor(Math.log10(step0 || 1));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => s >= step0) ?? mag * 10;
  const out = [];
  for (let t = Math.ceil(a / step) * step; t <= b + 1e-9; t += step) out.push(+t.toFixed(10));
  return out;
}

export function fmt(x) {
  if (!Number.isFinite(x)) return '–';
  if (Math.abs(x) < 1e-9) return '0';
  const a = Math.abs(x);
  return a >= 100 ? x.toFixed(0) : a >= 10 ? x.toFixed(1) : a >= 1 ? x.toFixed(2) : x.toFixed(3);
}
