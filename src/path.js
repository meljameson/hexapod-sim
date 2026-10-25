// Dig path in the vertical plane: x forward (in), z up (in), heading measured from
// horizontal (positive = climbing). Built from closed-form straight and arc segments.

const D2R = Math.PI / 180;

export function buildPath(p) {
  const R = p.radius, e = p.entryDeg * D2R, x = p.exitDeg * D2R;
  const dropArc1 = R * (1 - Math.cos(e));
  const riseArc2 = R * (1 - Math.cos(x));
  const L1 = (p.depth - dropArc1) / Math.sin(e);       // entry straight below the reference line
  const L5 = (p.depth - riseArc2) / Math.sin(x);
  if (L1 < 0 || L5 < 0) throw new Error('Depth too shallow for the given radius and angles');
  const flat = p.span - (L1 * Math.cos(e) + R * Math.sin(e) + R * Math.sin(x) + L5 * Math.cos(x));
  if (flat < 0) throw new Error('Span too short for the given radius, angles and depth');

  const segs = [];
  let s = 0, px = -p.leadIn * Math.cos(e), pz = p.leadIn * Math.sin(e), h = -e;
  const add = (len, k) => {
    segs.push({ s0: s, len, x0: px, z0: pz, h0: h, k });
    const end = evalSeg(segs[segs.length - 1], len);
    s += len; px = end.x; pz = end.z; h = end.heading;
  };
  add(p.leadIn + L1, 0);
  add(R * e, 1 / R);
  add(flat, 0);
  add(R * x, 1 / R);
  add(L5, 0);

  const length = s;
  const entryS = p.leadIn;
  return {
    segs, length, entryS, exitS: length,
    parts: { L1, flat, L5, arc1: R * e, arc2: R * x },
    poseAt(sq) {
      const c = Math.min(Math.max(sq, 0), length);
      let seg = segs[segs.length - 1];
      for (const g of segs) if (c <= g.s0 + g.len) { seg = g; break; }
      return evalSeg(seg, c - seg.s0);
    },
  };
}

function evalSeg(g, d) {
  if (g.k === 0) {
    return { x: g.x0 + d * Math.cos(g.h0), z: g.z0 + d * Math.sin(g.h0), heading: g.h0, curvature: 0 };
  }
  const R = 1 / g.k, h = g.h0 + d * g.k;
  return {
    x: g.x0 + R * (Math.sin(h) - Math.sin(g.h0)),
    z: g.z0 - R * (Math.cos(h) - Math.cos(g.h0)),
    heading: h,
    curvature: g.k,
  };
}
