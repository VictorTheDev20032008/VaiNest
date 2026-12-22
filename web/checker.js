// checker.js - checker chạy trên trình duyệt, cùng quy tắc với checker/check.py
// Xuất hàm global: checkLayout(input, output) -> {valid, n, WA, utilization, errors, bad:Set(index), ...}
(function () {
  const EPS = 1e-6, GAP = 1.0;

  function polyArea(v) {
    let s = 0;
    for (let i = 0; i < v.length; i++) {
      const a = v[i], b = v[(i + 1) % v.length];
      s += a[0] * b[1] - b[0] * a[1];
    }
    return s / 2;
  }
  function pieceArea(p) { return p.radius !== undefined ? Math.PI * p.radius * p.radius : Math.abs(polyArea(p.vertices)); }

  // Phép xoay + dời khớp nhất (số phức), trả về [đỉnh khớp, độ lệch lớn nhất]
  function fitRigid(src, dst) {
    const n = src.length;
    let mpx = 0, mpy = 0, mqx = 0, mqy = 0;
    for (let i = 0; i < n; i++) { mpx += src[i][0]; mpy += src[i][1]; mqx += dst[i][0]; mqy += dst[i][1]; }
    mpx /= n; mpy /= n; mqx /= n; mqy /= n;
    let sr = 0, si = 0; // sum (q - mq) * conj(p - mp)
    for (let i = 0; i < n; i++) {
      const px = src[i][0] - mpx, py = src[i][1] - mpy, qx = dst[i][0] - mqx, qy = dst[i][1] - mqy;
      sr += qx * px + qy * py; si += qy * px - qx * py;
    }
    const ang = Math.atan2(si, sr), c = Math.cos(ang), s = Math.sin(ang);
    const fit = []; let dev = 0;
    for (let i = 0; i < n; i++) {
      const px = src[i][0] - mpx, py = src[i][1] - mpy;
      const fx = mqx + c * px - s * py, fy = mqy + s * px + c * py;
      fit.push([fx, fy]);
      dev = Math.max(dev, Math.hypot(fx - dst[i][0], fy - dst[i][1]));
    }
    return [fit, dev];
  }

  function cross(o, a, b) { return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]); }
  function segInter(a, b, c, d) {
    const d1 = cross(c, d, a), d2 = cross(c, d, b), d3 = cross(a, b, c), d4 = cross(a, b, d);
    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return true;
    return false; // trường hợp chạm/thẳng hàng sẽ cho khoảng cách 0 ở bước đo khoảng cách
  }
  function ptSegClosest(p, a, b) {
    const dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy;
    let t = l2 > 0 ? ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2 : 0;
    t = Math.max(0, Math.min(1, t));
    const qx = a[0] + t * dx, qy = a[1] + t * dy;
    return [Math.hypot(qx - p[0], qy - p[1]), [qx, qy]];
  }
  function inPoly(p, v) {
    let c = false;
    for (let i = 0, j = v.length - 1; i < v.length; j = i++) {
      const a = v[i], b = v[j];
      if ((a[1] > p[1]) !== (b[1] > p[1]) && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]) c = !c;
    }
    return c;
  }
  function boundaryClosest(p, v) {
    let d = Infinity, bestQ = v[0];
    for (let i = 0; i < v.length; i++) {
      const [di, qi] = ptSegClosest(p, v[i], v[(i + 1) % v.length]);
      if (di < d) { d = di; bestQ = qi; }
    }
    return [d, bestQ];
  }
  function polyPolyClosest(A, B) {
    if (inPoly(A[0], B)) return [0, A[0], A[0]];
    if (inPoly(B[0], A)) return [0, B[0], B[0]];
    let d = Infinity, p1 = A[0], p2 = B[0];
    for (let i = 0; i < A.length; i++) {
      const a = A[i], a2 = A[(i + 1) % A.length];
      for (let j = 0; j < B.length; j++) {
        const b = B[j], b2 = B[(j + 1) % B.length];
        if (segInter(a, a2, b, b2)) return [0, a, b];
        const [d1, q1] = ptSegClosest(a, b, b2);
        if (d1 < d) { d = d1; p1 = a; p2 = q1; }
        const [d2, q2] = ptSegClosest(b, a, a2);
        if (d2 < d) { d = d2; p1 = q2; p2 = b; }
      }
    }
    return [d, p1, p2];
  }

  window.checkLayout = function (inp, out) {
    const L = (inp && inp.L != null) ? inp.L : 6000;
    const W = (inp && inp.W != null) ? inp.W : 1500;
    const pieces = (inp && Array.isArray(inp.pieces)) ? inp.pieces : [];
    const types = {}; let aSet = 0; const need = {};
    for (const p of pieces) { types[p.id] = p; aSet += pieceArea(p) * p.quantity; need[p.id] = p.quantity; }
    const errors = [], bad = new Set(), badSets = new Set();
    const shapes = [];
    const pl = (out && out.placements) || [];
    pl.forEach((q, idx) => {
      const t = types[q.piece_id];
      const tag = `#${idx} (${q.piece_id}, bộ ${q.set_id})`;
      if (!t) { errors.push(`${tag}: piece_id không có trong đầu vào`); bad.add(idx); badSets.add(q.set_id); return; }
      if (t.radius !== undefined) {
        const c = q.center, r = t.radius;
        if (!c) { errors.push(`${tag}: thiếu center`); bad.add(idx); badSets.add(q.set_id); return; }
        if (c[0] - r < -EPS || c[1] - r < -EPS || c[0] + r > L + EPS || c[1] + r > W + EPS) {
          errors.push(`${tag}: ra ngoài tấm vải`); bad.add(idx); badSets.add(q.set_id);
        }
        shapes.push({ idx, set: q.set_id, circle: true, c, r, box: [c[0] - r, c[1] - r, c[0] + r, c[1] + r] });
      } else {
        const v = q.vertices;
        if (!v || v.length !== t.vertices.length) { errors.push(`${tag}: sai số đỉnh`); bad.add(idx); badSets.add(q.set_id); return; }
        const [fit, dev] = fitRigid(t.vertices, v);
        if (dev > EPS) { errors.push(`${tag}: không phải bản sao cứng (lệch ${dev.toExponential(2)} mm)`); bad.add(idx); badSets.add(q.set_id); return; }
        let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
        for (const p of fit) { x0 = Math.min(x0, p[0]); y0 = Math.min(y0, p[1]); x1 = Math.max(x1, p[0]); y1 = Math.max(y1, p[1]); }
        if (x0 < -EPS || y0 < -EPS || x1 > L + EPS || y1 > W + EPS) { errors.push(`${tag}: ra ngoài tấm vải`); bad.add(idx); badSets.add(q.set_id); }
        shapes.push({ idx, set: q.set_id, circle: false, v: fit, box: [x0, y0, x1, y1] });
      }
    });
    // lưới băm không gian để lọc cặp
    const cell = 100, grid = new Map();
    shapes.forEach((s, k) => {
      for (let gx = Math.floor((s.box[0] - GAP) / cell); gx <= Math.floor((s.box[2] + GAP) / cell); gx++)
        for (let gy = Math.floor((s.box[1] - GAP) / cell); gy <= Math.floor((s.box[3] + GAP) / cell); gy++) {
          const key = gx * 100000 + gy;
          if (!grid.has(key)) grid.set(key, []);
          grid.get(key).push(k);
        }
    });
    const seen = new Set(); let minGap = Infinity; let minGapPair = null;
    for (const list of grid.values()) {
      for (let i = 0; i < list.length; i++) for (let j = i + 1; j < list.length; j++) {
        const a = Math.min(list[i], list[j]), b = Math.max(list[i], list[j]);
        const key = a * 1e6 + b;
        if (seen.has(key)) continue;
        seen.add(key);
        const A = shapes[a], B = shapes[b];
        if (A.box[0] > B.box[2] + GAP || B.box[0] > A.box[2] + GAP || A.box[1] > B.box[3] + GAP || B.box[1] > A.box[3] + GAP) continue;
        let d, p1 = null, p2 = null;
        if (A.circle && B.circle) {
          const dx = B.c[0] - A.c[0], dy = B.c[1] - A.c[1], len = Math.hypot(dx, dy) || 1;
          d = len - A.r - B.r;
          p1 = [A.c[0] + dx * A.r / len, A.c[1] + dy * A.r / len];
          p2 = [B.c[0] - dx * B.r / len, B.c[1] - dy * B.r / len];
        } else if (A.circle || B.circle) {
          const C = A.circle ? A : B, P = A.circle ? B : A;
          if (inPoly(C.c, P.v)) { d = -1; p1 = C.c; p2 = C.c; }
          else {
            const [bd, q] = boundaryClosest(C.c, P.v);
            d = bd - C.r;
            const dx = q[0] - C.c[0], dy = q[1] - C.c[1], len = Math.hypot(dx, dy) || 1;
            p1 = [C.c[0] + dx * C.r / len, C.c[1] + dy * C.r / len];
            p2 = q;
          }
        } else {
          [d, p1, p2] = polyPolyClosest(A.v, B.v);
        }
        if (d < minGap) {
          minGap = d;
          minGapPair = { d, p1, p2, idxA: A.idx, idxB: B.idx, setA: A.set, setB: B.set };
        }
        if (d < GAP - EPS) {
          errors.push(`#${A.idx} (bộ ${A.set}) và #${B.idx} (bộ ${B.set}): khoảng cách ${Math.max(d, 0).toFixed(6)} < 1 mm`);
          bad.add(A.idx); bad.add(B.idx); badSets.add(A.set); badSets.add(B.set);
        }
      }
    }
    const bySet = new Map();
    for (const q of pl) {
      if (!bySet.has(q.set_id)) bySet.set(q.set_id, {});
      const m = bySet.get(q.set_id); m[q.piece_id] = (m[q.piece_id] || 0) + 1;
    }
    for (const [sid, m] of bySet) {
      const ok = Object.keys(need).every(k => m[k] === need[k]) && Object.keys(m).every(k => need[k] !== undefined);
      if (!ok) { errors.push(`bộ ${sid}: không đủ/thừa mảnh`); badSets.add(sid); }
    }
    const valid = errors.length === 0;
    const n = valid ? bySet.size : 0;
    const nLen = [...bySet.keys()].filter(s => !badSets.has(s)).length;
    return {
      valid, n, nLenient: nLen, WA: L * W - n * aSet, utilization: n * aSet / (L * W),
      setArea: aSet, ub: aSet > 0 ? Math.floor(L * W / aSet) : 0, pieces: pl.length,
      minGap: minGap === Infinity ? null : minGap, minGapPair, errors, bad,
    };
  };
})();
