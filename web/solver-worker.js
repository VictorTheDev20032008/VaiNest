// solver-worker.js - Bộ giải xếp vải bảo đảm hợp lệ (khe >= 1.0 mm) chạy trực tiếp trong trình duyệt.
// Dùng raster bảo thủ (nở 0.505 + 0.5*sqrt(2)*res) + quét BLF theo đoạn trống (free-run) + tìm nhị phân số bộ n.
// Hỗ trợ chạy trong Web Worker (self.onmessage) lẫn gọi trực tiếp (window.solveInBrowser).

(function (global) {
  "use strict";

  const GAP = 1.0;
  const SAFE_HALF_GAP = 0.506; // > 0.5 mm => khoảng cách thực >= 1.012 mm > 1.0 mm
  const EDGE_MARGIN = 0.002;   // biên an toàn so với mép tấm vải [0, L] x [0, W]

  function polyAreaSigned(v) {
    let s = 0;
    for (let i = 0; i < v.length; i++) {
      const a = v[i], b = v[(i + 1) % v.length];
      s += a[0] * b[1] - b[0] * a[1];
    }
    return s * 0.5;
  }

  function pieceArea(p) {
    return p.radius !== undefined ? Math.PI * p.radius * p.radius : Math.abs(polyAreaSigned(p.vertices));
  }

  function rotateShift(verts, ang) {
    const c = Math.cos(ang), s = Math.sin(ang);
    let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
    const out = new Array(verts.length);
    for (let i = 0; i < verts.length; i++) {
      const x = c * verts[i][0] - s * verts[i][1];
      const y = s * verts[i][0] + c * verts[i][1];
      out[i] = [x, y];
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
    }
    for (let i = 0; i < out.length; i++) {
      out[i][0] -= minX;
      out[i][1] -= minY;
    }
    return { v: out, w: maxX - minX, h: maxY - minY };
  }

  function convexHull(pts) {
    const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    if (p.length <= 2) return p;
    const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lo = [], hi = [];
    for (const q of p) {
      while (lo.length >= 2 && cross(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop();
      lo.push(q);
    }
    for (let i = p.length - 1; i >= 0; i--) {
      const q = p[i];
      while (hi.length >= 2 && cross(hi[hi.length - 2], hi[hi.length - 1], q) <= 0) hi.pop();
      hi.push(q);
    }
    lo.pop(); hi.pop();
    return lo.concat(hi);
  }

  function candidateAngles(p) {
    if (p.radius !== undefined) return [0];
    const angs = [0, Math.PI * 0.5, Math.PI, Math.PI * 1.5];
    const hull = convexHull(p.vertices);
    // Tìm góc MBR (hình chữ nhật bao nhỏ nhất) và cạnh dài nhất của bao lồi
    let bestArea = Infinity, bestAng = 0;
    let longestLen2 = -1, longestAng = 0;
    for (let i = 0; i < hull.length; i++) {
      const a = hull[i], b = hull[(i + 1) % hull.length];
      const dx = b[0] - a[0], dy = b[1] - a[1];
      const l2 = dx * dx + dy * dy;
      if (l2 < 1e-12) continue;
      const th = -Math.atan2(dy, dx);
      if (l2 > longestLen2) { longestLen2 = l2; longestAng = th; }
      const c = Math.cos(th), s = Math.sin(th);
      let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
      for (let j = 0; j < hull.length; j++) {
        const rx = c * hull[j][0] - s * hull[j][1];
        const ry = s * hull[j][0] + c * hull[j][1];
        if (rx < x0) x0 = rx; if (rx > x1) x1 = rx;
        if (ry < y0) y0 = ry; if (ry > y1) y1 = ry;
      }
      const area = (x1 - x0) * (y1 - y0);
      if (area < bestArea) { bestArea = area; bestAng = th; }
    }
    for (const base of [bestAng, longestAng]) {
      for (let k = 0; k < 4; k++) angs.push(base + k * Math.PI * 0.5);
    }
    // Khử trùng góc (chênh < 2 độ), lấy tối đa 4 góc MBR sắc nét nhất để chạy cực nhanh trên trình duyệt
    const ordered = [];
    for (let k = 0; k < 4; k++) ordered.push(bestAng + k * Math.PI * 0.5);
    for (const a of angs) ordered.push(a);
    const norm = [];
    for (let a of ordered) {
      a = ((a % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
      let dup = false;
      for (const b of norm) {
        let d = Math.abs(a - b);
        d = Math.min(d, 2 * Math.PI - d);
        if (d < 0.035) { dup = true; break; }
      }
      if (!dup) norm.push(a);
      if (norm.length >= 4) break;
    }
    return norm;
  }

  function pointInPoly(px, py, v) {
    let inside = false;
    for (let i = 0, j = v.length - 1; i < v.length; j = i++) {
      const xi = v[i][0], yi = v[i][1], xj = v[j][0], yj = v[j][1];
      if ((yi > py) !== (yj > py) && px < ((xj - xi) * (py - yi)) / (yj - yi) + xi) {
        inside = !inside;
      }
    }
    return inside;
  }

  function distSqPointPolyBoundary(px, py, v) {
    let best = Infinity;
    for (let i = 0, n = v.length; i < n; i++) {
      const a = v[i], b = v[(i + 1) % n];
      const dx = b[0] - a[0], dy = b[1] - a[1];
      const l2 = dx * dx + dy * dy;
      let t = l2 > 0 ? ((px - a[0]) * dx + (py - a[1]) * dy) / l2 : 0;
      if (t < 0) t = 0; else if (t > 1) t = 1;
      const qx = a[0] + t * dx - px, qy = a[1] + t * dy - py;
      const d2 = qx * qx + qy * qy;
      if (d2 < best) best = d2;
    }
    return best;
  }

  // Raster bảo thủ siêu tốc: tô bên trong bằng scanline O(W*E) + nở biên đa giác O(ChuVi/res * pad^2).
  // Chứng minh hợp lệ tuyệt đối: nếu 2 mảnh không dùng chung ô lưới nào, lấy trung điểm m của cặp điểm gần nhất;
  // ô chứa m cách m tối đa 0.5*sqrt(2)*res. Vì ô chứa m không thể bị đánh dấu bởi cả 2 mảnh, nên
  // khoảng cách giữa 2 mảnh > 2 * SAFE_HALF_GAP = 1.012 mm > 1.0 mm!
  function rasterizeVariant(piece, ang, res, L, W) {
    const isCircle = piece.radius !== undefined;
    let v = null, pw = 0, ph = 0, r = 0;
    if (isCircle) {
      r = piece.radius;
      pw = 2 * r; ph = 2 * r;
    } else {
      const rs = rotateShift(piece.vertices, ang);
      v = rs.v; pw = rs.w; ph = rs.h;
    }
    if (pw > L - 2 * EDGE_MARGIN || ph > W - 2 * EDGE_MARGIN) return null;

    const dil = SAFE_HALF_GAP + 0.5 * Math.SQRT2 * res + 1e-6;
    const padCells = Math.ceil(dil / res);
    const gxMin = -padCells;
    const gyMin = -padCells;
    const gxMax = Math.ceil((pw + dil) / res);
    const gyMax = Math.ceil((ph + dil) / res);
    const bw = gxMax - gxMin + 1;
    const bh = gyMax - gyMin + 1;
    const buf = new Uint8Array(bw * bh);

    if (isCircle) {
      const rDil2 = (r + dil) * (r + dil);
      for (let gx = gxMin; gx <= gxMax; gx++) {
        const dx = (gx + 0.5) * res - r;
        const rem = rDil2 - dx * dx;
        if (rem < 0) continue;
        const dyMax = Math.sqrt(rem);
        const y0 = Math.max(gyMin, Math.floor((r - dyMax) / res - 0.5));
        const y1 = Math.min(gyMax, Math.ceil((r + dyMax) / res - 0.5));
        const colBase = (gx - gxMin) * bh;
        for (let gy = y0; gy <= y1; gy++) {
          const dy = (gy + 0.5) * res - r;
          if (dx * dx + dy * dy <= rDil2) buf[colBase + (gy - gyMin)] = 1;
        }
      }
    } else {
      const nv = v.length;
      // 1) Scanline tô ruột đa giác theo từng cột gx (O(bw * nv))
      const ys = [];
      for (let gx = 0; gx <= Math.ceil(pw / res); gx++) {
        const cx = (gx + 0.5) * res;
        ys.length = 0;
        for (let i = 0, j = nv - 1; i < nv; j = i++) {
          const x1 = v[j][0], y1 = v[j][1], x2 = v[i][0], y2 = v[i][1];
          if ((x1 > cx) !== (x2 > cx)) {
            ys.push(y1 + ((cx - x1) * (y2 - y1)) / (x2 - x1));
          }
        }
        if (ys.length < 2) continue;
        ys.sort((a, b) => a - b);
        const colBase = (gx - gxMin) * bh;
        for (let k = 0; k + 1 < ys.length; k += 2) {
          const y0 = Math.max(gyMin, Math.floor(ys[k] / res));
          const y1 = Math.min(gyMax, Math.floor(ys[k + 1] / res));
          for (let gy = y0; gy <= y1; gy++) buf[colBase + (gy - gyMin)] = 1;
        }
      }
      // 2) Nở biên từng đoạn cạnh với bán kính bảo thủ dil (chắc chắn phủ mọi ô có tâm cách cạnh <= dil)
      const dil2 = dil * dil;
      const rPad = Math.ceil(dil / res) + 1;
      for (let i = 0; i < nv; i++) {
        const a = v[i], b = v[(i + 1) % nv];
        const dx = b[0] - a[0], dy = b[1] - a[1];
        const l2 = dx * dx + dy * dy;
        const ex0 = Math.max(gxMin, Math.floor((Math.min(a[0], b[0]) - dil) / res) - 1);
        const ex1 = Math.min(gxMax, Math.ceil((Math.max(a[0], b[0]) + dil) / res) + 1);
        const ey0 = Math.max(gyMin, Math.floor((Math.min(a[1], b[1]) - dil) / res) - 1);
        const ey1 = Math.min(gyMax, Math.ceil((Math.max(a[1], b[1]) + dil) / res) + 1);
        for (let gx = ex0; gx <= ex1; gx++) {
          const cx = (gx + 0.5) * res;
          const colBase = (gx - gxMin) * bh;
          for (let gy = ey0; gy <= ey1; gy++) {
            if (buf[colBase + (gy - gyMin)]) continue;
            const cy = (gy + 0.5) * res;
            let t = l2 > 0 ? ((cx - a[0]) * dx + (cy - a[1]) * dy) / l2 : 0;
            if (t < 0) t = 0; else if (t > 1) t = 1;
            const qx = a[0] + t * dx - cx, qy = a[1] + t * dy - cy;
            if (qx * qx + qy * qy <= dil2) buf[colBase + (gy - gyMin)] = 1;
          }
        }
      }
    }

    const cols = [];
    for (let gx = gxMin; gx <= gxMax; gx++) {
      const colBase = (gx - gxMin) * bh;
      let inRun = false, runY0 = 0;
      const yRuns = [];
      for (let gy = gyMin; gy <= gyMax; gy++) {
        const occ = buf[colBase + (gy - gyMin)] === 1;
        if (occ && !inRun) { inRun = true; runY0 = gy; }
        else if (!occ && inRun) { inRun = false; yRuns.push(runY0, gy); }
      }
      if (inRun) yRuns.push(runY0, gyMax + 1);
      if (yRuns.length > 0) cols.push({ dx: gx, runs: yRuns });
    }

    const maxGx = Math.floor((L - pw - 2 * EDGE_MARGIN) / res);
    const maxGy = Math.floor((W - ph - 2 * EDGE_MARGIN) / res);
    if (maxGx < 0 || maxGy < 0) return null;

    return {
      isCircle, r, v, pw, ph, ang,
      padCells, maxGx, maxGy,
      cols,
      flat: null,
    };
  }

  function prepareGridAndVariants(inp, res) {
    const L = inp.L != null ? inp.L : 6000;
    const W = inp.W != null ? inp.W : 1500;
    const dil = SAFE_HALF_GAP + 0.5 * Math.SQRT2 * res + 1e-6;
    const pad = Math.ceil(dil / res) + 1;
    const GW = Math.floor(L / res) + 1;
    const GH = Math.floor(W / res) + 1;
    const TW = GW + 2 * pad + 2;
    const TH = GH + 2 * pad + 2;

    const pieceTypes = inp.pieces.map((p, idx) => {
      const angs = candidateAngles(p);
      const variants = [];
      for (const ang of angs) {
        const vr = rasterizeVariant(p, ang, res, L, W);
        if (!vr) continue;
        // Sắp các đoạn (run) theo độ dài giảm dần để lọc loại cực nhanh ở phép kiểm tra đầu tiên
        const runList = [];
        for (const col of vr.cols) {
          for (let k = 0; k < col.runs.length; k += 2) {
            const y0 = col.runs[k], y1 = col.runs[k + 1];
            runList.push([col.dx, y0, y1 - y0]);
          }
        }
        runList.sort((a, b) => b[2] - a[2]);
        const flat = new Int32Array(runList.length * 3);
        for (let i = 0; i < runList.length; i++) {
          flat[i * 3] = runList[i][0];
          flat[i * 3 + 1] = runList[i][1];
          flat[i * 3 + 2] = runList[i][2];
        }
        vr.flat = flat;
        variants.push(vr);
      }
      return {
        idx, id: p.id, qty: p.quantity, area: pieceArea(p),
        isCircle: p.radius !== undefined, radius: p.radius,
        variants,
      };
    });

    return { L, W, res, pad, GW, GH, TW, TH, pieceTypes };
  }

  class FreeGrid {
    constructor(TW, TH) {
      this.TW = TW;
      this.TH = TH;
      this.occ = new Uint8Array(TW * TH);
      this.freeUp = new Int16Array(TW * TH);
      this.clear();
    }
    clear() {
      this.occ.fill(0);
      const TW = this.TW, TH = this.TH, fu = this.freeUp;
      for (let x = 0; x < TW; x++) {
        const base = x * TH;
        for (let y = 0; y < TH; y++) fu[base + y] = TH - y;
      }
    }
    canPlace(vr, gx, gy, pad) {
      const TH = this.TH, fu = this.freeUp, flat = vr.flat, n = flat.length;
      const bx = gx + pad, by = gy + pad;
      for (let i = 0; i < n; i += 3) {
        const x = bx + flat[i];
        const y0 = by + flat[i + 1];
        const len = flat[i + 2];
        if (fu[x * TH + y0] < len) return false;
      }
      return true;
    }
    mark(vr, gx, gy, pad) {
      const TH = this.TH, occ = this.occ, fu = this.freeUp, flat = vr.flat, n = flat.length;
      const bx = gx + pad, by = gy + pad;
      for (let i = 0; i < n; i += 3) {
        const x = bx + flat[i];
        const y0 = by + flat[i + 1];
        const len = flat[i + 2];
        const base = x * TH;
        const y1 = y0 + len;
        for (let y = y0; y < y1; y++) {
          occ[base + y] = 1;
          fu[base + y] = 0;
        }
        // Cập nhật freeUp phía dưới y0 trong cột x
        let run = 0;
        for (let y = y0 - 1; y >= 0; y--) {
          if (occ[base + y]) break;
          run++;
          fu[base + y] = run;
        }
      }
    }
    // Tìm vị trí BLF với cắt tỉa maxXLimit và nhảy qua đoạn ngắn không đủ chỗ
    findPos(vr, pad, startX, fromTop, maxXLimit) {
      const maxGx = maxXLimit < vr.maxGx ? maxXLimit : vr.maxGx;
      const maxGy = vr.maxGy;
      const TH = this.TH, fu = this.freeUp, flat = vr.flat;
      const firstDx = flat[0], firstY0 = flat[1], firstLen = flat[2];
      for (let gx = startX; gx <= maxGx; gx++) {
        const colBase0 = (gx + pad + firstDx) * TH + pad + firstY0;
        if (!fromTop) {
          let gy = 0;
          while (gy <= maxGy) {
            const avail = fu[colBase0 + gy];
            if (avail < firstLen) {
              gy += avail > 0 ? avail : 1;
              continue;
            }
            if (this.canPlace(vr, gx, gy, pad)) return [gx, gy];
            gy++;
          }
        } else {
          for (let gy = maxGy; gy >= 0; gy--) {
            if (fu[colBase0 + gy] < firstLen) continue;
            if (this.canPlace(vr, gx, gy, pad)) return [gx, gy];
          }
        }
      }
      return null;
    }
  }

  // Xây danh sách thứ tự đặt mảnh cho n bộ
  function buildItemOrder(pieceTypes, nSets, mode, rng) {
    // mode 0: gom theo loại, diện tích giảm dần
    // mode 1: gom theo loại, chiều cao biến thể đầu giảm dần
    // mode 2: gom theo loại, chiều rộng biến thể đầu giảm dần
    // mode 3: gom theo loại, thứ tự ngẫu nhiên (mảnh lớn vẫn ưu tiên phía trước)
    // mode 4: theo từng bộ xen kẽ
    const order = pieceTypes.slice();
    if (mode === 0) order.sort((a, b) => b.area - a.area);
    else if (mode === 1) order.sort((a, b) => (b.variants[0]?.ph || 0) - (a.variants[0]?.ph || 0));
    else if (mode === 2) order.sort((a, b) => (b.variants[0]?.pw || 0) - (a.variants[0]?.pw || 0));
    else if (mode === 3) {
      order.sort((a, b) => (b.area * (0.6 + 0.8 * rng())) - (a.area * (0.6 + 0.8 * rng())));
    } else {
      order.sort((a, b) => b.area - a.area);
    }

    const items = [];
    if (mode === 4) {
      for (let s = 1; s <= nSets; s++) {
        for (const pt of order) {
          for (let q = 0; q < pt.qty; q++) items.push({ pt, setId: s });
        }
      }
    } else {
      for (const pt of order) {
        for (let s = 1; s <= nSets; s++) {
          for (let q = 0; q < pt.qty; q++) items.push({ pt, setId: s });
        }
      }
    }
    return items;
  }

  function makeRng(seed) {
    let s = (seed >>> 0) || 123456789;
    return function () {
      s = (s * 1664525 + 1013904223) >>> 0;
      return s / 4294967296;
    };
  }

  // Thử xếp đúng nSets bộ trên lưới ctx
  function tryPackN(ctx, grid, nSets, mode, altTop, rotShift, rng, deadlineMs) {
    grid.clear();
    const { pad, res, pieceTypes } = ctx;
    const items = buildItemOrder(pieceTypes, nSets, mode, rng);
    const placements = [];
    // Ghi nhớ startX theo từng (typeIdx, varIdx) khi cùng loại đặt liên tiếp
    const lastX = new Int32Array(pieceTypes.length * 12);

    for (let idx = 0; idx < items.length; idx++) {
      if ((idx & 15) === 0 && performance.now() > deadlineMs) return null;
      const { pt, setId } = items[idx];
      const vars = pt.variants;
      if (vars.length === 0) return null;

      let bestPos = null, bestVr = null, bestScore = Infinity, bestXLimit = 1e9;
      const nVar = vars.length;
      const fromTop = altTop ? ((idx & 1) === 1) : false;

      for (let k = 0; k < nVar; k++) {
        const vi = (k + rotShift) % nVar;
        const vr = vars[vi];
        const key = pt.idx * 12 + vi;
        const sx = mode === 4 ? 0 : lastX[key];
        // Cắt tỉa: nếu x đã vượt ngưỡng để thắng bestScore thì không cần quét tiếp!
        const xCap = bestScore < Infinity
          ? Math.min(vr.maxGx, Math.floor((bestScore - vr.pw) / (res * 1.25)) + 1)
          : vr.maxGx;
        if (sx > xCap) continue;
        const pos = grid.findPos(vr, pad, sx, fromTop, xCap);
        if (!pos) {
          // Không có vị trí nào <= xCap: cập nhật cận dưới sx cho đúng biến thể này để lần sau không quét lại từ 0!
          if (mode !== 4 && xCap >= vr.maxGx) lastX[key] = vr.maxGx + 1;
          else if (mode !== 4) lastX[key] = Math.max(lastX[key], xCap);
          continue;
        }
        if (mode !== 4) lastX[key] = Math.max(lastX[key], pos[0]);
        // Ưu tiên x + pw nhỏ (đẩy gọn sang trái), sau đó x nhỏ
        const score = (pos[0] * res + vr.pw) + pos[0] * res * 0.25 + (fromTop ? (vr.maxGy - pos[1]) : pos[1]) * 0.001;
        if (score < bestScore) {
          bestScore = score;
          bestPos = pos;
          bestVr = vr;
          bestXLimit = pos[0];
        }
      }
      if (!bestPos) return null;
      grid.mark(bestVr, bestPos[0], bestPos[1], pad);

      const ox = bestPos[0] * res + EDGE_MARGIN;
      const oy = bestPos[1] * res + EDGE_MARGIN;
      placements.push({ pt, setId, vr: bestVr, ox, oy });
    }
    return placements;
  }

  function toOutputJson(placed) {
    const out = [];
    for (const p of placed) {
      if (p.vr.isCircle) {
        out.push({
          set_id: p.setId,
          piece_id: p.pt.id,
          center: [
            Number((p.ox + p.vr.r).toFixed(10)),
            Number((p.oy + p.vr.r).toFixed(10)),
          ],
        });
      } else {
        const verts = p.vr.v.map(([vx, vy]) => [
          Number((vx + p.ox).toFixed(10)),
          Number((vy + p.oy).toFixed(10)),
        ]);
        out.push({
          set_id: p.setId,
          piece_id: p.pt.id,
          vertices: verts,
        });
      }
    }
    return { placements: out };
  }

  function solveLayout(inp, timeSec, onProgress, shouldStop) {
    const t0 = performance.now();
    const budgetMs = Math.max(1000, (timeSec || 5) * 1000);
    const deadlineMs = t0 + budgetMs;
    const L = inp.L != null ? inp.L : 6000;
    const W = inp.W != null ? inp.W : 1500;

    if (!inp || !Array.isArray(inp.pieces) || inp.pieces.length === 0) {
      return { output: { placements: [] }, n: 0, ub: 0, elapsedMs: 0 };
    }

    let aSet = 0;
    for (const p of inp.pieces) aSet += pieceArea(p) * p.quantity;
    const ub = aSet > 0 ? Math.floor((L * W) / aSet) : 0;
    if (ub <= 0) {
      return { output: { placements: [] }, n: 0, ub: 0, elapsedMs: performance.now() - t0 };
    }

    // Chọn độ phân giải lưới thích nghi theo kích thước tấm vải
    const maxDim = Math.max(L, W);
    const resList = maxDim <= 1200 ? [1.0] : maxDim <= 3500 ? [1.5] : [2.0, 1.5];

    let bestN = 0;
    let bestPlaced = null;
    const rng = makeRng(42);

    const report = (phase) => {
      if (onProgress) {
        onProgress({
          n: bestN, ub,
          pct: Math.min(99, Math.round(((performance.now() - t0) / budgetMs) * 100)),
          phase,
        });
      }
    };

    for (let rIdx = 0; rIdx < resList.length; rIdx++) {
      if (performance.now() >= deadlineMs || (shouldStop && shouldStop())) break;
      const res = resList[rIdx];
      report(`Khởi tạo lưới ${res} mm...`);
      const ctx = prepareGridAndVariants(inp, res);
      // Nếu có loại mảnh nào không đặt được dù 1 mảnh => không thể xếp bộ nào ở res này
      if (ctx.pieceTypes.some(pt => pt.variants.length === 0)) continue;
      const grid = new FreeGrid(ctx.TW, ctx.TH);

      // Pha 1: Tìm nhị phân nhanh tìm mức n nền
      let lo = bestN, hi = ub;
      if (bestN === 0) {
        while (lo < hi && performance.now() < deadlineMs && !(shouldStop && shouldStop())) {
          const mid = Math.ceil((lo + hi) / 2);
          const pl = tryPackN(ctx, grid, mid, 0, false, 0, rng, deadlineMs);
          if (pl) {
            bestN = mid; bestPlaced = pl; lo = mid;
            report(`Đã xếp được ${bestN}/${ub} bộ (lưới ${res} mm)`);
          } else {
            hi = mid - 1;
          }
        }
      }

      // Pha 2: Leo đồi tăng n + 1 với nhiều chiến lược sắp xếp & quét đáy/đỉnh
      const strategies = [
        [0, true, 0], [1, false, 0], [1, true, 0], [2, false, 0], [2, true, 0],
        [4, false, 0], [4, true, 0], [0, false, 1], [1, true, 1], [3, false, 0], [3, true, 1],
      ];
      let stratIdx = 0;
      const phaseDeadline = rIdx === 0 && resList.length > 1
        ? Math.min(deadlineMs, t0 + budgetMs * 0.42)
        : deadlineMs;

      while (bestN < ub && performance.now() < phaseDeadline && !(shouldStop && shouldStop())) {
        const target = bestN + 1;
        const st = stratIdx < strategies.length
          ? strategies[stratIdx]
          : [3, (stratIdx & 1) === 1, stratIdx % 6];
        stratIdx++;
        const pl = tryPackN(ctx, grid, target, st[0], st[1], st[2], rng, phaseDeadline);
        if (pl) {
          bestN = target;
          bestPlaced = pl;
          report(`Nâng lên ${bestN}/${ub} bộ (lưới ${res} mm)`);
          stratIdx = 0; // thử lại các chiến lược mạnh nhất cho target mới
        } else if (stratIdx > strategies.length + 18) {
          break;
        }
      }
    }

    const output = bestPlaced ? toOutputJson(bestPlaced) : { placements: [] };
    return {
      output,
      n: bestN,
      ub,
      elapsedMs: performance.now() - t0,
    };
  }

  // Hỗ trợ chạy trong Web Worker
  if (typeof self !== "undefined" && typeof window === "undefined" && typeof self.postMessage === "function") {
    let stopped = false;
    self.onmessage = function (ev) {
      const msg = ev.data || {};
      if (msg.type === "stop") { stopped = true; return; }
      if (msg.type === "solve") {
        stopped = false;
        try {
          const res = solveLayout(
            msg.input,
            msg.timeSec || 5,
            (prog) => self.postMessage({ type: "progress", ...prog }),
            () => stopped
          );
          self.postMessage({ type: "done", ...res });
        } catch (err) {
          self.postMessage({ type: "error", message: String(err && err.message || err) });
        }
      }
    };
  }

  // Hỗ trợ gọi trực tiếp (main thread fallback hoặc Node.js test)
  global.solveLayoutInBrowser = solveLayout;
  if (typeof module !== "undefined" && module.exports) {
    module.exports = { solveLayout };
  }
})(typeof self !== "undefined" ? self : globalThis);
