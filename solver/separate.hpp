#pragma once

#include "geom.hpp"
#include "raster.hpp"
#include "compact.hpp"
#include "tiling.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vainest {

namespace sep_detail {

struct DensityGrid {
    int NX = 0;
    int NY = 0;
    std::vector<uint16_t> occCnt;
    std::vector<uint16_t> occPen;
    std::vector<int32_t> colLoad;

    void init(int nx, int ny) {
        NX = nx;
        NY = ny;
        size_t tot = (size_t)NX * (size_t)NY;
        occCnt.assign(tot, 0);
        occPen.assign(tot, 0);
        colLoad.assign((size_t)NX, 0);
    }

    void clear() {
        std::fill(occCnt.begin(), occCnt.end(), 0);
        std::fill(occPen.begin(), occPen.end(), 0);
        std::fill(colLoad.begin(), colLoad.end(), 0);
    }

    inline void addRast(const Rast& R, int x, int y, int deltaCnt, int deltaPen) {
        const size_t ny = (size_t)NY;
        for (int j = 0; j < R.w; j++) {
            int cx = x + j;
            uint16_t* cntCol = occCnt.data() + (size_t)cx * ny + (size_t)y;
            uint16_t* penCol = occPen.data() + (size_t)cx * ny + (size_t)y;
            int32_t added = 0;
            for (const auto& ab : R.runs[j]) {
                int len = ab.second - ab.first + 1;
                added += len;
                if (deltaCnt > 0) {
                    for (int yy = ab.first; yy <= ab.second; yy++) {
                        cntCol[yy] = (uint16_t)(cntCol[yy] + (uint16_t)deltaCnt);
                        penCol[yy] = (uint16_t)(penCol[yy] + (uint16_t)deltaPen);
                    }
                } else {
                    uint16_t dc = (uint16_t)(-deltaCnt);
                    uint16_t dp = (uint16_t)(-deltaPen);
                    for (int yy = ab.first; yy <= ab.second; yy++) {
                        cntCol[yy] = (cntCol[yy] >= dc) ? (uint16_t)(cntCol[yy] - dc) : 0;
                        penCol[yy] = (penCol[yy] >= dp) ? (uint16_t)(penCol[yy] - dp) : 0;
                    }
                }
            }
            colLoad[cx] += deltaCnt * added;
        }
    }

    inline void addHeatOnly(const Rast& R, int x, int y, int deltaPen) {
        const size_t ny = (size_t)NY;
        for (int j = 0; j < R.w; j++) {
            uint16_t* penCol = occPen.data() + (size_t)(x + j) * ny + (size_t)y;
            for (const auto& ab : R.runs[j]) {
                for (int yy = ab.first; yy <= ab.second; yy++) {
                    int nv = (int)penCol[yy] + deltaPen;
                    penCol[yy] = (uint16_t)std::clamp(nv, 0, 60000);
                }
            }
        }
    }

    // Evaluate weighted GLS overlap cost when piece R is NOT currently on the grid.
    // Uses colOrder + strided 4x2 pre-check + exact early exit at `cap` (~15-30x faster!).
    inline uint64_t evalPen(const Rast& R, int x, int y, uint64_t cap) const {
        const uint16_t* penBase = occPen.data() + (size_t)x * (size_t)NY + (size_t)y;
        const size_t ny = (size_t)NY;
        const auto& co = R.colOrder;
        const size_t nw = co.size();
        uint64_t cost = 0;

        // Ultra-fast 4-col x 2-row pre-pass (1/8 of cells in densest colOrder)
        for (size_t idx = 0; idx < nw; idx += 4) {
            int j = co[idx];
            const uint16_t* pCol = penBase + (size_t)j * ny;
            for (const auto& ab : R.runs[j]) {
                for (int yy = ab.first; yy <= ab.second; yy += 2) {
                    cost += pCol[yy];
                }
            }
            if (cost >= cap) return cap;
        }
        // Second pass: odd rows of every 4th col + remaining cols (stride 2 rows first for speed)
        for (size_t idx = 0; idx < nw; idx++) {
            int j = co[idx];
            const uint16_t* pCol = penBase + (size_t)j * ny;
            int yStartOff = ((idx & 3) == 0) ? 1 : 0;
            for (const auto& ab : R.runs[j]) {
                for (int yy = ab.first + yStartOff; yy <= ab.second; yy += 2) {
                    cost += pCol[yy];
                }
            }
            if (cost >= cap) return cap;
        }
        // Final pass: odd rows of remaining 3/4 cols (only reached for near-best/zero candidates!)
        for (size_t idx = 0; idx < nw; idx++) {
            if ((idx & 3) == 0) continue;
            int j = co[idx];
            const uint16_t* pCol = penBase + (size_t)j * ny;
            for (const auto& ab : R.runs[j]) {
                for (int yy = ab.first + 1; yy <= ab.second; yy += 2) {
                    cost += pCol[yy];
                }
            }
            if (cost >= cap) return cap;
        }
        return cost;
    }

    // Count raw overlapping cells for piece R while R IS currently placed on the grid (occCnt > 1).
    inline uint32_t evalOverlapInPlace(const Rast& R, int x, int y) const {
        const uint16_t* cntBase = occCnt.data() + (size_t)x * (size_t)NY + (size_t)y;
        const size_t ny = (size_t)NY;
        uint32_t ov = 0;
        for (int j = 0; j < R.w; j++) {
            const uint16_t* cCol = cntBase + (size_t)j * ny;
            for (const auto& ab : R.runs[j]) {
                for (int yy = ab.first; yy <= ab.second; yy++) {
                    if (cCol[yy] > 1) ov++;
                }
            }
        }
        return ov;
    }
};

// Exact continuous vector repulsion to resolve tiny residual overlaps (< ~3 mm) strictly inside [0, L] x [0, W]
template <typename NowFn>
inline bool resolveExactVectorOverlaps(const InputData& in,
                                       std::vector<PlacedPiece>& layout,
                                       double targetGap,
                                       double deadlineSec,
                                       NowFn&& nowFn) {
    if (layout.empty() || nowFn() >= deadlineSec) return false;
    int n = (int)layout.size();
    SpatialGrid grid;
    grid.build(layout, in.L, in.W);
    std::vector<int> nbrs;

    auto clampInsideSheet = [&](PlacedPiece& pp, const Poly& T) {
        double dx = 0.0, dy = 0.0;
        if (pp.bbox.x0 < 0.0) dx = -pp.bbox.x0 + 1e-6;
        else if (pp.bbox.x1 > in.L) dx = in.L - pp.bbox.x1 - 1e-6;
        if (pp.bbox.y0 < 0.0) dy = -pp.bbox.y0 + 1e-6;
        else if (pp.bbox.y1 > in.W) dy = in.W - pp.bbox.y1 - 1e-6;
        if (dx != 0.0 || dy != 0.0) {
            pp.translateBy(dx, dy);
            pp.rebuildFromPose(T);
        }
    };

    for (int i = 0; i < n; i++) {
        BBox oldB = layout[i].bbox;
        clampInsideSheet(layout[i], in.pieces[layout[i].type]);
        grid.movePiece(i, oldB, layout[i].bbox);
    }

    for (int iter = 0; iter < 36 && nowFn() < deadlineSec; iter++) {
        std::vector<std::pair<int, int>> badPairs;
        std::vector<double> fx((size_t)n, 0.0), fy((size_t)n, 0.0);
        std::vector<int> badDeg((size_t)n, 0);

        for (int i = 0; i < n; i++) {
            grid.query(layout[i].bbox, targetGap + 1e-4, nbrs);
            for (int j : nbrs) {
                if (j <= i) continue;
                double d = polyDist(in.pieces[layout[i].type], layout[i],
                                    in.pieces[layout[j].type], layout[j]);
                if (d < targetGap - 1e-9) {
                    badPairs.push_back({i, j});
                    badDeg[i]++;
                    badDeg[j]++;
                    double pen = std::max(0.15, (targetGap + 0.05) - d);
                    double vx = layout[i].cx - layout[j].cx;
                    double vy = layout[i].cy - layout[j].cy;
                    double vl = std::hypot(vx, vy);
                    if (vl < 1e-6) {
                        vx = ((i & 1) ? 1.0 : -1.0);
                        vy = ((j & 1) ? 0.5 : -0.5);
                        vl = std::hypot(vx, vy);
                    }
                    double ux = vx / vl, uy = vy / vl;
                    fx[i] += ux * pen;
                    fy[i] += uy * pen;
                    fx[j] -= ux * pen;
                    fy[j] -= uy * pen;
                }
            }
        }

        if (badPairs.empty()) {
            return true;
        }
        if (iter == 0 && badPairs.size() > 70) {
            return false;  // too many overlaps for local continuous repulsion
        }

        double gain = (iter < 12) ? 0.72 : ((iter < 24) ? 0.50 : 0.30);
        for (int i = 0; i < n; i++) {
            if (badDeg[i] == 0) continue;
            double sx = (fx[i] / (double)badDeg[i]) * gain;
            double sy = (fy[i] / (double)badDeg[i]) * gain;
            double mag = std::hypot(sx, sy);
            if (mag > 14.0) {
                sx *= 14.0 / mag;
                sy *= 14.0 / mag;
            }
            BBox oldB = layout[i].bbox;
            layout[i].translateBy(sx, sy);
            clampInsideSheet(layout[i], in.pieces[layout[i].type]);
            grid.movePiece(i, oldB, layout[i].bbox);

            // Micro-rotation wiggle on stalled colliding polygons every 8 iters
            if ((iter == 8 || iter == 18 || iter == 28) && !in.pieces[layout[i].type].isCircle) {
                const Poly& T = in.pieces[layout[i].type];
                auto minNbrDist = [&](const PlacedPiece& cand) {
                    if (!fitsInSheet(T, cand, in.L, in.W, 1e-9)) return -1e9;
                    grid.query(cand.bbox, targetGap + 2.0, nbrs);
                    double md = 1e9;
                    for (int j : nbrs) {
                        if (j == i) continue;
                        double dj = polyDist(T, cand, in.pieces[layout[j].type], layout[j]);
                        if (dj < md) md = dj;
                    }
                    return md;
                };
                double curMd = minNbrDist(layout[i]);
                static const double kTwists[4] = {0.035, -0.035, 0.015, -0.015};
                for (double dt : kTwists) {
                    PlacedPiece cand = layout[i];
                    cand.setPose(T, cand.cx, cand.cy, cand.theta + dt);
                    clampInsideSheet(cand, T);
                    double md = minNbrDist(cand);
                    if (md > curMd + 0.05) {
                        BBox ob = layout[i].bbox;
                        layout[i] = std::move(cand);
                        grid.movePiece(i, ob, layout[i].bbox);
                        curMd = md;
                        break;
                    }
                }
            }
        }

        // Every 10 iterations, run a quick compaction pass to open room for stalled pairs
        if ((iter == 10 || iter == 22) && nowFn() < deadlineSec) {
            double cdl = std::min(deadlineSec, nowFn() + 0.08);
            compactLayout(in, layout, targetGap, cdl, nowFn, in.L, 1);
            grid.build(layout, in.L, in.W);
        }
    }

    // Final exact check
    for (int i = 0; i < n; i++) {
        if (!fitsInSheet(in.pieces[layout[i].type], layout[i], in.L, in.W, 1e-9)) return false;
        grid.query(layout[i].bbox, targetGap + 1e-4, nbrs);
        for (int j : nbrs) {
            if (j <= i) continue;
            if (!hasClearance(in.pieces[layout[i].type], layout[i],
                              in.pieces[layout[j].type], layout[j], targetGap)) {
                return false;
            }
        }
    }
    return true;
}

}  // namespace sep_detail

struct SepItem {
    int type = 0;
    int rot = 0;
    int x = 0;
    int y = 0;
    uint16_t heat = 1;
};

// Sparrow-inspired Collision-Guided Local Search (GLS) Overlap Separator.
// Starts from a near-miss layout of `targetN` sets slightly overflowing L (e.g. 1.00..1.10 * L),
// brings all pieces inside [0, L] x [0, W], and iteratively relocates colliding pieces using
// GLS pair/piece heat weights + local neighborhood + global low-density pockets until overlap == 0.
template <typename NowFn>
inline bool trySeparateGLS(const InputData& in,
                           const std::vector<RasterType>& rTypes,
                           double res,
                           int realNX,
                           int NY,
                           const std::vector<PlacedPiece>& seedLayout,
                           int targetN,
                           int initMode,
                           std::mt19937& rng,
                           double deadlineSec,
                           NowFn&& nowFn,
                           std::vector<PlacedPiece>& outValidLayout,
                           int* evalCounter = nullptr) {
    if (seedLayout.empty() || realNX <= 0 || NY <= 0 || nowFn() >= deadlineSec) return false;
    if ((uint64_t)realNX * (uint64_t)NY > 11000000ULL) return false;

    int M = (int)seedLayout.size();
    double maxX = 0.0;
    for (const auto& pp : seedLayout) {
        if (pp.bbox.x1 > maxX) maxX = pp.bbox.x1;
    }
    double squeezeX = (maxX > in.L && maxX > 1e-6) ? (in.L / maxX) : 1.0;

    sep_detail::DensityGrid grid;
    grid.init(realNX, NY);

    std::vector<SepItem> items((size_t)M);
    std::vector<int> overflowIdx;
    for (int i = 0; i < M; i++) {
        const PlacedPiece& pp = seedLayout[i];
        int t = pp.type;
        const auto& rots = rTypes[t].rots;
        if (rots.empty()) return false;

        int bestR = -1;
        double bestAngDiff = 1e30;
        for (size_t k = 0; k < rots.size(); k++) {
            if (rots[k].w > realNX || rots[k].h > NY) continue;
            double d = std::fabs(std::remainder(pp.theta - rots[k].theta, 2.0 * M_PI));
            if (d < bestAngDiff) {
                bestAngDiff = d;
                bestR = (int)k;
            }
        }
        if (bestR < 0) return false;

        const Rast& R = rots[bestR];
        double cx = pp.cx;
        if (initMode == 0 && squeezeX < 1.0) {
            // Mode 0: Gentle uniform horizontal squeeze spreads small overflow evenly across the sheet
            cx = pp.cx * squeezeX;
        }
        int gx = (int)std::llround((cx + R.ox + 0.5) / res);
        int gy = (int)std::llround((pp.cy + R.oy + 0.5) / res);
        bool wasOverflow = (pp.bbox.x1 > in.L - 1e-6);
        gx = std::clamp(gx, 0, std::max(0, realNX - R.w));
        gy = std::clamp(gy, 0, std::max(0, NY - R.h));

        items[i] = {t, bestR, gx, gy, 1};
        if (initMode == 1 && wasOverflow) {
            overflowIdx.push_back(i);
        } else {
            grid.addRast(R, gx, gy, +1, +1);
        }
    }

    // Mode 1: Drop overflowing right-tail pieces into lowest-density pockets across [0, L]
    if (initMode == 1 && !overflowIdx.empty()) {
        std::sort(overflowIdx.begin(), overflowIdx.end(), [&](int a, int b) {
            return in.pieces[items[a].type].area > in.pieces[items[b].type].area;
        });
        for (int idx : overflowIdx) {
            int t = items[idx].type;
            const auto& rots = rTypes[t].rots;
            uint64_t bestC = UINT64_MAX;
            int bestR = items[idx].rot, bx = items[idx].x, by = items[idx].y;
            int nProbeCols = 14;
            for (int pr = 0; pr < nProbeCols; pr++) {
                // Tournament pick a low-density column
                int candX = (int)(rng() % (uint32_t)realNX);
                for (int tr = 0; tr < 4; tr++) {
                    int x2 = (int)(rng() % (uint32_t)realNX);
                    if (grid.colLoad[x2] < grid.colLoad[candX]) candX = x2;
                }
                for (size_t k = 0; k < std::min<size_t>(rots.size(), 12); k++) {
                    const Rast& R = rots[k];
                    if (R.w > realNX || R.h > NY) continue;
                    int x = std::clamp(candX - R.w / 2, 0, realNX - R.w);
                    int ymax = NY - R.h;
                    const int ys[4] = {0, ymax, ymax / 2, (int)(rng() % (uint32_t)(ymax + 1))};
                    for (int y : ys) {
                        uint64_t c = grid.evalPen(R, x, y, bestC);
                        if (c < bestC) {
                            bestC = c;
                            bestR = (int)k;
                            bx = x;
                            by = y;
                            if (bestC == 0) break;
                        }
                    }
                    if (bestC == 0) break;
                }
                if (bestC == 0) break;
            }
            items[idx].rot = bestR;
            items[idx].x = bx;
            items[idx].y = by;
            grid.addRast(rots[bestR], bx, by, +1, +1);
        }
    }

    auto convertToPlaced = [&]() {
        std::vector<PlacedPiece> cand;
        cand.reserve((size_t)M);
        for (int i = 0; i < M; i++) {
            const auto& it = items[i];
            const Poly& T = in.pieces[it.type];
            const Rast& R = rTypes[it.type].rots[it.rot];
            double cx = -0.5 + it.x * res - R.ox;
            double cy = -0.5 + it.y * res - R.oy;
            PlacedPiece pp;
            pp.type = it.type;
            pp.setPose(T, cx, cy, R.theta);
            cand.push_back(std::move(pp));
        }
        assignSequentialSetIds(in, cand, 0);
        return cand;
    };

    auto tryCertifyCurrent = [&](bool exactZero) -> bool {
        if (nowFn() >= deadlineSec) return false;
        std::vector<PlacedPiece> cand = convertToPlaced();
        if (!exactZero) {
            double rDl = std::min(deadlineSec, nowFn() + 0.16);
            if (!sep_detail::resolveExactVectorOverlaps(in, cand, 1.0001, rDl, nowFn)) {
                return false;
            }
        }
        double cDl = std::min(deadlineSec, nowFn() + 0.16);
        compactLayout(in, cand, 1.0001, cDl, nowFn, in.L, 2);
        VerifyResult vr = verifySolution(in, cand, 1.0 - 1e-7);
        if (vr.valid && vr.nSets == targetN) {
            outValidLayout = std::move(cand);
            return true;
        }
        return false;
    };

    // Precompute scaled local search offsets in grid cells
    int stepScale = std::max(1, (int)std::llround(2.0 / res));
    const int baseSteps[6] = {1, 2, 5, 11, 24, 52};
    const int dir8[8][2] = {
        {-1, 0}, {1, 0}, {0, -1}, {0, 1},
        {-1, -1}, {-1, 1}, {1, -1}, {1, 1}
    };

    std::vector<int> colliding;
    colliding.reserve((size_t)M);
    uint64_t bestTotalOv = UINT64_MAX;
    int stall = 0;
    int maxHeat = 1;
    int vectorCheckCooldown = 0;
    const int maxIters = 4000;

    for (int iter = 0; iter < maxIters && nowFn() < deadlineSec; iter++) {
        // Refresh colliding set and total overlap every 8 moves (or iter == 0)
        if ((iter & 7) == 0 || colliding.empty()) {
            colliding.clear();
            uint64_t totalOv = 0;
            for (int i = 0; i < M; i++) {
                const auto& it = items[i];
                uint32_t ov = grid.evalOverlapInPlace(rTypes[it.type].rots[it.rot], it.x, it.y);
                if (ov > 0) {
                    colliding.push_back(i);
                    totalOv += ov;
                }
            }
            if (evalCounter && (iter & 63) == 0) (*evalCounter)++;

            if (totalOv == 0) {
                if (tryCertifyCurrent(false)) return true;
            }
            if (totalOv < bestTotalOv) {
                bestTotalOv = totalOv;
                stall = 0;
                // When raster overlap is tiny (grazing contacts), test exact continuous separation!
                uint64_t nearThresh = (uint64_t)std::max(140, M * 3) * (uint64_t)stepScale;
                if (totalOv <= nearThresh && vectorCheckCooldown <= 0) {
                    vectorCheckCooldown = 4;
                    if (tryCertifyCurrent(false)) return true;
                }
            } else {
                stall++;
            }
            if (vectorCheckCooldown > 0) vectorCheckCooldown--;
            if (colliding.empty()) break;

            // GLS Heat update on stall: boost penalty on stubbornly colliding pieces to break jams!
            if (stall >= 3 && (stall % 3 == 0)) {
                for (int idx : colliding) {
                    const auto& it = items[idx];
                    if (it.heat < 24) {
                        items[idx].heat++;
                        if (items[idx].heat > maxHeat) maxHeat = items[idx].heat;
                        grid.addHeatOnly(rTypes[it.type].rots[it.rot], it.x, it.y, +1);
                    }
                }
                if (maxHeat >= 24) {
                    maxHeat = 1;
                    grid.clear();
                    for (int i = 0; i < M; i++) {
                        items[i].heat = (uint16_t)std::max(1, (int)items[i].heat / 2);
                        if (items[i].heat > maxHeat) maxHeat = items[i].heat;
                        const auto& it = items[i];
                        grid.addRast(rTypes[it.type].rots[it.rot], it.x, it.y, +1, (int)it.heat);
                    }
                }
            }
        }

        // Pick a colliding piece (random tournament favoring slightly larger or hotter pieces)
        int pickIdx = colliding[rng() % colliding.size()];
        if (colliding.size() > 1 && (rng() % 3 != 0)) {
            int p2 = colliding[rng() % colliding.size()];
            if (items[p2].heat > items[pickIdx].heat ||
                (items[p2].heat == items[pickIdx].heat &&
                 in.pieces[items[p2].type].area > in.pieces[items[pickIdx].type].area)) {
                pickIdx = p2;
            }
        }

        SepItem& it = items[pickIdx];
        const auto& rots = rTypes[it.type].rots;
        int nr = (int)rots.size();

        // Remove piece from DensityGrid
        grid.addRast(rots[it.rot], it.x, it.y, -1, -(int)it.heat);

        uint64_t curCost = grid.evalPen(rots[it.rot], it.x, it.y, UINT64_MAX);
        uint64_t bestCost = curCost;
        int bestR = it.rot, bestX = it.x, bestY = it.y;

        if (bestCost > 0) {
            // 1. Local multi-scale neighborhood around (it.x, it.y)
            int maxRotTries = std::min(nr, 6);
            for (int rTry = 0; rTry < maxRotTries && bestCost > 0; rTry++) {
                int k = (rTry == 0) ? it.rot : (int)(rng() % (uint32_t)nr);
                const Rast& R = rots[k];
                if (R.w > realNX || R.h > NY) continue;
                int xMax = realNX - R.w;
                int yMax = NY - R.h;

                // Evaluate same center under new rotation
                int cx0 = std::clamp(it.x + (rots[it.rot].w - R.w) / 2, 0, xMax);
                int cy0 = std::clamp(it.y + (rots[it.rot].h - R.h) / 2, 0, yMax);
                if (rTry > 0) {
                    uint64_t c = grid.evalPen(R, cx0, cy0, bestCost);
                    if (c < bestCost) {
                        bestCost = c;
                        bestR = k;
                        bestX = cx0;
                        bestY = cy0;
                        if (bestCost == 0) break;
                    }
                }

                // Multi-scale step offsets (all 6 scales for current rot, 3 scales for alt rots)
                int nScales = (rTry == 0) ? 6 : 3;
                for (int si = 0; si < nScales && bestCost > 0; si++) {
                    int distCells = baseSteps[si] * stepScale;
                    for (int di = 0; di < 8; di++) {
                        int nx = std::clamp(cx0 + dir8[di][0] * distCells, 0, xMax);
                        int ny = std::clamp(cy0 + dir8[di][1] * distCells, 0, yMax);
                        if (nx == cx0 && ny == cy0) continue;
                        uint64_t c = grid.evalPen(R, nx, ny, bestCost);
                        if (c < bestCost) {
                            bestCost = c;
                            bestR = k;
                            bestX = nx;
                            bestY = ny;
                            if (bestCost == 0) break;
                        }
                    }
                }
            }

            // 2. Global pocket jump probes (low-density columns across [0, L])
            int nGlobalProbes = (stall >= 4) ? 10 : 5;
            for (int gp = 0; gp < nGlobalProbes && bestCost > 0; gp++) {
                // Tournament pick a sparse column
                int sparseX = (int)(rng() % (uint32_t)realNX);
                for (int tr = 0; tr < 4; tr++) {
                    int x2 = (int)(rng() % (uint32_t)realNX);
                    if (grid.colLoad[x2] < grid.colLoad[sparseX]) sparseX = x2;
                }
                int k = (gp < 2) ? it.rot : (int)(rng() % (uint32_t)nr);
                const Rast& R = rots[k];
                if (R.w > realNX || R.h > NY) continue;
                int x = std::clamp(sparseX - R.w / 2, 0, realNX - R.w);
                int yMax = NY - R.h;
                const int ys[4] = {0, yMax, yMax / 2, (int)(rng() % (uint32_t)(yMax + 1))};
                for (int y : ys) {
                    uint64_t c = grid.evalPen(R, x, y, bestCost);
                    if (c < bestCost) {
                        bestCost = c;
                        bestR = k;
                        bestX = x;
                        bestY = y;
                        if (bestCost == 0) break;
                    }
                }
            }
        }

        // Pairwise swap escape: trigger ONLY when stalled (stall >= 6) so fast GLS iterations stay unthrottled!
        if (bestCost > 0 && stall >= 6 && (iter % 8 == 7) && colliding.size() >= 2) {
            int otherIdx = colliding[rng() % colliding.size()];
            if (otherIdx != pickIdx) {
                double a1 = in.pieces[it.type].area;
                double a2 = in.pieces[items[otherIdx].type].area;
                double ratio = a1 / std::max(1.0, a2);
                if (ratio >= 0.45 && ratio <= 2.25) {
                    SepItem& ot = items[otherIdx];
                    const auto& rots2 = rTypes[ot.type].rots;
                    // Temporarily place `it` back to measure combined cost before swap
                    grid.addRast(rots[it.rot], it.x, it.y, +1, (int)it.heat);
                    uint64_t beforePair = (uint64_t)grid.evalOverlapInPlace(rots[it.rot], it.x, it.y)
                                        + (uint64_t)grid.evalOverlapInPlace(rots2[ot.rot], ot.x, ot.y);
                    // Remove BOTH pieces
                    grid.addRast(rots[it.rot], it.x, it.y, -1, -(int)it.heat);
                    grid.addRast(rots2[ot.rot], ot.x, ot.y, -1, -(int)ot.heat);

                    int c1x = it.x + rots[it.rot].w / 2, c1y = it.y + rots[it.rot].h / 2;
                    int c2x = ot.x + rots2[ot.rot].w / 2, c2y = ot.y + rots2[ot.rot].h / 2;

                    // Try placing `it` near c2 and `ot` near c1
                    int s1r = it.rot, s1x = std::clamp(c2x - rots[it.rot].w / 2, 0, realNX - rots[it.rot].w);
                    int s1y = std::clamp(c2y - rots[it.rot].h / 2, 0, NY - rots[it.rot].h);
                    uint64_t c1Best = UINT64_MAX;
                    for (int k = 0; k < std::min(nr, 4); k++) {
                        const Rast& R = rots[k];
                        if (R.w > realNX || R.h > NY) continue;
                        int nx = std::clamp(c2x - R.w / 2, 0, realNX - R.w);
                        int ny = std::clamp(c2y - R.h / 2, 0, NY - R.h);
                        uint64_t cc = grid.evalPen(R, nx, ny, c1Best);
                        if (cc < c1Best) { c1Best = cc; s1r = k; s1x = nx; s1y = ny; }
                    }
                    grid.addRast(rots[s1r], s1x, s1y, +1, (int)it.heat);
                    int s2r = ot.rot, s2x = std::clamp(c1x - rots2[ot.rot].w / 2, 0, realNX - rots2[ot.rot].w);
                    int s2y = std::clamp(c1y - rots2[ot.rot].h / 2, 0, NY - rots2[ot.rot].h);
                    uint64_t c2Best = UINT64_MAX;
                    for (int k = 0; k < std::min((int)rots2.size(), 4); k++) {
                        const Rast& R = rots2[k];
                        if (R.w > realNX || R.h > NY) continue;
                        int nx = std::clamp(c1x - R.w / 2, 0, realNX - R.w);
                        int ny = std::clamp(c1y - R.h / 2, 0, NY - R.h);
                        uint64_t cc = grid.evalPen(R, nx, ny, c2Best);
                        if (cc < c2Best) { c2Best = cc; s2r = k; s2x = nx; s2y = ny; }
                    }
                    grid.addRast(rots2[s2r], s2x, s2y, +1, (int)ot.heat);
                    uint64_t afterPair = (uint64_t)grid.evalOverlapInPlace(rots[s1r], s1x, s1y)
                                       + (uint64_t)grid.evalOverlapInPlace(rots2[s2r], s2x, s2y);
                    if (afterPair < beforePair) {
                        it.rot = s1r; it.x = s1x; it.y = s1y;
                        ot.rot = s2r; ot.x = s2x; ot.y = s2y;
                        continue;  // both pieces already updated on grid!
                    } else {
                        // Revert swap and leave `it` removed so normal placement puts `it` at bestX/bestY
                        grid.addRast(rots2[s2r], s2x, s2y, -1, -(int)ot.heat);
                        grid.addRast(rots[s1r], s1x, s1y, -1, -(int)it.heat);
                        grid.addRast(rots2[ot.rot], ot.x, ot.y, +1, (int)ot.heat);
                    }
                }
            }
        }

        // Escape kick if deeply stalled and piece failed to improve: allow slight random jump to low-density pocket
        if (stall >= 10 && bestCost == curCost && (rng() % 4 == 0)) {
            int sparseX = (int)(rng() % (uint32_t)realNX);
            for (int tr = 0; tr < 5; tr++) {
                int x2 = (int)(rng() % (uint32_t)realNX);
                if (grid.colLoad[x2] < grid.colLoad[sparseX]) sparseX = x2;
            }
            int k = (int)(rng() % (uint32_t)nr);
            const Rast& R = rots[k];
            if (R.w <= realNX && R.h <= NY) {
                bestR = k;
                bestX = std::clamp(sparseX - R.w / 2, 0, realNX - R.w);
                bestY = (int)(rng() % (uint32_t)(NY - R.h + 1));
            }
        }

        it.rot = bestR;
        it.x = bestX;
        it.y = bestY;
        grid.addRast(rots[bestR], bestX, bestY, +1, (int)it.heat);
    }

    // Final check after loop
    uint64_t finalOv = 0;
    for (int i = 0; i < M; i++) {
        finalOv += grid.evalOverlapInPlace(rTypes[items[i].type].rots[items[i].rot], items[i].x, items[i].y);
    }
    if (finalOv == 0) {
        return tryCertifyCurrent(false);
    }
    if (finalOv <= (uint64_t)std::max(160, M * 3) * (uint64_t)stepScale) {
        return tryCertifyCurrent(false);
    }
    return false;
}

// ============================================================================
// Simultaneous Multi-Body Elastic Wave Separation (breaks 2D crystal jams!)
// Gently compresses near-miss (maxX <= 1.075 * L) into [0, L] x [0, W] and applies
// simultaneous exact nearest-point repulsion + rotational torque + GLS pair weights
// across ALL colliding pieces at once, transmitting pocket slack across the whole sheet.
// ============================================================================
template <typename NowFn>
inline bool tryElasticWaveSeparate(const InputData& in,
                                   const std::vector<PlacedPiece>& seedLayout,
                                   int targetN,
                                   std::mt19937& rng,
                                   double deadlineSec,
                                   NowFn&& nowFn,
                                   std::vector<PlacedPiece>& outValidLayout,
                                   int* evalCounter = nullptr) {
    if (seedLayout.empty() || nowFn() >= deadlineSec) return false;
    int n = (int)seedLayout.size();
    double maxX = 0.0;
    for (const auto& pp : seedLayout) if (pp.bbox.x1 > maxX) maxX = pp.bbox.x1;
    if (maxX > in.L * 1.085) return false;

    std::vector<PlacedPiece> layout = seedLayout;
    assignSequentialSetIds(in, layout, 0);

    auto clampInside = [&](PlacedPiece& pp, const Poly& T) {
        double dx = 0.0, dy = 0.0;
        if (pp.bbox.x0 < 0.0) dx = -pp.bbox.x0 + 1e-6;
        else if (pp.bbox.x1 > in.L) dx = in.L - pp.bbox.x1 - 1e-6;
        if (pp.bbox.y0 < 0.0) dy = -pp.bbox.y0 + 1e-6;
        else if (pp.bbox.y1 > in.W) dy = in.W - pp.bbox.y1 - 1e-6;
        if (dx != 0.0 || dy != 0.0) {
            pp.translateBy(dx, dy);
            pp.rebuildFromPose(T);
        }
    };

    // Uniform horizontal squeeze into [0, L] so 2-6% overflow turns into small distributed overlaps
    if (maxX > in.L) {
        double scale = (in.L - 0.5) / maxX;
        for (int i = 0; i < n; i++) {
            const Poly& T = in.pieces[layout[i].type];
            double newCx = layout[i].cx * scale;
            layout[i].translateBy(newCx - layout[i].cx, 0.0);
            clampInside(layout[i], T);
        }
    }

    // Nearest contact pair helper for exact repulsion normal & torque lever arm
    auto closestContact = [&](const Poly& tA, const PlacedPiece& a,
                              const Poly& tB, const PlacedPiece& b,
                              P& ptA, P& ptB) -> double {
        double d = polyDist(tA, a, tB, b);
        if (tA.isCircle && tB.isCircle) {
            double vx = b.cx - a.cx, vy = b.cy - a.cy, vl = std::hypot(vx, vy);
            if (vl < 1e-9) { ptA = {a.cx, a.cy}; ptB = {b.cx, b.cy}; return d; }
            ptA = {a.cx + vx / vl * tA.radius, a.cy + vy / vl * tA.radius};
            ptB = {b.cx - vx / vl * tB.radius, b.cy - vy / vl * tB.radius};
            return d;
        }
        if (d <= 1e-7 || tA.isCircle || tB.isCircle) {
            ptA = {a.cx, a.cy};
            ptB = {b.cx, b.cy};
            return d;
        }
        // Subsampled vertex-to-segment closest pair (~16 samples/poly -> 25x faster normal & lever arm!)
        double bestD2 = 1e30;
        const auto& VA = a.worldVerts;
        const auto& VB = b.worldVerts;
        auto checkVertsAgainst = [&](const std::vector<P>& V1, const std::vector<P>& V2, bool flip) {
            size_t m1 = V1.size(), m2 = V2.size();
            size_t s1 = std::max<size_t>(1, m1 / 16);
            size_t s2 = std::max<size_t>(1, m2 / 16);
            for (size_t i = 0; i < m1; i += s1) {
                const P& p = V1[i];
                for (size_t k = 0; k < m2; k += s2) {
                    const P& u = V2[k];
                    const P& v = V2[(k + s2) % m2];
                    double dx = v.x - u.x, dy = v.y - u.y;
                    double l2 = dx * dx + dy * dy;
                    double t = (l2 > 1e-18) ? std::clamp(((p.x - u.x) * dx + (p.y - u.y) * dy) / l2, 0.0, 1.0) : 0.0;
                    P q{u.x + t * dx, u.y + t * dy};
                    double d2 = (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y);
                    if (d2 < bestD2) {
                        bestD2 = d2;
                        if (!flip) { ptA = p; ptB = q; }
                        else { ptA = q; ptB = p; }
                    }
                }
            }
        };
        checkVertsAgainst(VA, VB, false);
        checkVertsAgainst(VB, VA, true);
        return std::sqrt(bestD2);
    };

    SpatialGrid grid;
    grid.build(layout, in.L, in.W);
    std::vector<int> nbrs;
    std::unordered_map<uint64_t, float> pairWeight;
    pairWeight.reserve(256);

    constexpr double TARGET_GAP = 1.00015;
    int bestBadCnt = INT_MAX;
    int stall = 0;

    for (int iter = 0; iter < 90 && nowFn() < deadlineSec; iter++) {
        if (evalCounter && (iter & 15) == 0) (*evalCounter)++;
        std::vector<double> fx((size_t)n, 0.0), fy((size_t)n, 0.0), trq((size_t)n, 0.0);
        std::vector<int> deg((size_t)n, 0);
        int badCnt = 0;

        for (int i = 0; i < n; i++) {
            const Poly& tI = in.pieces[layout[i].type];
            grid.query(layout[i].bbox, TARGET_GAP + 1e-4, nbrs);
            for (int j : nbrs) {
                if (j <= i) continue;
                const Poly& tJ = in.pieces[layout[j].type];
                if (hasClearance(tI, layout[i], tJ, layout[j], TARGET_GAP)) continue;

                badCnt++;
                deg[i]++;
                deg[j]++;
                uint64_t pkey = ((uint64_t)(uint32_t)i << 20) | (uint64_t)(uint32_t)j;
                float& pw = pairWeight[pkey];
                if (pw < 1.0f) pw = 1.0f;
                else if (stall >= 4 && pw < 6.0f) pw += 0.35f;

                P pA{layout[i].cx, layout[i].cy}, pB{layout[j].cx, layout[j].cy};
                double d = closestContact(tI, layout[i], tJ, layout[j], pA, pB);

                double ux = 0.0, uy = 0.0, pen = 0.0;
                if (d > 1e-5) {
                    ux = pA.x - pB.x;
                    uy = pA.y - pB.y;
                    double ul = std::hypot(ux, uy);
                    if (ul > 1e-9) { ux /= ul; uy /= ul; }
                    pen = std::max(0.25, (TARGET_GAP + 0.08) - d);
                } else {
                    // Overlapping polygons: push along centroid vector + minimum bbox separation axis blend
                    double vx = layout[i].cx - layout[j].cx;
                    double vy = layout[i].cy - layout[j].cy;
                    double vl = std::hypot(vx, vy);
                    double ovX = std::min(layout[i].bbox.x1, layout[j].bbox.x1) -
                                 std::max(layout[i].bbox.x0, layout[j].bbox.x0);
                    double ovY = std::min(layout[i].bbox.y1, layout[j].bbox.y1) -
                                 std::max(layout[i].bbox.y0, layout[j].bbox.y0);
                    double minOv = std::max(0.5, std::min(ovX, ovY));
                    if (vl > 1e-6) {
                        ux = vx / vl;
                        uy = vy / vl;
                    } else {
                        double a = (double)(rng() % 360) * (M_PI / 180.0);
                        ux = std::cos(a);
                        uy = std::sin(a);
                    }
                    pen = std::min(16.0, 1.2 + 0.35 * minOv);
                }

                double mag = pen * (double)pw;
                // Lighter piece yields slightly more than massive piece (mass-weighted wave!)
                double aI = std::max(10.0, tI.area), aJ = std::max(10.0, tJ.area);
                double wI = aJ / (aI + aJ), wJ = aI / (aI + aJ);
                fx[i] += ux * mag * (0.4 + 1.2 * wI);
                fy[i] += uy * mag * (0.4 + 1.2 * wI);
                fx[j] -= ux * mag * (0.4 + 1.2 * wJ);
                fy[j] -= uy * mag * (0.4 + 1.2 * wJ);

                // Rotational torque from off-center contact
                if (d > 1e-5) {
                    double rAx = pA.x - layout[i].cx, rAy = pA.y - layout[i].cy;
                    double rBx = pB.x - layout[j].cx, rBy = pB.y - layout[j].cy;
                    trq[i] += (rAx * uy - rAy * ux) * mag * 1e-5;
                    trq[j] -= (rBx * uy - rBy * ux) * mag * 1e-5;
                }
            }
        }

        if (badCnt == 0) {
            double cDl = std::min(deadlineSec, nowFn() + 0.16);
            compactLayout(in, layout, 1.0001, cDl, nowFn, in.L, 2);
            VerifyResult vr = verifySolution(in, layout, 1.0 - 1e-7);
            if (vr.valid && vr.nSets == targetN) {
                outValidLayout = std::move(layout);
                return true;
            }
            // If tiny edge violation remained, continue a few more steps
            grid.build(layout, in.L, in.W);
            continue;
        }

        if (badCnt < bestBadCnt) {
            bestBadCnt = badCnt;
            stall = 0;
        } else {
            stall++;
        }

        // Bail early if massive pileup isn't shrinking after 25 iterations
        if (iter == 25 && badCnt > std::max(90, n / 2)) break;

        double stepGain = (iter < 25) ? 0.70 : ((iter < 55) ? 0.50 : 0.30);
        for (int i = 0; i < n; i++) {
            if (deg[i] == 0) continue;
            const Poly& T = in.pieces[layout[i].type];
            double sx = (fx[i] / (double)deg[i]) * stepGain;
            double sy = (fy[i] / (double)deg[i]) * stepGain;
            double sm = std::hypot(sx, sy);
            double maxStep = (iter < 35) ? 18.0 : 8.0;
            if (sm > maxStep) {
                sx *= maxStep / sm;
                sy *= maxStep / sm;
            }
            BBox oldB = layout[i].bbox;
            if (!T.isCircle && std::fabs(trq[i]) > 1e-5 && (iter % 3 == 0)) {
                double dth = std::clamp(trq[i] / (double)deg[i], -0.025, 0.025);
                layout[i].setPose(T, layout[i].cx + sx, layout[i].cy + sy, layout[i].theta + dth);
            } else {
                layout[i].translateBy(sx, sy);
            }
            clampInside(layout[i], T);
            grid.movePiece(i, oldB, layout[i].bbox);
        }

        // Periodically compact non-colliding slack & transmit free room toward jammed clusters!
        if ((iter == 20 || iter == 45 || iter == 70) && nowFn() < deadlineSec) {
            double cDl = std::min(deadlineSec, nowFn() + 0.10);
            compactLayout(in, layout, TARGET_GAP, cDl, nowFn, in.L, 1);
            grid.build(layout, in.L, in.W);
        }
    }
    return false;
}

// V8C: Direct Continuous-Angle Squeeze + Exact Vector Overlap Resolution.
// Preserves exact continuous mating angles of 180° pairs / lanes / columns (no discrete angle snapping!),
// gently compresses [0, maxX] -> [0, L] and resolves grazing overlaps directly in double-precision space.
template <typename NowFn>
inline bool tryDirectSqueezeSeparate(const InputData& in,
                                     const std::vector<PlacedPiece>& seedLayout,
                                     int targetN,
                                     double deadlineSec,
                                     NowFn&& nowFn,
                                     std::vector<PlacedPiece>& outValidLayout,
                                     int* evalCounter = nullptr) {
    if (seedLayout.empty() || nowFn() >= deadlineSec) return false;
    double maxX = 0.0;
    for (const auto& pp : seedLayout) {
        if (pp.bbox.x1 > maxX) maxX = pp.bbox.x1;
    }
    if (maxX > in.L * 1.045) return false;

    std::vector<PlacedPiece> cand = seedLayout;
    double sq = (maxX > in.L - 0.5 && maxX > 1e-6) ? ((in.L - 0.8) / maxX) : 1.0;
    for (auto& p : cand) {
        const Poly& T = in.pieces[p.type];
        if (sq < 1.0) p.translateBy(p.cx * (sq - 1.0), 0.0);
        double dx = 0.0, dy = 0.0;
        if (p.bbox.x0 < 0.0) dx = -p.bbox.x0;
        else if (p.bbox.x1 > in.L) dx = in.L - p.bbox.x1;
        if (p.bbox.y0 < 0.0) dy = -p.bbox.y0;
        else if (p.bbox.y1 > in.W) dy = in.W - p.bbox.y1;
        if (dx != 0.0 || dy != 0.0) p.translateBy(dx, dy);
        p.rebuildFromPose(T);
    }
    if (evalCounter) (*evalCounter)++;

    double rDl = std::min(deadlineSec, nowFn() + 0.24);
    if (!sep_detail::resolveExactVectorOverlaps(in, cand, 1.0001, rDl, nowFn)) {
        return false;
    }
    assignSequentialSetIds(in, cand, 0);
    double cDl = std::min(deadlineSec, nowFn() + 0.16);
    compactLayout(in, cand, 1.0001, cDl, nowFn, in.L, 2);
    VerifyResult vr = verifySolution(in, cand, 1.0 - 1e-7);
    if (vr.valid && vr.nSets == targetN) {
        outValidLayout = std::move(cand);
        return true;
    }
    return false;
}

}  // namespace vainest
