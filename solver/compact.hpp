#pragma once

#include "geom.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

namespace vainest {

namespace detail {

template <typename NowFn>
struct Compactor {
    const InputData& in;
    std::vector<PlacedPiece>& layout;
    double sheetL;
    double sheetW;
    double targetGap;
    double deadlineSec;
    NowFn& nowFn;
    SpatialGrid grid;
    std::vector<int> neighbors;
    std::vector<int> sweptObstacles;
    std::vector<std::pair<double, double>> blockedIntervals;

    Compactor(const InputData& in_, std::vector<PlacedPiece>& layout_,
              double targetGap_, double deadlineSec_, NowFn& nowFn_,
              double customL = -1.0)
        : in(in_), layout(layout_),
          sheetL(customL > 0.0 ? customL : in_.L), sheetW(in_.W),
          targetGap(targetGap_), deadlineSec(deadlineSec_), nowFn(nowFn_) {
        grid.build(layout, sheetL, sheetW);
    }

    bool isValidPose(int idx, const PlacedPiece& cand) {
        const Poly& T = in.pieces[cand.type];
        if (!fitsInSheet(T, cand, sheetL, sheetW, 1e-11)) return false;
        grid.query(cand.bbox, targetGap + 1e-4, neighbors);
        for (int j : neighbors) {
            if (j == idx) continue;
            const PlacedPiece& other = layout[j];
            if (!hasClearance(T, cand, in.pieces[other.type], other, targetGap)) {
                return false;
            }
        }
        return true;
    }

    double slidePiece(int idx, double dirX, double dirY, double maxDist) {
        double len = std::hypot(dirX, dirY);
        if (len <= 0.0) return 0.0;
        dirX /= len;
        dirY /= len;

        const BBox& ob = layout[idx].bbox;
        double bw = ob.x1 - ob.x0;
        double bh = ob.y1 - ob.y0;
        double marginX = (bw + 2e-7 <= sheetL) ? 1e-7 : 0.0;
        double marginY = (bh + 2e-7 <= sheetW) ? 1e-7 : 0.0;
        double minXBound = (ob.x0 >= 1e-7) ? marginX : 0.0;
        double maxXBound = (ob.x1 <= sheetL - 1e-7) ? (sheetL - marginX) : sheetL;
        double minYBound = (ob.y0 >= 1e-7) ? marginY : 0.0;
        double maxYBound = (ob.y1 <= sheetW - 1e-7) ? (sheetW - marginY) : sheetW;

        double tMax = maxDist;
        if (dirX < -1e-12) tMax = std::min(tMax, (ob.x0 - minXBound) / (-dirX));
        else if (dirX > 1e-12) tMax = std::min(tMax, (maxXBound - ob.x1) / dirX);
        if (dirY < -1e-12) tMax = std::min(tMax, (ob.y0 - minYBound) / (-dirY));
        else if (dirY > 1e-12) tMax = std::min(tMax, (maxYBound - ob.y1) / dirY);

        if (tMax <= 1e-5) return 0.0;

        double dxMax = tMax * dirX;
        double dyMax = tMax * dirY;
        BBox sweptBox = {
            std::min(ob.x0, ob.x0 + dxMax),
            std::min(ob.y0, ob.y0 + dyMax),
            std::max(ob.x1, ob.x1 + dxMax),
            std::max(ob.y1, ob.y1 + dyMax)
        };
        grid.query(sweptBox, targetGap + 1e-4, sweptObstacles);

        blockedIntervals.clear();
        const double pad = targetGap + 1e-9;
        for (int j : sweptObstacles) {
            if (j == idx) continue;
            const BBox& B = layout[j].bbox;
            double tx0 = 0.0, tx1 = tMax;
            double lx = (B.x0 - pad) - ob.x1;
            double rx = (B.x1 + pad) - ob.x0;
            if (std::fabs(dirX) <= 1e-12) {
                if (lx > 0.0 || rx < 0.0) continue;
            } else if (dirX > 0.0) {
                tx0 = lx / dirX;
                tx1 = rx / dirX;
            } else {
                tx0 = rx / dirX;
                tx1 = lx / dirX;
            }
            double ty0 = 0.0, ty1 = tMax;
            double ly = (B.y0 - pad) - ob.y1;
            double ry = (B.y1 + pad) - ob.y0;
            if (std::fabs(dirY) <= 1e-12) {
                if (ly > 0.0 || ry < 0.0) continue;
            } else if (dirY > 0.0) {
                ty0 = ly / dirY;
                ty1 = ry / dirY;
            } else {
                ty0 = ry / dirY;
                ty1 = ly / dirY;
            }
            double tEnter = std::max({0.0, tx0, ty0});
            double tExit = std::min({tMax, tx1, ty1});
            if (tEnter <= tExit) {
                blockedIntervals.push_back({tEnter, tExit});
            }
        }
        if (!blockedIntervals.empty()) {
            std::sort(blockedIntervals.begin(), blockedIntervals.end());
            size_t w = 0;
            for (size_t r = 1; r < blockedIntervals.size(); r++) {
                if (blockedIntervals[r].first <= blockedIntervals[w].second + 1e-9) {
                    blockedIntervals[w].second = std::max(blockedIntervals[w].second,
                                                          blockedIntervals[r].second);
                } else {
                    blockedIntervals[++w] = blockedIntervals[r];
                }
            }
            blockedIntervals.resize(w + 1);
        }

        PlacedPiece cand = layout[idx];
        if (blockedIntervals.empty()) {
            cand.translateBy(tMax * dirX, tMax * dirY);
            if (isValidPose(idx, cand)) {
                BBox oldBox = layout[idx].bbox;
                layout[idx] = std::move(cand);
                grid.movePiece(idx, oldBox, layout[idx].bbox);
                return tMax;
            }
        }

        cand = layout[idx];
        double tProbe = std::min(0.02, tMax);
        cand.translateBy(tProbe * dirX, tProbe * dirY);
        if (!isValidPose(idx, cand)) {
            if (tProbe > 0.002) {
                tProbe = 0.002;
                cand = layout[idx];
                cand.translateBy(tProbe * dirX, tProbe * dirY);
                if (!isValidPose(idx, cand)) return 0.0;
            } else {
                return 0.0;
            }
        }

        double lo = tProbe;
        double hi = tMax;
        bool hitInvalid = false;
        double step = std::min(1.0, tProbe * 4.0);
        size_t iv = 0;
        int stepCount = 0;
        while (lo < tMax - 1e-6) {
            if ((++stepCount & 255) == 0 && nowFn() >= deadlineSec) break;
            while (iv < blockedIntervals.size() && blockedIntervals[iv].second <= lo + 1e-9) {
                iv++;
            }
            double nextT;
            bool inGap = false;
            if (iv >= blockedIntervals.size()) {
                nextT = tMax;
                inGap = true;
            } else if (lo < blockedIntervals[iv].first - 1e-4) {
                nextT = std::min(tMax, blockedIntervals[iv].first - 1e-4);
                inGap = true;
            } else {
                nextT = std::min(tMax, lo + std::min(step, 1.0));
            }
            if (nextT <= lo + 1e-9) {
                nextT = std::min(tMax, lo + std::min(step, 1.0));
                inGap = false;
            }

            cand = layout[idx];
            cand.translateBy(nextT * dirX, nextT * dirY);
            if (isValidPose(idx, cand)) {
                lo = nextT;
                step = inGap ? std::min(1.0, std::max(0.08, step)) : std::min(1.0, step * 4.0);
            } else {
                hi = nextT;
                hitInvalid = true;
                break;
            }
        }

        if (hitInvalid) {
            int bisectIters = (hi - lo > 2.0) ? 24 : 15;
            for (int iter = 0; iter < bisectIters; iter++) {
                double mid = 0.5 * (lo + hi);
                cand = layout[idx];
                cand.translateBy(mid * dirX, mid * dirY);
                if (isValidPose(idx, cand)) lo = mid;
                else hi = mid;
            }
        }

        if (lo > 1e-6) {
            BBox oldBox = layout[idx].bbox;
            layout[idx].translateBy(lo * dirX, lo * dirY);
            grid.movePiece(idx, oldBox, layout[idx].bbox);
            return lo;
        }
        return 0.0;
    }

    double currentMaxX() const {
        double mx = 0.0;
        for (const auto& p : layout) {
            if (p.bbox.x1 > mx) mx = p.bbox.x1;
        }
        return mx;
    }

    bool run(int maxPasses = 5) {
        if (layout.empty()) return false;
        int n = (int)layout.size();
        std::vector<int> order((size_t)n);
        std::iota(order.begin(), order.end(), 0);

        bool anyMoved = false;
        const double d1n = std::hypot(1.0, 0.22);
        const double d1x = -1.0 / d1n, d1y = 0.22 / d1n;
        const double d2n = std::hypot(1.0, 0.65);
        const double d2x = -1.0 / d2n, d2y = 0.65 / d2n;
        static const double kRotDeltas[] = {0.07, -0.07, 0.03, -0.03, 0.012, -0.012};

        for (int pass = 0; pass < maxPasses; pass++) {
            if (nowFn() >= deadlineSec) break;
            double prevMaxX = currentMaxX();
            double totalDisp = 0.0;

            // 1. -x slide (leftmost pieces first)
            std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                return layout[a].bbox.x0 < layout[b].bbox.x0;
            });
            for (int k = 0; k < n; k++) {
                if ((k & 31) == 0 && nowFn() >= deadlineSec) break;
                totalDisp += slidePiece(order[k], -1.0, 0.0, sheetL);
            }

            // 2. Alternating vertical gravity: -y on even passes, +y (top wall) on pass 1 to open middle channels!
            if (nowFn() < deadlineSec) {
                if (pass == 1 && maxPasses >= 3) {
                    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                        return layout[a].bbox.y1 > layout[b].bbox.y1;
                    });
                    for (int k = 0; k < n; k++) {
                        if ((k & 31) == 0 && nowFn() >= deadlineSec) break;
                        if (layout[order[k]].cy > sheetW * 0.45) {
                            totalDisp += slidePiece(order[k], 0.0, 1.0, sheetW);
                        }
                    }
                    // Immediately re-slide -x after lifting upper pieces
                    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                        return layout[a].bbox.x0 < layout[b].bbox.x0;
                    });
                    for (int k = 0; k < n; k++) {
                        if ((k & 31) == 0 && nowFn() >= deadlineSec) break;
                        totalDisp += slidePiece(order[k], -1.0, 0.0, sheetL);
                    }
                } else {
                    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                        return layout[a].bbox.y0 < layout[b].bbox.y0;
                    });
                    for (int k = 0; k < n; k++) {
                        if ((k & 31) == 0 && nowFn() >= deadlineSec) break;
                        totalDisp += slidePiece(order[k], 0.0, -1.0, sheetW);
                    }
                }
            }

            // 3. Multi-slope diagonal slides (shallow ~12 deg for tapered garment seams + steeper ~33 deg)
            if (pass < 3 && nowFn() < deadlineSec) {
                std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                    return layout[a].bbox.x0 < layout[b].bbox.x0;
                });
                for (int k = 0; k < n; k++) {
                    if ((k & 31) == 0 && nowFn() >= deadlineSec) break;
                    int idx = order[k];
                    totalDisp += slidePiece(idx, d1x, -d1y, sheetL);
                    totalDisp += slidePiece(idx, d1x, +d1y, sheetL);
                    if (pass < 2) {
                        totalDisp += slidePiece(idx, d2x, -d2y, sheetL);
                        totalDisp += slidePiece(idx, d2x, +d2y, sheetL);
                    }
                }
            }

            // 4. Small-angle rotation wiggle + immediate -x/-y re-seat (polygons only)
            if ((pass == 0 || pass == 2) && n <= 1600 && nowFn() < deadlineSec) {
                std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                    return layout[a].bbox.x1 > layout[b].bbox.x1;
                });
                for (int idx : order) {
                    if (nowFn() >= deadlineSec) break;
                    const Poly& T = in.pieces[layout[idx].type];
                    if (T.isCircle) continue;

                    PlacedPiece orig = layout[idx];
                    for (double dTheta : kRotDeltas) {
                        PlacedPiece cand = orig;
                        cand.setPose(T, orig.cx, orig.cy, orig.theta + dTheta);
                        if (!isValidPose(idx, cand)) continue;

                        grid.movePiece(idx, orig.bbox, cand.bbox);
                        layout[idx] = cand;
                        double d1 = slidePiece(idx, -1.0, 0.0, sheetL);
                        double d2 = slidePiece(idx, 0.0, -1.0, sheetW);

                        bool better = (layout[idx].bbox.x1 < orig.bbox.x1 - 1e-4) ||
                                      (layout[idx].bbox.x1 <= orig.bbox.x1 + 1e-9 &&
                                       layout[idx].cx < orig.cx - 1e-4);
                        if (better) {
                            totalDisp += d1 + d2 + 1e-3;
                            break;
                        } else {
                            grid.movePiece(idx, layout[idx].bbox, orig.bbox);
                            layout[idx] = orig;
                        }
                    }
                }
            }

            if (totalDisp > 1e-5) anyMoved = true;
            double curMaxX = currentMaxX();
            if (totalDisp < 0.05 && (prevMaxX - curMaxX) < 0.05) break;
        }

        // Final -x / -y polish
        if (nowFn() < deadlineSec) {
            std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                return layout[a].bbox.x0 < layout[b].bbox.x0;
            });
            for (int k = 0; k < n; k++) {
                if ((k & 31) == 0 && nowFn() >= deadlineSec) break;
                if (slidePiece(order[k], -1.0, 0.0, sheetL) > 1e-6) anyMoved = true;
            }
        }
        if (nowFn() < deadlineSec) {
            std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                return layout[a].bbox.y0 < layout[b].bbox.y0;
            });
            for (int k = 0; k < n; k++) {
                if ((k & 31) == 0 && nowFn() >= deadlineSec) break;
                if (slidePiece(order[k], 0.0, -1.0, sheetW) > 1e-6) anyMoved = true;
            }
        }

        // Zero-drift recomputation of worldVerts directly from localVerts
        for (auto& p : layout) {
            p.rebuildFromPose(in.pieces[p.type]);
        }
        return anyMoved;
    }
};

}  // namespace detail

template <typename NowFn>
inline bool compactLayout(const InputData& in, std::vector<PlacedPiece>& layout,
                          double targetGap, double deadlineSec, NowFn&& nowFn,
                          double customL = -1.0, int maxPasses = 5) {
    detail::Compactor<NowFn> comp(in, layout, targetGap, deadlineSec, nowFn, customL);
    return comp.run(maxPasses);
}

inline bool compactLayout(const InputData& in, std::vector<PlacedPiece>& layout,
                          double targetGap = 1.0001, double deadlineSec = 1e9,
                          double customL = -1.0, int maxPasses = 5) {
    auto zeroNow = []() { return 0.0; };
    return compactLayout(in, layout, targetGap, deadlineSec, zeroNow, customL, maxPasses);
}

}  // namespace vainest
