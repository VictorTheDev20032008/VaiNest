#pragma once

#include "geom.hpp"
#include "raster.hpp"
#include "compact.hpp"
#include "tiling.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <numeric>
#include <random>
#include <thread>
#include <utility>
#include <vector>

namespace vainest {

namespace lane_detail {

inline bool blocksClearAtShiftY(const InputData& in,
                                const std::vector<PlacedPiece>& A,
                                SpatialGrid& gridA,
                                const std::vector<PlacedPiece>& B,
                                double shiftX, double shiftY, double gap,
                                std::vector<int>& neigh) {
    for (const auto& pb : B) {
        PlacedPiece q = pb;
        q.translateBy(shiftX, shiftY);
        gridA.query(q.bbox, gap + 1e-4, neigh);
        for (int idx : neigh) {
            if (!hasClearance(in.pieces[A[idx].type], A[idx],
                              in.pieces[q.type], q, gap)) {
                return false;
            }
        }
    }
    return true;
}

inline double findMinInterlockShiftY(const InputData& in,
                                     const std::vector<PlacedPiece>& A,
                                     SpatialGrid& gridA,
                                     double maxYA,
                                     const std::vector<PlacedPiece>& B,
                                     double shiftX, double gap,
                                     std::vector<int>& neigh) {
    double minYB = 1e30;
    for (const auto& p : B) if (p.bbox.y0 < minYB) minYB = p.bbox.y0;
    double safeHi = (maxYA - minYB) + gap + 1e-4;
    double step = std::max(1.5, (maxYA + 1.0) * 0.025);
    double good = safeHi;
    double bad = -minYB;
    bool hitBad = false;
    for (double y = safeHi - step; y >= -minYB; y -= step) {
        if (blocksClearAtShiftY(in, A, gridA, B, shiftX, y, gap, neigh)) {
            good = y;
        } else {
            bad = y;
            hitBad = true;
            break;
        }
    }
    if (!hitBad) {
        if (blocksClearAtShiftY(in, A, gridA, B, shiftX, -minYB, gap, neigh)) {
            return -minYB;
        }
        bad = -minYB;
    }
    for (int it = 0; it < 18; it++) {
        double mid = 0.5 * (bad + good);
        if (blocksClearAtShiftY(in, A, gridA, B, shiftX, mid, gap, neigh)) good = mid;
        else bad = mid;
    }
    return good;
}

inline double findMinInterlockShiftX(const InputData& in,
                                     const std::vector<PlacedPiece>& A,
                                     SpatialGrid& gridA,
                                     double maxXA,
                                     const std::vector<PlacedPiece>& B,
                                     double shiftY, double gap,
                                     std::vector<int>& neigh) {
    double minXB = 1e30;
    for (const auto& p : B) if (p.bbox.x0 < minXB) minXB = p.bbox.x0;
    double safeHi = (maxXA - minXB) + gap + 1e-4;
    double step = std::max(1.5, (maxXA + 1.0) * 0.025);
    double good = safeHi;
    double bad = -minXB;
    bool hitBad = false;
    for (double x = safeHi - step; x >= -minXB; x -= step) {
        if (blocksClearAtShiftY(in, A, gridA, B, x, shiftY, gap, neigh)) {
            good = x;
        } else {
            bad = x;
            hitBad = true;
            break;
        }
    }
    if (!hitBad) {
        if (blocksClearAtShiftY(in, A, gridA, B, -minXB, shiftY, gap, neigh)) {
            return -minXB;
        }
        bad = -minXB;
    }
    for (int it = 0; it < 18; it++) {
        double mid = 0.5 * (bad + good);
        if (blocksClearAtShiftY(in, A, gridA, B, mid, shiftY, gap, neigh)) good = mid;
        else bad = mid;
    }
    return good;
}

inline double findMinPeriodicPitchY(const InputData& in,
                                    const std::vector<PlacedPiece>& proto,
                                    double h,
                                    double gap) {
    if (proto.empty() || h <= 1e-6) return h + gap;
    double maxX = 0.0;
    for (const auto& p : proto) if (p.bbox.x1 > maxX) maxX = p.bbox.x1;
    SpatialGrid gridA;
    gridA.build(proto, std::max(10.0, maxX + 10.0), std::max(10.0, h + 10.0));
    std::vector<int> neigh;
    double safeHi = h + gap + 1e-4;
    double step = std::max(1.5, h * 0.04);
    double good = safeHi;
    double bad = 0.0;
    bool hitBad = false;
    for (double y = safeHi - step; y >= 0.0; y -= step) {
        if (blocksClearAtShiftY(in, proto, gridA, proto, 0.0, y, gap, neigh)) {
            good = y;
        } else {
            bad = y;
            hitBad = true;
            break;
        }
    }
    if (!hitBad) bad = 0.0;
    for (int it = 0; it < 18; it++) {
        double mid = 0.5 * (bad + good);
        if (blocksClearAtShiftY(in, proto, gridA, proto, 0.0, mid, gap, neigh)) good = mid;
        else bad = mid;
    }
    return good;
}

inline std::vector<PlacedPiece> rotateLane180(const InputData& in,
                                              const std::vector<PlacedPiece>& lane) {
    if (lane.empty()) return {};
    double x0 = 1e30, x1 = -1e30, y0 = 1e30, y1 = -1e30;
    for (const auto& p : lane) {
        x0 = std::min(x0, p.bbox.x0);
        x1 = std::max(x1, p.bbox.x1);
        y0 = std::min(y0, p.bbox.y0);
        y1 = std::max(y1, p.bbox.y1);
    }
    std::vector<PlacedPiece> out;
    out.reserve(lane.size());
    double minX = 1e30, minY = 1e30;
    for (const auto& p : lane) {
        PlacedPiece q;
        q.type = p.type;
        q.setPose(in.pieces[p.type], x0 + x1 - p.cx, y0 + y1 - p.cy, p.theta + M_PI);
        minX = std::min(minX, q.bbox.x0);
        minY = std::min(minY, q.bbox.y0);
        out.push_back(std::move(q));
    }
    for (auto& q : out) {
        q.translateBy(-minX, -minY);
        q.rebuildFromPose(in.pieces[q.type]);
    }
    return out;
}

struct LaneOri {
    bool valid = false;
    double w = 0.0;
    double h = 0.0;
    double xPitch = 0.0;
    int capPerLane = 0;
    double yPitch = 0.0;
    int capPerCol = 0;
    std::vector<PlacedPiece> proto;  // normalized to bbox.x0 = 0, bbox.y0 = 0
};

struct LaneUnit {
    int type = 0;         // single piece type owned by this unit
    int membersPerUnit = 1;
    double area = 0.0;
    LaneOri ori[2];       // 0: landscape (w >= h), 1: portrait (90 deg rotated)
};

struct LaneSeg {
    int unitIdx = 0;
    int oriIdx = 0;
    int count = 0;
};

struct LanePlan {
    double totH = 1e30;
    double freeArea = -1e30;
    double placedArea = 0.0;
    double netSlack = -1e30;
    int numLanes = 0;
    std::vector<double> laneH;
    std::vector<double> laneX;
    std::vector<std::vector<LaneSeg>> lanes;
    uint64_t sig = 0;
};

inline LaneOri buildLaneOri(const InputData& in,
                            const std::vector<MacroMember>& members,
                            double phi,
                            double gap) {
    LaneOri lo;
    if (members.empty()) return lo;
    double c = std::cos(phi), s = std::sin(phi);
    lo.proto.reserve(members.size());
    double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
    for (const auto& m : members) {
        PlacedPiece pp;
        pp.type = m.type;
        double rx = c * m.relX - s * m.relY;
        double ry = s * m.relX + c * m.relY;
        pp.setPose(in.pieces[m.type], rx, ry, m.relTheta + phi);
        x0 = std::min(x0, pp.bbox.x0);
        y0 = std::min(y0, pp.bbox.y0);
        x1 = std::max(x1, pp.bbox.x1);
        y1 = std::max(y1, pp.bbox.y1);
        lo.proto.push_back(std::move(pp));
    }
    for (auto& pp : lo.proto) {
        pp.translateBy(-x0, -y0);
        pp.rebuildFromPose(in.pieces[pp.type]);
    }
    lo.w = x1 - x0;
    lo.h = y1 - y0;
    if (lo.w > in.L + 1e-6 || lo.h > in.W + 1e-6 || lo.w <= 1e-6 || lo.h <= 1e-6) {
        lo.proto.clear();
        return lo;
    }
    lo.xPitch = findMinPeriodicPitch(in, lo.proto, lo.w, gap);
    if (lo.xPitch <= 1e-3) lo.xPitch = lo.w + gap;
    lo.capPerLane = 1 + (int)std::floor((in.L - lo.w + 1e-6) / lo.xPitch);
    lo.yPitch = findMinPeriodicPitchY(in, lo.proto, lo.h, gap);
    if (lo.yPitch <= 1e-3) lo.yPitch = lo.h + gap;
    lo.capPerCol = 1 + (int)std::floor((in.W - lo.h + 1e-6) / lo.yPitch);
    lo.valid = (lo.capPerLane >= 1 && lo.capPerCol >= 1);
    return lo;
}

inline LanePlan packLanesHeuristic(const std::vector<LaneUnit>& units,
                                   const std::vector<int>& unitQtys,
                                   const std::vector<int>& unitOris,
                                   double L, double W, double gap,
                                   int mode) {
    LanePlan plan;
    struct ActiveItem {
        int uIdx;
        int oIdx;
        int qty;
        double h;
        double w;
        double xp;
        double area;
    };
    std::vector<ActiveItem> items;
    for (size_t i = 0; i < units.size(); i++) {
        int q = unitQtys[i];
        int o = unitOris[i];
        if (q <= 0 || o < 0 || !units[i].ori[o].valid) continue;
        const auto& lo = units[i].ori[o];
        items.push_back({(int)i, o, q, lo.h, lo.w, lo.xPitch, units[i].area});
    }
    if (items.empty()) return plan;

    // Sort by lane height descending (classic FFDH / BFDH shelf packing)
    std::sort(items.begin(), items.end(), [](const ActiveItem& a, const ActiveItem& b) {
        if (std::fabs(a.h - b.h) > 0.5) return a.h > b.h;
        return a.area > b.area;
    });

    // Mode 1 & Mode 2: pack FULL lanes first, then place leftovers flexibly in EITHER ori 0 or ori 1!
    // Mode 3: FFDH mixed-lane top-off (skip full-lane greedy so smaller pieces top off open lane ends!) + sparse shedding!
    std::vector<ActiveItem> leftovers;
    if (mode == 1 || mode == 2) {
        for (auto& it : items) {
            int cap = units[it.uIdx].ori[it.oIdx].capPerLane;
            while (it.qty >= cap && cap >= 1) {
                double usedX = it.w + (cap - 1) * it.xp;
                plan.laneH.push_back(it.h);
                plan.laneX.push_back(usedX);
                plan.lanes.push_back({{it.uIdx, it.oIdx, cap}});
                it.qty -= cap;
            }
            if (it.qty > 0) leftovers.push_back(it);
        }
        items = std::move(leftovers);
        std::sort(items.begin(), items.end(), [](const ActiveItem& a, const ActiveItem& b) {
            if (std::fabs(a.h - b.h) > 0.5) return a.h > b.h;
            return a.area > b.area;
        });
    }

    for (const auto& it : items) {
        int rem = it.qty;
        while (rem > 0) {
            int bestLi = -1;
            int bestO = it.oIdx;
            int bestFit = 0;
            double bestCost = 1e30;

            // Try fitting into an existing lane (Mode 1/2/3 also tries alternate ori & small height raise!)
            int nOriTry = (mode >= 1) ? 2 : 1;
            for (int ot = 0; ot < nOriTry; ot++) {
                int candO = (ot == 0) ? it.oIdx : (1 - it.oIdx);
                const auto& lo = units[it.uIdx].ori[candO];
                if (!lo.valid) continue;
                for (size_t li = 0; li < plan.lanes.size(); li++) {
                    double H = plan.laneH[li];
                    double curX = plan.laneX[li];
                    double maxRaise = (mode >= 1 && curX > 0.0) ? ((mode == 3) ? 18.0 : 28.0) : 1e-6;
                    if (lo.h > H + maxRaise) continue;
                    double gap0 = (curX > 0.0) ? gap : 0.0;
                    double avail = L - curX - gap0;
                    if (avail < lo.w - 1e-6) continue;
                    int fit = std::min(rem, 1 + (int)std::floor((avail - lo.w + 1e-6) / std::max(1.0, lo.xPitch)));
                    if (fit <= 0) continue;
                    double raise = std::max(0.0, lo.h - H);
                    double hd = std::max(0.0, H - lo.h);
                    double cost = raise * 6.0 + hd - fit * 0.5;
                    if (cost < bestCost) {
                        bestCost = cost;
                        bestLi = (int)li;
                        bestO = candO;
                        bestFit = fit;
                    }
                }
            }

            if (bestLi >= 0) {
                const auto& lo = units[it.uIdx].ori[bestO];
                double gap0 = (plan.laneX[bestLi] > 0.0) ? gap : 0.0;
                plan.laneH[bestLi] = std::max(plan.laneH[bestLi], lo.h);
                plan.laneX[bestLi] += gap0 + lo.w + (bestFit - 1) * lo.xPitch;
                plan.lanes[bestLi].push_back({it.uIdx, bestO, bestFit});
                rem -= bestFit;
            } else {
                const auto& lo = units[it.uIdx].ori[it.oIdx];
                int cap = lo.capPerLane;
                if (cap <= 0) return LanePlan{};
                int take = std::min(rem, cap);
                double usedX = lo.w + (take - 1) * lo.xPitch;
                plan.laneH.push_back(lo.h);
                plan.laneX.push_back(usedX);
                plan.lanes.push_back({{it.uIdx, it.oIdx, take}});
                rem -= take;
            }
        }
    }

    // Greedily merge pairs of partial lanes whose combined X <= L (maximizing vertical height saved!)
    bool merged = true;
    while (merged) {
        merged = false;
        double bestSave = 0.0;
        int bi = -1, bj = -1;
        for (size_t i = 0; i < plan.lanes.size(); i++) {
            for (size_t j = i + 1; j < plan.lanes.size(); j++) {
                if (plan.laneX[i] + gap + plan.laneX[j] <= L + 1e-6) {
                    double save = std::min(plan.laneH[i], plan.laneH[j]) + gap;
                    if (save > bestSave) {
                        bestSave = save;
                        bi = (int)i;
                        bj = (int)j;
                    }
                }
            }
        }
        if (bi >= 0) {
            plan.laneH[bi] = std::max(plan.laneH[bi], plan.laneH[bj]);
            plan.laneX[bi] += gap + plan.laneX[bj];
            plan.lanes[bi].insert(plan.lanes[bi].end(), plan.lanes[bj].begin(), plan.lanes[bj].end());
            plan.laneH.erase(plan.laneH.begin() + bj);
            plan.laneX.erase(plan.laneX.begin() + bj);
            plan.lanes.erase(plan.lanes.begin() + bj);
            merged = true;
        }
    }

    // Mode 2 & Mode 3: shed lowest-fill sparse lanes (area <= 14% of sheet) whenever totH > W!
    if (mode == 2 || mode == 3) {
        double curTotH = 0.0;
        for (double h : plan.laneH) curTotH += h;
        curTotH += std::max(0, (int)plan.lanes.size() - 1) * gap;
        while (curTotH > W + 1e-6 && plan.lanes.size() > 1) {
            int worstLi = -1;
            double worstFill = 1e30;
            for (size_t li = 0; li < plan.lanes.size(); li++) {
                double fillFrac = plan.laneX[li] / std::max(1.0, L);
                double laneArea = 0.0;
                for (const auto& sg : plan.lanes[li]) laneArea += (double)sg.count * units[sg.unitIdx].area;
                if (laneArea <= 0.14 * L * W && fillFrac < worstFill) {
                    worstFill = fillFrac;
                    worstLi = (int)li;
                }
            }
            if (worstLi < 0) break;
            plan.laneH.erase(plan.laneH.begin() + worstLi);
            plan.laneX.erase(plan.laneX.begin() + worstLi);
            plan.lanes.erase(plan.lanes.begin() + worstLi);
            curTotH = 0.0;
            for (double h : plan.laneH) curTotH += h;
            curTotH += std::max(0, (int)plan.lanes.size() - 1) * gap;
        }
    }

    plan.numLanes = (int)plan.lanes.size();
    double sumH = 0.0;
    double endSlackArea = 0.0;
    double pArea = 0.0;
    uint64_t hSig = 1469598103934665603ULL;
    for (int i = 0; i < plan.numLanes; i++) {
        sumH += plan.laneH[i];
        endSlackArea += std::max(0.0, L - plan.laneX[i]) * plan.laneH[i];
        for (const auto& sg : plan.lanes[i]) {
            pArea += (double)sg.count * units[sg.unitIdx].area;
        }
        hSig ^= (uint64_t)std::llround(plan.laneH[i] * 10.0);
        hSig *= 1099511628211ULL;
        hSig ^= (uint64_t)std::llround(plan.laneX[i]);
        hSig *= 1099511628211ULL;
        hSig ^= (uint64_t)plan.lanes[i].size();
        hSig *= 1099511628211ULL;
    }
    plan.totH = sumH + std::max(0, plan.numLanes - 1) * gap;
    plan.freeArea = (W - plan.totH) * L + endSlackArea;
    plan.placedArea = pArea;
    plan.sig = hSig;
    return plan;
}

inline std::vector<int> buildResidualOrder(const InputData& in,
                                           const std::vector<RasterType>& rTypes,
                                           const std::vector<int>& remCounts,
                                           int sortMode) {
    std::vector<int> ord;
    int total = 0;
    for (int c : remCounts) total += c;
    ord.reserve((size_t)total);
    for (size_t t = 0; t < remCounts.size(); t++) {
        for (int k = 0; k < remCounts[t]; k++) ord.push_back((int)t);
    }
    std::vector<double> key(in.pieces.size(), 0.0);
    for (size_t t = 0; t < in.pieces.size(); t++) {
        if (sortMode == 0) {
            key[t] = in.pieces[t].area;
        } else if (sortMode == 1) {
            double maxD = 0.0;
            for (const auto& R : rTypes[t].rots) maxD = std::max(maxD, (double)std::max(R.w, R.h));
            key[t] = maxD * 1000.0 + in.pieces[t].area * 0.001;
        } else {
            double minD = 1e18;
            for (const auto& R : rTypes[t].rots) minD = std::min(minD, (double)std::min(R.w, R.h));
            key[t] = (minD < 1e17 ? minD : 0.0) * 1000.0 + in.pieces[t].area * 0.001;
        }
    }
    std::stable_sort(ord.begin(), ord.end(), [&](int a, int b) {
        return key[a] > key[b];
    });
    return ord;
}

// Dual vertical column strip planner (columns span Y in [0, W], stacked along X in [0, L])
// Uses LanePlan fields symmetrically: laneH = column width Wc (along X), laneX = column used Y (along Y),
// totH = total X span across columns, freeArea = (L - totX) * W + topSlackArea!
inline LanePlan packColsHeuristic(const std::vector<LaneUnit>& units,
                                  const std::vector<int>& unitQtys,
                                  const std::vector<int>& unitOris,
                                  double L, double W, double gap,
                                  int mode) {
    LanePlan plan;
    struct ActiveItem {
        int uIdx;
        int oIdx;
        int qty;
        double w;
        double h;
        double yp;
        double area;
    };
    std::vector<ActiveItem> items;
    for (size_t i = 0; i < units.size(); i++) {
        int q = unitQtys[i];
        int o = unitOris[i];
        if (q <= 0 || o < 0 || !units[i].ori[o].valid) continue;
        const auto& lo = units[i].ori[o];
        items.push_back({(int)i, o, q, lo.w, lo.h, lo.yPitch, units[i].area});
    }
    if (items.empty()) return plan;

    std::sort(items.begin(), items.end(), [](const ActiveItem& a, const ActiveItem& b) {
        if (std::fabs(a.w - b.w) > 0.5) return a.w > b.w;
        return a.area > b.area;
    });

    std::vector<ActiveItem> leftovers;
    if (mode == 1 || mode == 2) {
        for (auto& it : items) {
            int cap = units[it.uIdx].ori[it.oIdx].capPerCol;
            while (it.qty >= cap && cap >= 1) {
                double usedY = it.h + (cap - 1) * it.yp;
                plan.laneH.push_back(it.w);
                plan.laneX.push_back(usedY);
                plan.lanes.push_back({{it.uIdx, it.oIdx, cap}});
                it.qty -= cap;
            }
            if (it.qty > 0) leftovers.push_back(it);
        }
        items = std::move(leftovers);
        std::sort(items.begin(), items.end(), [](const ActiveItem& a, const ActiveItem& b) {
            if (std::fabs(a.w - b.w) > 0.5) return a.w > b.w;
            return a.area > b.area;
        });
    }

    for (const auto& it : items) {
        int rem = it.qty;
        while (rem > 0) {
            int bestCi = -1;
            int bestO = it.oIdx;
            int bestFit = 0;
            double bestCost = 1e30;

            int nOriTry = (mode >= 1) ? 2 : 1;
            for (int ot = 0; ot < nOriTry; ot++) {
                int candO = (ot == 0) ? it.oIdx : (1 - it.oIdx);
                const auto& lo = units[it.uIdx].ori[candO];
                if (!lo.valid) continue;
                for (size_t ci = 0; ci < plan.lanes.size(); ci++) {
                    double Wc = plan.laneH[ci];
                    double curY = plan.laneX[ci];
                    double maxRaise = (mode >= 1 && curY > 0.0) ? ((mode == 3) ? 18.0 : 28.0) : 1e-6;
                    if (lo.w > Wc + maxRaise) continue;
                    double gap0 = (curY > 0.0) ? gap : 0.0;
                    double avail = W - curY - gap0;
                    if (avail < lo.h - 1e-6) continue;
                    int fit = std::min(rem, 1 + (int)std::floor((avail - lo.h + 1e-6) / std::max(1.0, lo.yPitch)));
                    if (fit <= 0) continue;
                    double raise = std::max(0.0, lo.w - Wc);
                    double wd = std::max(0.0, Wc - lo.w);
                    double cost = raise * 6.0 + wd - fit * 0.5;
                    if (cost < bestCost) {
                        bestCost = cost;
                        bestCi = (int)ci;
                        bestO = candO;
                        bestFit = fit;
                    }
                }
            }

            if (bestCi >= 0) {
                const auto& lo = units[it.uIdx].ori[bestO];
                double gap0 = (plan.laneX[bestCi] > 0.0) ? gap : 0.0;
                plan.laneH[bestCi] = std::max(plan.laneH[bestCi], lo.w);
                plan.laneX[bestCi] += gap0 + lo.h + (bestFit - 1) * lo.yPitch;
                plan.lanes[bestCi].push_back({it.uIdx, bestO, bestFit});
                rem -= bestFit;
            } else {
                const auto& lo = units[it.uIdx].ori[it.oIdx];
                int cap = lo.capPerCol;
                if (cap <= 0) return LanePlan{};
                int take = std::min(rem, cap);
                double usedY = lo.h + (take - 1) * lo.yPitch;
                plan.laneH.push_back(lo.w);
                plan.laneX.push_back(usedY);
                plan.lanes.push_back({{it.uIdx, it.oIdx, take}});
                rem -= take;
            }
        }
    }

    // Greedily merge pairs of partial columns whose combined Y <= W (maximizing horizontal width saved!)
    bool merged = true;
    while (merged) {
        merged = false;
        double bestSave = 0.0;
        int bi = -1, bj = -1;
        for (size_t i = 0; i < plan.lanes.size(); i++) {
            for (size_t j = i + 1; j < plan.lanes.size(); j++) {
                if (plan.laneX[i] + gap + plan.laneX[j] <= W + 1e-6) {
                    double save = std::min(plan.laneH[i], plan.laneH[j]) + gap;
                    if (save > bestSave) {
                        bestSave = save;
                        bi = (int)i;
                        bj = (int)j;
                    }
                }
            }
        }
        if (bi >= 0) {
            plan.laneH[bi] = std::max(plan.laneH[bi], plan.laneH[bj]);
            plan.laneX[bi] += gap + plan.laneX[bj];
            plan.lanes[bi].insert(plan.lanes[bi].end(), plan.lanes[bj].begin(), plan.lanes[bj].end());
            plan.laneH.erase(plan.laneH.begin() + bj);
            plan.laneX.erase(plan.laneX.begin() + bj);
            plan.lanes.erase(plan.lanes.begin() + bj);
            merged = true;
        }
    }

    // Mode 2 & Mode 3: shed lowest-fill sparse columns (area <= 14% of sheet) whenever totX > L
    if (mode == 2 || mode == 3) {
        double curTotX = 0.0;
        for (double w : plan.laneH) curTotX += w;
        curTotX += std::max(0, (int)plan.lanes.size() - 1) * gap;
        while (curTotX > L + 1e-6 && plan.lanes.size() > 1) {
            int worstCi = -1;
            double worstFill = 1e30;
            for (size_t ci = 0; ci < plan.lanes.size(); ci++) {
                double fillFrac = plan.laneX[ci] / std::max(1.0, W);
                double colArea = 0.0;
                for (const auto& sg : plan.lanes[ci]) colArea += (double)sg.count * units[sg.unitIdx].area;
                if (colArea <= 0.14 * L * W && fillFrac < worstFill) {
                    worstFill = fillFrac;
                    worstCi = (int)ci;
                }
            }
            if (worstCi < 0) break;
            plan.laneH.erase(plan.laneH.begin() + worstCi);
            plan.laneX.erase(plan.laneX.begin() + worstCi);
            plan.lanes.erase(plan.lanes.begin() + worstCi);
            curTotX = 0.0;
            for (double w : plan.laneH) curTotX += w;
            curTotX += std::max(0, (int)plan.lanes.size() - 1) * gap;
        }
    }

    plan.numLanes = (int)plan.lanes.size();
    double sumX = 0.0;
    double topSlackArea = 0.0;
    double pArea = 0.0;
    uint64_t hSig = 1469598103934665603ULL;
    for (int i = 0; i < plan.numLanes; i++) {
        sumX += plan.laneH[i];
        topSlackArea += std::max(0.0, W - plan.laneX[i]) * plan.laneH[i];
        for (const auto& sg : plan.lanes[i]) {
            pArea += (double)sg.count * units[sg.unitIdx].area;
        }
        hSig ^= (uint64_t)std::llround(plan.laneH[i] * 10.0);
        hSig *= 1099511628211ULL;
        hSig ^= (uint64_t)std::llround(plan.laneX[i]);
        hSig *= 1099511628211ULL;
        hSig ^= (uint64_t)plan.lanes[i].size();
        hSig *= 1099511628211ULL;
    }
    plan.totH = sumX + std::max(0, plan.numLanes - 1) * gap;
    plan.freeArea = (L - plan.totH) * W + topSlackArea;
    plan.placedArea = pArea;
    plan.sig = hSig;
    return plan;
}

// V8A: Continuous vector compaction rescue + Lift-and-Reinsert Tail right inside Engine D / Engine E!
// Turns 0.5%..4.5% extended-sheet raster near-misses (e.g. 6050..6150 mm) directly into valid [0, L] solutions.
template <typename NowFn>
inline bool rescueNearMissInPlace(const InputData& in,
                                  const std::vector<RasterType>& fineRTypes,
                                  const std::vector<const MacroPiece*>& resPlan1,
                                  double fineRes, int fineRealNX,
                                  int target,
                                  std::vector<PlacedPiece>& nm,
                                  double rawMx,
                                  Sheet& baseSheet,
                                  Sheet& trialSheet,
                                  std::vector<std::vector<std::pair<int, int>>>& residualFr,
                                  const std::vector<BLFConfig>& blfCfgs,
                                  double deadlineSec,
                                  NowFn&& nowFn,
                                  double& outCompMaxX,
                                  VerifyResult& outVR) {
    outCompMaxX = rawMx;
    if (nm.empty() || nowFn() >= deadlineSec) return false;
    assignSequentialSetIds(in, nm, 0);

    // 1. Continuous exact vector compaction on extended [0, max(L, rawMx+5)]
    double cDl = std::min(deadlineSec, nowFn() + 0.16);
    compactLayout(in, nm, 1.0001, cDl, nowFn, std::max(in.L, rawMx + 5.0), 2);
    double compMaxX = 0.0;
    for (const auto& pp : nm) if (pp.bbox.x1 > compMaxX) compMaxX = pp.bbox.x1;
    outCompMaxX = compMaxX;

    if (compMaxX <= in.L + 1e-6) {
        VerifyResult vr = verifySolution(in, nm, 1.0 - 1e-7);
        if (vr.valid && vr.nSets == target) {
            outVR = vr;
            return true;
        }
    }

    // 2. Two-depth Lift-and-Reinsert Tail on tight <= 5.5% post-compaction overflow!
    if (compMaxX > in.L + 1e-6 && compMaxX <= in.L * 1.055 && nowFn() < deadlineSec) {
        int M = (int)nm.size();
        std::vector<int> byRight(M);
        std::iota(byRight.begin(), byRight.end(), 0);
        std::sort(byRight.begin(), byRight.end(), [&](int a, int b) {
            return nm[a].bbox.x1 > nm[b].bbox.x1;
        });
        int overCnt = 0;
        for (int idx : byRight) {
            if (nm[idx].bbox.x1 > in.L - 1e-6) overCnt++;
            else break;
        }
        int depths[2] = {
            std::min(M, std::max(overCnt + 6, std::min(32, overCnt + M / 10))),
            std::min(M, std::max(overCnt + 14, std::min(56, overCnt + M / 5)))
        };
        int nDepths = (depths[1] > depths[0] + 3) ? 2 : 1;
        for (int di = 0; di < nDepths && nowFn() < deadlineSec; di++) {
            int liftCnt = depths[di];
            if (overCnt <= 0 || liftCnt <= 0 || liftCnt * 2 > M) continue;
            std::vector<uint8_t> isLifted((size_t)M, 0);
            std::vector<int> remCnt(in.pieces.size(), 0);
            for (int k = 0; k < liftCnt; k++) {
                isLifted[byRight[k]] = 1;
                remCnt[nm[byRight[k]].type]++;
            }
            std::vector<PlacedPiece> kept;
            kept.reserve((size_t)(M - liftCnt));
            for (int i = 0; i < M; i++) if (!isLifted[i]) kept.push_back(nm[i]);

            baseSheet.reset();
            for (const auto& pp : kept) {
                baseSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, fineRes, 0.5003);
            }
            baseSheet.rebuildFuFromOcc();

            // 2a. Try Composite-BLF if lifted pieces can still form Plan 1 pairs
            if (!resPlan1.empty() && nowFn() < deadlineSec) {
                std::vector<CompositeOrderItem> cItems;
                std::vector<int> remLeft = remCnt;
                int pUsed = 0;
                for (size_t mi = 0; mi < resPlan1.size(); mi++) {
                    const MacroPiece* mp = resPlan1[mi];
                    int t0 = mp->members[0].type;
                    int needPer = mp->typeCounts[t0];
                    if (needPer <= 0) continue;
                    int cnt = remLeft[t0] / needPer;
                    for (int k = 0; k < cnt; k++) { cItems.push_back({true, (int)mi, mp->totalArea}); pUsed++; }
                    remLeft[t0] -= cnt * needPer;
                }
                if (pUsed > 0) {
                    for (size_t t = 0; t < in.pieces.size(); t++) {
                        for (int k = 0; k < remLeft[t]; k++) cItems.push_back({false, (int)t, in.pieces[t].area});
                    }
                    std::stable_sort(cItems.begin(), cItems.end(),
                                     [](const CompositeOrderItem& a, const CompositeOrderItem& b) { return a.area > b.area; });
                    for (int ym : {0, 1, 2}) {
                        if (nowFn() >= deadlineSec) break;
                        trialSheet.occ = baseSheet.occ;
                        trialSheet.fu = baseSheet.fu;
                        trialSheet.maxFree = baseSheet.maxFree;
                        trialSheet.highestOcc = baseSheet.highestOcc;
                        trialSheet.maxUsedX = baseSheet.maxUsedX;
                        trialSheet.maxDirtyX = baseSheet.maxDirtyX;
                        std::vector<PlacedPiece> extraVec;
                        BLFResult er = runCompositeOrderBLFPrepared(
                            in, fineRTypes, resPlan1, trialSheet, cItems,
                            1, 2.0, 1, true, fineRealNX, fineRes, extraVec, deadlineSec, nowFn,
                            nullptr, nullptr, ym);
                        if (!er.timedOut && er.allPlaced) {
                            std::vector<PlacedPiece> cand = kept;
                            cand.insert(cand.end(), extraVec.begin(), extraVec.end());
                            assignSequentialSetIds(in, cand, 0);
                            double dl2 = std::min(deadlineSec, nowFn() + 0.14);
                            compactLayout(in, cand, 1.0001, dl2, nowFn, in.L, 2);
                            VerifyResult vr = verifySolution(in, cand, 1.0 - 1e-7);
                            if (vr.valid && vr.nSets == target) {
                                nm = std::move(cand);
                                outCompMaxX = vr.maxX;
                                outVR = vr;
                                return true;
                            }
                        }
                    }
                }
            }

            // 2b. Try 3 fast singleton Fine-BLF configs to tuck lifted tail pieces into compacted pockets
            for (int ci = 0; ci < std::min<int>(3, (int)blfCfgs.size()) && nowFn() < deadlineSec; ci++) {
                trialSheet.occ = baseSheet.occ;
                trialSheet.fu = baseSheet.fu;
                trialSheet.maxFree = baseSheet.maxFree;
                trialSheet.highestOcc = baseSheet.highestOcc;
                trialSheet.maxUsedX = baseSheet.maxUsedX;
                trialSheet.maxDirtyX = baseSheet.maxDirtyX;
                auto ord = buildResidualOrder(in, fineRTypes, remCnt, ci % 2);
                std::vector<Placed> extraPlaced;
                BLFResult er = runBLFPreparedEx(in, fineRTypes, trialSheet, residualFr,
                                                ord, blfCfgs[ci], true, fineRealNX,
                                                extraPlaced, deadlineSec, nowFn);
                if (er.timedOut) break;
                if (er.allPlaced) {
                    auto extraVec = toPlacedPieces(in, fineRTypes, fineRes, extraPlaced, 0);
                    std::vector<PlacedPiece> cand = kept;
                    cand.insert(cand.end(), extraVec.begin(), extraVec.end());
                    assignSequentialSetIds(in, cand, 0);
                    double dl2 = std::min(deadlineSec, nowFn() + 0.14);
                    compactLayout(in, cand, 1.0001, dl2, nowFn, in.L, 2);
                    VerifyResult vr = verifySolution(in, cand, 1.0 - 1e-7);
                    if (vr.valid && vr.nSets == target) {
                        nm = std::move(cand);
                        outCompMaxX = vr.maxX;
                        outVR = vr;
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

}  // namespace lane_detail

struct LaneStripResult {
    int nSets = 0;
    double maxX = 1e30;
    std::vector<PlacedPiece> layout;
    // Also export best tight near-miss (if target+1 only overflowed slightly) for GLS Separator!
    int nearTarget = 0;
    double nearMaxX = 1e30;
    std::vector<PlacedPiece> nearLayout;
};

// ============================================================================
// Engine D: Interlocking Horizontal Multi-Lane Strip Packer
// Packs same-type pairs & large pieces into exact X-interlocking horizontal
// lanes spanning [0, L], vertically interlocks adjacent lanes (with 180° flip
// & brick-wall alignment), compacts in continuous vector space, and fills all
// residual small pieces/pockets via fast fine-grid BLF!
// ============================================================================
template <typename NowFn>
inline LaneStripResult solveMultiLaneStrip(const InputData& in,
                                           const std::vector<RasterType>& fineRTypes,
                                           const MacroLibrary& fineMacros,
                                           double fineRes,
                                           int fineRealNX, int fineExtNX, int fineNY,
                                           int startN, int ub,
                                           double deadlineSec,
                                           NowFn&& nowFn,
                                           int numThreads = 1) {
    LaneStripResult res;
    if (ub < 2 || startN >= ub || in.pieces.empty() || nowFn() >= deadlineSec) return res;
    // Skip on massive tiny-tile sheets (ub > 140) where periodic tiling & Phase 1A dominate
    if (ub > 140) return res;
    if ((uint64_t)fineExtNX * (uint64_t)fineNY > 14000000ULL) return res;

    constexpr double LANE_GAP = 1.00025;
    int numTypes = (int)in.pieces.size();

    // 1. Collect Plan 1 best single-type macro per piece type (180° pair or 0° spoon pair/k-stack)
    std::vector<const MacroPiece*> bestMacro(numTypes, nullptr);
    std::vector<double> bestMacroSave(numTypes, -1.0);
    for (const auto& m : fineMacros.pairMacros) {
        if (m.members.size() < 2 || m.isLattice4) continue;
        int t0 = m.members[0].type;
        bool sameType = true;
        for (size_t i = 1; i < m.members.size(); i++) {
            if (m.members[i].type != t0) { sameType = false; break; }
        }
        if (!sameType) continue;
        double perPieceSaved = m.areaSaved / (double)m.members.size();
        if (perPieceSaved > bestMacroSave[t0]) {
            bestMacroSave[t0] = perPieceSaved;
            bestMacro[t0] = &m;
        }
    }

    // 2. Build LaneUnit catalog with exact horizontal interlocking pitch in both 0° and 90° orientations
    std::vector<lane_detail::LaneUnit> units;
    for (int t = 0; t < numTypes && nowFn() < deadlineSec; t++) {
        double share = (in.setArea > 1e-9) ? (in.pieces[t].area * in.pieces[t].quantity / in.setArea) : 0.0;
        if (share < 0.012 && !bestMacro[t]) continue;

        lane_detail::LaneUnit u;
        u.type = t;
        std::vector<MacroMember> mems;
        double basePhi = 0.0;
        if (bestMacro[t]) {
            mems = bestMacro[t]->members;
            u.membersPerUnit = (int)mems.size();
            u.area = bestMacro[t]->totalArea;
            std::vector<P> pts;
            for (const auto& mm : mems) {
                PlacedPiece pp;
                pp.type = mm.type;
                pp.setPose(in.pieces[mm.type], mm.relX, mm.relY, mm.relTheta);
                appendPieceBoundarySample(in.pieces[mm.type], pp, pts);
            }
            basePhi = computeCanonicalMBR(pts).angle;
        } else {
            mems = {{t, 0.0, 0.0, 0.0}};
            u.membersPerUnit = 1;
            u.area = in.pieces[t].area;
            basePhi = in.pieces[t].isCircle ? 0.0 : computeCanonicalMBR(in.pieces[t].hull).angle;
        }

        auto oA = lane_detail::buildLaneOri(in, mems, basePhi, LANE_GAP);
        auto oB = lane_detail::buildLaneOri(in, mems, basePhi + M_PI * 0.5, LANE_GAP);
        // Ensure ori[0] is the shorter-height (landscape) orientation whenever both fit!
        if (oA.valid && oB.valid) {
            if (oA.h <= oB.h) { u.ori[0] = std::move(oA); u.ori[1] = std::move(oB); }
            else { u.ori[0] = std::move(oB); u.ori[1] = std::move(oA); }
        } else if (oA.valid) {
            u.ori[0] = std::move(oA);
        } else if (oB.valid) {
            u.ori[0] = std::move(oB);
        } else {
            continue;
        }
        units.push_back(std::move(u));
    }
    if (units.empty() || nowFn() >= deadlineSec) return res;

    // Sort units by total per-set area share descending
    std::sort(units.begin(), units.end(), [&](const lane_detail::LaneUnit& a, const lane_detail::LaneUnit& b) {
        return in.pieces[a.type].area * in.pieces[a.type].quantity >
               in.pieces[b.type].area * in.pieces[b.type].quantity;
    });

    // 4 fast residual fine-BLF configs covering bottom/top/alternating & area/dim sorts
    const double resCfgs[4][4] = {
        {1, 2.0, 0, 0},  // crit=1 lam=2.0 yMode=0 sortMode=0
        {1, 2.0, 2, 0},  // alternating bottom/top
        {0, 1.0, 0, 0},  // min-X
        {1, 0.5, 1, 1},  // top-left, max-dim sort
    };
    std::vector<BLFConfig> blfCfgs(4);
    for (int ci = 0; ci < 4; ci++) {
        blfCfgs[ci] = makeBLFCfg(fineRTypes, (int)resCfgs[ci][0], 0);
        blfCfgs[ci].lam = resCfgs[ci][1];
        blfCfgs[ci].yMode = (int)resCfgs[ci][2];
    }

    std::mt19937 laneRng(271828u);

    // Collect Plan 1 macros vector for Residual Composite-BLF Fill (keeps shed pairs mated!)
    std::vector<const MacroPiece*> resPlan1;
    for (int t = 0; t < numTypes; t++) {
        if (bestMacro[t]) resPlan1.push_back(bestMacro[t]);
    }
    std::sort(resPlan1.begin(), resPlan1.end(),
              [](const MacroPiece* a, const MacroPiece* b) { return a->areaSaved > b->areaSaved; });

    // Try target = startN + 1 (and climb to target + 1 if we crack it!)
    for (int target = std::max(1, startN + 1); target <= ub && nowFn() < deadlineSec; target++) {
        // Sweep 4 area cutoffs & build TWO complementary pools:
        //  1) poolFree: maximum open freeArea (cleanest low-totH skeletons + sparse-lane shedding)
        //  2) poolNet:  maximum netSlack = freeArea - 1.38*remArea (tight full-skeleton plans)
        // Interleave both pools and evaluate across up to `numThreads` threads in parallel!
        static const double kCutoffs[4] = {0.015, 0.045, 0.095, 0.145};
        double targetTotalArea = (double)target * in.setArea;

        auto betterFree = [&](const lane_detail::LanePlan& a, const lane_detail::LanePlan& b) {
            bool aFit = (a.totH <= in.W + 1e-6);
            bool bFit = (b.totH <= in.W + 1e-6);
            if (aFit != bFit) return aFit;
            if (aFit) return a.freeArea > b.freeArea;
            return a.totH < b.totH;
        };
        auto betterNet = [&](const lane_detail::LanePlan& a, const lane_detail::LanePlan& b) {
            bool aFit = (a.totH <= in.W + 1e-6);
            bool bFit = (b.totH <= in.W + 1e-6);
            if (aFit != bFit) return aFit;
            if (aFit) return a.netSlack > b.netSlack;
            return a.totH < b.totH;
        };

        std::vector<lane_detail::LanePlan> poolFree, poolNet;
        poolFree.reserve(14);
        poolNet.reserve(14);

        for (double cutFrac : kCutoffs) {
            if (nowFn() >= deadlineSec) break;
            std::vector<int> activeIdx;
            std::vector<int> unitQtys(units.size(), 0);
            for (size_t ui = 0; ui < units.size(); ui++) {
                int t = units[ui].type;
                double share = (in.setArea > 1e-9) ? (in.pieces[t].area * in.pieces[t].quantity / in.setArea) : 0.0;
                if (share < cutFrac) continue;
                int totQ = target * in.pieces[t].quantity;
                int nUnits = totQ / units[ui].membersPerUnit;
                if (nUnits > 0) {
                    unitQtys[ui] = nUnits;
                    activeIdx.push_back((int)ui);
                }
            }
            if (activeIdx.empty()) continue;

            std::vector<int> flexIdx;
            for (int ui : activeIdx) {
                if (units[ui].ori[1].valid) flexIdx.push_back(ui);
            }
            int nFlex = (int)flexIdx.size();
            int nMasks = (nFlex <= 6) ? (1 << nFlex) : 72;

            for (int mi = 0; mi < nMasks; mi++) {
                std::vector<int> unitOris(units.size(), 0);
                if (nFlex <= 6) {
                    for (int bi = 0; bi < nFlex; bi++) {
                        unitOris[flexIdx[bi]] = (mi >> bi) & 1;
                    }
                } else {
                    if (mi == 0) {
                        // all landscape (ori = 0)
                    } else if (mi <= nFlex) {
                        unitOris[flexIdx[mi - 1]] = 1;
                    } else {
                        for (int bi = 0; bi < nFlex; bi++) {
                            unitOris[flexIdx[bi]] = ((laneRng() % 100) < 32) ? 1 : 0;
                        }
                    }
                }

                for (int hMode = 0; hMode < 4; hMode++) {
                    auto lp = lane_detail::packLanesHeuristic(
                        units, unitQtys, unitOris, in.L, in.W, LANE_GAP, hMode);
                    if (lp.numLanes == 0 || lp.totH > in.W * 1.11) continue;
                    double remA = std::max(0.0, targetTotalArea - lp.placedArea);
                    lp.netSlack = lp.freeArea - 1.38 * remA;

                    auto insertPool = [&](std::vector<lane_detail::LanePlan>& pool, auto&& cmp) {
                        for (const auto& ex : pool) {
                            if (ex.sig == lp.sig && std::fabs(ex.totH - lp.totH) < 0.2) return;
                        }
                        if (pool.size() < 16 || cmp(lp, pool.back())) {
                            pool.push_back(lp);
                            std::sort(pool.begin(), pool.end(), cmp);
                            if (pool.size() > 16) pool.pop_back();
                        }
                    };
                    insertPool(poolFree, betterFree);
                    insertPool(poolNet, betterNet);
                }
            }
        }

        // Interleave poolFree & poolNet (deduplicated) so Wave 1 hits BOTH V7.1 winners & tight skeletons!
        std::vector<lane_detail::LanePlan> topPlans;
        topPlans.reserve(32);
        auto addUnique = [&](const lane_detail::LanePlan& cand) {
            for (const auto& ex : topPlans) {
                if (ex.sig == cand.sig && std::fabs(ex.totH - cand.totH) < 0.2) return;
            }
            topPlans.push_back(cand);
        };
        size_t maxP = std::max(poolFree.size(), poolNet.size());
        for (size_t i = 0; i < maxP && topPlans.size() < 32; i++) {
            if (i < poolFree.size()) addUnique(poolFree[i]);
            if (i < poolNet.size() && topPlans.size() < 32) addUnique(poolNet[i]);
        }
        if (topPlans.empty()) break;

        std::atomic<bool> foundTarget{false};
        std::atomic<size_t> nextPlan{0};
        std::mutex resMtx;

        auto evalWorker = [&]() {
            Sheet baseSheet, trialSheet, extSheet;
            baseSheet.init(fineRealNX, fineNY);
            trialSheet.init(fineRealNX, fineNY);
            std::vector<std::vector<std::pair<int, int>>> residualFr;
            std::vector<int> neigh;

            while (!foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec) {
                size_t pi = nextPlan.fetch_add(1, std::memory_order_relaxed);
                if (pi >= topPlans.size()) break;
                const auto& lp = topPlans[pi];

                // Step A: Build each horizontal lane geometrically with exact X-interlock
                std::vector<std::vector<PlacedPiece>> geomLanes;
                std::vector<double> geomLaneMaxX;
                geomLanes.reserve((size_t)lp.numLanes);
                geomLaneMaxX.reserve((size_t)lp.numLanes);

                for (int li = 0; li < lp.numLanes && !foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec; li++) {
                    std::vector<PlacedPiece> lanePcs;
                    double curMaxX = 0.0;
                    for (const auto& seg : lp.lanes[li]) {
                        const auto& lo = units[seg.unitIdx].ori[seg.oriIdx];
                        if (!lo.valid || seg.count <= 0) continue;

                        double segStartX = 0.0;
                        if (!lanePcs.empty()) {
                            segStartX = findMinInterlockShift(in, lanePcs, lo.proto, LANE_GAP);
                        }
                        for (int ci = 0; ci < seg.count; ci++) {
                            double sx = segStartX + ci * lo.xPitch;
                            if (sx + lo.w > in.L + 1e-6) break;
                            for (const auto& p : lo.proto) {
                                PlacedPiece q = p;
                                q.translateBy(sx, 0.0);
                                q.rebuildFromPose(in.pieces[q.type]);
                                if (q.bbox.x1 > curMaxX) curMaxX = q.bbox.x1;
                                lanePcs.push_back(std::move(q));
                            }
                        }
                    }
                    if (!lanePcs.empty()) {
                        geomLanes.push_back(std::move(lanePcs));
                        geomLaneMaxX.push_back(curMaxX);
                    }
                }
                if (geomLanes.empty() || foundTarget.load(std::memory_order_acquire)) continue;

                // Step B: Stack lanes vertically (2 fast orders: full-lanes-first + original)
                std::vector<std::vector<int>> orders;
                {
                    std::vector<int> oFull(geomLanes.size());
                    std::iota(oFull.begin(), oFull.end(), 0);
                    std::stable_sort(oFull.begin(), oFull.end(), [&](int a, int b) {
                        return geomLaneMaxX[a] > geomLaneMaxX[b] + 25.0;
                    });
                    orders.push_back(oFull);

                    std::vector<int> o0(geomLanes.size());
                    std::iota(o0.begin(), o0.end(), 0);
                    if (o0 != oFull) orders.push_back(o0);
                }

                std::vector<PlacedPiece> bestSkel;
                double bestSkelY = 1e30;

                for (const auto& ordL : orders) {
                    if (foundTarget.load(std::memory_order_acquire) || nowFn() >= deadlineSec) break;
                    std::vector<PlacedPiece> placed;
                    double maxY = 0.0;
                    bool okY = true;

                    for (size_t pos = 0; pos < ordL.size(); pos++) {
                        int li = ordL[pos];
                        const auto& L0 = geomLanes[li];
                        if (pos == 0) {
                            for (const auto& p : L0) {
                                if (p.bbox.y1 > maxY) maxY = p.bbox.y1;
                                placed.push_back(p);
                            }
                            if (maxY > in.W + 1e-6) { okY = false; break; }
                            continue;
                        }

                        SpatialGrid gridP;
                        gridP.build(placed, in.L, std::max(in.W, maxY + 10.0));
                        double slackX = std::max(0.0, in.L - geomLaneMaxX[li]);

                        std::vector<PlacedPiece> L180 = lane_detail::rotateLane180(in, L0);
                        double bestShiftX = 0.0, bestShiftY = 1e30, bestCandMaxY = 1e30;
                        bool bestUse180 = false;

                        double shiftCands[3] = {0.0, slackX, 0.5 * slackX};
                        int nShifts = (slackX >= 25.0) ? 3 : ((slackX >= 4.0) ? 2 : 1);

                        for (int f = 0; f < 2; f++) {
                            const auto& Lc = (f == 0) ? L0 : L180;
                            double lh = 0.0;
                            for (const auto& p : Lc) if (p.bbox.y1 > lh) lh = p.bbox.y1;
                            for (int si = 0; si < nShifts; si++) {
                                double sx = shiftCands[si];
                                double dy = lane_detail::findMinInterlockShiftY(
                                    in, placed, gridP, maxY, Lc, sx, LANE_GAP, neigh);
                                double candMaxY = std::max(maxY, dy + lh);
                                if (candMaxY < bestCandMaxY - 1e-4) {
                                    bestCandMaxY = candMaxY;
                                    bestShiftX = sx;
                                    bestShiftY = dy;
                                    bestUse180 = (f == 1);
                                }
                            }
                        }

                        if (bestCandMaxY > in.W + 1e-6) { okY = false; break; }
                        const auto& Lwin = bestUse180 ? L180 : L0;
                        for (const auto& p : Lwin) {
                            PlacedPiece q = p;
                            q.translateBy(bestShiftX, bestShiftY);
                            q.rebuildFromPose(in.pieces[q.type]);
                            if (q.bbox.y1 > maxY) maxY = q.bbox.y1;
                            placed.push_back(std::move(q));
                        }
                    }

                    if (okY && maxY <= in.W + 1e-6 && maxY < bestSkelY) {
                        bestSkelY = maxY;
                        bestSkel = std::move(placed);
                    }
                }

                if (bestSkel.empty() || foundTarget.load(std::memory_order_acquire)) continue;

                // Step C: Compact lane skeleton cleanly in continuous vector space
                {
                    double compDl = std::min(deadlineSec, nowFn() + 0.07);
                    compactLayout(in, bestSkel, 1.00015, compDl, nowFn, in.L, 1);
                }

                std::vector<int> placedCnt(numTypes, 0);
                for (const auto& p : bestSkel) placedCnt[p.type]++;
                std::vector<int> remCnt(numTypes, 0);
                int totalRem = 0;
                double remArea = 0.0;
                bool overPlaced = false;
                for (int t = 0; t < numTypes; t++) {
                    int need = target * in.pieces[t].quantity;
                    if (placedCnt[t] > need) { overPlaced = true; break; }
                    remCnt[t] = need - placedCnt[t];
                    totalRem += remCnt[t];
                    remArea += (double)remCnt[t] * in.pieces[t].area;
                }
                if (overPlaced) continue;

                auto commitCand = [&](std::vector<PlacedPiece>&& cand) -> bool {
                    assignSequentialSetIds(in, cand, 0);
                    double compDl = std::min(deadlineSec, nowFn() + 0.14);
                    compactLayout(in, cand, 1.0001, compDl, nowFn, in.L, 2);
                    VerifyResult vr = verifySolution(in, cand, 1.0 - 1e-7);
                    if (vr.valid && vr.nSets == target) {
                        std::lock_guard<std::mutex> lk(resMtx);
                        if (target > res.nSets || (target == res.nSets && vr.maxX < res.maxX)) {
                            res.nSets = target;
                            res.maxX = vr.maxX;
                            res.layout = std::move(cand);
                        }
                        foundTarget.store(true, std::memory_order_release);
                        return true;
                    }
                    return false;
                };

                // Case 1: All pieces of all `target` sets are already inside the lanes!
                if (totalRem == 0) {
                    if (commitCand(std::move(bestSkel))) break;
                    continue;
                }

                // Case 2: Fill residual pieces via Composite-BLF (keeps shed pairs mated!) + raw Fine-BLF
                baseSheet.reset();
                for (const auto& pp : bestSkel) {
                    baseSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, fineRes, 0.5003);
                }
                baseSheet.rebuildFuFromOcc();

                std::vector<CompositeOrderItem> compItems;
                int pairsUsed = 0;
                if (!resPlan1.empty()) {
                    std::vector<int> remLeft = remCnt;
                    for (size_t mi = 0; mi < resPlan1.size(); mi++) {
                        const MacroPiece* mp = resPlan1[mi];
                        int t0 = mp->members[0].type;
                        int needPer = mp->typeCounts[t0];
                        if (needPer <= 0) continue;
                        int cnt = remLeft[t0] / needPer;
                        for (int k = 0; k < cnt; k++) {
                            compItems.push_back({true, (int)mi, mp->totalArea});
                            pairsUsed++;
                        }
                        remLeft[t0] -= cnt * needPer;
                    }
                    if (pairsUsed > 0) {
                        for (int t = 0; t < numTypes; t++) {
                            for (int k = 0; k < remLeft[t]; k++) {
                                compItems.push_back({false, t, in.pieces[t].area});
                            }
                        }
                        std::stable_sort(compItems.begin(), compItems.end(),
                                         [](const CompositeOrderItem& a, const CompositeOrderItem& b) {
                                             return a.area > b.area;
                                         });
                    }
                }

                bool localSolved = false;
                if (pairsUsed > 0) {
                    const double compResCfgs[3][3] = {{1, 2.0, 0}, {1, 2.0, 1}, {1, 2.0, 2}};
                    for (int ci = 0; ci < 3 && !foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec; ci++) {
                        trialSheet.occ = baseSheet.occ;
                        trialSheet.fu = baseSheet.fu;
                        trialSheet.maxFree = baseSheet.maxFree;
                        trialSheet.highestOcc = baseSheet.highestOcc;
                        trialSheet.maxUsedX = baseSheet.maxUsedX;
                        trialSheet.maxDirtyX = baseSheet.maxDirtyX;
                        std::vector<PlacedPiece> extraVec;
                        BLFResult er = runCompositeOrderBLFPrepared(
                            in, fineRTypes, resPlan1, trialSheet, compItems,
                            (int)compResCfgs[ci][0], compResCfgs[ci][1], 1, true,
                            fineRealNX, fineRes, extraVec, deadlineSec, nowFn,
                            nullptr, nullptr, (int)compResCfgs[ci][2]);
                        if (er.timedOut) break;
                        if (er.allPlaced) {
                            std::vector<PlacedPiece> cand = bestSkel;
                            cand.insert(cand.end(), extraVec.begin(), extraVec.end());
                            if (commitCand(std::move(cand))) { localSolved = true; break; }
                        }
                    }
                }

                for (int ci = 0; ci < 4 && !localSolved && !foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec; ci++) {
                    trialSheet.occ = baseSheet.occ;
                    trialSheet.fu = baseSheet.fu;
                    trialSheet.maxFree = baseSheet.maxFree;
                    trialSheet.highestOcc = baseSheet.highestOcc;
                    trialSheet.maxUsedX = baseSheet.maxUsedX;
                    trialSheet.maxDirtyX = baseSheet.maxDirtyX;

                    auto ord = lane_detail::buildResidualOrder(in, fineRTypes, remCnt, (int)resCfgs[ci][3]);
                    std::vector<Placed> extraPlaced;
                    BLFResult er = runBLFPreparedEx(in, fineRTypes, trialSheet, residualFr,
                                                    ord, blfCfgs[ci], true, fineRealNX,
                                                    extraPlaced, deadlineSec, nowFn);
                    if (er.timedOut) break;
                    if (er.allPlaced) {
                        auto extraVec = toPlacedPieces(in, fineRTypes, fineRes, extraPlaced, 0);
                        std::vector<PlacedPiece> cand = bestSkel;
                        cand.insert(cand.end(), extraVec.begin(), extraVec.end());
                        if (commitCand(std::move(cand))) { localSolved = true; break; }
                    }
                }

                // Case 3 (V8A): Extended-sheet near-miss -> immediate Continuous Compaction + Lift-and-Reinsert Rescue!
                if (!localSolved && !foundTarget.load(std::memory_order_acquire) &&
                    remArea <= 0.28 * in.L * in.W && nowFn() < deadlineSec) {
                    if (extSheet.NX != fineExtNX || extSheet.NY != fineNY) {
                        extSheet.init(fineExtNX, fineNY);
                    } else {
                        extSheet.reset();
                    }
                    for (const auto& pp : bestSkel) {
                        extSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, fineRes, 0.5003);
                    }
                    extSheet.rebuildFuFromOcc();

                    auto handleNearMiss = [&](std::vector<PlacedPiece>&& nm, double rawMx) -> bool {
                        double compMx = rawMx;
                        VerifyResult vr;
                        if (rawMx <= in.L * 1.090 &&
                            lane_detail::rescueNearMissInPlace(
                                in, fineRTypes, resPlan1, fineRes, fineRealNX, target,
                                nm, rawMx, baseSheet, trialSheet, residualFr, blfCfgs,
                                deadlineSec, nowFn, compMx, vr)) {
                            std::lock_guard<std::mutex> lk(resMtx);
                            if (target > res.nSets || (target == res.nSets && vr.maxX < res.maxX)) {
                                res.nSets = target;
                                res.maxX = vr.maxX;
                                res.layout = std::move(nm);
                            }
                            foundTarget.store(true, std::memory_order_release);
                            return true;
                        }
                        if (compMx <= in.L * 1.095) {
                            assignSequentialSetIds(in, nm, 0);
                            std::lock_guard<std::mutex> lk(resMtx);
                            if (target > res.nearTarget || compMx < res.nearMaxX - 1.0) {
                                res.nearTarget = target;
                                res.nearMaxX = compMx;
                                res.nearLayout = std::move(nm);
                            }
                        }
                        return false;
                    };

                    bool gotNm = false;
                    if (pairsUsed > 0) {
                        std::vector<PlacedPiece> extraVec;
                        BLFResult er = runCompositeOrderBLFPrepared(
                            in, fineRTypes, resPlan1, extSheet, compItems,
                            1, 2.0, 1, false, fineExtNX, fineRes, extraVec, deadlineSec, nowFn,
                            nullptr, nullptr, 1);
                        if (er.allPlaced && er.maxUsedX >= 0) {
                            double mx = (er.maxUsedX + 1) * fineRes - 0.5;
                            if (mx <= in.L * 1.095) {
                                std::vector<PlacedPiece> nm = bestSkel;
                                nm.insert(nm.end(), extraVec.begin(), extraVec.end());
                                if (handleNearMiss(std::move(nm), mx)) { localSolved = true; }
                                gotNm = true;
                            }
                        }
                    }
                    if (!gotNm && !localSolved && !foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec) {
                        extSheet.reset();
                        for (const auto& pp : bestSkel) {
                            extSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, fineRes, 0.5003);
                        }
                        extSheet.rebuildFuFromOcc();
                        auto ord = lane_detail::buildResidualOrder(in, fineRTypes, remCnt, 0);
                        std::vector<Placed> extraPlaced;
                        BLFResult er = runBLFPreparedEx(in, fineRTypes, extSheet, residualFr,
                                                        ord, blfCfgs[0], false, fineExtNX,
                                                        extraPlaced, deadlineSec, nowFn);
                        if (er.allPlaced && er.maxUsedX >= 0) {
                            double mx = (er.maxUsedX + 1) * fineRes - 0.5;
                            if (mx <= in.L * 1.095) {
                                auto extraVec = toPlacedPieces(in, fineRTypes, fineRes, extraPlaced, 0);
                                std::vector<PlacedPiece> nm = bestSkel;
                                nm.insert(nm.end(), extraVec.begin(), extraVec.end());
                                handleNearMiss(std::move(nm), mx);
                            }
                        }
                    }
                }
            }
        };

        int nW = std::max(1, std::min<int>(numThreads, std::min<int>(8, (int)topPlans.size())));
        if (nW <= 1) {
            evalWorker();
        } else {
            std::vector<std::thread> pool;
            pool.reserve((size_t)nW);
            for (int wi = 0; wi < nW; wi++) pool.emplace_back(evalWorker);
            for (auto& th : pool) th.join();
        }

        if (!foundTarget.load(std::memory_order_acquire)) break;
    }

    return res;
}

// ============================================================================
// Engine E (V8B): Interlocking Vertical Multi-Column Strip Packer
// Exact 90-degree geometric dual of Engine D: stacks pairs vertically with exact
// periodic Y-interlock (yPitch) across [0, W], merges partial columns & sheds
// sparse columns, interlocks adjacent columns along X (with 180° flip + vertical
// brick-wall alignment), places full columns on the left so partial columns merge
// into the giant [maxX, L] x [0, W] right bay, fills residual pieces via
// Composite-BLF + Fine-BLF, and rescues near-misses via continuous compaction!
// ============================================================================
template <typename NowFn>
inline LaneStripResult solveMultiColStrip(const InputData& in,
                                          const std::vector<RasterType>& fineRTypes,
                                          const MacroLibrary& fineMacros,
                                          double fineRes,
                                          int fineRealNX, int fineExtNX, int fineNY,
                                          int startN, int ub,
                                          double deadlineSec,
                                          NowFn&& nowFn,
                                          int numThreads = 1) {
    LaneStripResult res;
    if (ub < 2 || startN >= ub || in.pieces.empty() || nowFn() >= deadlineSec) return res;
    if (ub > 140) return res;
    if ((uint64_t)fineExtNX * (uint64_t)fineNY > 14000000ULL) return res;

    constexpr double LANE_GAP = 1.00025;
    int numTypes = (int)in.pieces.size();

    std::vector<const MacroPiece*> bestMacro(numTypes, nullptr);
    std::vector<double> bestMacroSave(numTypes, -1.0);
    for (const auto& m : fineMacros.pairMacros) {
        if (m.members.size() < 2 || m.isLattice4) continue;
        int t0 = m.members[0].type;
        bool sameType = true;
        for (size_t i = 1; i < m.members.size(); i++) {
            if (m.members[i].type != t0) { sameType = false; break; }
        }
        if (!sameType) continue;
        double perPieceSaved = m.areaSaved / (double)m.members.size();
        if (perPieceSaved > bestMacroSave[t0]) {
            bestMacroSave[t0] = perPieceSaved;
            bestMacro[t0] = &m;
        }
    }

    std::vector<lane_detail::LaneUnit> units;
    for (int t = 0; t < numTypes && nowFn() < deadlineSec; t++) {
        double share = (in.setArea > 1e-9) ? (in.pieces[t].area * in.pieces[t].quantity / in.setArea) : 0.0;
        if (share < 0.012 && !bestMacro[t]) continue;

        lane_detail::LaneUnit u;
        u.type = t;
        std::vector<MacroMember> mems;
        double basePhi = 0.0;
        if (bestMacro[t]) {
            mems = bestMacro[t]->members;
            u.membersPerUnit = (int)mems.size();
            u.area = bestMacro[t]->totalArea;
            std::vector<P> pts;
            for (const auto& mm : mems) {
                PlacedPiece pp;
                pp.type = mm.type;
                pp.setPose(in.pieces[mm.type], mm.relX, mm.relY, mm.relTheta);
                appendPieceBoundarySample(in.pieces[mm.type], pp, pts);
            }
            basePhi = computeCanonicalMBR(pts).angle;
        } else {
            mems = {{t, 0.0, 0.0, 0.0}};
            u.membersPerUnit = 1;
            u.area = in.pieces[t].area;
            basePhi = in.pieces[t].isCircle ? 0.0 : computeCanonicalMBR(in.pieces[t].hull).angle;
        }

        auto oA = lane_detail::buildLaneOri(in, mems, basePhi, LANE_GAP);
        auto oB = lane_detail::buildLaneOri(in, mems, basePhi + M_PI * 0.5, LANE_GAP);
        if (oA.valid && oB.valid) {
            if (oA.h <= oB.h) { u.ori[0] = std::move(oA); u.ori[1] = std::move(oB); }
            else { u.ori[0] = std::move(oB); u.ori[1] = std::move(oA); }
        } else if (oA.valid) {
            u.ori[0] = std::move(oA);
        } else if (oB.valid) {
            u.ori[0] = std::move(oB);
        } else {
            continue;
        }
        units.push_back(std::move(u));
    }
    if (units.empty() || nowFn() >= deadlineSec) return res;

    std::sort(units.begin(), units.end(), [&](const lane_detail::LaneUnit& a, const lane_detail::LaneUnit& b) {
        return in.pieces[a.type].area * in.pieces[a.type].quantity >
               in.pieces[b.type].area * in.pieces[b.type].quantity;
    });

    const double resCfgs[4][4] = {
        {1, 2.0, 0, 0},
        {1, 2.0, 2, 0},
        {0, 1.0, 0, 0},
        {1, 0.5, 1, 1},
    };
    std::vector<BLFConfig> blfCfgs(4);
    for (int ci = 0; ci < 4; ci++) {
        blfCfgs[ci] = makeBLFCfg(fineRTypes, (int)resCfgs[ci][0], 0);
        blfCfgs[ci].lam = resCfgs[ci][1];
        blfCfgs[ci].yMode = (int)resCfgs[ci][2];
    }

    std::mt19937 colRng(314159u);
    std::vector<const MacroPiece*> resPlan1;
    for (int t = 0; t < numTypes; t++) {
        if (bestMacro[t]) resPlan1.push_back(bestMacro[t]);
    }
    std::sort(resPlan1.begin(), resPlan1.end(),
              [](const MacroPiece* a, const MacroPiece* b) { return a->areaSaved > b->areaSaved; });

    for (int target = std::max(1, startN + 1); target <= ub && nowFn() < deadlineSec; target++) {
        static const double kCutoffs[4] = {0.015, 0.045, 0.095, 0.145};
        double targetTotalArea = (double)target * in.setArea;

        auto betterFree = [&](const lane_detail::LanePlan& a, const lane_detail::LanePlan& b) {
            bool aFit = (a.totH <= in.L + 1e-6);
            bool bFit = (b.totH <= in.L + 1e-6);
            if (aFit != bFit) return aFit;
            if (aFit) return a.freeArea > b.freeArea;
            return a.totH < b.totH;
        };
        auto betterNet = [&](const lane_detail::LanePlan& a, const lane_detail::LanePlan& b) {
            bool aFit = (a.totH <= in.L + 1e-6);
            bool bFit = (b.totH <= in.L + 1e-6);
            if (aFit != bFit) return aFit;
            if (aFit) return a.netSlack > b.netSlack;
            return a.totH < b.totH;
        };

        std::vector<lane_detail::LanePlan> poolFree, poolNet;
        poolFree.reserve(16);
        poolNet.reserve(16);

        for (double cutFrac : kCutoffs) {
            if (nowFn() >= deadlineSec) break;
            std::vector<int> activeIdx;
            std::vector<int> unitQtys(units.size(), 0);
            for (size_t ui = 0; ui < units.size(); ui++) {
                int t = units[ui].type;
                double share = (in.setArea > 1e-9) ? (in.pieces[t].area * in.pieces[t].quantity / in.setArea) : 0.0;
                if (share < cutFrac) continue;
                int totQ = target * in.pieces[t].quantity;
                int nUnits = totQ / units[ui].membersPerUnit;
                if (nUnits > 0) {
                    unitQtys[ui] = nUnits;
                    activeIdx.push_back((int)ui);
                }
            }
            if (activeIdx.empty()) continue;

            std::vector<int> flexIdx;
            for (int ui : activeIdx) {
                if (units[ui].ori[1].valid) flexIdx.push_back(ui);
            }
            int nFlex = (int)flexIdx.size();
            int nMasks = (nFlex <= 6) ? (1 << nFlex) : 72;

            for (int mi = 0; mi < nMasks; mi++) {
                std::vector<int> unitOris(units.size(), 0);
                if (nFlex <= 6) {
                    for (int bi = 0; bi < nFlex; bi++) {
                        unitOris[flexIdx[bi]] = (mi >> bi) & 1;
                    }
                } else {
                    if (mi == 0) {
                        // all ori 0 (smaller h -> taller vertical packing count per column!)
                    } else if (mi <= nFlex) {
                        unitOris[flexIdx[mi - 1]] = 1;
                    } else {
                        for (int bi = 0; bi < nFlex; bi++) {
                            unitOris[flexIdx[bi]] = ((colRng() % 100) < 32) ? 1 : 0;
                        }
                    }
                }

                for (int hMode = 0; hMode < 4; hMode++) {
                    auto lp = lane_detail::packColsHeuristic(
                        units, unitQtys, unitOris, in.L, in.W, LANE_GAP, hMode);
                    if (lp.numLanes == 0 || lp.totH > in.L * 1.11) continue;
                    double remA = std::max(0.0, targetTotalArea - lp.placedArea);
                    lp.netSlack = lp.freeArea - 1.38 * remA;

                    auto insertPool = [&](std::vector<lane_detail::LanePlan>& pool, auto&& cmp) {
                        for (const auto& ex : pool) {
                            if (ex.sig == lp.sig && std::fabs(ex.totH - lp.totH) < 0.2) return;
                        }
                        if (pool.size() < 14 || cmp(lp, pool.back())) {
                            pool.push_back(lp);
                            std::sort(pool.begin(), pool.end(), cmp);
                            if (pool.size() > 14) pool.pop_back();
                        }
                    };
                    insertPool(poolFree, betterFree);
                    insertPool(poolNet, betterNet);
                }
            }
        }

        std::vector<lane_detail::LanePlan> topPlans;
        topPlans.reserve(28);
        auto addUnique = [&](const lane_detail::LanePlan& cand) {
            for (const auto& ex : topPlans) {
                if (ex.sig == cand.sig && std::fabs(ex.totH - cand.totH) < 0.2) return;
            }
            topPlans.push_back(cand);
        };
        size_t maxP = std::max(poolFree.size(), poolNet.size());
        for (size_t i = 0; i < maxP && topPlans.size() < 28; i++) {
            if (i < poolFree.size()) addUnique(poolFree[i]);
            if (i < poolNet.size() && topPlans.size() < 28) addUnique(poolNet[i]);
        }
        if (topPlans.empty()) break;

        std::atomic<bool> foundTarget{false};
        std::atomic<size_t> nextPlan{0};
        std::mutex resMtx;

        auto evalWorker = [&]() {
            Sheet baseSheet, trialSheet, extSheet;
            baseSheet.init(fineRealNX, fineNY);
            trialSheet.init(fineRealNX, fineNY);
            std::vector<std::vector<std::pair<int, int>>> residualFr;
            std::vector<int> neigh;

            while (!foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec) {
                size_t pi = nextPlan.fetch_add(1, std::memory_order_relaxed);
                if (pi >= topPlans.size()) break;
                const auto& lp = topPlans[pi];

                // Step A: Build each vertical column geometrically with exact Y-interlock
                std::vector<std::vector<PlacedPiece>> geomCols;
                std::vector<double> geomColMaxY;
                geomCols.reserve((size_t)lp.numLanes);
                geomColMaxY.reserve((size_t)lp.numLanes);

                for (int ci = 0; ci < lp.numLanes && !foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec; ci++) {
                    std::vector<PlacedPiece> colPcs;
                    double curMaxY = 0.0;
                    double curMaxX = 0.0;
                    for (const auto& seg : lp.lanes[ci]) {
                        const auto& lo = units[seg.unitIdx].ori[seg.oriIdx];
                        if (!lo.valid || seg.count <= 0) continue;

                        double segStartY = 0.0;
                        if (!colPcs.empty()) {
                            SpatialGrid gCol;
                            gCol.build(colPcs, std::max(10.0, curMaxX + 10.0), std::max(in.W, curMaxY + 10.0));
                            segStartY = lane_detail::findMinInterlockShiftY(
                                in, colPcs, gCol, curMaxY, lo.proto, 0.0, LANE_GAP, neigh);
                        }
                        for (int k = 0; k < seg.count; k++) {
                            double sy = segStartY + k * lo.yPitch;
                            if (sy + lo.h > in.W + 1e-6) break;
                            for (const auto& p : lo.proto) {
                                PlacedPiece q = p;
                                q.translateBy(0.0, sy);
                                q.rebuildFromPose(in.pieces[q.type]);
                                if (q.bbox.y1 > curMaxY) curMaxY = q.bbox.y1;
                                if (q.bbox.x1 > curMaxX) curMaxX = q.bbox.x1;
                                colPcs.push_back(std::move(q));
                            }
                        }
                    }
                    if (!colPcs.empty()) {
                        geomCols.push_back(std::move(colPcs));
                        geomColMaxY.push_back(curMaxY);
                    }
                }
                if (geomCols.empty() || foundTarget.load(std::memory_order_acquire)) continue;

                // Step B: Stack columns horizontally along X with exact X-interlock + 180° flip + vertical brick-wall alignment!
                // Place tallest (full-height) columns on the LEFT so any partial column sits at the FAR RIGHT,
                // merging its open top bay directly into the giant [maxX, L] x [0, W] right bay!
                std::vector<std::vector<int>> orders;
                {
                    std::vector<int> oFull(geomCols.size());
                    std::iota(oFull.begin(), oFull.end(), 0);
                    std::stable_sort(oFull.begin(), oFull.end(), [&](int a, int b) {
                        return geomColMaxY[a] > geomColMaxY[b] + 25.0;
                    });
                    orders.push_back(oFull);

                    std::vector<int> o0(geomCols.size());
                    std::iota(o0.begin(), o0.end(), 0);
                    if (o0 != oFull) orders.push_back(o0);
                }

                std::vector<PlacedPiece> bestSkel;
                double bestSkelX = 1e30;

                for (const auto& ordC : orders) {
                    if (foundTarget.load(std::memory_order_acquire) || nowFn() >= deadlineSec) break;
                    std::vector<PlacedPiece> placed;
                    double maxX = 0.0;
                    bool okX = true;

                    for (size_t pos = 0; pos < ordC.size(); pos++) {
                        int ci = ordC[pos];
                        const auto& C0 = geomCols[ci];
                        if (pos == 0) {
                            for (const auto& p : C0) {
                                if (p.bbox.x1 > maxX) maxX = p.bbox.x1;
                                placed.push_back(p);
                            }
                            if (maxX > in.L + 1e-6) { okX = false; break; }
                            continue;
                        }

                        SpatialGrid gridP;
                        gridP.build(placed, std::max(in.L, maxX + 10.0), in.W);
                        double slackY = std::max(0.0, in.W - geomColMaxY[ci]);

                        std::vector<PlacedPiece> C180 = lane_detail::rotateLane180(in, C0);
                        double bestShiftX = 1e30, bestShiftY = 0.0, bestCandMaxX = 1e30;
                        bool bestUse180 = false;

                        double shiftCands[3] = {0.0, slackY, 0.5 * slackY};
                        int nShifts = (slackY >= 25.0) ? 3 : ((slackY >= 4.0) ? 2 : 1);

                        for (int f = 0; f < 2; f++) {
                            const auto& Cc = (f == 0) ? C0 : C180;
                            double cw = 0.0;
                            for (const auto& p : Cc) if (p.bbox.x1 > cw) cw = p.bbox.x1;
                            for (int si = 0; si < nShifts; si++) {
                                double sy = shiftCands[si];
                                double dx = lane_detail::findMinInterlockShiftX(
                                    in, placed, gridP, maxX, Cc, sy, LANE_GAP, neigh);
                                double candMaxX = std::max(maxX, dx + cw);
                                if (candMaxX < bestCandMaxX - 1e-4) {
                                    bestCandMaxX = candMaxX;
                                    bestShiftX = dx;
                                    bestShiftY = sy;
                                    bestUse180 = (f == 1);
                                }
                            }
                        }

                        if (bestCandMaxX > in.L + 1e-6) { okX = false; break; }
                        const auto& Cwin = bestUse180 ? C180 : C0;
                        for (const auto& p : Cwin) {
                            PlacedPiece q = p;
                            q.translateBy(bestShiftX, bestShiftY);
                            q.rebuildFromPose(in.pieces[q.type]);
                            if (q.bbox.x1 > maxX) maxX = q.bbox.x1;
                            placed.push_back(std::move(q));
                        }
                    }

                    if (okX && maxX <= in.L + 1e-6 && maxX < bestSkelX) {
                        bestSkelX = maxX;
                        bestSkel = std::move(placed);
                    }
                }

                if (bestSkel.empty() || foundTarget.load(std::memory_order_acquire)) continue;

                // Step C: Compact column skeleton cleanly in continuous vector space
                {
                    double compDl = std::min(deadlineSec, nowFn() + 0.07);
                    compactLayout(in, bestSkel, 1.00015, compDl, nowFn, in.L, 1);
                }

                std::vector<int> placedCnt(numTypes, 0);
                for (const auto& p : bestSkel) placedCnt[p.type]++;
                std::vector<int> remCnt(numTypes, 0);
                int totalRem = 0;
                double remArea = 0.0;
                bool overPlaced = false;
                for (int t = 0; t < numTypes; t++) {
                    int need = target * in.pieces[t].quantity;
                    if (placedCnt[t] > need) { overPlaced = true; break; }
                    remCnt[t] = need - placedCnt[t];
                    totalRem += remCnt[t];
                    remArea += (double)remCnt[t] * in.pieces[t].area;
                }
                if (overPlaced) continue;

                auto commitCand = [&](std::vector<PlacedPiece>&& cand) -> bool {
                    assignSequentialSetIds(in, cand, 0);
                    double compDl = std::min(deadlineSec, nowFn() + 0.14);
                    compactLayout(in, cand, 1.0001, compDl, nowFn, in.L, 2);
                    VerifyResult vr = verifySolution(in, cand, 1.0 - 1e-7);
                    if (vr.valid && vr.nSets == target) {
                        std::lock_guard<std::mutex> lk(resMtx);
                        if (target > res.nSets || (target == res.nSets && vr.maxX < res.maxX)) {
                            res.nSets = target;
                            res.maxX = vr.maxX;
                            res.layout = std::move(cand);
                        }
                        foundTarget.store(true, std::memory_order_release);
                        return true;
                    }
                    return false;
                };

                if (totalRem == 0) {
                    if (commitCand(std::move(bestSkel))) break;
                    continue;
                }

                baseSheet.reset();
                for (const auto& pp : bestSkel) {
                    baseSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, fineRes, 0.5003);
                }
                baseSheet.rebuildFuFromOcc();

                std::vector<CompositeOrderItem> compItems;
                int pairsUsed = 0;
                if (!resPlan1.empty()) {
                    std::vector<int> remLeft = remCnt;
                    for (size_t mi = 0; mi < resPlan1.size(); mi++) {
                        const MacroPiece* mp = resPlan1[mi];
                        int t0 = mp->members[0].type;
                        int needPer = mp->typeCounts[t0];
                        if (needPer <= 0) continue;
                        int cnt = remLeft[t0] / needPer;
                        for (int k = 0; k < cnt; k++) {
                            compItems.push_back({true, (int)mi, mp->totalArea});
                            pairsUsed++;
                        }
                        remLeft[t0] -= cnt * needPer;
                    }
                    if (pairsUsed > 0) {
                        for (int t = 0; t < numTypes; t++) {
                            for (int k = 0; k < remLeft[t]; k++) {
                                compItems.push_back({false, t, in.pieces[t].area});
                            }
                        }
                        std::stable_sort(compItems.begin(), compItems.end(),
                                         [](const CompositeOrderItem& a, const CompositeOrderItem& b) {
                                             return a.area > b.area;
                                         });
                    }
                }

                bool localSolved = false;
                if (pairsUsed > 0) {
                    const double compResCfgs[3][3] = {{1, 2.0, 0}, {1, 2.0, 1}, {1, 2.0, 2}};
                    for (int ci = 0; ci < 3 && !foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec; ci++) {
                        trialSheet.occ = baseSheet.occ;
                        trialSheet.fu = baseSheet.fu;
                        trialSheet.maxFree = baseSheet.maxFree;
                        trialSheet.highestOcc = baseSheet.highestOcc;
                        trialSheet.maxUsedX = baseSheet.maxUsedX;
                        trialSheet.maxDirtyX = baseSheet.maxDirtyX;
                        std::vector<PlacedPiece> extraVec;
                        BLFResult er = runCompositeOrderBLFPrepared(
                            in, fineRTypes, resPlan1, trialSheet, compItems,
                            (int)compResCfgs[ci][0], compResCfgs[ci][1], 1, true,
                            fineRealNX, fineRes, extraVec, deadlineSec, nowFn,
                            nullptr, nullptr, (int)compResCfgs[ci][2]);
                        if (er.timedOut) break;
                        if (er.allPlaced) {
                            std::vector<PlacedPiece> cand = bestSkel;
                            cand.insert(cand.end(), extraVec.begin(), extraVec.end());
                            if (commitCand(std::move(cand))) { localSolved = true; break; }
                        }
                    }
                }

                for (int ci = 0; ci < 4 && !localSolved && !foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec; ci++) {
                    trialSheet.occ = baseSheet.occ;
                    trialSheet.fu = baseSheet.fu;
                    trialSheet.maxFree = baseSheet.maxFree;
                    trialSheet.highestOcc = baseSheet.highestOcc;
                    trialSheet.maxUsedX = baseSheet.maxUsedX;
                    trialSheet.maxDirtyX = baseSheet.maxDirtyX;

                    auto ord = lane_detail::buildResidualOrder(in, fineRTypes, remCnt, (int)resCfgs[ci][3]);
                    std::vector<Placed> extraPlaced;
                    BLFResult er = runBLFPreparedEx(in, fineRTypes, trialSheet, residualFr,
                                                    ord, blfCfgs[ci], true, fineRealNX,
                                                    extraPlaced, deadlineSec, nowFn);
                    if (er.timedOut) break;
                    if (er.allPlaced) {
                        auto extraVec = toPlacedPieces(in, fineRTypes, fineRes, extraPlaced, 0);
                        std::vector<PlacedPiece> cand = bestSkel;
                        cand.insert(cand.end(), extraVec.begin(), extraVec.end());
                        if (commitCand(std::move(cand))) { localSolved = true; break; }
                    }
                }

                // Case 3 (V8A+V8B): Extended-sheet near-miss -> immediate Compaction + Lift-and-Reinsert Rescue!
                if (!localSolved && !foundTarget.load(std::memory_order_acquire) &&
                    remArea <= 0.32 * in.L * in.W && nowFn() < deadlineSec) {
                    if (extSheet.NX != fineExtNX || extSheet.NY != fineNY) {
                        extSheet.init(fineExtNX, fineNY);
                    } else {
                        extSheet.reset();
                    }
                    for (const auto& pp : bestSkel) {
                        extSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, fineRes, 0.5003);
                    }
                    extSheet.rebuildFuFromOcc();

                    auto handleNearMiss = [&](std::vector<PlacedPiece>&& nm, double rawMx) -> bool {
                        double compMx = rawMx;
                        VerifyResult vr;
                        if (rawMx <= in.L * 1.090 &&
                            lane_detail::rescueNearMissInPlace(
                                in, fineRTypes, resPlan1, fineRes, fineRealNX, target,
                                nm, rawMx, baseSheet, trialSheet, residualFr, blfCfgs,
                                deadlineSec, nowFn, compMx, vr)) {
                            std::lock_guard<std::mutex> lk(resMtx);
                            if (target > res.nSets || (target == res.nSets && vr.maxX < res.maxX)) {
                                res.nSets = target;
                                res.maxX = vr.maxX;
                                res.layout = std::move(nm);
                            }
                            foundTarget.store(true, std::memory_order_release);
                            return true;
                        }
                        if (compMx <= in.L * 1.095) {
                            assignSequentialSetIds(in, nm, 0);
                            std::lock_guard<std::mutex> lk(resMtx);
                            if (target > res.nearTarget || compMx < res.nearMaxX - 1.0) {
                                res.nearTarget = target;
                                res.nearMaxX = compMx;
                                res.nearLayout = std::move(nm);
                            }
                        }
                        return false;
                    };

                    bool gotNm = false;
                    if (pairsUsed > 0) {
                        std::vector<PlacedPiece> extraVec;
                        BLFResult er = runCompositeOrderBLFPrepared(
                            in, fineRTypes, resPlan1, extSheet, compItems,
                            1, 2.0, 1, false, fineExtNX, fineRes, extraVec, deadlineSec, nowFn,
                            nullptr, nullptr, 1);
                        if (er.allPlaced && er.maxUsedX >= 0) {
                            double mx = (er.maxUsedX + 1) * fineRes - 0.5;
                            if (mx <= in.L * 1.095) {
                                std::vector<PlacedPiece> nm = bestSkel;
                                nm.insert(nm.end(), extraVec.begin(), extraVec.end());
                                if (handleNearMiss(std::move(nm), mx)) { localSolved = true; }
                                gotNm = true;
                            }
                        }
                    }
                    if (!gotNm && !localSolved && !foundTarget.load(std::memory_order_acquire) && nowFn() < deadlineSec) {
                        extSheet.reset();
                        for (const auto& pp : bestSkel) {
                            extSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, fineRes, 0.5003);
                        }
                        extSheet.rebuildFuFromOcc();
                        auto ord = lane_detail::buildResidualOrder(in, fineRTypes, remCnt, 0);
                        std::vector<Placed> extraPlaced;
                        BLFResult er = runBLFPreparedEx(in, fineRTypes, extSheet, residualFr,
                                                        ord, blfCfgs[0], false, fineExtNX,
                                                        extraPlaced, deadlineSec, nowFn);
                        if (er.allPlaced && er.maxUsedX >= 0) {
                            double mx = (er.maxUsedX + 1) * fineRes - 0.5;
                            if (mx <= in.L * 1.095) {
                                auto extraVec = toPlacedPieces(in, fineRTypes, fineRes, extraPlaced, 0);
                                std::vector<PlacedPiece> nm = bestSkel;
                                nm.insert(nm.end(), extraVec.begin(), extraVec.end());
                                handleNearMiss(std::move(nm), mx);
                            }
                        }
                    }
                }
            }
        };

        int nW = std::max(1, std::min<int>(numThreads, std::min<int>(8, (int)topPlans.size())));
        if (nW <= 1) {
            evalWorker();
        } else {
            std::vector<std::thread> pool;
            pool.reserve((size_t)nW);
            for (int wi = 0; wi < nW; wi++) pool.emplace_back(evalWorker);
            for (auto& th : pool) th.join();
        }

        if (!foundTarget.load(std::memory_order_acquire)) break;
    }

    return res;
}

}  // namespace vainest
