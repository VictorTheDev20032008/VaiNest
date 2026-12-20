#pragma once

#include "geom.hpp"
#include "raster.hpp"
#include "compact.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

namespace vainest {

// ============================================================================
// Helpers: Sequential Set IDs, Exact MBR Area, Layout Normalization
// ============================================================================
inline void assignSequentialSetIds(const InputData& in,
                                   std::vector<PlacedPiece>& pieces,
                                   int setOffset = 0) {
    std::vector<int> cnt(in.pieces.size(), 0);
    for (auto& p : pieces) {
        int q = in.pieces[p.type].quantity;
        p.set_id = setOffset + (cnt[p.type]++ / q) + 1;
    }
}

inline std::pair<double, double> computeExactMBRAreaAndAngle(const std::vector<P>& pts) {
    CanonicalMBR m = computeCanonicalMBR(pts);
    return {m.area, m.angle};
}

inline void appendPieceBoundarySample(const Poly& T, const PlacedPiece& pp, std::vector<P>& pts) {
    if (T.isCircle) {
        constexpr int K = 16;
        for (int i = 0; i < K; i++) {
            double a = (2.0 * M_PI * i) / K;
            pts.push_back({pp.cx + T.radius * std::cos(a), pp.cy + T.radius * std::sin(a)});
        }
    } else {
        pts.insert(pts.end(), pp.worldVerts.begin(), pp.worldVerts.end());
    }
}

inline double computePolyMBRArea(const Poly& T) {
    if (T.isCircle) return 4.0 * T.radius * T.radius;
    return computeExactMBRAreaAndAngle(T.v).first;
}

// ============================================================================
// Engine A: Exact-Vector Tight Placement (solves exact 1.0 mm gap cases)
// ============================================================================
template <typename NowFn>
inline bool solveExactTight(const InputData& in,
                            int targetN,
                            std::vector<PlacedPiece>& outLayout,
                            double deadlineSec,
                            NowFn&& nowFn) {
    if (targetN <= 0 || in.pieces.empty()) return false;
    int totalPcs = 0;
    for (const auto& T : in.pieces) totalPcs += T.quantity * targetN;
    if (totalPcs > 64) return false;  // reserved for small exact-boundary cases

    // Precompute candidate angles per piece type
    std::vector<std::vector<double>> candAngles(in.pieces.size());
    for (size_t t = 0; t < in.pieces.size(); t++) {
        const Poly& T = in.pieces[t];
        if (T.isCircle) {
            candAngles[t] = {0.0};
        } else {
            double base = computeMBRAngle(T.hull);
            for (int k = 0; k < 4; k++) candAngles[t].push_back(base + k * M_PI * 0.5);
            candAngles[t].push_back(0.0);
            candAngles[t].push_back(M_PI * 0.5);
        }
    }

    const double gapsToTry[2] = {1.0001, 1.0};
    for (double gap : gapsToTry) {
        if (nowFn() >= deadlineSec) break;
        for (int sortMode = 0; sortMode < 3; sortMode++) {
            if (nowFn() >= deadlineSec) break;
            std::vector<std::pair<double, int>> ordKey;
            ordKey.reserve((size_t)totalPcs);
            for (int t = 0; t < (int)in.pieces.size(); t++) {
                const Poly& T = in.pieces[t];
                double k = (sortMode == 0) ? T.area
                         : (sortMode == 1) ? (T.localBBox.x1 - T.localBBox.x0)
                                           : (T.localBBox.y1 - T.localBBox.y0);
                for (int c = 0; c < T.quantity * targetN; c++) ordKey.push_back({k, t});
            }
            std::stable_sort(ordKey.begin(), ordKey.end(),
                             [](const auto& a, const auto& b) { return a.first > b.first; });

            std::vector<PlacedPiece> placed;
            placed.reserve((size_t)totalPcs);
            bool ok = true;

            for (const auto& item : ordKey) {
                if (nowFn() >= deadlineSec) { ok = false; break; }
                int t = item.second;
                const Poly& T = in.pieces[t];
                bool found = false;
                PlacedPiece bestPP;
                double bestScore = 1e30;

                std::vector<double> xs, ys;
                xs.reserve(placed.size() * 2 + 4);
                ys.reserve(placed.size() * 2 + 4);

                for (double ang : candAngles[t]) {
                    PlacedPiece probe;
                    probe.type = t;
                    probe.setPose(T, 0.0, 0.0, ang);
                    double minLx = probe.bbox.x0, maxLx = probe.bbox.x1;
                    double minLy = probe.bbox.y0, maxLy = probe.bbox.y1;
                    double bw = maxLx - minLx, bh = maxLy - minLy;
                    if (bw > in.L + 1e-9 || bh > in.W + 1e-9) continue;

                    xs.clear();
                    ys.clear();
                    xs.push_back(0.0);
                    xs.push_back(in.L - bw);
                    ys.push_back(0.0);
                    ys.push_back(in.W - bh);
                    for (const auto& op : placed) {
                        double xR = op.bbox.x1 + gap;
                        if (xR + bw <= in.L + 1e-9) xs.push_back(xR);
                        double xL = op.bbox.x0 - gap - bw;
                        if (xL >= -1e-9) xs.push_back(xL);
                        xs.push_back(op.bbox.x0);
                        double yT = op.bbox.y1 + gap;
                        if (yT + bh <= in.W + 1e-9) ys.push_back(yT);
                        double yB = op.bbox.y0 - gap - bh;
                        if (yB >= -1e-9) ys.push_back(yB);
                        ys.push_back(op.bbox.y0);
                    }
                    std::sort(xs.begin(), xs.end());
                    xs.erase(std::unique(xs.begin(), xs.end(),
                                         [](double a, double b) { return std::fabs(a - b) < 1e-7; }),
                             xs.end());
                    std::sort(ys.begin(), ys.end());
                    ys.erase(std::unique(ys.begin(), ys.end(),
                                         [](double a, double b) { return std::fabs(a - b) < 1e-7; }),
                             ys.end());

                    for (double x0 : xs) {
                        if (x0 < -1e-9 || x0 + bw > in.L + 1e-9) continue;
                        if (x0 > bestScore) break;
                        for (double y0 : ys) {
                            if (y0 < -1e-9 || y0 + bh > in.W + 1e-9) continue;
                            double sc = x0 + 1e-4 * y0;
                            if (sc >= bestScore) continue;
                            PlacedPiece cand;
                            cand.type = t;
                            cand.setPose(T, x0 - minLx, y0 - minLy, ang);
                            if (!fitsInSheet(T, cand, in.L, in.W, 1e-10)) continue;
                            bool clear = true;
                            for (const auto& op : placed) {
                                if (!hasClearance(T, cand, in.pieces[op.type], op, gap)) {
                                    clear = false;
                                    break;
                                }
                            }
                            if (clear) {
                                found = true;
                                bestScore = sc;
                                bestPP = std::move(cand);
                                break;
                            }
                        }
                    }
                }
                if (!found) { ok = false; break; }
                placed.push_back(std::move(bestPP));
            }
            if (ok) {
                assignSequentialSetIds(in, placed, 0);
                VerifyResult vr = verifySolution(in, placed, 1.0 - 1e-7);
                if (vr.valid && vr.nSets == targetN) {
                    outLayout = std::move(placed);
                    return true;
                }
            }
        }
    }
    return false;
}

// ============================================================================
// Engine B: Macro Pieces (Cavity Pre-Nesting + 180° & Edge-Mating Pairs)
// ============================================================================
struct MacroMember {
    int type = 0;
    double relX = 0.0;
    double relY = 0.0;
    double relTheta = 0.0;
};

struct MacroPiece {
    std::vector<MacroMember> members;
    std::vector<int> typeCounts;
    double totalArea = 0.0;
    double effRatio = 1.0;  // < 1.0 means bounding area saved
    double areaSaved = 0.0;
    double shortDimMm = 0.0;
    bool isCavity = false;
    bool isLattice4 = false;
    std::vector<Rast> rots;
    std::vector<double> rotAngles;
};

struct MacroLibrary {
    std::vector<MacroPiece> cavityMacros;
    std::vector<MacroPiece> pairMacros;
};

inline bool verifyMacroMembers(const InputData& in,
                               const std::vector<MacroMember>& members,
                               double minGap = 1.0005) {
    std::vector<PlacedPiece> tmp;
    tmp.reserve(members.size());
    for (const auto& m : members) {
        PlacedPiece pp;
        pp.type = m.type;
        pp.setPose(in.pieces[m.type], m.relX, m.relY, m.relTheta);
        tmp.push_back(std::move(pp));
    }
    for (size_t i = 0; i < tmp.size(); i++) {
        for (size_t j = i + 1; j < tmp.size(); j++) {
            if (!hasClearance(in.pieces[tmp[i].type], tmp[i],
                              in.pieces[tmp[j].type], tmp[j], minGap)) {
                return false;
            }
        }
    }
    return true;
}

inline Rast rasterizeMacroAt(const InputData& in,
                             const std::vector<MacroMember>& members,
                             double phi, double res, double dil) {
    double c = std::cos(phi), s = std::sin(phi);
    BBox box = BBox::empty();
    std::vector<std::vector<P>> polys(members.size());
    std::vector<P> centers(members.size());

    for (size_t i = 0; i < members.size(); i++) {
        const auto& m = members[i];
        const Poly& T = in.pieces[m.type];
        double rx = c * m.relX - s * m.relY;
        double ry = s * m.relX + c * m.relY;
        centers[i] = {rx, ry};
        if (T.isCircle) {
            box.expand({rx - T.radius, ry - T.radius});
            box.expand({rx + T.radius, ry + T.radius});
        } else {
            double ang = m.relTheta + phi;
            double ca = std::cos(ang), sa = std::sin(ang);
            polys[i].resize(T.localVerts.size());
            for (size_t vi = 0; vi < T.localVerts.size(); vi++) {
                const P& lv = T.localVerts[vi];
                P q = {rx + ca * lv.x - sa * lv.y, ry + sa * lv.x + ca * lv.y};
                polys[i][vi] = q;
                box.expand(q);
            }
        }
    }

    Rast R;
    R.theta = phi;
    R.ox = box.x0 - dil - res;
    R.oy = box.y0 - dil - res;
    R.w = (int)std::ceil((box.x1 - box.x0 + 2.0 * dil) / res) + 3;
    R.h = (int)std::ceil((box.y1 - box.y0 + 2.0 * dil) / res) + 3;
    std::vector<uint8_t> g((size_t)R.w * R.h, 0);

    for (size_t i = 0; i < members.size(); i++) {
        const Poly& T = in.pieces[members[i].type];
        if (T.isCircle) {
            rasterizeCircleIntoGrid(centers[i], T.radius, R.ox, R.oy, R.w, R.h, res, dil, g);
        } else {
            rasterizePolyIntoGrid(polys[i], R.ox, R.oy, R.w, R.h, res, dil, g);
        }
    }
    finalizeRast(R, g, res, true, true);
    return R;
}

inline bool buildMacroRotations(const InputData& in,
                                MacroPiece& mp,
                                double res, double dil,
                                int realNX, int NY) {
    std::vector<P> allPts;
    for (const auto& m : mp.members) {
        PlacedPiece pp;
        pp.type = m.type;
        pp.setPose(in.pieces[m.type], m.relX, m.relY, m.relTheta);
        appendPieceBoundarySample(in.pieces[m.type], pp, allPts);
    }
    CanonicalMBR mbr = computeCanonicalMBR(allPts);
    {
        double cM = std::cos(mbr.angle), sM = std::sin(mbr.angle);
        double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18;
        for (P pt : allPts) {
            double rx = cM * pt.x - sM * pt.y, ry = sM * pt.x + cM * pt.y;
            if (rx < x0) x0 = rx;
            if (rx > x1) x1 = rx;
            if (ry < y0) y0 = ry;
            if (ry > y1) y1 = ry;
        }
        mp.shortDimMm = std::min(x1 - x0, y1 - y0);
    }

    mp.rots.clear();
    mp.rotAngles.clear();
    std::vector<double> angs;
    for (int k = 0; k < 4; k++) angs.push_back(mbr.angle + k * M_PI * 0.5);
    if (mbr.aspect > 1.75) {
        angs.push_back(mbr.angle + 0.048);
        angs.push_back(mbr.angle - 0.048);
    }
    for (double phi : angs) {
        Rast R = rasterizeMacroAt(in, mp.members, phi, res, dil);
        if (R.w <= realNX && R.h <= NY) {
            mp.rots.push_back(std::move(R));
            mp.rotAngles.push_back(phi);
        }
    }
    return !mp.rots.empty();
}

inline void unpackMacro(const InputData& in,
                        const MacroPiece& mp,
                        int rotIdx, int px, int py, double res,
                        std::vector<PlacedPiece>& out) {
    const Rast& R = mp.rots[rotIdx];
    double phi = mp.rotAngles[rotIdx];
    double c = std::cos(phi), s = std::sin(phi);
    double ox = -0.5 + px * res - R.ox;
    double oy = -0.5 + py * res - R.oy;
    for (const auto& m : mp.members) {
        double rx = c * m.relX - s * m.relY;
        double ry = s * m.relX + c * m.relY;
        PlacedPiece pp;
        pp.type = m.type;
        pp.setPose(in.pieces[m.type], ox + rx, oy + ry, m.relTheta + phi);
        out.push_back(std::move(pp));
    }
}

// Pull moving piece B tightly toward anchor piece A in exact vector space
inline void pullPairTight(const Poly& tA, const PlacedPiece& pA,
                          const Poly& tB, PlacedPiece& pB,
                          double gap = 1.0005) {
    // 1. Pull directly along centroid-to-centroid vector
    double dx = pA.cx - pB.cx;
    double dy = pA.cy - pB.cy;
    double distAB = std::hypot(dx, dy);
    if (distAB > 1e-6) {
        double ux = dx / distAB, uy = dy / distAB;
        double lo = 0.0, hi = distAB;
        // find first collision along ray
        double probe = 0.0;
        double step = std::max(0.5, distAB * 0.05);
        while (probe + step < distAB) {
            PlacedPiece c = pB;
            c.translateBy((probe + step) * ux, (probe + step) * uy);
            if (hasClearance(tA, pA, tB, c, gap)) {
                probe += step;
            } else {
                hi = probe + step;
                break;
            }
        }
        lo = probe;
        for (int it = 0; it < 18; it++) {
            double mid = 0.5 * (lo + hi);
            PlacedPiece c = pB;
            c.translateBy(mid * ux, mid * uy);
            if (hasClearance(tA, pA, tB, c, gap)) lo = mid;
            else hi = mid;
        }
        if (lo > 1e-6) pB.translateBy(lo * ux, lo * uy);
    }

    // 2. Axis slides toward A's center to settle snugly
    for (int pass = 0; pass < 2; pass++) {
        const double dirs[4][2] = {
            {(pA.cx >= pB.cx) ? 1.0 : -1.0, 0.0},
            {0.0, (pA.cy >= pB.cy) ? 1.0 : -1.0},
            {(pA.cx >= pB.cx) ? 1.0 : -1.0, (pA.cy >= pB.cy) ? 1.0 : -1.0},
            {(pA.cx >= pB.cx) ? 1.0 : -1.0, (pA.cy >= pB.cy) ? -1.0 : 1.0}
        };
        for (const auto& d : dirs) {
            double dl = std::hypot(d[0], d[1]);
            double ux = d[0] / dl, uy = d[1] / dl;
            double maxStep = std::max(std::fabs(pA.cx - pB.cx), std::fabs(pA.cy - pB.cy)) + 20.0;
            double lo = 0.0, hi = std::min(maxStep, 8.0);
            PlacedPiece testHi = pB;
            testHi.translateBy(hi * ux, hi * uy);
            while (hi < maxStep && hasClearance(tA, pA, tB, testHi, gap)) {
                lo = hi;
                hi = std::min(maxStep, hi * 2.0);
                testHi = pB;
                testHi.translateBy(hi * ux, hi * uy);
            }
            if (hi == maxStep && hasClearance(tA, pA, tB, testHi, gap)) continue;
            for (int it = 0; it < 14; it++) {
                double mid = 0.5 * (lo + hi);
                PlacedPiece c = pB;
                c.translateBy(mid * ux, mid * uy);
                if (hasClearance(tA, pA, tB, c, gap)) lo = mid;
                else hi = mid;
            }
            if (lo > 1e-6) {
                // Only keep axis slide if it reduces combined bbox or moves closer to A
                BBox before = pA.bbox;
                before.expand({pB.bbox.x0, pB.bbox.y0});
                before.expand({pB.bbox.x1, pB.bbox.y1});
                PlacedPiece moved = pB;
                moved.translateBy(lo * ux, lo * uy);
                BBox after = pA.bbox;
                after.expand({moved.bbox.x0, moved.bbox.y0});
                after.expand({moved.bbox.x1, moved.bbox.y1});
                double aBefore = (before.x1 - before.x0) * (before.y1 - before.y0);
                double aAfter = (after.x1 - after.x0) * (after.y1 - after.y0);
                if (aAfter <= aBefore + 1e-3) {
                    pB = std::move(moved);
                }
            }
        }
    }
    pB.rebuildFromPose(tB);
}

// Slide pB tangentially along the contact seam with pA and re-pull tight if it improves W-aware pair MBR score
inline void tangentialSlidePair(const Poly& tA, const PlacedPiece& pA,
                                const Poly& tB, PlacedPiece& pB,
                                double sheetW, double gap = 1.0005) {
    auto evalPose = [&](const PlacedPiece& cand) {
        std::vector<P> pts;
        pts.reserve(pA.worldVerts.size() + cand.worldVerts.size());
        pts.insert(pts.end(), pA.worldVerts.begin(), pA.worldVerts.end());
        pts.insert(pts.end(), cand.worldVerts.begin(), cand.worldVerts.end());
        CanonicalMBR cm = computeCanonicalMBR(pts);
        double cM = std::cos(cm.angle), sM = std::sin(cm.angle);
        double mx0 = 1e18, mx1 = -1e18, my0 = 1e18, my1 = -1e18;
        for (P pt : pts) {
            double rx = cM * pt.x - sM * pt.y, ry = sM * pt.x + cM * pt.y;
            if (rx < mx0) mx0 = rx;
            if (rx > mx1) mx1 = rx;
            if (ry < my0) my0 = ry;
            if (ry > my1) my1 = ry;
        }
        auto sw = [&](double d) {
            if (d <= 1e-6 || d > sheetW + 1e-6) return 1.0;
            int rows = (int)std::floor((sheetW + 1.0) / (d + 1.005));
            if (rows <= 0) return 1.0;
            return std::max(0.0, (sheetW - (rows * d + (rows - 1) * 1.005)) / sheetW);
        };
        double wp = std::min(sw(mx1 - mx0), sw(my1 - my0));
        return cm.area * (1.0 + 0.14 * wp);
    };

    double origScore = evalPose(pB);
    double bestScore = origScore;
    PlacedPiece bestCand = pB;
    double vx = pB.cx - pA.cx, vy = pB.cy - pA.cy;
    double vl = std::hypot(vx, vy);
    if (vl < 1e-6) return;
    // Tangent direction perpendicular to centroid vector
    double tx = -vy / vl, ty = vx / vl;
    double nx = vx / vl, ny = vy / vl;
    static const double kSlides[6] = {6.0, -6.0, 16.0, -16.0, 30.0, -30.0};
    for (double sd : kSlides) {
        PlacedPiece cand = pB;
        cand.translateBy(sd * tx + 3.0 * nx, sd * ty + 3.0 * ny);
        if (!hasClearance(tA, pA, tB, cand, gap)) {
            cand = pB;
            cand.translateBy(sd * tx + 14.0 * nx, sd * ty + 14.0 * ny);
            if (!hasClearance(tA, pA, tB, cand, gap)) continue;
        }
        pullPairTight(tA, pA, tB, cand, gap);
        if (!hasClearance(tA, pA, tB, cand, gap)) continue;
        double sc = evalPose(cand);
        if (sc < bestScore) {
            bestScore = sc;
            bestCand = std::move(cand);
        }
    }
    // Accept tangential slide only on genuine >1.0% W-aware MBR gain (avoid noisy tilt!)
    if (bestScore < origScore * 0.990) {
        pB = std::move(bestCand);
        pB.rebuildFromPose(tB);
    }
}

template <typename NowFn>
inline MacroLibrary buildMacroLibrary(const InputData& in,
                                      double res, double dil,
                                      int realNX, int NY,
                                      double deadlineSec,
                                      NowFn&& nowFn) {
    MacroLibrary lib;
    int numTypes = (int)in.pieces.size();
    if (numTypes == 0) return lib;

    std::vector<double> mbrAreas(numTypes, 0.0);
    std::vector<double> baseAngles(numTypes, 0.0);
    std::vector<double> hullAreas(numTypes, 0.0);
    for (int t = 0; t < numTypes; t++) {
        const Poly& T = in.pieces[t];
        if (T.isCircle) {
            mbrAreas[t] = 4.0 * T.radius * T.radius;
            baseAngles[t] = 0.0;
            hullAreas[t] = T.area;
        } else {
            auto [ma, ba] = computeExactMBRAreaAndAngle(T.v);
            mbrAreas[t] = ma;
            baseAngles[t] = ba;
            hullAreas[t] = (T.convexity > 1e-9) ? (T.area / T.convexity) : T.area;
        }
    }

    // ------------------------------------------------------------------------
    // Part 1: Cavity Pre-Nesting (nest small pieces/circles inside concave hosts)
    // ------------------------------------------------------------------------
    std::vector<int> hosts;
    for (int t = 0; t < numTypes; t++) {
        if (!in.pieces[t].isCircle && in.pieces[t].convexity < 0.86) {
            hosts.push_back(t);
        }
    }
    std::sort(hosts.begin(), hosts.end(), [&](int a, int b) {
        return (hullAreas[a] - in.pieces[a].area) > (hullAreas[b] - in.pieces[b].area);
    });
    if (hosts.size() > 6) hosts.resize(6);

    for (int h : hosts) {
        if (nowFn() >= deadlineSec) break;
        const Poly& H = in.pieces[h];
        double cavityArea = hullAreas[h] - H.area;
        if (cavityArea <= 10.0) continue;

        double hostDim = std::max(H.localBBox.x1 - H.localBBox.x0, H.localBBox.y1 - H.localBBox.y0);
        double locRes = std::clamp(hostDim / 120.0, std::min(1.0, res), 2.5);
        double locDil = 0.502;

        Rast rHost = rasterizePoly(H, baseAngles[h], locRes, locDil, in.L, in.W, 100000, 100000);
        int pad = 6;
        int gw = rHost.w + 2 * pad;
        int gh = rHost.h + 2 * pad;
        if ((long long)gw * gh > 500000LL) continue;

        Sheet locSheet;
        locSheet.init(gw, gh);
        locSheet.place(rHost, pad, pad);

        std::vector<MacroMember> members;
        std::vector<PlacedPiece> placedLocal;
        double hostCx = pad * locRes - rHost.ox;
        double hostCy = pad * locRes - rHost.oy;
        members.push_back({h, hostCx, hostCy, baseAngles[h]});
        PlacedPiece pHost;
        pHost.type = h;
        pHost.setPose(H, hostCx, hostCy, baseAngles[h]);
        BBox hostBox = pHost.bbox;
        double hostBoxArea = (hostBox.x1 - hostBox.x0) * (hostBox.y1 - hostBox.y0);
        placedLocal.push_back(pHost);

        std::vector<int> remQty(numTypes, 0);
        for (int t = 0; t < numTypes; t++) remQty[t] = in.pieces[t].quantity;
        remQty[h]--;

        // Candidate guests sorted by area descending
        std::vector<int> guests;
        for (int g = 0; g < numTypes; g++) {
            if (remQty[g] > 0 && in.pieces[g].area <= cavityArea * 0.85) {
                guests.push_back(g);
            }
        }
        std::sort(guests.begin(), guests.end(), [&](int a, int b) {
            return in.pieces[a].area > in.pieces[b].area;
        });

        int addedGuests = 0;
        for (int g : guests) {
            if (nowFn() >= deadlineSec || addedGuests >= 6) break;
            const Poly& G = in.pieces[g];
            std::vector<Rast> gRots;
            std::vector<double> gAngs;
            if (G.isCircle) {
                gRots.push_back(rasterizeCircle(G, locRes, locDil, in.L, in.W, 100000, 100000));
                gAngs.push_back(0.0);
            } else {
                for (int k = 0; k < 4; k++) {
                    double a = baseAngles[g] + k * M_PI * 0.5;
                    gRots.push_back(rasterizePoly(G, a, locRes, locDil, in.L, in.W, 100000, 100000));
                    gAngs.push_back(a);
                }
            }

            while (remQty[g] > 0 && addedGuests < 6 && nowFn() < deadlineSec) {
                int bestR = -1, bx = 0, by = 0;
                double bestInc = 1e30;
                double bestDistCenter = 1e30;
                double hostMidX = 0.5 * (hostBox.x0 + hostBox.x1);
                double hostMidY = 0.5 * (hostBox.y0 + hostBox.y1);

                for (size_t rk = 0; rk < gRots.size(); rk++) {
                    const Rast& rG = gRots[rk];
                    if (rG.w > gw || rG.h > gh) continue;
                    int xMin = std::max(0, pad - 2);
                    int xMax = std::min(gw - rG.w, pad + rHost.w - rG.w + 2);
                    int yMin = std::max(0, pad - 2);
                    int yMax = std::min(gh - rG.h, pad + rHost.h - rG.h + 2);
                    for (int x = xMin; x <= xMax; x++) {
                        if (locSheet.maxFree[x + rG.jmax] < rG.hmax) continue;
                        int y = yMin;
                        while (y <= yMax) {
                            int step = locSheet.check(rG, x, y);
                            if (step == 0) {
                                double gx = x * locRes - rG.ox;
                                double gy = y * locRes - rG.oy;
                                // Measure bbox expansion relative to hostBox
                                double nx0 = std::min(hostBox.x0, x * locRes);
                                double nx1 = std::max(hostBox.x1, (x + rG.w) * locRes);
                                double ny0 = std::min(hostBox.y0, y * locRes);
                                double ny1 = std::max(hostBox.y1, (y + rG.h) * locRes);
                                double inc = (nx1 - nx0) * (ny1 - ny0) - hostBoxArea;
                                double dc = std::hypot(gx - hostMidX, gy - hostMidY);
                                if (inc < bestInc - 1e-6 || (std::fabs(inc - bestInc) <= 1e-6 && dc < bestDistCenter)) {
                                    bestInc = inc;
                                    bestDistCenter = dc;
                                    bestR = (int)rk;
                                    bx = x;
                                    by = y;
                                }
                                y += std::max(1, rG.h / 8);
                            } else {
                                y += step;
                            }
                        }
                    }
                }
                if (bestR < 0) break;
                const Rast& rChosen = gRots[bestR];
                double gcx = bx * locRes - rChosen.ox;
                double gcy = by * locRes - rChosen.oy;
                PlacedPiece pGuest;
                pGuest.type = g;
                pGuest.setPose(G, gcx, gcy, gAngs[bestR]);

                // Exact clearance & bounding-box expansion check
                bool clear = true;
                for (const auto& ex : placedLocal) {
                    if (!hasClearance(G, pGuest, in.pieces[ex.type], ex, 1.0005)) {
                        clear = false;
                        break;
                    }
                }
                if (!clear) break;
                BBox unionBox = hostBox;
                unionBox.expand({pGuest.bbox.x0, pGuest.bbox.y0});
                unionBox.expand({pGuest.bbox.x1, pGuest.bbox.y1});
                double unionArea = (unionBox.x1 - unionBox.x0) * (unionBox.y1 - unionBox.y0);
                if (unionArea > hostBoxArea * 1.05 + 1e-6) break;

                locSheet.place(rChosen, bx, by);
                placedLocal.push_back(pGuest);
                members.push_back({g, gcx, gcy, gAngs[bestR]});
                remQty[g]--;
                addedGuests++;
            }
        }

        if (addedGuests > 0 && verifyMacroMembers(in, members, 1.0005)) {
            // Re-center around first member
            double ox = members[0].relX, oy = members[0].relY;
            for (auto& m : members) { m.relX -= ox; m.relY -= oy; }

            MacroPiece mp;
            mp.members = std::move(members);
            mp.typeCounts.assign(numTypes, 0);
            mp.totalArea = 0.0;
            double sumMBR = 0.0;
            std::vector<P> allPts;
            for (const auto& m : mp.members) {
                mp.typeCounts[m.type]++;
                mp.totalArea += in.pieces[m.type].area;
                sumMBR += mbrAreas[m.type];
                PlacedPiece pp;
                pp.type = m.type;
                pp.setPose(in.pieces[m.type], m.relX, m.relY, m.relTheta);
                appendPieceBoundarySample(in.pieces[m.type], pp, allPts);
            }
            double unionMBR = computeExactMBRAreaAndAngle(allPts).first;
            mp.effRatio = (sumMBR > 1e-9) ? (unionMBR / sumMBR) : 1.0;
            mp.areaSaved = std::max(0.0, sumMBR - unionMBR);
            mp.isCavity = true;
            if (mp.effRatio < 0.96 && buildMacroRotations(in, mp, res, dil, realNX, NY)) {
                lib.cavityMacros.push_back(std::move(mp));
            }
        }
    }

    // ------------------------------------------------------------------------
    // Part 2: 180° & Edge-Mating Pair-Clustering (Same-Type + Cross-Type)
    // ------------------------------------------------------------------------
    std::vector<int> rankedPolys;
    for (int t = 0; t < numTypes; t++) {
        if (in.pieces[t].isCircle) continue;
        double fill = (mbrAreas[t] > 1e-9) ? (in.pieces[t].area / mbrAreas[t]) : 1.0;
        if (fill < 0.94 || in.pieces[t].convexity < 0.95) {
            rankedPolys.push_back(t);
        }
    }
    std::sort(rankedPolys.begin(), rankedPolys.end(), [&](int a, int b) {
        return in.pieces[a].area * in.pieces[a].quantity > in.pieces[b].area * in.pieces[b].quantity;
    });

    std::vector<std::pair<int, int>> pairCands;
    // Same-type pairs: ALL non-rectangular types (up to 16) so every garment leg gets a 180° pair!
    for (size_t i = 0; i < std::min<size_t>(rankedPolys.size(), 16); i++) {
        pairCands.push_back({rankedPolys[i], rankedPolys[i]});
    }
    // Cross-type pairs (top 6 non-rectangular types with compatible areas)
    size_t crossLim = std::min<size_t>(rankedPolys.size(), 6);
    for (size_t i = 0; i < crossLim; i++) {
        for (size_t j = i + 1; j < crossLim; j++) {
            int a = rankedPolys[i], b = rankedPolys[j];
            double ratio = in.pieces[a].area / std::max(1.0, in.pieces[b].area);
            if (ratio >= 0.45 && ratio <= 2.25) {
                pairCands.push_back({a, b});
            }
        }
    }

    for (const auto& pr : pairCands) {
        if (nowFn() >= deadlineSec) break;
        int tA = pr.first, tB = pr.second;
        const Poly& A = in.pieces[tA];
        const Poly& B = in.pieces[tB];

        double dimA = std::max(A.localBBox.x1 - A.localBBox.x0, A.localBBox.y1 - A.localBBox.y0);
        double dimB = std::max(B.localBBox.x1 - B.localBBox.x0, B.localBBox.y1 - B.localBBox.y0);
        double pairRes = std::clamp(std::max(dimA, dimB) / 70.0, std::max(1.0, res), 4.0);
        double pairDil = 0.502;

        Rast rA = rasterizePoly(A, baseAngles[tA], pairRes, pairDil, in.L, in.W, 100000, 100000);
        int maxB = (int)std::ceil((dimB + 4.0) / pairRes) + 4;
        int gw = rA.w + 2 * maxB + 4;
        int gh = rA.h + 2 * maxB + 4;
        if ((long long)gw * gh > 350000LL) continue;

        int ax = maxB + 2;
        int ay = maxB + 2;
        Sheet locSheet;
        locSheet.init(gw, gh);
        locSheet.place(rA, ax, ay);

        PlacedPiece pA;
        pA.type = tA;
        pA.setPose(A, ax * pairRes - rA.ox, ay * pairRes - rA.oy, baseAngles[tA]);

        std::vector<double> bAngles;
        if (tA == tB) {
            double fillA = (mbrAreas[tA] > 1e-9) ? (A.area / mbrAreas[tA]) : 1.0;
            bAngles = {
                baseAngles[tA] + M_PI,
                baseAngles[tA] + M_PI + 0.05,
                baseAngles[tA] + M_PI - 0.05,
                baseAngles[tA] + M_PI * 0.5,
                baseAngles[tA] - M_PI * 0.5
            };
            if (fillA < 0.76 || A.convexity < 0.90) {
                // 0-deg spoon-nesting for curved arcs / C-shapes / L-shapes + wider taper angles
                bAngles.push_back(baseAngles[tA]);
                bAngles.push_back(baseAngles[tA] + 0.04);
                bAngles.push_back(baseAngles[tA] - 0.04);
                bAngles.push_back(baseAngles[tA] + M_PI + 0.11);
                bAngles.push_back(baseAngles[tA] + M_PI - 0.11);
            }
        } else {
            for (int k = 0; k < 4; k++) bAngles.push_back(baseAngles[tB] + k * M_PI * 0.5);
            auto longestEdgePhi = [](const std::vector<P>& pts) {
                double bestL = -1.0, phi = 0.0;
                for (size_t i = 0; i < pts.size(); i++) {
                    P u = pts[i], v = pts[(i + 1) % pts.size()];
                    double l = dist(u, v);
                    if (l > bestL) { bestL = l; phi = std::atan2(v.y - u.y, v.x - u.x); }
                }
                return phi;
            };
            double phiA = longestEdgePhi(A.hull) + baseAngles[tA];
            double phiB = longestEdgePhi(B.hull);
            bAngles.push_back(phiA + M_PI - phiB);
            bAngles.push_back(phiA - phiB);
            double phiAv = longestEdgePhi(A.v) + baseAngles[tA];
            double phiBv = longestEdgePhi(B.v);
            bAngles.push_back(phiAv + M_PI - phiBv);
            bAngles.push_back(phiAv - phiBv);
        }

        double bestScoreEff = 1e30;
        double bestPairMBR = 1e30;
        PlacedPiece bestPB;
        bool foundPair = false;

        double sumMBR = mbrAreas[tA] + mbrAreas[tB];
        constexpr double PAIR_GAP = 1.0005;

        auto stripMetrics = [&](const std::vector<P>& pts, const CanonicalMBR& cm, int& outRows, double& outWaste) {
            double cM = std::cos(cm.angle), sM = std::sin(cm.angle);
            double mx0 = 1e18, mx1 = -1e18, my0 = 1e18, my1 = -1e18;
            for (P pt : pts) {
                double rx = cM * pt.x - sM * pt.y, ry = sM * pt.x + cM * pt.y;
                if (rx < mx0) mx0 = rx;
                if (rx > mx1) mx1 = rx;
                if (ry < my0) my0 = ry;
                if (ry > my1) my1 = ry;
            }
            auto sw = [&](double d, int& rOut) {
                if (d <= 1e-6 || d > in.W + 1e-6) { rOut = 0; return 1.0; }
                rOut = (int)std::floor((in.W + 1.0) / (d + 1.005));
                if (rOut <= 0) return 1.0;
                double used = rOut * d + (rOut - 1) * 1.005;
                return std::max(0.0, (in.W - used) / in.W);
            };
            int r1 = 0, r2 = 0;
            double w1 = sw(mx1 - mx0, r1), w2 = sw(my1 - my0, r2);
            if (w1 <= w2) { outRows = r1; outWaste = w1; }
            else { outRows = r2; outWaste = w2; }
        };

        struct CandPos {
            double approxArea;
            int x, y;
        };
        std::vector<CandPos> topPos;

        // Ultra-fast V5 2D boundary-transition contact scan (L2-resident, < 2 ms per pair, zero blind spots!)
        for (double angB : bAngles) {
            if (nowFn() >= deadlineSec) break;
            Rast rB = rasterizePoly(B, angB, pairRes, pairDil, in.L, in.W, 100000, 100000);
            if (rB.w >= gw || rB.h >= gh) continue;

            topPos.clear();
            int xStart = std::max(0, ax - rB.w);
            int xEnd = std::min(gw - rB.w, ax + rA.w);
            int yStart = std::max(0, ay - rB.h);
            int yEnd = std::min(gh - rB.h, ay + rA.h);
            int xStep = std::max(1, (xEnd - xStart) / 48);

            for (int x = xStart; x <= xEnd; x += xStep) {
                if (locSheet.maxFree[x + rB.jmax] < rB.hmax) continue;
                int y = yStart;
                int prevFree = -1;
                while (y <= yEnd) {
                    int step = locSheet.check(rB, x, y);
                    if (step == 0) {
                        auto evalXY = [&](int cy) {
                            int ux0 = std::min(ax, x), ux1 = std::max(ax + rA.w, x + rB.w);
                            int uy0 = std::min(ay, cy), uy1 = std::max(ay + rA.h, cy + rB.h);
                            double approx = (double)(ux1 - ux0) * (double)(uy1 - uy0);
                            if (topPos.size() < 6 || approx < topPos.back().approxArea) {
                                topPos.push_back({approx, x, cy});
                                std::sort(topPos.begin(), topPos.end(),
                                          [](const CandPos& u, const CandPos& v) { return u.approxArea < v.approxArea; });
                                if (topPos.size() > 6) topPos.pop_back();
                            }
                        };
                        if (prevFree < 0) evalXY(y);
                        prevFree = y;
                        int yNext = y + std::max(1, rB.h / 6);
                        if (yNext > yEnd) {
                            if (y != prevFree) evalXY(y);
                            break;
                        }
                        if (locSheet.check(rB, x, yNext) != 0) {
                            int loY = y, hiY = yNext;
                            while (loY + 1 < hiY) {
                                int midY = (loY + hiY) / 2;
                                if (locSheet.check(rB, x, midY) == 0) loY = midY;
                                else hiY = midY;
                            }
                            evalXY(loY);
                            y = hiY;
                            prevFree = -1;
                        } else {
                            evalXY(yNext);
                            y = yNext;
                        }
                    } else {
                        prevFree = -1;
                        y += step;
                    }
                }
            }

            // Refine top 6 candidate contact positions in exact vector space with V5's W-divisor awareness!
            for (const auto& cp : topPos) {
                PlacedPiece pB;
                pB.type = tB;
                pB.setPose(B, cp.x * pairRes - rB.ox, cp.y * pairRes - rB.oy, angB);
                if (!hasClearance(A, pA, B, pB, PAIR_GAP)) continue;
                pullPairTight(A, pA, B, pB, PAIR_GAP);
                if (!hasClearance(A, pA, B, pB, PAIR_GAP)) continue;

                std::vector<P> pts;
                pts.reserve(pA.worldVerts.size() + pB.worldVerts.size());
                pts.insert(pts.end(), pA.worldVerts.begin(), pA.worldVerts.end());
                pts.insert(pts.end(), pB.worldVerts.begin(), pB.worldVerts.end());
                CanonicalMBR pairMBRInfo = computeCanonicalMBR(pts);
                double pairMBR = pairMBRInfo.area;
                double eff = (sumMBR > 1e-9) ? (pairMBR / sumMBR) : 1.0;

                int rows = 0;
                double wPenalty = 1.0;
                stripMetrics(pts, pairMBRInfo, rows, wPenalty);
                // Sheet-width divisor awareness (exact V5 formula: strongly favors pairs that tile W cleanly!)
                double scoreEff = eff * (1.0 + 0.14 * wPenalty);
                if (scoreEff < bestScoreEff) {
                    bestScoreEff = scoreEff;
                    bestPairMBR = pairMBR;
                    bestPB = std::move(pB);
                    foundPair = true;
                }
            }
        }

        // Single-pass tangential seam slide on top-4 largest pairs ONLY if >1.0% W-aware MBR gain!
        if (foundPair && (&pr - pairCands.data()) < 4 && nowFn() < deadlineSec) {
            PlacedPiece slid = bestPB;
            tangentialSlidePair(A, pA, B, slid, in.W, PAIR_GAP);
            if (hasClearance(A, pA, B, slid, PAIR_GAP)) {
                std::vector<P> pts;
                pts.reserve(pA.worldVerts.size() + slid.worldVerts.size());
                pts.insert(pts.end(), pA.worldVerts.begin(), pA.worldVerts.end());
                pts.insert(pts.end(), slid.worldVerts.begin(), slid.worldVerts.end());
                CanonicalMBR cm = computeCanonicalMBR(pts);
                int sRows = 0;
                double sWp = 1.0;
                stripMetrics(pts, cm, sRows, sWp);
                double sEff = (sumMBR > 1e-9) ? (cm.area / sumMBR) : 1.0;
                double sScore = sEff * (1.0 + 0.14 * sWp);
                if (sScore < bestScoreEff * 0.990) {
                    bestScoreEff = sScore;
                    bestPairMBR = cm.area;
                    bestPB = std::move(slid);
                }
            }
        }

        double trueEff = (sumMBR > 1e-9) ? (bestPairMBR / sumMBR) : 1.0;
        if (foundPair && trueEff <= 0.950) {
            double relDx = bestPB.cx - pA.cx;
            double relDy = bestPB.cy - pA.cy;
            MacroPiece mp;
            mp.members = {
                {tA, 0.0, 0.0, pA.theta},
                {tB, relDx, relDy, bestPB.theta}
            };
            mp.typeCounts.assign(numTypes, 0);
            mp.typeCounts[tA]++;
            mp.typeCounts[tB]++;
            mp.totalArea = A.area + B.area;
            mp.effRatio = trueEff;
            mp.areaSaved = std::max(0.0, sumMBR - bestPairMBR);
            mp.isCavity = false;
            if (verifyMacroMembers(in, mp.members, PAIR_GAP) &&
                buildMacroRotations(in, mp, res, dil, realNX, NY)) {
                lib.pairMacros.push_back(std::move(mp));
            }

            // k-Arc Spoon Stack (k = 3, 4) for identical low-fill curved pieces nested at ~0 deg!
            bool madeSpoonStack = false;
            if (tA == tB && trueEff <= 0.85) {
                double dAng = std::fabs(std::remainder(bestPB.theta - pA.theta, 2.0 * M_PI));
                double fillA = (mbrAreas[tA] > 1e-9) ? (A.area / mbrAreas[tA]) : 1.0;
                if (dAng < 0.08 && fillA < 0.60 && A.quantity >= 2) {
                    int maxStackK = (A.quantity >= 4 || A.quantity == 2) ? 4 : 3;
                    for (int stackK = maxStackK; stackK >= 3; stackK--) {
                        std::vector<MacroMember> sm;
                        sm.reserve((size_t)stackK);
                        std::vector<P> sPts;
                        for (int ci = 0; ci < stackK; ci++) {
                            double mx = ci * relDx;
                            double my = ci * relDy;
                            sm.push_back({tA, mx, my, pA.theta});
                            PlacedPiece pp;
                            pp.type = tA;
                            pp.setPose(A, mx, my, pA.theta);
                            appendPieceBoundarySample(A, pp, sPts);
                        }
                        if (!verifyMacroMembers(in, sm, PAIR_GAP)) continue;
                        double stackMBR = computeExactMBRAreaAndAngle(sPts).first;
                        double stackSumMBR = stackK * mbrAreas[tA];
                        double stackEff = (stackSumMBR > 1e-9) ? (stackMBR / stackSumMBR) : 1.0;
                        if (stackEff < trueEff * 0.96) {
                            MacroPiece sp;
                            sp.members = std::move(sm);
                            sp.typeCounts.assign(numTypes, 0);
                            sp.typeCounts[tA] = stackK;
                            sp.totalArea = stackK * A.area;
                            sp.effRatio = stackEff;
                            sp.areaSaved = std::max(0.0, stackSumMBR - stackMBR);
                            sp.isCavity = false;
                            if (buildMacroRotations(in, sp, res, dil, realNX, NY)) {
                                lib.pairMacros.push_back(std::move(sp));
                                madeSpoonStack = true;
                                break;
                            }
                        }
                    }
                }
            }

            // 2x2 Pair-of-Pairs Interlocking Lattice Cluster ONLY for top deeply-tapered high-qty (q>=4, fill<0.70) legs
            if (tA == tB && !madeSpoonStack && (&pr - pairCands.data()) < 3 &&
                A.quantity >= 4 && trueEff <= 0.85 && nowFn() < deadlineSec) {
                double fillA = (mbrAreas[tA] > 1e-9) ? (A.area / mbrAreas[tA]) : 1.0;
                if (fillA < 0.70) {
                    // Align pair to its canonical MBR frame and find min interlocking X-pitch & Y-pitch
                    std::vector<P> p2Pts;
                    p2Pts.insert(p2Pts.end(), pA.worldVerts.begin(), pA.worldVerts.end());
                    p2Pts.insert(p2Pts.end(), bestPB.worldVerts.begin(), bestPB.worldVerts.end());
                    CanonicalMBR p2m = computeCanonicalMBR(p2Pts);
                    double phi = p2m.angle;
                    double cP = std::cos(phi), sP = std::sin(phi);
                    PlacedPiece q0, q1;
                    q0.type = tA; q0.setPose(A, 0.0, 0.0, pA.theta + phi);
                    q1.type = tA; q1.setPose(A, cP * relDx - sP * relDy, sP * relDx + cP * relDy, bestPB.theta + phi);
                    BBox p2b = q0.bbox;
                    p2b.expand({q1.bbox.x0, q1.bbox.y0});
                    p2b.expand({q1.bbox.x1, q1.bbox.y1});
                    double spanX = p2b.x1 - p2b.x0, spanY = p2b.y1 - p2b.y0;

                    auto pairClearAt = [&](double sx, double sy) {
                        PlacedPiece r0 = q0, r1 = q1;
                        r0.translateBy(sx, sy);
                        r1.translateBy(sx, sy);
                        return hasClearance(A, q0, A, r0, PAIR_GAP) &&
                               hasClearance(A, q0, A, r1, PAIR_GAP) &&
                               hasClearance(A, q1, A, r0, PAIR_GAP) &&
                               hasClearance(A, q1, A, r1, PAIR_GAP);
                    };

                    double best4Eff = trueEff * 0.975;
                    std::vector<MacroMember> best4Members;
                    double best4MBR = 1e30;
                    const double axisDirs[2][2] = {{1.0, 0.0}, {0.0, 1.0}};
                    for (int ai = 0; ai < 2; ai++) {
                        double hi = (ai == 0 ? spanX : spanY) + PAIR_GAP + 2.0;
                        double lo = 0.0;
                        if (!pairClearAt(axisDirs[ai][0] * hi, axisDirs[ai][1] * hi)) continue;
                        for (int bi = 0; bi < 10; bi++) {
                            double mid = 0.5 * (lo + hi);
                            if (pairClearAt(axisDirs[ai][0] * mid, axisDirs[ai][1] * mid)) hi = mid;
                            else lo = mid;
                        }
                        double sx = axisDirs[ai][0] * hi, sy = axisDirs[ai][1] * hi;
                        std::vector<MacroMember> m4 = {
                            {tA, 0.0, 0.0, q0.theta},
                            {tA, q1.cx, q1.cy, q1.theta},
                            {tA, sx, sy, q0.theta},
                            {tA, q1.cx + sx, q1.cy + sy, q1.theta}
                        };
                        std::vector<P> pts4;
                        for (const auto& mm : m4) {
                            PlacedPiece pp; pp.type = tA; pp.setPose(A, mm.relX, mm.relY, mm.relTheta);
                            appendPieceBoundarySample(A, pp, pts4);
                        }
                        CanonicalMBR cm4 = computeCanonicalMBR(pts4);
                        double eff4 = cm4.area / (4.0 * mbrAreas[tA]);
                        if (eff4 < best4Eff) {
                            best4Eff = eff4;
                            best4MBR = cm4.area;
                            best4Members = std::move(m4);
                        }
                    }
                    if (!best4Members.empty() && verifyMacroMembers(in, best4Members, PAIR_GAP)) {
                        MacroPiece mp4;
                        mp4.members = std::move(best4Members);
                        mp4.typeCounts.assign(numTypes, 0);
                        mp4.typeCounts[tA] = 4;
                        mp4.totalArea = 4.0 * A.area;
                        mp4.effRatio = best4Eff;
                        mp4.areaSaved = std::max(0.0, 4.0 * mbrAreas[tA] - best4MBR);
                        mp4.isCavity = false;
                        mp4.isLattice4 = true;
                        if (buildMacroRotations(in, mp4, res, dil, realNX, NY)) {
                            // Keep 2x2 lattice clusters reasonable size (<= 35% of sheet length)
                            if (mp4.rots[0].w * res <= in.L * 0.35 && mp4.rots[0].h * res <= in.W + 1.0) {
                                lib.pairMacros.push_back(std::move(mp4));
                            }
                        }
                    }
                }
            }
        }
    }

    std::sort(lib.cavityMacros.begin(), lib.cavityMacros.end(),
              [](const MacroPiece& a, const MacroPiece& b) { return a.areaSaved > b.areaSaved; });
    std::sort(lib.pairMacros.begin(), lib.pairMacros.end(),
              [](const MacroPiece& a, const MacroPiece& b) { return a.areaSaved > b.areaSaved; });

    return lib;
}

// ============================================================================
// Composite-Aware BLF (packs selected MacroPieces + remaining singletons)
// ============================================================================
struct CompositeOrderItem {
    bool isMacro = false;
    int idx = 0;  // index into activeMacros, or piece type index
    double area = 0.0;
};

struct CompositePlaced {
    bool isMacro = false;
    int idx = 0;
    int rot = 0;
    int x = 0;
    int y = 0;
};

// Build 4 diverse, non-conflicting macro plans:
// Plan 0: Raw unclustered
// Plan 1: ALL Same-Type 180° pairs (zero conflicts across types!)
// Plan 2: Best Disjoint Greedy (Cavity + Cross + Same ranked by total set savings)
// Plan 3: Cavity + Top-3 Biggest Same-Type pairs (keeps medium/small pieces flexible)
inline std::vector<std::vector<const MacroPiece*>> buildDiverseMacroPlans(
    const InputData& in,
    const MacroLibrary& macros) {
    std::vector<std::vector<const MacroPiece*>> plans;
    plans.push_back({});  // Plan 0: raw

    // Plan 1: Best Single-Type macro per piece type (180° pair OR 0° spoon pair/k-stack; keep 2x2 lattice for Plan 2!)
    std::vector<const MacroPiece*> bestForType(in.pieces.size(), nullptr);
    std::vector<double> bestTypeSavings(in.pieces.size(), -1.0);
    for (const auto& m : macros.pairMacros) {
        if (m.members.size() < 2 || m.isLattice4) continue;
        int t0 = m.members[0].type;
        bool sameType = true;
        for (size_t i = 1; i < m.members.size(); i++) {
            if (m.members[i].type != t0) { sameType = false; break; }
        }
        if (!sameType) continue;
        double perPieceSaved = m.areaSaved / (double)m.members.size();
        if (perPieceSaved > bestTypeSavings[t0]) {
            bestTypeSavings[t0] = perPieceSaved;
            bestForType[t0] = &m;
        }
    }
    std::vector<const MacroPiece*> allSame;
    for (size_t t = 0; t < in.pieces.size(); t++) {
        if (bestForType[t]) allSame.push_back(bestForType[t]);
    }
    std::sort(allSame.begin(), allSame.end(),
              [](const MacroPiece* a, const MacroPiece* b) { return a->areaSaved > b->areaSaved; });
    if (!allSame.empty()) {
        plans.push_back(allSame);
    }

    // Plan 2: Best Disjoint Greedy (Cavity + Cross + Same) ranked by per-set area saved
    struct RankedMacro {
        const MacroPiece* ptr;
        double score;
    };
    std::vector<RankedMacro> pool;
    auto pushPool = [&](const MacroPiece& m) {
        int copiesIn2Sets = INT_MAX;
        for (size_t t = 0; t < in.pieces.size(); t++) {
            if (m.typeCounts[t] > 0) {
                copiesIn2Sets = std::min(copiesIn2Sets, (2 * in.pieces[t].quantity) / m.typeCounts[t]);
            }
        }
        if (copiesIn2Sets <= 0 || copiesIn2Sets == INT_MAX) copiesIn2Sets = 1;
        pool.push_back({&m, m.areaSaved * (double)copiesIn2Sets});
    };
    for (const auto& m : macros.cavityMacros) pushPool(m);
    for (const auto& m : macros.pairMacros) pushPool(m);
    std::sort(pool.begin(), pool.end(),
              [](const RankedMacro& a, const RankedMacro& b) { return a.score > b.score; });

    std::vector<uint8_t> usedType(in.pieces.size(), 0);
    std::vector<const MacroPiece*> disjointPlan;
    for (const auto& rm : pool) {
        bool conflict = false;
        for (size_t t = 0; t < in.pieces.size(); t++) {
            if (rm.ptr->typeCounts[t] > 0 && usedType[t]) {
                conflict = true;
                break;
            }
        }
        if (!conflict) {
            disjointPlan.push_back(rm.ptr);
            for (size_t t = 0; t < in.pieces.size(); t++) {
                if (rm.ptr->typeCounts[t] > 0) usedType[t] = 1;
            }
        }
    }
    if (!disjointPlan.empty() && disjointPlan != allSame) {
        plans.push_back(std::move(disjointPlan));
    }

    // Plan 3: Cavity + Top-3 largest Same-Type pairs (leaves medium/small singletons free)
    std::vector<const MacroPiece*> topPlan;
    for (const auto& m : macros.cavityMacros) topPlan.push_back(&m);
    for (size_t i = 0; i < std::min<size_t>(allSame.size(), 3); i++) {
        // Skip if a cavity macro already consumes this type
        bool usedByCav = false;
        for (const auto* cm : macros.cavityMacros.empty() ? std::vector<const MacroPiece*>{} : topPlan) {
            if (cm->isCavity) {
                for (size_t t = 0; t < in.pieces.size(); t++) {
                    if (cm->typeCounts[t] > 0 && allSame[i]->typeCounts[t] > 0) usedByCav = true;
                }
            }
        }
        if (!usedByCav) topPlan.push_back(allSame[i]);
    }
    if (!topPlan.empty() && topPlan != allSame &&
        (plans.size() < 3 || topPlan != plans.back())) {
        plans.push_back(std::move(topPlan));
    }

    return plans;
}

inline std::vector<CompositeOrderItem> buildCompositeOrder(
    const InputData& in,
    const std::vector<RasterType>& rTypes,
    const std::vector<const MacroPiece*>& macros,
    int nSets,
    int sortMode,
    std::mt19937* rng = nullptr,
    double noise = 0.0,
    double macroFillFrac = 1.0) {
    int numTypes = (int)in.pieces.size();
    std::vector<int> rem(numTypes, 0);
    for (int t = 0; t < numTypes; t++) rem[t] = nSets * in.pieces[t].quantity;

    struct SortItem {
        CompositeOrderItem item;
        double key;
        double hMm;
    };
    std::vector<SortItem> sItems;

    auto polyShortDimMm = [](const Poly& T) {
        if (T.isCircle) return 2.0 * T.radius;
        CanonicalMBR cm = computeCanonicalMBR(T.hull);
        double cM = std::cos(cm.angle), sM = std::sin(cm.angle);
        double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18;
        for (P pt : T.hull) {
            double rx = cM * pt.x - sM * pt.y, ry = sM * pt.x + cM * pt.y;
            if (rx < x0) x0 = rx;
            if (rx > x1) x1 = rx;
            if (ry < y0) y0 = ry;
            if (ry > y1) y1 = ry;
        }
        return std::min(x1 - x0, y1 - y0);
    };

    for (size_t m = 0; m < macros.size(); m++) {
        const MacroPiece* mp = macros[m];
        if (!mp || mp->rots.empty()) continue;
        int maxCopies = INT_MAX;
        for (int t = 0; t < numTypes; t++) {
            if (mp->typeCounts[t] > 0) {
                maxCopies = std::min(maxCopies, rem[t] / mp->typeCounts[t]);
            }
        }
        if (maxCopies <= 0 || maxCopies == INT_MAX) continue;
        if (macroFillFrac < 0.999 && maxCopies >= 2) {
            maxCopies = std::max(1, (int)std::floor(maxCopies * macroFillFrac));
        }
        for (int t = 0; t < numTypes; t++) rem[t] -= maxCopies * mp->typeCounts[t];
        const Rast& r0 = mp->rots[0];
        double k = (sortMode == 0 || sortMode == 4) ? mp->totalArea
                 : (sortMode == 1) ? (double)r0.w * r0.h
                                   : (double)std::max(r0.w, r0.h);
        if (rng && noise > 0.0) {
            k *= 1.0 + noise * std::uniform_real_distribution<double>(-1.0, 1.0)(*rng);
        }
        for (int c = 0; c < maxCopies; c++) {
            sItems.push_back({{true, (int)m, mp->totalArea}, k, mp->shortDimMm});
        }
    }

    for (int t = 0; t < numTypes; t++) {
        if (rem[t] <= 0) continue;
        const Poly& T = in.pieces[t];
        const Rast& r0 = rTypes[t].rots[0];
        double k = (sortMode == 0 || sortMode == 4) ? T.area
                 : (sortMode == 1) ? (double)r0.w * r0.h
                                   : (double)std::max(r0.w, r0.h);
        if (rng && noise > 0.0) {
            k *= 1.0 + noise * std::uniform_real_distribution<double>(-1.0, 1.0)(*rng);
        }
        double hMm = (sortMode == 4) ? polyShortDimMm(T) : 0.0;
        for (int c = 0; c < rem[t]; c++) {
            sItems.push_back({{false, t, T.area}, k, hMm});
        }
    }

    std::stable_sort(sItems.begin(), sItems.end(),
                     [](const SortItem& a, const SortItem& b) { return a.key > b.key; });

    std::vector<CompositeOrderItem> out;
    out.reserve(sItems.size());

    if (sortMode == 4 && sItems.size() > 4 && sItems.size() <= 360) {
        // W-Knapsack Mixed-Column Ordering: pack vertical strip columns whose heights sum close to W!
        double smallThresh = std::max(55.0, in.W * 0.055);
        std::vector<uint8_t> used(sItems.size(), 0);
        std::vector<size_t> colPool, smallPool;
        for (size_t i = 0; i < sItems.size(); i++) {
            if (sItems[i].hMm >= smallThresh && sItems[i].hMm <= in.W + 1e-6) colPool.push_back(i);
            else smallPool.push_back(i);
        }
        for (size_t anchorPos = 0; anchorPos < colPool.size(); anchorPos++) {
            size_t ai = colPool[anchorPos];
            if (used[ai]) continue;
            used[ai] = 1;
            out.push_back(sItems[ai].item);
            double remW = in.W - (sItems[ai].hMm + 1.05);
            // Greedily complete vertical column to [0.95*W, W] choosing best-fitting height
            while (remW >= smallThresh) {
                size_t bestIdx = SIZE_MAX;
                double bestScore = -1e30;
                for (size_t pi = anchorPos + 1; pi < colPool.size(); pi++) {
                    size_t ci = colPool[pi];
                    if (used[ci]) continue;
                    double need = sItems[ci].hMm + 1.05;
                    if (need <= remW + 1e-6) {
                        // Strongly prefer items that fill remaining strip height tightly (largest h that fits)
                        double sc = need * 2.0 + std::sqrt(std::max(1.0, sItems[ci].item.area)) * 0.1;
                        if (rng && noise > 0.0) {
                            sc *= 1.0 + 0.5 * noise * std::uniform_real_distribution<double>(-1.0, 1.0)(*rng);
                        }
                        if (sc > bestScore) {
                            bestScore = sc;
                            bestIdx = ci;
                        }
                    }
                }
                if (bestIdx == SIZE_MAX) break;
                used[bestIdx] = 1;
                out.push_back(sItems[bestIdx].item);
                remW -= (sItems[bestIdx].hMm + 1.05);
            }
        }
        for (size_t si : smallPool) out.push_back(sItems[si].item);
        return out;
    }

    for (const auto& si : sItems) out.push_back(si.item);
    return out;
}

inline MacroLibrary rerasterizeMacroLibrary(const InputData& in,
                                            const MacroLibrary& src,
                                            double res, double dil,
                                            int realNX, int NY) {
    MacroLibrary dst;
    for (const auto& m : src.cavityMacros) {
        MacroPiece cp = m;
        if (buildMacroRotations(in, cp, res, dil, realNX, NY)) {
            dst.cavityMacros.push_back(std::move(cp));
        }
    }
    for (const auto& m : src.pairMacros) {
        MacroPiece cp = m;
        if (buildMacroRotations(in, cp, res, dil, realNX, NY)) {
            dst.pairMacros.push_back(std::move(cp));
        }
    }
    return dst;
}

template <typename NowFn>
inline BLFResult runCompositeOrderBLFPrepared(const InputData& in,
                                              const std::vector<RasterType>& rTypes,
                                              const std::vector<const MacroPiece*>& macros,
                                              Sheet& sheet,
                                              const std::vector<CompositeOrderItem>& items,
                                              int crit,
                                              double lam,
                                              int rotMode,
                                              bool abortOnFail,
                                              int maxColsLimit,
                                              double res,
                                              std::vector<PlacedPiece>& outPieces,
                                              double deadlineSec,
                                              NowFn&& nowFn,
                                              const std::vector<std::vector<uint8_t>>* macroMask = nullptr,
                                              std::vector<CompositePlaced>* outCPlaced = nullptr,
                                              int yMode = 0) {
    BLFResult resInfo;
    outPieces.clear();
    if (outCPlaced) outCPlaced->clear();
    int numTypes = (int)in.pieces.size();

    std::vector<std::vector<std::pair<int, int>>> macroFr(macros.size());
    for (size_t m = 0; m < macros.size(); m++) {
        macroFr[m].assign(macros[m]->rots.size(), {0, 0});
    }
    std::vector<std::vector<std::pair<int, int>>> singleFr(numTypes);
    for (int t = 0; t < numTypes; t++) {
        singleFr[t].assign(rTypes[t].rots.size(), {0, 0});
    }

    resInfo.allPlaced = true;
    double sumWX = 0.0;
    int colCap = std::min(sheet.NX, maxColsLimit);
    std::vector<CompositePlaced> cPlaced;
    cPlaced.reserve(items.size());

    for (size_t idx = 0; idx < items.size(); idx++) {
        if ((idx & 63) == 0 && nowFn() >= deadlineSec) {
            resInfo.allPlaced = false;
            resInfo.timedOut = true;
            resInfo.maxUsedX = sheet.maxUsedX;
            return resInfo;
        }
        const auto& it = items[idx];
        const std::vector<Rast>& rots = it.isMacro ? macros[it.idx]->rots : rTypes[it.idx].rots;
        auto& frVec = it.isMacro ? macroFr[it.idx] : singleFr[it.idx];
        int nr = (int)rots.size();
        int rotLim = nr;
        if (!it.isMacro) {
            int np = rTypes[it.idx].nPrimary;
            int na = rTypes[it.idx].nAxis;
            rotLim = (rotMode == 0) ? np : ((rotMode == 1) ? nr : std::min(nr, std::max(na, np + 4)));
        }

        int bestR = -1, bx = 0, by = 0;
        double bestKey = 1e30;
        bool wantTop = (yMode == 1) || (yMode == 2 && ((idx & 1) != 0));
        int bestY = wantTop ? -1 : INT_MAX;
        for (int k = 0; k < std::min(nr, rotLim); k++) {
            if (it.isMacro && macroMask && (size_t)it.idx < macroMask->size() &&
                (size_t)k < (*macroMask)[it.idx].size() && !(*macroMask)[it.idx][k]) {
                continue;
            }
            const Rast& R = rots[k];
            if (R.w > colCap || R.h > sheet.NY) continue;
            double off = (crit == 1) ? R.w : (crit == 2 ? R.w * 0.5 : 0.0);
            double bonusMax = lam * std::sqrt((double)R.cells);
            int xlim = colCap - R.w;
            int ylimAt = sheet.NY + 1;
            if (bestR >= 0) {
                double xl = bestKey + bonusMax - off;
                if (xl < -1e-9) continue;
                int xlimFloor = (int)std::floor(xl + 1e-9);
                if (xlimFloor < xlim) {
                    xlim = std::max(0, xlimFloor);
                    if (!wantTop && lam == 0.0 && std::fabs(xl - xlimFloor) < 1e-9) ylimAt = bestY;
                }
            }
            auto& fr = frVec[k];
            if (fr.first > xlim) continue;
            int x = 0, y = 0;
            bool findTimedOut = false;
            if (sheet.findWithDeadline(R, xlim, ylimAt, x, y, fr.first, fr.second,
                                       deadlineSec, nowFn, findTimedOut)) {
                if (wantTop) {
                    y = sheet.findTopInCol(R, x, y);
                }
                double key = x + off;
                if (lam > 0.0) {
                    double cChosen = sheet.contact(R, x, y);
                    if (!wantTop) {
                        int yTop = sheet.NY - R.h;
                        if (yTop > y && sheet.check(R, x, yTop) == 0) {
                            double cTop = sheet.contact(R, x, yTop);
                            if (cTop > cChosen + 0.04) {
                                cChosen = cTop;
                                y = yTop;
                            }
                        }
                    } else {
                        if (y > 0 && sheet.check(R, x, 0) == 0) {
                            double cBot = sheet.contact(R, x, 0);
                            if (cBot > cChosen + 0.04) {
                                cChosen = cBot;
                                y = 0;
                            }
                        }
                    }
                    key -= lam * cChosen * std::sqrt((double)R.cells);
                }
                bool yTieBetter = wantTop ? (y > bestY) : (y < bestY);
                if (key < bestKey - 1e-9 || (std::fabs(key - bestKey) <= 1e-9 && yTieBetter)) {
                    bestKey = key;
                    bestY = y;
                    bestR = k;
                    bx = x;
                    by = y;
                }
            }
            if (findTimedOut) {
                resInfo.allPlaced = false;
                resInfo.timedOut = true;
                resInfo.maxUsedX = sheet.maxUsedX;
                return resInfo;
            }
        }
        if (bestR < 0) {
            resInfo.allPlaced = false;
            if (abortOnFail) {
                resInfo.maxUsedX = sheet.maxUsedX;
                return resInfo;
            }
            continue;
        }
        const Rast& chosen = rots[bestR];
        sheet.place(chosen, bx, by);
        cPlaced.push_back({it.isMacro, it.idx, bestR, bx, by});
        resInfo.area += it.area;
        sumWX += it.area * (bx + 0.5 * chosen.w);
    }

    resInfo.maxUsedX = sheet.maxUsedX;
    resInfo.meanX = (resInfo.area > 0.0) ? (sumWX / resInfo.area) : 0.0;

    for (const auto& cp : cPlaced) {
        if (cp.isMacro) {
            unpackMacro(in, *macros[cp.idx], cp.rot, cp.x, cp.y, res, outPieces);
        } else {
            const Poly& T = in.pieces[cp.idx];
            const Rast& R = rTypes[cp.idx].rots[cp.rot];
            PlacedPiece pp;
            pp.type = cp.idx;
            pp.setPose(T, -0.5 + cp.x * res - R.ox, -0.5 + cp.y * res - R.oy, R.theta);
            outPieces.push_back(std::move(pp));
        }
    }
    if (outCPlaced) *outCPlaced = std::move(cPlaced);
    return resInfo;
}

template <typename NowFn>
inline BLFResult runCompositeBLFPrepared(const InputData& in,
                                         const std::vector<RasterType>& rTypes,
                                         const std::vector<const MacroPiece*>& macros,
                                         Sheet& sheet,
                                         int nSets,
                                         int sortMode,
                                         int crit,
                                         double lam,
                                         int rotMode,
                                         bool abortOnFail,
                                         int maxColsLimit,
                                         double res,
                                         std::vector<PlacedPiece>& outPieces,
                                         double deadlineSec,
                                         NowFn&& nowFn,
                                         std::mt19937* rng = nullptr,
                                         double noise = 0.0,
                                         double macroFillFrac = 1.0) {
    auto items = buildCompositeOrder(in, rTypes, macros, nSets, sortMode, rng, noise, macroFillFrac);
    return runCompositeOrderBLFPrepared(in, rTypes, macros, sheet, items, crit, lam, rotMode,
                                        abortOnFail, maxColsLimit, res, outPieces, deadlineSec, nowFn);
}

// ============================================================================
// Engine C: Interlocking Periodic Set-Block Tiling + 180° Super-Block + Tail Fill
// ============================================================================
inline bool blocksClearAtShift(const InputData& in,
                               const std::vector<PlacedPiece>& A,
                               SpatialGrid& gridA,
                               const std::vector<PlacedPiece>& B,
                               double dx, double gap,
                               std::vector<int>& neigh) {
    for (const auto& pb : B) {
        PlacedPiece sb = pb;
        sb.translateBy(dx, 0.0);
        gridA.query(sb.bbox, gap + 1e-4, neigh);
        const Poly& tB = in.pieces[sb.type];
        for (int ia : neigh) {
            const PlacedPiece& pa = A[ia];
            if (!hasClearance(in.pieces[pa.type], pa, tB, sb, gap)) {
                return false;
            }
        }
    }
    return true;
}

inline double findMinInterlockShift(const InputData& in,
                                    const std::vector<PlacedPiece>& A,
                                    const std::vector<PlacedPiece>& B,
                                    double gap) {
    double maxXA = 0.0, minXB = 1e30;
    for (const auto& p : A) if (p.bbox.x1 > maxXA) maxXA = p.bbox.x1;
    for (const auto& p : B) if (p.bbox.x0 < minXB) minXB = p.bbox.x0;
    double safeHi = (maxXA - minXB) + gap + 1e-4;

    SpatialGrid gridA;
    gridA.build(A, std::max(in.L, maxXA + 10.0), in.W);
    std::vector<int> neigh;

    // Step leftwards from known-safe safeHi until first collision (handles concavities safely!)
    double step = std::max(1.0, (maxXA + 1.0) * 0.025);
    double good = safeHi;
    double bad = -1.0;
    for (double x = safeHi - step; x >= -minXB; x -= step) {
        if (blocksClearAtShift(in, A, gridA, B, x, gap, neigh)) {
            good = x;
        } else {
            bad = x;
            break;
        }
    }
    if (bad < -minXB) bad = -minXB;
    if (!blocksClearAtShift(in, A, gridA, B, bad, gap, neigh)) {
        for (int it = 0; it < 20; it++) {
            double mid = 0.5 * (bad + good);
            if (blocksClearAtShift(in, A, gridA, B, mid, gap, neigh)) good = mid;
            else bad = mid;
        }
    }
    return good;
}

inline double findMinPeriodicPitch(const InputData& in,
                                   const std::vector<PlacedPiece>& B,
                                   double spanX, double gap) {
    double dx = findMinInterlockShift(in, B, B, gap);
    if (dx <= 1e-3) dx = spanX + gap + 1e-4;
    // Verify multi-step periodic clearance (B vs B + m*dx for m = 2 .. ceil(spanX/dx))
    SpatialGrid gridB;
    gridB.build(B, std::max(in.L, spanX + 10.0), in.W);
    std::vector<int> neigh;
    int maxM = (int)std::ceil((spanX + gap) / std::max(1.0, dx));
    if (maxM >= 2) {
        bool allClear = true;
        for (int m = 2; m <= maxM; m++) {
            if (!blocksClearAtShift(in, B, gridB, B, m * dx, gap, neigh)) {
                allClear = false;
                break;
            }
        }
        if (!allClear) {
            // Safely bisect between dx and spanX + gap
            double lo = dx, hi = spanX + gap + 1e-4;
            for (int it = 0; it < 16; it++) {
                double mid = 0.5 * (lo + hi);
                bool ok = true;
                int mm = (int)std::ceil((spanX + gap) / std::max(1.0, mid));
                for (int m = 1; m <= mm; m++) {
                    if (!blocksClearAtShift(in, B, gridB, B, m * mid, gap, neigh)) {
                        ok = false;
                        break;
                    }
                }
                if (ok) hi = mid;
                else lo = mid;
            }
            dx = hi;
        }
    }
    return dx;
}

inline std::vector<PlacedPiece> rotateBlock180(const InputData& in,
                                               const std::vector<PlacedPiece>& B) {
    std::vector<PlacedPiece> out;
    out.reserve(B.size());
    double minX = 1e30;
    for (const auto& p : B) {
        PlacedPiece q;
        q.type = p.type;
        q.setPose(in.pieces[p.type], -p.cx, in.W - p.cy, p.theta + M_PI);
        if (q.bbox.x0 < minX) minX = q.bbox.x0;
        out.push_back(std::move(q));
    }
    for (auto& q : out) {
        q.translateBy(-minX, 0.0);
        q.rebuildFromPose(in.pieces[q.type]);
    }
    return out;
}

inline void normalizeBlockLeft(const InputData& in, std::vector<PlacedPiece>& B, double& spanX) {
    double minX = 1e30, maxX = -1e30;
    for (const auto& p : B) {
        if (p.bbox.x0 < minX) minX = p.bbox.x0;
        if (p.bbox.x1 > maxX) maxX = p.bbox.x1;
    }
    if (minX > 1e-9 || minX < -1e-9) {
        for (auto& p : B) {
            p.translateBy(-minX, 0.0);
            p.rebuildFromPose(in.pieces[p.type]);
        }
        maxX -= minX;
    }
    spanX = maxX;
}

struct TilingResult {
    int nSets = 0;
    double maxX = 1e30;
    std::vector<PlacedPiece> layout;
};

template <typename NowFn>
inline TilingResult solvePeriodicTiling(const InputData& in,
                                        const std::vector<RasterType>& rTypes,
                                        const MacroLibrary& macros,
                                        double res,
                                        int realNX, int NY,
                                        int ub,
                                        double deadlineSec,
                                        NowFn&& nowFn) {
    TilingResult best;
    if (ub < 2 || in.pieces.empty()) return best;

    int setPcs = 0;
    for (const auto& T : in.pieces) setPcs += T.quantity;

    auto macroPlans = buildDiverseMacroPlans(in, macros);

    // Block sizes k to test: prioritize k=2 FIRST so q=1 piece types can form same-type pairs!
    std::vector<int> ks;
    if (ub >= 4 && 2 * setPcs <= 140) ks.push_back(2);
    ks.push_back(1);
    if (ub >= 8 && 3 * setPcs <= 140) ks.push_back(3);
    if (ub >= 12 && 4 * setPcs <= 140) ks.push_back(4);

    int maxItemW = 1;
    for (const auto& rt : rTypes) {
        for (const auto& R : rt.rots) maxItemW = std::max(maxItemW, R.w);
    }
    for (const auto& m : macros.cavityMacros) {
        for (const auto& R : m.rots) maxItemW = std::max(maxItemW, R.w);
    }
    for (const auto& m : macros.pairMacros) {
        for (const auto& R : m.rots) maxItemW = std::max(maxItemW, R.w);
    }
    int blkNX = realNX;
    if (ub >= 40) {
        int estCols = (int)std::ceil(24.0 * (double)realNX / (double)ub) + maxItemW;
        blkNX = std::min(realNX, std::max(maxItemW * 5 + 128, estCols));
    }

    Sheet blockSheet;
    blockSheet.init(blkNX, NY);

    const double blockCfgs[4][3] = {
        {1, 2.0, 1},
        {0, 1.0, 0},
        {1, 0.5, 1},
        {2, 2.5, 1},
    };

    constexpr double TILE_GAP = 1.0002;
    std::mt19937 tileRng(314159u);

    auto tryBlockCandidate = [&](int k, std::vector<PlacedPiece>& blk) {
        double blkCompDeadline = std::min(deadlineSec, nowFn() + 0.25);
        compactLayout(in, blk, TILE_GAP, blkCompDeadline, nowFn, -1.0, 2);
        double spanX = 0.0;
        normalizeBlockLeft(in, blk, spanX);
        if (spanX > in.L + 1e-9 || spanX <= 1e-6) return;

        // ---- Mode 1: Direct periodic interlocking ----
        double dx1 = findMinPeriodicPitch(in, blk, spanX, TILE_GAP);
        int m1 = 1 + (int)std::floor((in.L - spanX + 1e-9) / dx1);
        int n1 = m1 * k;
        double maxX1 = spanX + (m1 - 1) * dx1;
        if (n1 > best.nSets || (n1 == best.nSets && maxX1 < best.maxX - 1.0)) {
            std::vector<PlacedPiece> tiled;
            tiled.reserve((size_t)m1 * blk.size());
            for (int rep = 0; rep < m1; rep++) {
                double shift = rep * dx1;
                for (const auto& p : blk) {
                    PlacedPiece q = p;
                    q.translateBy(shift, 0.0);
                    q.rebuildFromPose(in.pieces[q.type]);
                    tiled.push_back(std::move(q));
                }
            }
            assignSequentialSetIds(in, tiled, 0);
            VerifyResult vr = verifySolution(in, tiled, 1.0 - 1e-7);
            if (vr.valid && vr.nSets == n1) {
                best.nSets = n1;
                best.maxX = vr.maxX;
                best.layout = std::move(tiled);
                if (best.nSets >= ub) return;
            }
        }

        // ---- Mode 2: Alternating 180°-rotated super-block (B, Rot180(B)) ----
        if (nowFn() < deadlineSec && 2 * k <= ub && spanX * 1.2 < in.L) {
            std::vector<PlacedPiece> blk180 = rotateBlock180(in, blk);
            double dxAB = findMinInterlockShift(in, blk, blk180, TILE_GAP);
            std::vector<PlacedPiece> superBlk;
            superBlk.reserve(blk.size() * 2);
            superBlk.insert(superBlk.end(), blk.begin(), blk.end());
            for (const auto& p : blk180) {
                PlacedPiece q = p;
                q.translateBy(dxAB, 0.0);
                q.rebuildFromPose(in.pieces[q.type]);
                superBlk.push_back(std::move(q));
            }
            double spanS = 0.0;
            normalizeBlockLeft(in, superBlk, spanS);
            if (spanS <= in.L + 1e-9) {
                double dx2 = findMinPeriodicPitch(in, superBlk, spanS, TILE_GAP);
                int m2 = 1 + (int)std::floor((in.L - spanS + 1e-9) / dx2);
                double lastS = spanS + (m2 - 1) * dx2;
                bool addTrail = false;
                double trailShift = 0.0;
                if (lastS + 1.0 < in.L) {
                    double dxTrail = findMinInterlockShift(in, superBlk, blk, TILE_GAP);
                    trailShift = (m2 - 1) * dx2 + dxTrail;
                    if (trailShift + spanX <= in.L + 1e-9) addTrail = true;
                }
                int n2 = m2 * (2 * k) + (addTrail ? k : 0);
                double maxX2 = addTrail ? (trailShift + spanX) : lastS;
                if (n2 > best.nSets || (n2 == best.nSets && maxX2 < best.maxX - 1.0)) {
                    std::vector<PlacedPiece> tiled;
                    tiled.reserve((size_t)m2 * superBlk.size() + (addTrail ? blk.size() : 0));
                    for (int rep = 0; rep < m2; rep++) {
                        double shift = rep * dx2;
                        for (const auto& p : superBlk) {
                            PlacedPiece q = p;
                            q.translateBy(shift, 0.0);
                            q.rebuildFromPose(in.pieces[q.type]);
                            tiled.push_back(std::move(q));
                        }
                    }
                    if (addTrail) {
                        for (const auto& p : blk) {
                            PlacedPiece q = p;
                            q.translateBy(trailShift, 0.0);
                            q.rebuildFromPose(in.pieces[q.type]);
                            tiled.push_back(std::move(q));
                        }
                    }
                    assignSequentialSetIds(in, tiled, 0);
                    VerifyResult vr = verifySolution(in, tiled, 1.0 - 1e-7);
                    if (vr.valid && vr.nSets == n2) {
                        best.nSets = n2;
                        best.maxX = vr.maxX;
                        best.layout = std::move(tiled);
                    }
                }
            }
        }
    };

    struct RawBlockCand {
        double rasterSpan = 1e30;
        std::vector<PlacedPiece> blk;
    };

    for (int k : ks) {
        if (nowFn() >= deadlineSec || best.nSets >= ub) break;
        std::vector<RawBlockCand> cands;
        auto pushCand = [&](double rSpan, std::vector<PlacedPiece>&& blk) {
            if (cands.size() < 6 || rSpan < cands.back().rasterSpan) {
                cands.push_back({rSpan, std::move(blk)});
                std::sort(cands.begin(), cands.end(),
                          [](const RawBlockCand& a, const RawBlockCand& b) {
                              return a.rasterSpan < b.rasterSpan;
                          });
                if (cands.size() > 6) cands.pop_back();
            }
        };

        for (size_t pi = 0; pi < macroPlans.size() && nowFn() < deadlineSec; pi++) {
            int cfgLim = (pi <= 2 || k <= 2) ? 4 : 2;
            for (int ci = 0; ci < cfgLim && nowFn() < deadlineSec; ci++) {
                blockSheet.reset();
                std::vector<PlacedPiece> blk;
                BLFResult br = runCompositeBLFPrepared(
                    in, rTypes, macroPlans[pi], blockSheet,
                    k, 0, (int)blockCfgs[ci][0], blockCfgs[ci][1], (int)blockCfgs[ci][2],
                    true, blkNX, res, blk, deadlineSec, nowFn);
                if (!br.allPlaced || blk.empty() || br.maxUsedX < 0) continue;
                pushCand((br.maxUsedX + 1) * res, std::move(blk));
            }
            if (k <= 2 && pi < 3) {
                if (setPcs >= 6 && nowFn() < deadlineSec) {
                    // Dedicated deterministic W-Knapsack mixed-column trial for multi-piece sets
                    blockSheet.reset();
                    std::vector<PlacedPiece> blk;
                    BLFResult br = runCompositeBLFPrepared(
                        in, rTypes, macroPlans[pi], blockSheet,
                        k, 4, 1, 1.5, 1, true, blkNX, res, blk, deadlineSec, nowFn);
                    if (br.allPlaced && !blk.empty() && br.maxUsedX >= 0) {
                        pushCand((br.maxUsedX + 1) * res, std::move(blk));
                    }
                }
                int randTrials = (k == 2) ? 5 : 4;
                for (int rt = 0; rt < randTrials && nowFn() < deadlineSec; rt++) {
                    blockSheet.reset();
                    std::vector<PlacedPiece> blk;
                    int crit = (int)(tileRng() % 3);
                    double lam = (double)(tileRng() % 7) * 0.5;
                    int sm = (int)(tileRng() % 3);
                    BLFResult br = runCompositeBLFPrepared(
                        in, rTypes, macroPlans[pi], blockSheet,
                        k, sm, crit, lam, 1,
                        true, blkNX, res, blk, deadlineSec, nowFn, &tileRng, 0.22);
                    if (!br.allPlaced || blk.empty() || br.maxUsedX < 0) continue;
                    pushCand((br.maxUsedX + 1) * res, std::move(blk));
                }
            }
        }

        // Only run exact compaction + Rot180 + pitch search on top 6 tightest blocks for this k!
        for (auto& rc : cands) {
            if (nowFn() >= deadlineSec || best.nSets >= ub) break;
            tryBlockCandidate(k, rc.blk);
        }
    }

    // ---- Global compaction + Fast Incremental Multi-Set Tail & Cavity Fill ----
    if (best.nSets > 0 && best.nSets < ub && nowFn() < deadlineSec) {
        double compDl = std::min(deadlineSec, nowFn() + 0.60);
        std::vector<PlacedPiece> comp = best.layout;
        compactLayout(in, comp, 1.00015, compDl, nowFn, -1.0, 2);
        VerifyResult vr = verifySolution(in, comp, 1.0 - 1e-7);
        if (vr.valid && vr.nSets == best.nSets) {
            best.layout = std::move(comp);
            best.maxX = vr.maxX;
        }

        // Rasterize compacted layout ONCE, then greedily place extra complete sets incrementally!
        if (blockSheet.NX != realNX) blockSheet.init(realNX, NY);
        else blockSheet.reset();
        Sheet stepTrial;
        stepTrial.init(realNX, NY);
        for (const auto& pp : best.layout) {
            blockSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, res, 0.5005);
        }
        blockSheet.rebuildFuFromOcc();

        int extraAddedTotal = 0;
        std::vector<PlacedPiece> accLayout = best.layout;
        int accSets = best.nSets;
        while (accSets < ub && extraAddedTotal < 40 && nowFn() < deadlineSec) {
            bool added = false;
            for (size_t pi = 0; pi < std::min<size_t>(macroPlans.size(), 3) && !added && nowFn() < deadlineSec; pi++) {
                for (int ci = 0; ci < 2 && !added && nowFn() < deadlineSec; ci++) {
                    stepTrial.occ = blockSheet.occ;
                    stepTrial.fu = blockSheet.fu;
                    stepTrial.maxFree = blockSheet.maxFree;
                    stepTrial.highestOcc = blockSheet.highestOcc;
                    stepTrial.maxUsedX = blockSheet.maxUsedX;
                    stepTrial.maxDirtyX = blockSheet.maxDirtyX;
                    std::vector<PlacedPiece> extra;
                    BLFResult er = runCompositeBLFPrepared(
                        in, rTypes, macroPlans[pi], stepTrial,
                        1, 0, (int)blockCfgs[ci][0], blockCfgs[ci][1], (int)blockCfgs[ci][2],
                        true, realNX, res, extra, deadlineSec, nowFn);
                    if (er.allPlaced && !extra.empty()) {
                        std::swap(blockSheet, stepTrial);
                        assignSequentialSetIds(in, extra, accSets);
                        accLayout.insert(accLayout.end(), extra.begin(), extra.end());
                        accSets++;
                        extraAddedTotal++;
                        added = true;
                    }
                }
            }
            if (!added) break;
        }
        if (extraAddedTotal > 0) {
            double cdl = std::min(deadlineSec, nowFn() + 0.35);
            compactLayout(in, accLayout, 1.00015, cdl, nowFn);
            VerifyResult vrPlus = verifySolution(in, accLayout, 1.0 - 1e-7);
            if (vrPlus.valid && vrPlus.nSets > best.nSets) {
                best.layout = std::move(accLayout);
                best.nSets = vrPlus.nSets;
                best.maxX = vrPlus.maxX;
            }
        }
    }

    return best;
}

}  // namespace vainest
