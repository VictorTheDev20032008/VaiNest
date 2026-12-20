#pragma once

#include "geom.hpp"
#include "raster.hpp"
#include "compact.hpp"
#include "tiling.hpp"
#include "lanes.hpp"
#include "separate.hpp"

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

struct SearchOptions {
    double timeLimit = 110.0;
    double res = 1.0;
    int seed = 1;
    int threads = 1;
    int rotLevel = 12;
    int maxEvals = 0;
    bool fastTiebreak = false;
    int onlyCrit = -1;
    int onlyRm = 1;
    double onlyLam = 0.0;
};

struct SearchOutput {
    std::vector<PlacedPiece> layout;
    VerifyResult verify;
    int evals = 0;
    double tPrep = 0.0;
    double effRes = 1.0;
    double maxXBefore = 0.0;
    double maxXAfter = 0.0;
    int ub = 0;
};

namespace search_detail {

struct SharedBest {
    std::mutex mtx;
    std::atomic<int> bestN{0};
    std::atomic<int> totalEvals{0};
    std::atomic<bool> stopAll{false};
    double bestMaxX = 1e30;
    double lastImproveSec = 0.0;
    std::vector<PlacedPiece> bestLayout;
    VerifyResult bestVR;

    // Shared Near-Miss Pool for GLS Overlap Separator (layouts of targetN = bestN + 1 slightly > L)
    int nearTargetN = 0;
    double nearMaxX = 1e30;
    uint64_t nearVersion = 0;
    std::vector<PlacedPiece> nearLayout;

    bool tryCommit(const InputData& in,
                   std::vector<PlacedPiece>&& cand,
                   double verifyGap = 1.0 - 1e-7,
                   double curTimeSec = 0.0) {
        VerifyResult vr = verifySolution(in, cand, verifyGap);
        if (!vr.valid) return false;
        std::lock_guard<std::mutex> lk(mtx);
        int curN = bestN.load(std::memory_order_relaxed);
        if (vr.nSets > curN ||
            (vr.nSets == curN && vr.maxX < bestMaxX - 0.5)) {
            if (vr.nSets > curN) {
                lastImproveSec = curTimeSec;
                // Reset near-miss pool for the new higher target
                nearTargetN = vr.nSets + 1;
                nearMaxX = 1e30;
                nearLayout.clear();
                nearVersion++;
            }
            bestN.store(vr.nSets, std::memory_order_release);
            bestMaxX = vr.maxX;
            bestLayout = std::move(cand);
            bestVR = vr;
            return true;
        }
        return false;
    }

    void tryUpdateNearMiss(int targetN, double mx, const std::vector<PlacedPiece>& cand) {
        if (cand.empty() || mx <= 0.0) return;
        std::lock_guard<std::mutex> lk(mtx);
        if (targetN <= bestN.load(std::memory_order_relaxed)) return;
        if (targetN != nearTargetN || mx < nearMaxX - 1.5) {
            nearTargetN = targetN;
            nearMaxX = mx;
            nearLayout = cand;
            nearVersion++;
        }
    }

    bool fetchNearMiss(int targetN, uint64_t& lastVer,
                       std::vector<PlacedPiece>& outSeed, double& outMx) {
        std::lock_guard<std::mutex> lk(mtx);
        if (nearTargetN != targetN || nearLayout.empty()) return false;
        if (nearVersion == lastVer) return false;
        lastVer = nearVersion;
        outSeed = nearLayout;
        outMx = nearMaxX;
        return true;
    }

    bool peekBestNearMiss(int targetN, std::vector<PlacedPiece>& outSeed, double& outMx) {
        std::lock_guard<std::mutex> lk(mtx);
        if (nearTargetN != targetN || nearLayout.empty()) return false;
        outSeed = nearLayout;
        outMx = nearMaxX;
        return true;
    }
};

// Reinsert overflowing / rightmost tail pieces into ALL open pockets of a compacted layout
template <typename NowFn>
inline bool tryOverflowReinsert(const InputData& in,
                                const std::vector<RasterType>& fineRTypes,
                                double fineRes,
                                int fineRealNX,
                                int fineNY,
                                const std::vector<PlacedPiece>& compacted,
                                int targetN,
                                SharedBest& shared,
                                std::mt19937& rng,
                                double deadlineSec,
                                NowFn&& nowFn) {
    if (compacted.empty() || nowFn() >= deadlineSec) return false;

    // Collect indices sorted by bbox.x1 descending
    std::vector<int> byRight(compacted.size());
    std::iota(byRight.begin(), byRight.end(), 0);
    std::sort(byRight.begin(), byRight.end(), [&](int a, int b) {
        return compacted[a].bbox.x1 > compacted[b].bbox.x1;
    });

    // Lift all pieces with bbox.x1 > in.L plus a small buffer of rightmost pieces (up to 36 total)
    int overflowCnt = 0;
    for (int idx : byRight) {
        if (compacted[idx].bbox.x1 > in.L - 1e-9) overflowCnt++;
        else break;
    }
    if (overflowCnt == 0) return false;
    if (overflowCnt > 40) return false;  // too far over L for local tail reinsertion

    int liftCnt = std::min<int>((int)compacted.size(), std::max(overflowCnt + 8, std::min(overflowCnt * 2 + 4, 34)));
    std::vector<uint8_t> isLifted(compacted.size(), 0);
    std::vector<int> liftedTypes;
    liftedTypes.reserve((size_t)liftCnt);
    for (int k = 0; k < liftCnt; k++) {
        isLifted[byRight[k]] = 1;
        liftedTypes.push_back(compacted[byRight[k]].type);
    }

    std::vector<PlacedPiece> kept;
    kept.reserve(compacted.size() - (size_t)liftCnt);
    for (size_t i = 0; i < compacted.size(); i++) {
        if (!isLifted[i]) kept.push_back(compacted[i]);
    }

    Sheet rSheet;
    rSheet.init(fineRealNX, fineNY);
    for (const auto& pp : kept) {
        rSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, fineRes, 0.5003);
    }
    rSheet.rebuildFuFromOcc();
    Sheet snap = rSheet;
    std::vector<std::vector<std::pair<int, int>>> fr;

    // Sort lifted pieces largest-area first, then try 4 fast configs
    std::sort(liftedTypes.begin(), liftedTypes.end(), [&](int a, int b) {
        return in.pieces[a].area > in.pieces[b].area;
    });

    const double reCfgs[4][3] = {
        {1, 2.0, 1},
        {0, 1.0, 1},
        {2, 0.0, 1},
        {1, 3.0, 1},
    };

    std::vector<Placed> placedExtra;
    for (int ci = 0; ci < 4 && nowFn() < deadlineSec; ci++) {
        if (shared.bestN.load(std::memory_order_acquire) >= targetN) return false;
        rSheet = snap;
        std::vector<int> ord = liftedTypes;
        if (ci == 3 && ord.size() > 2) {
            // Mild local shuffle of lifted items
            for (size_t i = 0; i + 1 < ord.size(); i++) {
                if (rng() % 3 == 0) std::swap(ord[i], ord[i + 1]);
            }
        }
        BLFConfig cfg = makeBLFCfg(fineRTypes, (int)reCfgs[ci][0], (int)reCfgs[ci][2]);
        cfg.lam = reCfgs[ci][1];
        BLFResult er = runBLFPreparedEx(in, fineRTypes, rSheet, fr, ord, cfg, true,
                                        fineRealNX, placedExtra, deadlineSec, nowFn);
        if (er.timedOut) break;
        if (er.allPlaced) {
            std::vector<PlacedPiece> merged = kept;
            auto extraPP = toPlacedPieces(in, fineRTypes, fineRes, placedExtra, 0);
            merged.insert(merged.end(), extraPP.begin(), extraPP.end());
            assignSequentialSetIds(in, merged, 0);
            double cdl = std::min(deadlineSec, nowFn() + 0.18);
            compactLayout(in, merged, 1.0001, cdl, nowFn, in.L, 2);
            if (shared.tryCommit(in, std::move(merged), 1.0 - 1e-7)) {
                return true;
            }
        }
    }
    return false;
}

// Try converting extended-sheet BLF result into a valid [0, L] layout via:
// 1) Direct fit if rasterMaxX <= L
// 2) Continuous exact vector compaction rescue on [0, L_ext]
// 3) Overflow tail reinsertion into newly opened pockets across [0, L]
template <typename NowFn>
inline bool rescueAndCommit(const InputData& in,
                            const std::vector<RasterType>& fineRTypes,
                            double fineRes,
                            int fineRealNX,
                            int fineNY,
                            std::vector<PlacedPiece>&& cand,
                            int targetN,
                            double rasterMaxX,
                            double& bestTargetRasterX,
                            int& rescueCooldown,
                            SharedBest& shared,
                            std::mt19937& rng,
                            double deadlineSec,
                            NowFn&& nowFn,
                            bool allowCompactionRescue,
                            double maxRescueRatio = 1.13) {
    if (cand.empty()) return false;
    assignSequentialSetIds(in, cand, 0);

        // Direct fit inside [0, L]
    if (rasterMaxX <= in.L + 1e-9) {
        if (shared.tryCommit(in, std::move(cand), 1.0 - 1e-7, nowFn())) {
            return true;
        }
        return false;
    }

    bool isRecord = (rasterMaxX < bestTargetRasterX - 0.8);
    bool isNearBest = (rasterMaxX <= bestTargetRasterX + 25.0 && rescueCooldown <= 0);
    if (rescueCooldown > 0) rescueCooldown--;

    // Publish raw near-miss to SharedBest for GLS Overlap Separator if reasonably close
    if (rasterMaxX <= in.L * 1.12 && isRecord) {
        shared.tryUpdateNearMiss(targetN, rasterMaxX, cand);
    }

    // Extended-sheet Compaction Rescue + Overflow Reinsertion + GLS Handoff
    if (allowCompactionRescue && rasterMaxX <= in.L * maxRescueRatio &&
        (isRecord || isNearBest) && nowFn() < deadlineSec) {
        if (isRecord) bestTargetRasterX = rasterMaxX;
        rescueCooldown = 6;
        double compDl = std::min(deadlineSec, nowFn() + std::min(0.38, std::max(0.10, (deadlineSec - nowFn()) * 0.25)));
        double virtL = std::max(in.L, rasterMaxX + 5.0);
        compactLayout(in, cand, 1.00015, compDl, nowFn, virtL, 3);

        double mx = 0.0;
        for (const auto& p : cand) if (p.bbox.x1 > mx) mx = p.bbox.x1;
        if (mx <= in.L + 1e-9) {
            if (shared.tryCommit(in, std::move(cand), 1.0 - 1e-7, nowFn())) {
                return true;
            }
        } else if (mx <= in.L + 45.0 && nowFn() < deadlineSec) {
            double compDl2 = std::min(deadlineSec, nowFn() + 0.22);
            compactLayout(in, cand, 1.00005, compDl2, nowFn, mx + 2.0, 3);
            double mx2 = 0.0;
            for (const auto& p : cand) if (p.bbox.x1 > mx2) mx2 = p.bbox.x1;
            if (mx2 <= in.L + 1e-9) {
                if (shared.tryCommit(in, std::move(cand), 1.0 - 1e-7, nowFn())) {
                    return true;
                }
            }
            mx = mx2;
        }

        // Share compacted near-miss with the GLS Separator worker!
        if (mx > in.L + 1e-9 && mx <= in.L * 1.10) {
            shared.tryUpdateNearMiss(targetN, mx, cand);
        }

        // If still slightly overflowing after compaction, lift overflowing tail & reinsert into pockets!
        if (mx > in.L + 1e-9 && mx <= in.L + std::max(380.0, in.L * 0.085) && nowFn() < deadlineSec) {
            double reDl = std::min(deadlineSec, nowFn() + 0.30);
            if (tryOverflowReinsert(in, fineRTypes, fineRes, fineRealNX, fineNY,
                                    cand, targetN, shared, rng, reDl, nowFn)) {
                return true;
            }
        }
    }
    return false;
}

// Composite-Bulk + Unpacked-Singleton-Tail Ruin-and-Recreate:
// Keeps the dense paired bulk (x + w <= cutCol), breaks open remaining tail macros into flexible
// individual single pieces, and re-packs the tail using full 14-angle single-piece BLF!
template <typename NowFn>
inline BLFResult runCompositeUnpackedTailRR(const InputData& in,
                                            const std::vector<RasterType>& rTypes,
                                            const std::vector<const MacroPiece*>& macros,
                                            Sheet& sheet,
                                            std::vector<std::vector<std::pair<int, int>>>& frontier,
                                            const std::vector<CompositePlaced>& basePlaced,
                                            int targetN,
                                            double cutFrac,
                                            int maxColsLimit,
                                            double res,
                                            const BLFConfig& tailCfg,
                                            std::vector<PlacedPiece>& outPieces,
                                            std::mt19937& rng,
                                            double deadlineSec,
                                            NowFn&& nowFn) {
    BLFResult resInfo;
    sheet.reset();
    outPieces.clear();

    int maxX = 0;
    for (const auto& cp : basePlaced) {
        const Rast& R = cp.isMacro ? macros[cp.idx]->rots[cp.rot] : rTypes[cp.idx].rots[cp.rot];
        if (cp.x + R.w > maxX) maxX = cp.x + R.w;
    }
    int cutCol = (int)(maxX * cutFrac);

    std::vector<int> keptCounts(in.pieces.size(), 0);
    double keptArea = 0.0;
    for (const auto& cp : basePlaced) {
        const Rast& R = cp.isMacro ? macros[cp.idx]->rots[cp.rot] : rTypes[cp.idx].rots[cp.rot];
        if (cp.x + R.w <= cutCol) {
            sheet.place(R, cp.x, cp.y);
            if (cp.isMacro) {
                unpackMacro(in, *macros[cp.idx], cp.rot, cp.x, cp.y, res, outPieces);
                for (size_t t = 0; t < in.pieces.size(); t++) {
                    keptCounts[t] += macros[cp.idx]->typeCounts[t];
                }
                keptArea += macros[cp.idx]->totalArea;
            } else {
                const Poly& T = in.pieces[cp.idx];
                PlacedPiece pp;
                pp.type = cp.idx;
                pp.setPose(T, -0.5 + cp.x * res - R.ox, -0.5 + cp.y * res - R.oy, R.theta);
                outPieces.push_back(std::move(pp));
                keptCounts[cp.idx]++;
                keptArea += T.area;
            }
        }
    }

    // Build unpacked singleton tail order for ALL remaining pieces of targetN sets
    std::vector<std::pair<double, int>> tkey;
    std::uniform_real_distribution<double> ud(-0.20, 0.20);
    for (int t = 0; t < (int)in.pieces.size(); t++) {
        int rem = targetN * in.pieces[t].quantity - keptCounts[t];
        for (int c = 0; c < rem; c++) {
            tkey.push_back({in.pieces[t].area * (1.0 + ud(rng)), t});
        }
    }
    std::stable_sort(tkey.begin(), tkey.end(),
                     [](const auto& a, const auto& b) { return a.first > b.first; });
    std::vector<int> tailOrder;
    tailOrder.reserve(tkey.size());
    for (const auto& kv : tkey) tailOrder.push_back(kv.second);

    std::vector<Placed> tailPlaced;
    resInfo = runBLFPreparedEx(in, rTypes, sheet, frontier, tailOrder, tailCfg, false,
                               maxColsLimit, tailPlaced, deadlineSec, nowFn);
    resInfo.area += keptArea;
    auto tailPP = toPlacedPieces(in, rTypes, res, tailPlaced, 0);
    outPieces.insert(outPieces.end(), tailPP.begin(), tailPP.end());
    return resInfo;
}

inline double makespanScore(const BLFResult& br, double res, double fullTargetArea) {
    if (br.allPlaced && br.maxUsedX >= 0) {
        double rx = (br.maxUsedX + 1) * res - 0.5;
        return 1e12 - rx - 0.03 * (br.meanX * res);
    }
    return br.area - fullTargetArea - 0.01 * (br.meanX * res);
}

template <typename NowFn>
inline BLFResult runTailRuinRecreate(const InputData& in,
                                     const std::vector<RasterType>& rTypes,
                                     Sheet& sheet,
                                     std::vector<std::vector<std::pair<int, int>>>& frontier,
                                     const std::vector<Placed>& basePlaced,
                                     const std::vector<int>& fullOrder,
                                     const BLFConfig& cfg,
                                     double cutFrac,
                                     int maxColsLimit,
                                     std::vector<Placed>& outPlaced,
                                     std::mt19937& rng,
                                     double deadlineSec,
                                     NowFn&& nowFn) {
    BLFResult res;
    sheet.reset();
    outPlaced.clear();

    int maxX = 0;
    for (const auto& p : basePlaced) {
        int ex = p.x + rTypes[p.type].rots[p.rot].w;
        if (ex > maxX) maxX = ex;
    }
    int cutCol = (int)(maxX * cutFrac);

    std::vector<int> keptCounts(in.pieces.size(), 0);
    double keptArea = 0.0;
    for (const auto& p : basePlaced) {
        const Rast& R = rTypes[p.type].rots[p.rot];
        if (p.x + R.w <= cutCol) {
            sheet.place(R, p.x, p.y);
            outPlaced.push_back(p);
            keptCounts[p.type]++;
            keptArea += in.pieces[p.type].area;
        }
    }

    std::vector<int> needCounts(in.pieces.size(), 0);
    for (int t : fullOrder) needCounts[t]++;
    std::vector<int> tailOrder;
    tailOrder.reserve(fullOrder.size());
    for (int t = 0; t < (int)in.pieces.size(); t++) {
        int rem = needCounts[t] - keptCounts[t];
        for (int c = 0; c < rem; c++) tailOrder.push_back(t);
    }

    std::vector<std::pair<double, int>> tkey;
    tkey.reserve(tailOrder.size());
    std::uniform_real_distribution<double> ud(-0.22, 0.22);
    for (int t : tailOrder) {
        tkey.push_back({in.pieces[t].area * (1.0 + ud(rng)), t});
    }
    std::stable_sort(tkey.begin(), tkey.end(),
                     [](const auto& a, const auto& b) { return a.first > b.first; });
    tailOrder.clear();
    for (const auto& kv : tkey) tailOrder.push_back(kv.second);

    std::vector<Placed> tailPlaced;
    res = runBLFPreparedEx(in, rTypes, sheet, frontier, tailOrder, cfg, false,
                           maxColsLimit, tailPlaced, deadlineSec, nowFn);
    res.area += keptArea;
    outPlaced.insert(outPlaced.end(), tailPlaced.begin(), tailPlaced.end());
    return res;
}

inline std::vector<std::vector<const MacroPiece*>> makeMacroPlans(const MacroLibrary& macros) {
    std::vector<std::vector<const MacroPiece*>> plans;
    plans.push_back({});  // 0: raw unclustered
    if (!macros.cavityMacros.empty()) {
        std::vector<const MacroPiece*> p;
        for (const auto& m : macros.cavityMacros) p.push_back(&m);
        plans.push_back(std::move(p));
    }
    if (!macros.pairMacros.empty()) {
        std::vector<const MacroPiece*> p;
        for (size_t i = 0; i < std::min<size_t>(macros.pairMacros.size(), 6); i++) {
            p.push_back(&macros.pairMacros[i]);
        }
        plans.push_back(std::move(p));
    }
    if (!macros.cavityMacros.empty() && !macros.pairMacros.empty()) {
        std::vector<const MacroPiece*> p;
        for (const auto& m : macros.cavityMacros) p.push_back(&m);
        for (size_t i = 0; i < std::min<size_t>(macros.pairMacros.size(), 4); i++) {
            p.push_back(&macros.pairMacros[i]);
        }
        plans.push_back(std::move(p));
    }
    return plans;
}

inline std::vector<std::pair<int, BLFConfig>> makeDefaultStarts(
    const std::vector<RasterType>& rTypes,
    const SearchOptions& opt) {
    std::vector<std::pair<int, BLFConfig>> starts;
    if (opt.onlyCrit >= 0) {
        BLFConfig c = makeBLFCfg(rTypes, opt.onlyCrit, opt.onlyRm);
        c.lam = opt.onlyLam;
        starts.push_back({0, std::move(c)});
    } else {
        // {crit, rotMode, lam, sortMode, yMode}
        const double C[][5] = {
            {1, 0, 2.0, 0, 0}, {1, 1, 2.0, 0, 0}, {0, 0, 1.0, 0, 0}, {2, 1, 1.0, 0, 0},
            {0, 1, 0.5, 0, 0}, {0, 0, 3.0, 0, 0}, {1, 1, 1.5, 0, 2}, {0, 1, 0.5, 1, 2},
            {1, 1, 2.0, 1, 0}, {1, 2, 1.5, 3, 0}, {1, 1, 1.5, 4, 0}, {0, 1, 1.0, 4, 2}
        };
        for (const auto& r : C) {
            BLFConfig c = makeBLFCfg(rTypes, (int)r[0], (int)r[1]);
            c.lam = r[2];
            c.yMode = (int)r[4];
            starts.push_back({(int)r[3], std::move(c)});
        }
    }
    return starts;
}

}  // namespace search_detail

// ============================================================================
// Main Portfolio Orchestrator (Dual-Resolution + Multi-Threaded / Deterministic)
// ============================================================================
template <typename NowFn>
inline SearchOutput solvePortfolio(const InputData& in,
                                   const SearchOptions& opt,
                                   NowFn&& nowFn) {
    SearchOutput out;
    out.ub = (in.setArea > 0.0) ? (int)std::floor(in.L * in.W / in.setArea + 1e-9) : 0;

    // 1. Fine shared read-only RasterContext (int16_t fu, 15% virtual extended length)
    double xScale = (opt.onlyCrit >= 0) ? 1.0 : 1.15;
    RasterContext fineCtx;
    initRasterContext(in, fineCtx, opt.res, opt.rotLevel, 0.502, xScale);
    int fineRealNX = std::clamp((int)std::floor((in.L + 1.0) / fineCtx.res + 1e-9), 1, fineCtx.NX);
    int fineExtNX = fineCtx.NX;
    out.effRes = fineCtx.res;

    // Optional L3-resident Coarse Context (2.0 mm, ~8x faster BLF!) for large sheets
    bool hasCoarse = (opt.onlyCrit < 0 && fineCtx.res <= 1.25 && in.L >= 2000.0 && in.W >= 500.0);
    RasterContext coarseCtx;
    int coarseRealNX = 0, coarseExtNX = 0;
    std::vector<RasterType> sepRTypes;
    if (hasCoarse) {
        initRasterContext(in, coarseCtx, 2.0, opt.rotLevel, 0.502, 1.18);
        coarseRealNX = std::clamp((int)std::floor((in.L + 1.0) / coarseCtx.res + 1e-9), 1, coarseCtx.NX);
        coarseExtNX = coarseCtx.NX;
        // Zero-false-collision interior-only silhouette rasters (2.0 mm, dil=-1.0) for Sparrow-style GLS separation!
        if (opt.threads >= 4 || opt.timeLimit > 12.0) {
            sepRTypes.resize(in.pieces.size());
            for (size_t i = 0; i < in.pieces.size(); i++) {
                buildRotations(in.pieces[i], (int)i, sepRTypes[i], opt.rotLevel,
                               coarseCtx.res, -1.0, in.L, in.W, coarseRealNX, coarseCtx.NY);
            }
        }
    }

    uint64_t minSetCells = 0;
    int setPieceCount = 0;
    size_t maxVerts = 3;
    for (size_t t = 0; t < in.pieces.size(); t++) {
        setPieceCount += in.pieces[t].quantity;
        if (!in.pieces[t].isCircle) maxVerts = std::max(maxVerts, in.pieces[t].v.size());
        long long mc = std::numeric_limits<long long>::max();
        for (const auto& R : fineCtx.rTypes[t].rots) {
            if (R.cells > 0 && R.cells < mc) mc = R.cells;
        }
        if (mc == std::numeric_limits<long long>::max()) mc = 1;
        minSetCells += (uint64_t)in.pieces[t].quantity * (uint64_t)mc;
    }
    constexpr int MAX_ORDER_PIECES = 250000;
    int orderCapSets = std::max(1, MAX_ORDER_PIECES / std::max(1, setPieceCount));
    uint64_t totalGridCells = (uint64_t)fineRealNX * (uint64_t)fineCtx.NY;
    int rasterCapSets = (minSetCells > 0)
                            ? std::max(1, (int)std::min<uint64_t>((uint64_t)out.ub,
                                                                  (totalGridCells * 115ULL / 100ULL) / minSetCells))
                            : out.ub;
    int searchUb = (out.ub > 0) ? std::min({out.ub, orderCapSets, rasterCapSets}) : 0;

    // 2. Time-budget partitioning
    double tInit = nowFn();
    double estPieces = std::min((double)std::max(1, searchUb) * (double)setPieceCount, 25000.0);
    double verifyReserve = (opt.timeLimit >= 6.0)
                               ? std::clamp(0.15 + estPieces * (double)maxVerts * 1e-7, 0.15, 2.0)
                               : std::min(opt.timeLimit * 0.14, 0.15 + estPieces * (double)maxVerts * 1e-7);
    double finalCompReserve = (opt.timeLimit > 3.0)
                                  ? std::min(1.6, std::max(0.45, opt.timeLimit * 0.10))
                                  : opt.timeLimit * 0.15;
    if (opt.timeLimit <= 2.5 && finalCompReserve + verifyReserve > opt.timeLimit * 0.40) {
        double sc = (opt.timeLimit * 0.40) / (finalCompReserve + verifyReserve);
        finalCompReserve *= sc;
        verifyReserve *= sc;
    }
    double searchDeadline = opt.timeLimit - (finalCompReserve + verifyReserve);
    if (searchDeadline <= tInit) {
        searchDeadline = std::max(tInit + 0.05, opt.timeLimit - verifyReserve - 0.05);
    }

    search_detail::SharedBest shared;

    auto budgetOk = [&](double dl) {
        if (shared.stopAll.load(std::memory_order_relaxed)) return false;
        if (opt.maxEvals > 0 && shared.totalEvals.load(std::memory_order_relaxed) >= opt.maxEvals) return false;
        double tNow = nowFn();
        if (tNow >= dl) return false;
        if (opt.fastTiebreak && opt.timeLimit >= 35.0 &&
            tNow >= std::max(18.0, opt.timeLimit * 0.35)) {
            std::lock_guard<std::mutex> lk(shared.mtx);
            if (shared.bestN.load(std::memory_order_relaxed) > 0 &&
                (tNow - shared.lastImproveSec) >= 22.0 &&
                shared.nearMaxX > in.L * 1.14) {
                shared.stopAll.store(true, std::memory_order_relaxed);
                return false;
            }
        }
        return true;
    };

    // 3. Build MacroLibrary once (scale prep budget smoothly for 120s competition mode)
    MacroLibrary fineMacros, coarseMacros;
    if (opt.onlyCrit < 0 && out.ub > 0 && budgetOk(searchDeadline)) {
        double macroCap = (opt.timeLimit >= 60.0) ? 1.80 : 0.85;
        double macroBudget = std::min(searchDeadline, tInit + std::min(macroCap, (searchDeadline - tInit) * 0.18));
        fineMacros = buildMacroLibrary(in, fineCtx.res, fineCtx.dil, fineRealNX, fineCtx.NY, macroBudget, nowFn);
        if (hasCoarse && budgetOk(searchDeadline)) {
            coarseMacros = rerasterizeMacroLibrary(in, fineMacros, coarseCtx.res, coarseCtx.dil,
                                                   coarseRealNX, coarseCtx.NY);
        }
    }
    out.tPrep = nowFn();

    // V8.2: Inject exact pair-aligned continuous angles from fineMacros into sepRTypes (GLS-only, 0 BLF cost!)
    // Prevents 5-14 deg discrete angle snapping when lane/column/macro near-misses enter trySeparateGLS!
    if (hasCoarse && !sepRTypes.empty() && !fineMacros.pairMacros.empty()) {
        for (const auto& m : fineMacros.pairMacros) {
            if (m.isLattice4 || m.members.size() < 2) continue;
            std::vector<P> pts;
            for (const auto& mm : m.members) {
                PlacedPiece pp;
                pp.type = mm.type;
                pp.setPose(in.pieces[mm.type], mm.relX, mm.relY, mm.relTheta);
                appendPieceBoundarySample(in.pieces[mm.type], pp, pts);
            }
            double pairPhi = computeCanonicalMBR(pts).angle;
            for (const auto& mm : m.members) {
                int t = mm.type;
                if (t < 0 || t >= (int)in.pieces.size() || in.pieces[t].isCircle) continue;
                auto& rots = sepRTypes[t].rots;
                for (int k = 0; k < 4; k++) {
                    if (rots.size() >= 24) break;
                    double th = std::remainder(mm.relTheta + pairPhi + k * (M_PI * 0.5), 2.0 * M_PI);
                    if (th < 0.0) th += 2.0 * M_PI;
                    bool dup = false;
                    for (const auto& ex : rots) {
                        if (std::fabs(std::remainder(th - ex.theta, 2.0 * M_PI)) < 0.012) { dup = true; break; }
                    }
                    if (dup) continue;
                    Rast r = rasterizePoly(in.pieces[t], th, coarseCtx.res, -1.0, in.L, in.W, coarseRealNX, coarseCtx.NY);
                    if (r.w > 0 && r.h > 0 && r.w <= coarseRealNX && r.h <= coarseCtx.NY) {
                        rots.push_back(std::move(r));
                    }
                }
            }
        }
    }

    // Macro plans via unified zero-conflict diverse plan builder
    auto fineMacroPlans = buildDiverseMacroPlans(in, fineMacros);
    auto coarseMacroPlans = hasCoarse ? buildDiverseMacroPlans(in, coarseMacros)
                                      : std::vector<std::vector<const MacroPiece*>>{{}};

    auto fineStarts = search_detail::makeDefaultStarts(fineCtx.rTypes, opt);
    auto coarseStarts = hasCoarse ? search_detail::makeDefaultStarts(coarseCtx.rTypes, opt)
                                  : std::vector<std::pair<int, BLFConfig>>{};

    // Quick individual vector fit check
    bool anyVectorFit = !in.pieces.empty() && out.ub > 0;
    for (const auto& T : in.pieces) {
        if (T.isCircle) {
            if (2.0 * T.radius > in.L + 1e-9 || 2.0 * T.radius > in.W + 1e-9) {
                anyVectorFit = false;
                break;
            }
        } else {
            double base = computeMBRAngle(T.hull);
            PlacedPiece probe;
            probe.setPose(T, 0.0, 0.0, base);
            double bw = probe.bbox.x1 - probe.bbox.x0;
            double bh = probe.bbox.y1 - probe.bbox.y0;
            bool fitsH = (bw <= in.L + 1e-9 && bh <= in.W + 1e-9);
            bool fitsV = (bh <= in.L + 1e-9 && bw <= in.W + 1e-9);
            if (!fitsH && !fitsV) {
                bool ok = false;
                for (const auto& R : fineCtx.rTypes[&T - in.pieces.data()].rots) {
                    if (R.w <= fineRealNX && R.h <= fineCtx.NY) { ok = true; break; }
                }
                if (!ok) { anyVectorFit = false; break; }
            }
        }
    }

    if (anyVectorFit && out.ub > 0) {
        // ---- Phase 0A: Exact-Vector Tight Placement (small ub <= 6 or exact 1mm gaps) ----
        if (opt.onlyCrit < 0 && out.ub <= 6 && setPieceCount <= 20 && budgetOk(searchDeadline)) {
            double exactDl = std::min(searchDeadline, nowFn() + std::min(0.25, (searchDeadline - nowFn()) * 0.15));
            for (int tn = 1; tn <= std::min(out.ub, 4) && nowFn() < exactDl; tn++) {
                std::vector<PlacedPiece> exactLay;
                if (solveExactTight(in, tn, exactLay, exactDl, nowFn)) {
                    shared.tryCommit(in, std::move(exactLay), 1.0 - 1e-7);
                    if (shared.bestN.load() >= out.ub) {
                        shared.stopAll.store(true);
                        break;
                    }
                } else {
                    break;
                }
            }
        }

        // ---- Phase 0B: Interlocking Periodic Set-Block Tiling + 180° Super-Block + Pitch Search ----
        if (opt.onlyCrit < 0 && !shared.stopAll.load() && out.ub >= 2 && budgetOk(searchDeadline)) {
            double tileCap = (opt.timeLimit >= 60.0) ? 4.2 : 2.2;
            double tileBudget = std::min(searchDeadline,
                                         nowFn() + std::min(tileCap, std::max(0.40, (searchDeadline - nowFn()) * 0.28)));
            // Use fast coarse grid for tiling search on big sheets, else fine grid!
            const auto& tRTypes = hasCoarse ? coarseCtx.rTypes : fineCtx.rTypes;
            const auto& tMacros = hasCoarse ? coarseMacros : fineMacros;
            double tRes = hasCoarse ? coarseCtx.res : fineCtx.res;
            int tNX = hasCoarse ? coarseRealNX : fineRealNX;
            int tNY = hasCoarse ? coarseCtx.NY : fineCtx.NY;

            TilingResult tr = solvePeriodicTiling(
                in, tRTypes, tMacros, tRes, tNX, tNY,
                out.ub, tileBudget, nowFn);
            if (tr.nSets > 0 && !tr.layout.empty()) {
                shared.tryCommit(in, std::move(tr.layout), 1.0 - 1e-7);
                if (shared.bestN.load() >= out.ub) {
                    shared.stopAll.store(true);
                }
            }
        }

        // ---- Phase 1: Fast Binary Search (starting from bestN up to searchUb) ----
        bool anyRasterFit = true;
        for (size_t t = 0; t < in.pieces.size(); t++) {
            bool ok = false;
            for (const auto& R : fineCtx.rTypes[t].rots) {
                if (R.w <= fineRealNX && R.h <= fineCtx.NY) { ok = true; break; }
            }
            if (!ok) { anyRasterFit = false; break; }
        }

        // ---- Phase 1A: Ultra-Fast Coarse (2.0 mm) Binary Search (8x faster, immune to CPU throttling!) ----
        if (hasCoarse && anyRasterFit && !shared.stopAll.load() &&
            shared.bestN.load() < searchUb && budgetOk(searchDeadline)) {
            std::mt19937 cRng((uint32_t)opt.seed);
            Sheet cSheet;
            cSheet.init(coarseRealNX, coarseCtx.NY);
            std::vector<std::vector<std::pair<int, int>>> cFr;
            std::vector<Placed> cPlaced;
            double p1aDeadline = nowFn() + 0.55 * std::max(0.0, searchDeadline - nowFn());

            int cLo = shared.bestN.load();
            int cHi = searchUb;
            while (cLo < cHi && budgetOk(p1aDeadline)) {
                int mid = (cLo + cHi + 1) / 2;
                bool ok = false;
                bool anyTO = false;

                if (coarseMacroPlans.size() > 1 && budgetOk(p1aDeadline)) {
                    shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                    cSheet.reset();
                    std::vector<PlacedPiece> compOut;
                    BLFResult br = runCompositeBLFPrepared(
                        in, coarseCtx.rTypes, coarseMacroPlans[1], cSheet,
                        mid, 0, 1, 2.0, 0, true,
                        coarseRealNX, coarseCtx.res, compOut, p1aDeadline, nowFn,
                        nullptr, 0.0, 1.0);
                    if (br.timedOut) anyTO = true;
                    else if (br.allPlaced) {
                        assignSequentialSetIds(in, compOut, 0);
                        if (shared.tryCommit(in, std::move(compOut), 1.0 - 1e-7, nowFn())) ok = true;
                    }
                }
                size_t cMaxStarts = std::min<size_t>(coarseStarts.size(), 3);
                for (size_t k = 0; k < cMaxStarts && !ok && !anyTO && budgetOk(p1aDeadline); k++) {
                    std::vector<int> ord = makeOrder(in, coarseCtx.rTypes, mid, coarseStarts[k].first, cRng, 0.0);
                    shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                    cSheet.reset();
                    BLFResult br = runBLFPreparedEx(in, coarseCtx.rTypes, cSheet, cFr,
                                                    ord, coarseStarts[k].second, true, coarseRealNX,
                                                    cPlaced, p1aDeadline, nowFn);
                    if (br.timedOut) { anyTO = true; break; }
                    if (br.allPlaced) {
                        auto pp = toPlacedPieces(in, coarseCtx.rTypes, coarseCtx.res, cPlaced, 0);
                        if (shared.tryCommit(in, std::move(pp), 1.0 - 1e-7, nowFn())) ok = true;
                    }
                }
                if (ok) {
                    cLo = mid;
                    if (cLo >= out.ub) { shared.stopAll.store(true); break; }
                } else {
                    cHi = anyTO ? cLo : (mid - 1);
                }
            }
        }

        // ---- Phase 1B: Fine Binary Search (starting from bestN up to searchUb) ----
        if (anyRasterFit && !shared.stopAll.load() && shared.bestN.load() < searchUb && budgetOk(searchDeadline)) {
            std::mt19937 rng((uint32_t)opt.seed);
            Sheet p1Sheet;
            p1Sheet.init(fineExtNX, fineCtx.NY);
            std::vector<std::vector<std::pair<int, int>>> p1Fr;
            std::vector<Placed> curPlaced;
            double p1Deadline = nowFn() + 0.45 * std::max(0.0, searchDeadline - nowFn());

            int lo = shared.bestN.load();
            int hi = searchUb;

            if (hi - lo > 128 && lo < 16) {
                int probe = std::max(1, lo * 2);
                while (probe <= hi && budgetOk(p1Deadline)) {
                    bool ok = false;
                    bool anyTO = false;
                    for (size_t k = 0; k < std::min<size_t>(fineStarts.size(), 3) && !ok && budgetOk(p1Deadline); k++) {
                        std::vector<int> ord = makeOrder(in, fineCtx.rTypes, probe, fineStarts[k].first, rng, 0.0);
                        shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                        p1Sheet.reset();
                        BLFResult br = runBLFPreparedEx(in, fineCtx.rTypes, p1Sheet, p1Fr,
                                                        ord, fineStarts[k].second, true, fineRealNX,
                                                        curPlaced, p1Deadline, nowFn);
                        if (br.timedOut) { anyTO = true; break; }
                        if (br.allPlaced) {
                            auto pp = toPlacedPieces(in, fineCtx.rTypes, fineCtx.res, curPlaced, 0);
                            if (shared.tryCommit(in, std::move(pp), 1.0 - 1e-7, nowFn())) ok = true;
                        }
                    }
                    if (ok) {
                        lo = probe;
                        if (probe == hi) break;
                        probe = (probe <= hi / 4) ? probe * 4 : hi;
                    } else {
                        hi = anyTO ? lo : (probe - 1);
                        break;
                    }
                }
            }

            while (lo < hi && budgetOk(p1Deadline)) {
                int mid = (lo + hi + 1) / 2;
                bool ok = false;
                bool anyTO = false;

                // Fast 1-config probe on Plan 1 (all same-type/spoon macros)
                if (fineMacroPlans.size() > 1 && budgetOk(p1Deadline)) {
                    shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                    p1Sheet.reset();
                    std::vector<PlacedPiece> compOut;
                    BLFResult br = runCompositeBLFPrepared(
                        in, fineCtx.rTypes, fineMacroPlans[1], p1Sheet,
                        mid, 0, 1, 2.0, 0, true,
                        fineRealNX, fineCtx.res, compOut, p1Deadline, nowFn,
                        nullptr, 0.0, 1.0);
                    if (br.timedOut) {
                        anyTO = true;
                    } else if (br.allPlaced) {
                        assignSequentialSetIds(in, compOut, 0);
                        if (shared.tryCommit(in, std::move(compOut), 1.0 - 1e-7, nowFn())) ok = true;
                    }
                }

                size_t p1MaxStarts = std::min<size_t>(fineStarts.size(), 3);
                for (size_t k = 0; k < p1MaxStarts && !ok && !anyTO && budgetOk(p1Deadline); k++) {
                    std::vector<int> ord = makeOrder(in, fineCtx.rTypes, mid, fineStarts[k].first, rng, 0.0);
                    shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                    p1Sheet.reset();
                    BLFResult br = runBLFPreparedEx(in, fineCtx.rTypes, p1Sheet, p1Fr,
                                                    ord, fineStarts[k].second, true, fineRealNX,
                                                    curPlaced, p1Deadline, nowFn);
                    if (br.timedOut) { anyTO = true; break; }
                    if (br.allPlaced) {
                        auto pp = toPlacedPieces(in, fineCtx.rTypes, fineCtx.res, curPlaced, 0);
                        if (shared.tryCommit(in, std::move(pp), 1.0 - 1e-7, nowFn())) {
                            ok = true;
                            std::rotate(fineStarts.begin(), fineStarts.begin() + (ptrdiff_t)k,
                                        fineStarts.begin() + (ptrdiff_t)k + 1);
                        }
                    }
                }

                if (ok) {
                    lo = mid;
                    if (lo >= out.ub) {
                        shared.stopAll.store(true);
                        break;
                    }
                } else {
                    hi = anyTO ? lo : (mid - 1);
                }
            }
        }

        // ---- Phase 1C: Engine D — Interlocking Horizontal Multi-Lane Strip Packer ----
        // Breaks column-first BLF dead-strip ceiling on tapered garment sets by packing same-type pairs
        // into exact X-interlocking horizontal lanes + inter-lane vertical interlock + residual Fine-BLF fill!
        if (opt.onlyCrit < 0 && anyRasterFit && !shared.stopAll.load() &&
            shared.bestN.load() < searchUb && out.ub >= 2 && out.ub <= 140 &&
            budgetOk(searchDeadline)) {
            double laneCap = (opt.timeLimit >= 60.0) ? 4.8 : 2.4;
            double laneBudget = std::min(searchDeadline,
                                         nowFn() + std::min(laneCap, std::max(0.25, (searchDeadline - nowFn()) * 0.18)));
            LaneStripResult lr = solveMultiLaneStrip(
                in, fineCtx.rTypes, fineMacros, fineCtx.res,
                fineRealNX, fineExtNX, fineCtx.NY,
                shared.bestN.load(), searchUb, laneBudget, nowFn,
                std::max(1, std::min(opt.threads, 8)));
            if (lr.nSets > shared.bestN.load() && !lr.layout.empty()) {
                shared.tryCommit(in, std::move(lr.layout), 1.0 - 1e-7, nowFn());
                if (shared.bestN.load() >= out.ub) {
                    shared.stopAll.store(true);
                }
            }
            if (lr.nearTarget == shared.bestN.load() + 1 && !lr.nearLayout.empty() &&
                lr.nearMaxX <= in.L * 1.095) {
                shared.tryUpdateNearMiss(lr.nearTarget, lr.nearMaxX, lr.nearLayout);
            }
        }

        // ---- Phase 1D (V8B): Engine E — Interlocking Vertical Multi-Column Strip Packer ----
        // Exact 90-degree geometric dual of Engine D: stacks pairs vertically along [0, W] with exact
        // periodic yPitch interlock, merges partial columns onto the right bay, and interlocks columns along X!
        if (opt.onlyCrit < 0 && anyRasterFit && !shared.stopAll.load() &&
            shared.bestN.load() < searchUb && out.ub >= 2 && out.ub <= 140 &&
            budgetOk(searchDeadline)) {
            double colCap = (opt.timeLimit >= 60.0) ? 4.2 : 2.1;
            double colBudget = std::min(searchDeadline,
                                        nowFn() + std::min(colCap, std::max(0.25, (searchDeadline - nowFn()) * 0.16)));
            LaneStripResult cr = solveMultiColStrip(
                in, fineCtx.rTypes, fineMacros, fineCtx.res,
                fineRealNX, fineExtNX, fineCtx.NY,
                shared.bestN.load(), searchUb, colBudget, nowFn,
                std::max(1, std::min(opt.threads, 8)));
            if (cr.nSets > shared.bestN.load() && !cr.layout.empty()) {
                shared.tryCommit(in, std::move(cr.layout), 1.0 - 1e-7, nowFn());
                if (shared.bestN.load() >= out.ub) {
                    shared.stopAll.store(true);
                }
            }
            if (cr.nearTarget == shared.bestN.load() + 1 && !cr.nearLayout.empty() &&
                cr.nearMaxX <= in.L * 1.095) {
                shared.tryUpdateNearMiss(cr.nearTarget, cr.nearMaxX, cr.nearLayout);
            }
        }

        // ---- Phase 2: Dual-Resolution Multi-Threaded Portfolio (SA + Tail R&R + Compaction Rescue + Overflow Reinsert) ----
        if (anyRasterFit && opt.onlyCrit < 0 && !shared.stopAll.load() &&
            shared.bestN.load() < searchUb && budgetOk(searchDeadline)) {

            int numWorkers = std::max(1, opt.threads);
            if (numWorkers > 1) {
                size_t sheetBytes = (size_t)fineExtNX * (size_t)fineCtx.NY * 3ULL;
                if (sheetBytes > 48ULL * 1024ULL * 1024ULL) {
                    numWorkers = std::min(numWorkers, 4);
                }
                numWorkers = std::min(numWorkers, 12);
            }

            auto workerFn = [&](int tid) {
                std::mt19937 rng((uint32_t)opt.seed + (uint32_t)(tid * 10007));

                // Worker specialization:
                // tid == 0 (or single-thread): Fine 1.0mm — Hybrid Composite SA + Raw SA + Tail R&R (+ GLS burst)
                // tid == 1: Coarse 2.0mm L3-resident — Plan 1 (All Same-Type / Spoon-Stack) Composite-Order SA
                // tid == 2: Fine 1.0mm — Raw Bidirectional Single-Piece Makespan SA + Tail R&R
                // tid == 3: GLS Overlap Separator + Plan 1 Composite Hybrid (attacks SharedBest near-misses!)
                // tid == 4: Coarse 2.0mm L3-resident — Plan 2/Raw Hybrid SA + Tail R&R
                // tid == 5+: Fine 1.0mm — Plan 2/3 (Disjoint Cavity+Cross+Same) Composite-Order SA
                bool useCoarse = (hasCoarse && numWorkers >= 2 && (tid == 1 || tid == 4));
                const auto& wRTypes = useCoarse ? coarseCtx.rTypes : fineCtx.rTypes;
                const auto& wMacroPlans = useCoarse ? coarseMacroPlans : fineMacroPlans;
                const auto& wStarts = useCoarse ? coarseStarts : fineStarts;
                double wRes = useCoarse ? coarseCtx.res : fineCtx.res;
                int wExtNX = useCoarse ? coarseExtNX : fineExtNX;
                int wNY = useCoarse ? coarseCtx.NY : fineCtx.NY;
                double rescueRatio = useCoarse ? 1.17 : 1.13;

                Sheet wSheet;
                wSheet.init(wExtNX, wNY);
                std::vector<std::vector<std::pair<int, int>>> wFr;
                std::vector<Placed> curPlaced, bestPlacedForTarget;

                bool hasMacros = (wMacroPlans.size() > 1);
                bool glsWorker = (numWorkers >= 4 && tid == 3);
                bool pureMacroWorker = hasMacros && (tid == 1 || tid >= 5);
                bool hybridWorker = hasMacros && (tid == 0 || tid == 4);

                int lastTarget = -1;
                double bestTargetRasterX = 1e30;
                int rescueCooldown = 0;
                int cycleIdx = 0;
                uint64_t lastGlsVer = 0;
                int glsTriesOnTarget = 0;

                // Helper: build preset macro orientation masks (0: all, 1: landscape {0,2}, 2: portrait {1,3}, 3: per-macro W-optimal)
                auto makePresetMacroMask = [&](const std::vector<const MacroPiece*>& macrosRef, int mode) {
                    std::vector<std::vector<uint8_t>> mm(macrosRef.size());
                    for (size_t m = 0; m < macrosRef.size(); m++) {
                        size_t nr = macrosRef[m]->rots.size();
                        mm[m].assign(nr, 0);
                        int chosenMode = mode;
                        if (mode == 3 && nr >= 2) {
                            auto sw = [&](double hMm) {
                                if (hMm <= 1e-6 || hMm > in.W + 1e-6) return 1.0;
                                int rows = (int)std::floor((in.W + 1.0) / (hMm + 1.005));
                                return (rows > 0) ? std::max(0.0, (in.W - rows * hMm) / in.W) : 1.0;
                            };
                            double wLand = sw(macrosRef[m]->rots[0].h * wRes);
                            double wPort = sw(macrosRef[m]->rots[1].h * wRes);
                            chosenMode = (wLand <= wPort) ? 1 : 2;
                        }
                        int active = 0;
                        for (size_t k = 0; k < nr; k++) {
                            bool keep = (chosenMode == 0)
                                     || (chosenMode == 1 && (k == 0 || k == 2))
                                     || (chosenMode == 2 && (k == 1 || k == 3));
                            if (keep) { mm[m][k] = 1; active++; }
                        }
                        if (active == 0 && nr > 0) mm[m][0] = 1;
                    }
                    return mm;
                };

                // Helper: run Composite-Order Simulated Annealing + Per-Macro Orientation Masks + Unpacked-Tail R&R
                auto runCompositeSABurst = [&](int target, size_t planIdx, int maxIters) {
                    if (planIdx >= wMacroPlans.size() || wMacroPlans[planIdx].empty()) return;
                    const auto& macrosRef = wMacroPlans[planIdx];
                    double fullTargetArea = target * in.setArea;
                    const double fillFracs[4] = {1.0, 0.85, 0.72, 0.55};

                    std::vector<CompositeOrderItem> curOrd;
                    std::vector<CompositePlaced> bestCPlaced;
                    std::vector<std::vector<uint8_t>> curMM = makePresetMacroMask(macrosRef, 0);
                    int curCrit = 1;
                    double curLam = 2.0;
                    int curRm = 1;
                    int curYMode = 0;
                    double curFill = 1.0;
                    double curScore = -1e30;

                    // Deterministic multi-config init: V5's 8 proven starts + W-Knapsack + Per-Macro W-Optimal Mask!
                    const double initC[10][6] = {
                        // {crit, lam, sortMode, fillFrac, maskPreset, yMode}
                        {1, 2.0, 0, 1.0, 0, 0}, {1, 0.0, 0, 1.0, 2, 0}, {0, 0.0, 0, 1.0, 1, 0},
                        {0, 1.0, 0, 0.85, 0, 2}, {2, 1.0, 0, 1.0, 0, 0}, {1, 0.5, 1, 0.85, 0, 2},
                        {1, 2.5, 0, 0.72, 0, 0}, {0, 0.0, 2, 1.0, 2, 1}, {1, 1.5, 4, 1.0, 0, 0},
                        {1, 2.0, 0, 1.0, 3, 0}
                    };
                    for (int ci = 0; ci < 10 && budgetOk(searchDeadline); ci++) {
                        if (shared.bestN.load(std::memory_order_acquire) >= target) return;
                        int crit = (int)initC[ci][0];
                        double lam = initC[ci][1];
                        int sm = (int)initC[ci][2];
                        double ff = initC[ci][3];
                        auto mm = makePresetMacroMask(macrosRef, (int)initC[ci][4]);
                        int ym = (int)initC[ci][5];
                        double initNoise = (tid == 0 && ci < 6) ? 0.0 : 0.03;
                        auto ord = buildCompositeOrder(in, wRTypes, macrosRef, target, sm, &rng, initNoise, ff);
                        shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                        wSheet.reset();
                        std::vector<PlacedPiece> cOut;
                        std::vector<CompositePlaced> cPl;
                        BLFResult br = runCompositeOrderBLFPrepared(
                            in, wRTypes, macrosRef, wSheet, ord, crit, lam, 1, false,
                            wExtNX, wRes, cOut, searchDeadline, nowFn, &mm, &cPl, ym);
                        if (br.timedOut) return;
                        if (br.allPlaced && br.maxUsedX >= 0) {
                            double rx = (br.maxUsedX + 1) * wRes - 0.5;
                            if (search_detail::rescueAndCommit(
                                    in, fineCtx.rTypes, fineCtx.res, fineRealNX, fineCtx.NY,
                                    std::move(cOut), target, rx, bestTargetRasterX, rescueCooldown,
                                    shared, rng, searchDeadline, nowFn, true, rescueRatio)) {
                                return;
                            }
                        }
                        double sc = search_detail::makespanScore(br, wRes, fullTargetArea);
                        if (sc > curScore) {
                            curScore = sc;
                            curOrd = std::move(ord);
                            curMM = std::move(mm);
                            curCrit = crit;
                            curLam = lam;
                            curYMode = ym;
                            curFill = ff;
                            if (br.allPlaced) bestCPlaced = std::move(cPl);
                        }
                    }

                    // SA over CompositeOrderItem order + per-macro orientation mask + fillFrac + Unpacked-Tail R&R!
                    int stall = 0;
                    double temp = std::max(14.0, in.L * 0.014);
                    std::uniform_real_distribution<double> prob01(0.0, 1.0);
                    for (int it = 0; it < maxIters && budgetOk(searchDeadline); it++) {
                        if (shared.bestN.load(std::memory_order_acquire) >= target) return;
                        if (curOrd.empty()) break;

                        int mv = (int)(rng() % 20);
                        int N = (int)curOrd.size();

                        // 20% of moves: Composite-Bulk + Unpacked-Singleton-Tail Ruin-and-Recreate!
                        if (mv >= 16 && !bestCPlaced.empty()) {
                            BLFConfig tcfg = makeBLFCfg(wRTypes, (int)(rng() % 3), (int)(rng() % 3));
                            tcfg.lam = (double)(rng() % 8) * 0.5;
                            double cutFrac = 0.55 + 0.25 * prob01(rng);
                            shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                            std::vector<PlacedPiece> cOut;
                            BLFResult br = search_detail::runCompositeUnpackedTailRR(
                                in, wRTypes, macrosRef, wSheet, wFr, bestCPlaced, target,
                                cutFrac, wExtNX, wRes, tcfg, cOut, rng, searchDeadline, nowFn);
                            if (br.timedOut) return;
                            if (br.allPlaced && br.maxUsedX >= 0) {
                                double rx = (br.maxUsedX + 1) * wRes - 0.5;
                                if (search_detail::rescueAndCommit(
                                        in, fineCtx.rTypes, fineCtx.res, fineRealNX, fineCtx.NY,
                                        std::move(cOut), target, rx, bestTargetRasterX, rescueCooldown,
                                        shared, rng, searchDeadline, nowFn, true, rescueRatio)) {
                                    return;
                                }
                            }
                            continue;
                        }

                        auto ord = curOrd;
                        auto mm = curMM;
                        int crit = curCrit;
                        double lam = curLam;
                        int rm = curRm;
                        int ym = curYMode;
                        double ff = curFill;

                        if (N > 1 && mv < 5) {
                            int i = (int)(rng() % N);
                            int span = std::max(2, N / 5);
                            int j = i + 1 + (int)(rng() % span);
                            if (j >= N) j = (int)(rng() % N);
                            if (ord[i].isMacro == ord[j].isMacro && ord[i].idx == ord[j].idx) continue;
                            std::swap(ord[i], ord[j]);
                        } else if (N > 1 && mv < 9) {
                            int i = (int)(rng() % N);
                            int j = (int)(rng() % (i + 1));
                            auto item = ord[i];
                            ord.erase(ord.begin() + i);
                            ord.insert(ord.begin() + j, item);
                        } else if (mv < 11) {
                            ff = fillFracs[rng() % 4];
                            static const int kSm[8] = {0, 1, 2, 0, 1, 2, 0, 4};
                            ord = buildCompositeOrder(in, wRTypes, macrosRef, target, kSm[rng() % 8], &rng, 0.14, ff);
                        } else if (mv < 14 && !mm.empty()) {
                            // Mutate per-macro orientation mask (toggle 1 bit or switch 1 macro to landscape/portrait/all!)
                            size_t mi = (size_t)(rng() % mm.size());
                            size_t nr = mm[mi].size();
                            if (nr > 1) {
                                if (rng() % 2 == 0) {
                                    int sub = (int)(rng() % 3);
                                    int act = 0;
                                    for (size_t k = 0; k < nr; k++) {
                                        bool keep = (sub == 0) || (sub == 1 && (k == 0 || k == 2))
                                                               || (sub == 2 && (k == 1 || k == 3));
                                        mm[mi][k] = keep ? 1 : 0;
                                        act += mm[mi][k];
                                    }
                                    if (act == 0) mm[mi][0] = 1;
                                } else {
                                    size_t bit = (size_t)(rng() % nr);
                                    int act = 0;
                                    for (uint8_t b : mm[mi]) act += (b != 0);
                                    if (mm[mi][bit] && act <= 1) continue;
                                    mm[mi][bit] ^= 1;
                                }
                            }
                        } else {
                            int m4 = (int)(rng() % 4);
                            if (m4 == 0) crit = (crit + 1 + (int)(rng() % 2)) % 3;
                            else if (m4 == 1) lam = std::clamp(lam + ((rng() % 2) ? 0.5 : -0.5), 0.0, 4.5);
                            else if (m4 == 2) ym = (ym + 1 + (int)(rng() % 2)) % 3;
                            else rm = (rm + 1) % 3;
                        }

                        shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                        wSheet.reset();
                        std::vector<PlacedPiece> cOut;
                        std::vector<CompositePlaced> cPl;
                        BLFResult br = runCompositeOrderBLFPrepared(
                            in, wRTypes, macrosRef, wSheet, ord, crit, lam, rm, false,
                            wExtNX, wRes, cOut, searchDeadline, nowFn, &mm, &cPl, ym);
                        if (br.timedOut) return;
                        if (br.allPlaced && br.maxUsedX >= 0) {
                            double rx = (br.maxUsedX + 1) * wRes - 0.5;
                            if (search_detail::rescueAndCommit(
                                    in, fineCtx.rTypes, fineCtx.res, fineRealNX, fineCtx.NY,
                                    std::move(cOut), target, rx, bestTargetRasterX, rescueCooldown,
                                    shared, rng, searchDeadline, nowFn, true, rescueRatio)) {
                                return;
                            }
                        }

                        double sc = search_detail::makespanScore(br, wRes, fullTargetArea);
                        double delta = sc - curScore;
                        bool accept = (delta >= 0.0);
                        if (!accept && temp > 0.5 && std::fabs(delta) < 1e6) {
                            if (prob01(rng) < std::exp(delta / temp)) accept = true;
                        }
                        if (accept) {
                            if (delta > 1e-3) stall = 0;
                            else stall++;
                            curScore = sc;
                            curOrd = std::move(ord);
                            curMM = std::move(mm);
                            curCrit = crit;
                            curLam = lam;
                            curRm = rm;
                            curYMode = ym;
                            curFill = ff;
                            if (br.allPlaced) bestCPlaced = std::move(cPl);
                        } else {
                            stall++;
                        }
                        temp *= 0.982;

                        if (stall > 35 && budgetOk(searchDeadline)) {
                            curFill = fillFracs[rng() % 4];
                            static const int kSm[4] = {0, 1, 2, 4};
                            curOrd = buildCompositeOrder(in, wRTypes, macrosRef, target, kSm[rng() % 4], &rng, 0.18, curFill);
                            curMM = makePresetMacroMask(macrosRef, (int)(rng() % 3));
                            curCrit = (int)(rng() % 3);
                            curLam = (double)(rng() % 8) * 0.5;
                            curYMode = (int)(rng() % 3);
                            temp = std::max(14.0, in.L * 0.014);
                            stall = 0;
                        }
                    }
                };

                while (budgetOk(searchDeadline)) {
                    int curBestN = shared.bestN.load(std::memory_order_acquire);
                    if (curBestN >= searchUb || curBestN >= out.ub) {
                        shared.stopAll.store(true);
                        break;
                    }
                    int target = curBestN + 1;
                    if (target != lastTarget) {
                        lastTarget = target;
                        bestTargetRasterX = 1e30;
                        rescueCooldown = 0;
                        lastGlsVer = 0;
                        glsTriesOnTarget = 0;
                    }
                    double fullTargetArea = target * in.setArea;

                    // Helper to run Simultaneous Multi-Body Elastic Wave Separation OR Collision-Guided GLS on best near-miss
                    auto runGlsBurst = [&](double maxSecs) -> bool {
                        std::vector<PlacedPiece> seedLay;
                        double seedMx = 1e30;
                        bool fresh = shared.fetchNearMiss(target, lastGlsVer, seedLay, seedMx);
                        if (!fresh) {
                            if (!shared.peekBestNearMiss(target, seedLay, seedMx)) return false;
                        }
                        if (seedLay.empty() || seedMx > in.L * 1.11) return false;
                        double gDl = std::min(searchDeadline, nowFn() + maxSecs);
                        int mode = glsTriesOnTarget % 5;
                        glsTriesOnTarget++;

                        std::vector<PlacedPiece> validOut;
                        int glsEvals = 0;
                        bool ok = false;
                        if (mode == 4 && seedMx <= in.L * 1.045) {
                            // Mode 4 (20% fallback on ultra-tight <=4.5% jams): Continuous-Angle Direct Squeeze + Elastic Wave!
                            double dsDl = std::min(gDl, nowFn() + 0.35);
                            ok = tryDirectSqueezeSeparate(in, seedLay, target, dsDl, nowFn, validOut, &glsEvals);
                            if (!ok && seedMx <= in.L * 1.035 && nowFn() < gDl) {
                                double ewDl = std::min(gDl, nowFn() + 0.40);
                                ok = tryElasticWaveSeparate(in, seedLay, target, rng, ewDl, nowFn, validOut, &glsEvals);
                            }
                        } else {
                            // Mode 0..3 (80-100% budget): Fast L3-resident 2.0 mm silhouette GLS + stalled Pairwise Swap
                            bool useFastSep = (hasCoarse && !sepRTypes.empty());
                            const auto& gRTypes = useFastSep ? sepRTypes : fineCtx.rTypes;
                            double gRes = useFastSep ? coarseCtx.res : fineCtx.res;
                            int gNX = useFastSep ? coarseRealNX : fineRealNX;
                            int gNY = useFastSep ? coarseCtx.NY : fineCtx.NY;
                            int initMode = (mode & 1);
                            ok = trySeparateGLS(in, gRTypes, gRes, gNX, gNY,
                                                seedLay, target, initMode, rng,
                                                gDl, nowFn, validOut, &glsEvals);
                        }
                        if (glsEvals > 0) shared.totalEvals.fetch_add(glsEvals, std::memory_order_relaxed);
                        if (ok && shared.tryCommit(in, std::move(validOut), 1.0 - 1e-7, nowFn())) {
                            return true;
                        }
                        return false;
                    };

                    // Dedicated GLS Overlap Separator + Plan 1 Hybrid worker (tid == 3 when >= 4 threads)
                    if (glsWorker) {
                        if (runGlsBurst(1.6)) {
                            cycleIdx++;
                            continue;
                        }
                        if (shared.bestN.load(std::memory_order_acquire) >= target) continue;
                        // Between GLS bursts (or before first near-miss arrives), run Plan 1 Composite SA!
                        if (hasMacros) {
                            size_t pIdx = (wMacroPlans.size() > 2 && (cycleIdx % 3 == 2)) ? 2 : 1;
                            runCompositeSABurst(target, pIdx, 45);
                        } else {
                            // No macros available: run a short Raw SA cycle to generate near-misses
                            cycleIdx++;
                            goto run_raw_sa;
                        }
                        cycleIdx++;
                        continue;
                    }

                    // Pure Composite-Macro workers (Plan 1 on tid=1; Plan 2/3 cycling on tid>=5)
                    if (pureMacroWorker) {
                        size_t pIdx = 1;
                        if (tid >= 5 && wMacroPlans.size() > 2) {
                            pIdx = 1 + ((size_t)(tid + cycleIdx) % (wMacroPlans.size() - 1));
                        } else if (wMacroPlans.size() > 2 && (cycleIdx % 3 == 2)) {
                            pIdx = 2;
                        }
                        runCompositeSABurst(target, pIdx, 120);
                        cycleIdx++;
                        continue;
                    }

                    // Hybrid workers (tid == 0 single-thread/fine, tid == 4 coarse): run Composite SA burst FIRST!
                    if (hybridWorker && (cycleIdx % 2 == 0)) {
                        size_t pIdx = (wMacroPlans.size() > 2 && ((cycleIdx / 2) % 2 == 1)) ? 2 : 1;
                        runCompositeSABurst(target, pIdx, 45);
                        if (numWorkers == 1 && shared.bestN.load(std::memory_order_acquire) < target &&
                            budgetOk(searchDeadline) && bestTargetRasterX <= in.L * 1.055) {
                            runGlsBurst(std::min(0.45, std::max(0.12, (searchDeadline - nowFn()) * 0.12)));
                        }
                        cycleIdx++;
                        if (shared.bestN.load(std::memory_order_acquire) >= target) continue;
                    } else {
                        cycleIdx++;
                    }

                run_raw_sa:
                    // Raw Extended-Sheet Makespan SA + Tail Ruin-and-Recreate
                    std::vector<int> curOrder;
                    BLFConfig curCfg;
                    double curScore = -1e30;
                    bestPlacedForTarget.clear();

                    size_t nStarts = wStarts.size();
                    for (size_t kk = 0; kk < nStarts && budgetOk(searchDeadline); kk++) {
                        if (shared.bestN.load(std::memory_order_acquire) >= target) break;
                        size_t k = (kk + (size_t)tid) % nStarts;
                        double initNoise = (tid == 0 && kk < 4) ? 0.0 : 0.05;
                        std::vector<int> ord = makeOrder(in, wRTypes, target, wStarts[k].first, rng, initNoise);
                        shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                        wSheet.reset();
                        BLFResult br = runBLFPreparedEx(in, wRTypes, wSheet, wFr,
                                                        ord, wStarts[k].second, false, wExtNX,
                                                        curPlaced, searchDeadline, nowFn);
                        if (br.timedOut) break;
                        if (br.allPlaced && br.maxUsedX >= 0) {
                            double rx = (br.maxUsedX + 1) * wRes - 0.5;
                            auto pp = toPlacedPieces(in, wRTypes, wRes, curPlaced, 0);
                            if (search_detail::rescueAndCommit(
                                    in, fineCtx.rTypes, fineCtx.res, fineRealNX, fineCtx.NY,
                                    std::move(pp), target, rx, bestTargetRasterX, rescueCooldown,
                                    shared, rng, searchDeadline, nowFn, true, rescueRatio)) {
                                break;
                            }
                        }
                        double sc = search_detail::makespanScore(br, wRes, fullTargetArea);
                        if (sc > curScore) {
                            curScore = sc;
                            curOrder = std::move(ord);
                            curCfg = wStarts[k].second;
                            bestPlacedForTarget = curPlaced;
                        }
                    }

                    int stall = 0;
                    int rawIters = hybridWorker ? 55 : 240;
                    double temp = std::max(15.0, in.L * 0.014);
                    std::uniform_real_distribution<double> prob01(0.0, 1.0);

                    for (int rIt = 0; rIt < rawIters &&
                                      shared.bestN.load(std::memory_order_acquire) < target &&
                                      budgetOk(searchDeadline) && !curOrder.empty(); rIt++) {
                        int mv = (int)(rng() % 20);
                        int N = (int)curOrder.size();
                        BLFResult br;

                        // Tail Ruin-and-Recreate (20% of moves!)
                        if (mv >= 16 && !bestPlacedForTarget.empty() && bestPlacedForTarget.size() == curOrder.size()) {
                            BLFConfig c = curCfg;
                            if (rng() % 2 == 0) c.crit = (int)(rng() % 3);
                            if (rng() % 2 == 0) c.lam = (double)(rng() % 9) * 0.5;
                            double cutFrac = 0.45 + 0.30 * prob01(rng);
                            shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                            br = search_detail::runTailRuinRecreate(
                                in, wRTypes, wSheet, wFr, bestPlacedForTarget, curOrder,
                                c, cutFrac, wExtNX, curPlaced, rng, searchDeadline, nowFn);
                            if (br.timedOut) break;
                            if (br.allPlaced && br.maxUsedX >= 0) {
                                double rx = (br.maxUsedX + 1) * wRes - 0.5;
                                auto pp = toPlacedPieces(in, wRTypes, wRes, curPlaced, 0);
                                if (search_detail::rescueAndCommit(
                                        in, fineCtx.rTypes, fineCtx.res, fineRealNX, fineCtx.NY,
                                        std::move(pp), target, rx, bestTargetRasterX, rescueCooldown,
                                        shared, rng, searchDeadline, nowFn, true, rescueRatio)) {
                                    break;
                                }
                            }
                            double sc = search_detail::makespanScore(br, wRes, fullTargetArea);
                            if (sc > curScore) {
                                curScore = sc;
                                curCfg = std::move(c);
                                bestPlacedForTarget = curPlaced;
                                stall = 0;
                            } else {
                                stall++;
                            }
                            continue;
                        }

                        std::vector<int> ord = curOrder;
                        BLFConfig c = curCfg;

                        if (N > 1 && in.pieces.size() > 1 && mv < 7) {
                            int i = (int)(rng() % N);
                            int span = std::max(2, N / 8);
                            int j = i + 1 + (int)(rng() % span);
                            if (j >= N) j = (int)(rng() % N);
                            if (ord[i] == ord[j]) continue;
                            std::swap(ord[i], ord[j]);
                        } else if (N > 1 && in.pieces.size() > 1 && mv < 11) {
                            int i = (int)(rng() % N);
                            int j = (int)(rng() % (i + 1));
                            int t = ord[i];
                            ord.erase(ord.begin() + i);
                            ord.insert(ord.begin() + j, t);
                        } else if (in.pieces.size() > 1 && mv < 13) {
                            int t1 = (int)(rng() % in.pieces.size());
                            int t2 = (int)(rng() % in.pieces.size());
                            if (t1 == t2) continue;
                            std::vector<int> pos2;
                            int first1 = N;
                            for (int i = 0; i < N; i++) {
                                if (ord[i] == t1 && first1 == N) first1 = i;
                                if (ord[i] == t2) pos2.push_back(i);
                            }
                            if (pos2.empty() || first1 >= N) continue;
                            int moveCnt = std::max(1, (int)pos2.size() / 2);
                            std::vector<int> rebuilt;
                            rebuilt.reserve(N);
                            int moved = 0;
                            for (int i = 0; i < N; i++) {
                                if (i == first1) {
                                    for (int m = 0; m < moveCnt; m++) rebuilt.push_back(t2);
                                }
                                if (ord[i] == t2 && moved < moveCnt) {
                                    moved++;
                                    continue;
                                }
                                rebuilt.push_back(ord[i]);
                            }
                            ord = std::move(rebuilt);
                        } else {
                            int m5 = (int)(rng() % 5);
                            if (m5 == 0) c.crit = (c.crit + 1 + (int)(rng() % 2)) % 3;
                            else if (m5 == 1) c.lam = std::clamp(c.lam + ((rng() % 2) ? 0.5 : -0.5), 0.0, 5.0);
                            else if (m5 == 2) c.yMode = (c.yMode + 1 + (int)(rng() % 2)) % 3;
                            else {
                                int t = (int)(rng() % in.pieces.size());
                                int nr = (int)c.mask[t].size();
                                if (nr > 1) {
                                    int bit = (int)(rng() % nr);
                                    int activeCount = 0;
                                    for (uint8_t b : c.mask[t]) activeCount += (b != 0);
                                    if (c.mask[t][bit] && activeCount <= 1) continue;
                                    c.mask[t][bit] ^= 1;
                                }
                            }
                        }

                        shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                        wSheet.reset();
                        br = runBLFPreparedEx(in, wRTypes, wSheet, wFr,
                                              ord, c, false, wExtNX, curPlaced, searchDeadline, nowFn);
                        if (br.timedOut) break;
                        if (br.allPlaced && br.maxUsedX >= 0) {
                            double rx = (br.maxUsedX + 1) * wRes - 0.5;
                            auto pp = toPlacedPieces(in, wRTypes, wRes, curPlaced, 0);
                            if (search_detail::rescueAndCommit(
                                    in, fineCtx.rTypes, fineCtx.res, fineRealNX, fineCtx.NY,
                                    std::move(pp), target, rx, bestTargetRasterX, rescueCooldown,
                                    shared, rng, searchDeadline, nowFn, true, rescueRatio)) {
                                break;
                            }
                        }

                        double sc = search_detail::makespanScore(br, wRes, fullTargetArea);
                        double delta = sc - curScore;
                        bool accept = (delta >= 0.0);
                        if (!accept && temp > 0.5 && std::fabs(delta) < 1e6) {
                            if (prob01(rng) < std::exp(delta / temp)) accept = true;
                        }
                        if (accept) {
                            if (delta > 1e-3) stall = 0;
                            else stall++;
                            curScore = sc;
                            curOrder = std::move(ord);
                            curCfg = std::move(c);
                            if (br.allPlaced) bestPlacedForTarget = curPlaced;
                        } else {
                            stall++;
                        }
                        temp *= 0.985;

                        if (stall > 50 && budgetOk(searchDeadline)) {
                            curOrder = makeOrder(in, wRTypes, target, (int)(rng() % 5), rng, 0.16);
                            curCfg = wStarts[rng() % wStarts.size()].second;
                            shared.totalEvals.fetch_add(1, std::memory_order_relaxed);
                            wSheet.reset();
                            br = runBLFPreparedEx(in, wRTypes, wSheet, wFr,
                                                  curOrder, curCfg, false, wExtNX,
                                                  curPlaced, searchDeadline, nowFn);
                            if (br.timedOut) break;
                            if (br.allPlaced && br.maxUsedX >= 0) {
                                double rx = (br.maxUsedX + 1) * wRes - 0.5;
                                auto pp = toPlacedPieces(in, wRTypes, wRes, curPlaced, 0);
                                if (search_detail::rescueAndCommit(
                                        in, fineCtx.rTypes, fineCtx.res, fineRealNX, fineCtx.NY,
                                        std::move(pp), target, rx, bestTargetRasterX, rescueCooldown,
                                        shared, rng, searchDeadline, nowFn, true, rescueRatio)) {
                                    break;
                                }
                            }
                            curScore = search_detail::makespanScore(br, wRes, fullTargetArea);
                            if (br.allPlaced) bestPlacedForTarget = curPlaced;
                            temp = std::max(15.0, in.L * 0.014);
                            stall = 0;
                        }
                    }

                    if (numWorkers == 1 && shared.bestN.load(std::memory_order_acquire) < target &&
                        budgetOk(searchDeadline) && bestTargetRasterX <= in.L * 1.055) {
                        runGlsBurst(std::min(0.55, std::max(0.15, (searchDeadline - nowFn()) * 0.14)));
                    }

                    if (shared.bestN.load(std::memory_order_acquire) < target && !budgetOk(searchDeadline)) {
                        break;
                    }
                }
            };

            if (numWorkers == 1) {
                workerFn(0);
            } else {
                std::vector<std::thread> pool;
                pool.reserve((size_t)numWorkers);
                for (int t = 0; t < numWorkers; t++) {
                    pool.emplace_back(workerFn, t);
                }
                for (auto& th : pool) th.join();
            }
        }
    }

    // ---- Final Compaction Polish + Extra-Set Tail Probe + Final Verification ----
    out.evals = shared.totalEvals.load();
    if (shared.bestN.load() == 0 || shared.bestLayout.empty()) {
        out.verify.valid = true;
        out.verify.nSets = 0;
        return out;
    }

    std::vector<PlacedPiece> bestVec = std::move(shared.bestLayout);
    VerifyResult bestVR = shared.bestVR;
    for (const auto& pp : bestVec) {
        if (pp.bbox.x1 > out.maxXBefore) out.maxXBefore = pp.bbox.x1;
    }

    double actualVerifyReserve = std::clamp(
        0.05 + (double)bestVec.size() * (double)maxVerts * 1.5e-7, 0.05, 1.5);
    if (opt.timeLimit < 1.5) {
        actualVerifyReserve = std::min(actualVerifyReserve, opt.timeLimit * 0.22);
    }
    double extraProbeReserve = (opt.onlyCrit < 0 && bestVR.valid && bestVR.nSets < out.ub && opt.timeLimit >= 2.5)
                                   ? std::min(0.65, std::max(0.30, finalCompReserve * 0.58))
                                   : 0.0;
    double compactDeadline = opt.timeLimit - actualVerifyReserve - extraProbeReserve - 0.03;
    int finalCompPasses = (bestVec.size() > 600) ? 2 : 5;

    if (nowFn() < compactDeadline) {
        std::vector<PlacedPiece> compVec = bestVec;
        compactLayout(in, compVec, 1.0001, compactDeadline, nowFn, in.L, finalCompPasses);
        VerifyResult vrComp = verifySolution(in, compVec, 1.0 - 1e-7);
        if (vrComp.valid && vrComp.nSets == bestVR.nSets) {
            bestVec = std::move(compVec);
            bestVR = vrComp;
        }
    }

    // Post-compaction extra-set probe (incremental raster fill, zero-realloc swap, single final compaction!)
    if (opt.onlyCrit < 0 && bestVR.valid && bestVR.nSets < out.ub &&
        nowFn() < opt.timeLimit - actualVerifyReserve - 0.10 &&
        (opt.maxEvals <= 0 || out.evals < opt.maxEvals)) {
        Sheet tailSheet, trialSheet;
        tailSheet.init(fineRealNX, fineCtx.NY);
        trialSheet.init(fineRealNX, fineCtx.NY);
        std::vector<std::vector<std::pair<int, int>>> tailFr;
        std::mt19937 rng((uint32_t)opt.seed + 99991u);

        tailSheet.reset();
        for (const auto& pp : bestVec) {
            tailSheet.rasterizePlacedWorld(in.pieces[pp.type], pp, fineCtx.res, 0.5003);
        }
        tailSheet.rebuildFuFromOcc();

        int addedCount = 0;
        std::vector<PlacedPiece> accVec = bestVec;
        int accSets = bestVR.nSets;
        double extraDl = opt.timeLimit - actualVerifyReserve - 0.06;

        while (accSets < out.ub && addedCount < 32 &&
               nowFn() < extraDl &&
               (opt.maxEvals <= 0 || out.evals < opt.maxEvals)) {
            bool extraAdded = false;

            for (size_t pi = 1; pi < fineMacroPlans.size() && !extraAdded && nowFn() < extraDl; pi++) {
                trialSheet.occ = tailSheet.occ;
                trialSheet.fu = tailSheet.fu;
                trialSheet.maxFree = tailSheet.maxFree;
                trialSheet.highestOcc = tailSheet.highestOcc;
                trialSheet.maxUsedX = tailSheet.maxUsedX;
                trialSheet.maxDirtyX = tailSheet.maxDirtyX;
                std::vector<PlacedPiece> extraVec;
                out.evals++;
                BLFResult er = runCompositeBLFPrepared(
                    in, fineCtx.rTypes, fineMacroPlans[pi], trialSheet,
                    1, 0, 1, 2.0, 1, true, fineRealNX, fineCtx.res,
                    extraVec, extraDl, nowFn);
                if (er.timedOut) break;
                if (er.allPlaced && !extraVec.empty()) {
                    std::swap(tailSheet, trialSheet);
                    assignSequentialSetIds(in, extraVec, accSets);
                    accVec.insert(accVec.end(), extraVec.begin(), extraVec.end());
                    accSets++;
                    addedCount++;
                    extraAdded = true;
                }
            }

            size_t tailStarts = std::min<size_t>(fineStarts.size(), 6);
            for (size_t k = 0; k < tailStarts && !extraAdded && nowFn() < extraDl &&
                               (opt.maxEvals <= 0 || out.evals < opt.maxEvals); k++) {
                trialSheet.occ = tailSheet.occ;
                trialSheet.fu = tailSheet.fu;
                trialSheet.maxFree = tailSheet.maxFree;
                trialSheet.highestOcc = tailSheet.highestOcc;
                trialSheet.maxUsedX = tailSheet.maxUsedX;
                trialSheet.maxDirtyX = tailSheet.maxDirtyX;
                std::vector<int> ord = makeOrder(in, fineCtx.rTypes, 1, fineStarts[k].first, rng, 0.0);
                std::vector<Placed> extraPlaced;
                out.evals++;
                BLFResult er = runBLFPreparedEx(in, fineCtx.rTypes, trialSheet, tailFr,
                                                ord, fineStarts[k].second, true, fineRealNX,
                                                extraPlaced, extraDl, nowFn);
                if (er.timedOut) break;
                if (er.allPlaced) {
                    std::swap(tailSheet, trialSheet);
                    auto extraVec = toPlacedPieces(in, fineCtx.rTypes, fineCtx.res, extraPlaced, accSets);
                    accVec.insert(accVec.end(), extraVec.begin(), extraVec.end());
                    accSets++;
                    addedCount++;
                    extraAdded = true;
                }
            }
            if (!extraAdded) break;
        }
        if (addedCount > 0) {
            if (nowFn() < extraDl) compactLayout(in, accVec, 1.0001, extraDl, nowFn, in.L, 2);
            VerifyResult vrPlus = verifySolution(in, accVec, 1.0 - 1e-7);
            if (vrPlus.valid && vrPlus.nSets > bestVR.nSets) {
                bestVec = std::move(accVec);
                bestVR = vrPlus;
            }
        }
    }

    VerifyResult finalVR = verifySolution(in, bestVec, 1.0 - 1e-7);
    if (finalVR.valid) {
        out.layout = std::move(bestVec);
        out.verify = finalVR;
        out.maxXAfter = finalVR.maxX;
    } else {
        out.verify = finalVR;
    }
    return out;
}

}  // namespace vainest
