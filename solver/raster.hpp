#pragma once

#include "geom.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

namespace vainest {

struct FlatRun {
    int32_t col = 0;
    int32_t y0 = 0;
    int32_t len = 0;
};

struct Rast {
    double theta = 0.0;
    double ox = 0.0, oy = 0.0;
    int w = 0, h = 0;
    std::vector<std::vector<std::pair<int, int>>> runs;
    std::vector<FlatRun> flatRuns;
    std::vector<int> colOrder;
    int jmax = 0, hmax = 0;
    long long cells = 0;
    std::vector<std::pair<int32_t, int32_t>> rim;
    std::vector<std::pair<int32_t, int32_t>> rimSample;
};

struct RasterType {
    int typeIdx = 0;
    std::vector<Rast> rots;
    int nPrimary = 0;
    int nAxis = 0;
};

struct Sheet {
    int NX = 0;
    int NY = 0;
    int maxDirtyX = -1;
    int maxUsedX = -1;
    std::vector<uint8_t> occ;
    std::vector<int16_t> fu;
    std::vector<int16_t> emptyCol;
    std::vector<int16_t> maxFree;
    std::vector<int16_t> highestOcc;

    void init(int nx, int ny) {
        NX = nx;
        NY = ny;
        size_t tot = (size_t)NX * (size_t)NY;
        occ.assign(tot, 0);
        fu.resize(tot);
        emptyCol.resize((size_t)NY);
        for (int y = 0; y < NY; y++) {
            emptyCol[y] = (int16_t)(NY - y);
        }
        for (int x = 0; x < NX; x++) {
            std::memcpy(&fu[(size_t)x * NY], emptyCol.data(), (size_t)NY * sizeof(int16_t));
        }
        maxFree.assign((size_t)NX, (int16_t)NY);
        highestOcc.assign((size_t)NX, (int16_t)-1);
        maxDirtyX = -1;
        maxUsedX = -1;
    }

    void reset() {
        if (maxDirtyX < 0) {
            maxUsedX = -1;
            return;
        }
        int lim = std::min(NX - 1, maxDirtyX);
        size_t clearBytes = (size_t)(lim + 1) * (size_t)NY;
        std::memset(occ.data(), 0, clearBytes);
        size_t colBytes = (size_t)NY * sizeof(int16_t);
        for (int x = 0; x <= lim; x++) {
            std::memcpy(&fu[(size_t)x * NY], emptyCol.data(), colBytes);
            maxFree[x] = (int16_t)NY;
            highestOcc[x] = (int16_t)-1;
        }
        maxDirtyX = -1;
        maxUsedX = -1;
    }

    inline int check(const Rast& R, int x, int y) const {
        const int16_t* fuBase = fu.data() + (size_t)x * (size_t)NY + (size_t)y;
        const size_t ny = (size_t)NY;
        const FlatRun* fr = R.flatRuns.data();
        const size_t n = R.flatRuns.size();
        for (size_t i = 0; i < n; i++) {
            int f = (int)fuBase[(size_t)fr[i].col * ny + (size_t)fr[i].y0];
            if (f <= 0) return -f;
            if (f < fr[i].len) return f + 1;
        }
        return 0;
    }

    template <typename NowFn>
    bool findWithDeadline(const Rast& R, int xlim, int ylimAtXlim,
                          int& bx, int& by, int& fx, int& fy,
                          double deadlineSec, NowFn&& nowFn, bool& timedOut) const {
        timedOut = false;
        int xe = std::min(NX - R.w, xlim);
        int ymaxPos = NY - R.h;
        if (ymaxPos < 0 || xe < 0) {
            fx = NX;
            fy = 0;
            return false;
        }
        int colSteps = 0;
        const int jmax = R.jmax;
        const int hmax = R.hmax;
        const int16_t* mf = maxFree.data();
        for (int x = fx; x <= xe; x++) {
            if ((++colSteps & 255) == 0 && nowFn() >= deadlineSec) {
                timedOut = true;
                return false;
            }
            if ((int)mf[x + jmax] < hmax) continue;
            int ylim = (x == xlim) ? std::min(ymaxPos, ylimAtXlim - 1) : ymaxPos;
            int y = (x == fx) ? fy : 0;
            while (y <= ylim) {
                int step = check(R, x, y);
                if (step == 0) {
                    bx = x;
                    by = y;
                    fx = x;
                    fy = y;
                    return true;
                }
                y += step;
            }
        }
        if (xe < xlim) {
            fx = NX;
            fy = 0;
        } else if (xlim >= fx) {
            int ylim = std::min(ymaxPos, ylimAtXlim - 1);
            if (xlim > fx || ylim + 1 > fy) {
                fx = xlim;
                fy = ylim + 1;
            }
        }
        return false;
    }

    bool find(const Rast& R, int xlim, int ylimAtXlim,
              int& bx, int& by, int& fx, int& fy) const {
        auto zeroNow = []() { return 0.0; };
        bool timedOut = false;
        return findWithDeadline(R, xlim, ylimAtXlim, bx, by, fx, fy, 1e18, zeroNow, timedOut);
    }

    // Given column x where yMin is known valid (check(R, x, yMin) == 0),
    // find the highest valid y in [yMin, NY - R.h] while preserving monotone frontier safety.
    int findTopInCol(const Rast& R, int x, int yMin) const {
        int ymaxPos = NY - R.h;
        if (ymaxPos <= yMin) return yMin;
        if (check(R, x, ymaxPos) == 0) return ymaxPos;
        int bestY = yMin;
        int y = yMin;
        int stride = std::max(1, R.h / 6);
        while (y < ymaxPos) {
            int yNext = std::min(ymaxPos, y + stride);
            int step = check(R, x, yNext);
            if (step == 0) {
                bestY = yNext;
                y = yNext;
            } else {
                if (y == bestY && y + 1 < yNext) {
                    int lo = y, hi = yNext;
                    while (lo + 1 < hi) {
                        int mid = (lo + hi) >> 1;
                        if (check(R, x, mid) == 0) lo = mid;
                        else hi = mid;
                    }
                    if (lo > bestY) bestY = lo;
                }
                y = yNext + step;
                while (y <= ymaxPos) {
                    int st2 = check(R, x, y);
                    if (st2 == 0) {
                        bestY = y;
                        break;
                    }
                    y += st2;
                }
            }
        }
        return bestY;
    }

    double contact(const Rast& R, int x, int y) const {
        const auto& sample = R.rimSample.empty() ? R.rim : R.rimSample;
        if (sample.empty()) return 0.0;
        int c = 0;
        const uint8_t* oc = occ.data();
        for (const auto& d : sample) {
            int X = x + d.first;
            int Y = y + d.second;
            if (X < 0 || Y < 0 || X >= NX || Y >= NY || oc[(size_t)X * NY + Y]) c++;
        }
        return (double)c / (double)sample.size();
    }

    void place(const Rast& R, int x, int y) {
        if (x + R.w - 1 > maxDirtyX) maxDirtyX = x + R.w - 1;
        if (x + R.w - 1 > maxUsedX) maxUsedX = x + R.w - 1;
        for (int j = 0; j < R.w; j++) {
            int cx = x + j;
            uint8_t* oc = &occ[(size_t)cx * NY];
            int top = -1;
            for (const auto& ab : R.runs[j]) {
                std::memset(oc + y + ab.first, 1, (size_t)(ab.second - ab.first + 1));
                top = std::max(top, y + ab.second);
            }
            if (top < 0) continue;
            int16_t* col = &fu[(size_t)cx * NY];
            int oldHighest = (int)highestOcc[cx];
            if (top >= oldHighest) {
                highestOcc[cx] = (int16_t)top;
                int mf = (top + 1 < NY) ? (NY - 1 - top) : 0;
                for (int yy = top; yy >= 0; yy--) {
                    int up = (yy + 1 < NY) ? (int)col[yy + 1] : 0;
                    if (oc[yy]) col[yy] = (int16_t)((up <= 0 && yy + 1 < NY) ? (up - 1) : -1);
                    else col[yy] = (int16_t)((up > 0) ? (up + 1) : 1);
                    if ((int)col[yy] > mf) mf = (int)col[yy];
                }
                maxFree[cx] = (int16_t)mf;
            } else {
                for (int yy = top; yy >= 0; yy--) {
                    int up = (yy + 1 < NY) ? (int)col[yy + 1] : 0;
                    if (oc[yy]) col[yy] = (int16_t)((up <= 0 && yy + 1 < NY) ? (up - 1) : -1);
                    else col[yy] = (int16_t)((up > 0) ? (up + 1) : 1);
                }
                int mf = (oldHighest + 1 < NY) ? (NY - 1 - oldHighest) : 0;
                for (int yy = 0; yy <= oldHighest; yy++) {
                    if ((int)col[yy] > mf) mf = (int)col[yy];
                }
                maxFree[cx] = (int16_t)mf;
            }
        }
    }

    void rasterizePlacedWorld(const Poly& T, const PlacedPiece& p, double res, double dil) {
        if (NX <= 0 || NY <= 0) return;
        const double ox0 = -0.5;
        const double oy0 = -0.5;
        if (T.isCircle) {
            double rad = T.radius + dil;
            int cx0 = std::max(0, (int)std::floor((p.cx - rad - ox0) / res));
            int cx1 = std::min(NX - 1, (int)std::floor((p.cx + rad - ox0) / res));
            int cy0 = std::max(0, (int)std::floor((p.cy - rad - oy0) / res));
            int cy1 = std::min(NY - 1, (int)std::floor((p.cy + rad - oy0) / res));
            if (cx1 > maxDirtyX) maxDirtyX = cx1;
            if (cx1 > maxUsedX) maxUsedX = cx1;
            P c{p.cx, p.cy};
            for (int x = cx0; x <= cx1; x++) {
                double bx0 = ox0 + x * res;
                uint8_t* oc = &occ[(size_t)x * NY];
                for (int y = cy0; y <= cy1; y++) {
                    if (oc[y]) continue;
                    double by0 = oy0 + y * res;
                    if (pointBoxDist(c, bx0, by0, bx0 + res, by0 + res) <= rad) oc[y] = 1;
                }
            }
            return;
        }

        const auto& q = p.worldVerts;
        size_t m = q.size();
        if (m < 3) return;
        int rx0 = std::max(0, (int)std::floor((p.bbox.x0 - dil - ox0) / res));
        int rx1 = std::min(NX - 1, (int)std::floor((p.bbox.x1 + dil - ox0) / res));
        if (rx1 > maxDirtyX) maxDirtyX = rx1;
        if (rx1 > maxUsedX) maxUsedX = rx1;
        std::vector<double> ys;
        for (int x = rx0; x <= rx1; x++) {
            double xc = ox0 + (x + 0.5) * res;
            ys.clear();
            for (size_t i = 0; i < m; i++) {
                P a = q[i], b = q[(i + 1) % m];
                if ((a.x <= xc && xc < b.x) || (b.x <= xc && xc < a.x)) {
                    ys.push_back(a.y + (xc - a.x) * (b.y - a.y) / (b.x - a.x));
                }
            }
            std::sort(ys.begin(), ys.end());
            uint8_t* oc = &occ[(size_t)x * NY];
            for (size_t k = 0; k + 1 < ys.size(); k += 2) {
                int y0 = (int)std::ceil((ys[k] - oy0) / res - 0.5);
                int y1 = (int)std::floor((ys[k + 1] - oy0) / res - 0.5);
                for (int y = std::max(0, y0); y <= std::min(NY - 1, y1); y++) oc[y] = 1;
            }
        }
        for (size_t i = 0; i < m; i++) {
            P a = q[i], b = q[(i + 1) % m];
            int cx0 = std::max(0, (int)std::floor((std::min(a.x, b.x) - dil - ox0) / res));
            int cx1 = std::min(NX - 1, (int)std::floor((std::max(a.x, b.x) + dil - ox0) / res));
            for (int x = cx0; x <= cx1; x++) {
                double X0 = ox0 + x * res - dil;
                double X1 = ox0 + (x + 1) * res + dil;
                double ylo, yhi;
                if (std::fabs(b.x - a.x) < 1e-12) {
                    ylo = std::min(a.y, b.y);
                    yhi = std::max(a.y, b.y);
                } else {
                    double t0 = (X0 - a.x) / (b.x - a.x);
                    double t1 = (X1 - a.x) / (b.x - a.x);
                    if (t0 > t1) std::swap(t0, t1);
                    t0 = std::max(0.0, t0);
                    t1 = std::min(1.0, t1);
                    if (t0 > t1) continue;
                    double ya = a.y + t0 * (b.y - a.y);
                    double yb = a.y + t1 * (b.y - a.y);
                    ylo = std::min(ya, yb);
                    yhi = std::max(ya, yb);
                }
                int cy0 = std::max(0, (int)std::floor((ylo - dil - oy0) / res));
                int cy1 = std::min(NY - 1, (int)std::floor((yhi + dil - oy0) / res));
                uint8_t* oc = &occ[(size_t)x * NY];
                double bx0 = ox0 + x * res;
                for (int y = cy0; y <= cy1; y++) {
                    if (oc[y]) continue;
                    double by0 = oy0 + y * res;
                    if (segBoxDist(a, b, bx0, by0, bx0 + res, by0 + res) <= dil) oc[y] = 1;
                }
            }
        }
    }

    void rebuildFuFromOcc() {
        int lim = (maxDirtyX >= 0) ? std::min(NX - 1, maxDirtyX) : (NX - 1);
        maxUsedX = -1;
        for (int x = 0; x <= lim; x++) {
            const uint8_t* oc = &occ[(size_t)x * NY];
            int16_t* col = &fu[(size_t)x * NY];
            int mf = 0;
            int ho = -1;
            for (int yy = NY - 1; yy >= 0; yy--) {
                int up = (yy + 1 < NY) ? (int)col[yy + 1] : 0;
                if (oc[yy]) {
                    col[yy] = (int16_t)((up <= 0 && yy + 1 < NY) ? (up - 1) : -1);
                    if (ho < 0) ho = yy;
                } else {
                    col[yy] = (int16_t)((up > 0) ? (up + 1) : 1);
                }
                if ((int)col[yy] > mf) mf = (int)col[yy];
            }
            maxFree[x] = (int16_t)mf;
            highestOcc[x] = (int16_t)ho;
            if (ho >= 0 && x > maxUsedX) maxUsedX = x;
        }
        maxDirtyX = maxUsedX;
    }
};

struct BLFConfig {
    int crit = 0;
    double lam = 0.0;
    int yMode = 0;  // 0: bottom-left, 1: top-left, 2: alternating bottom/top
    std::vector<std::vector<uint8_t>> mask;
};

struct Placed {
    int type = 0;
    int rot = 0;
    int x = 0;
    int y = 0;
};

struct RasterContext {
    double res = 1.0;
    double dil = 0.502;
    int NX = 0;
    int NY = 0;
    std::vector<RasterType> rTypes;
    Sheet sheet;
    std::vector<std::vector<std::pair<int, int>>> frontier;
};

inline double computeEffectiveRes(double L, double W, double reqRes,
                                  uint64_t maxCells = 12000000ULL) {
    double spanX = L + 1.0;
    double spanY = W + 1.0;
    constexpr double MAX_NX = 20000000.0;
    constexpr double MAX_NY = 32000.0;  // fits safely in int16_t fu
    double eff = std::max({reqRes, spanX / MAX_NX, spanY / MAX_NY});
    double est = (spanX / eff) * (spanY / eff);
    if (est <= (double)maxCells) return eff;
    double minRes = std::sqrt((spanX * spanY) / (double)maxCells);
    return std::max(eff, minRes);
}

inline void finalizeRast(Rast& R, const std::vector<uint8_t>& g, double res,
                         bool trimX = true, bool trimY = true) {
    int x0 = trimX ? R.w : 0;
    int x1 = trimX ? -1 : R.w - 1;
    int y0 = trimY ? R.h : 0;
    int y1 = trimY ? -1 : R.h - 1;
    if (trimX || trimY) {
        for (int x = 0; x < R.w; x++) {
            for (int y = 0; y < R.h; y++) {
                if (g[(size_t)x * R.h + y]) {
                    if (trimX) { x0 = std::min(x0, x); x1 = std::max(x1, x); }
                    if (trimY) { y0 = std::min(y0, y); y1 = std::max(y1, y); }
                }
            }
        }
    }
    if (x1 < x0 || y1 < y0) {
        x0 = 0; x1 = 0; y0 = 0; y1 = 0;
    }
    int nw = x1 - x0 + 1;
    int nh = y1 - y0 + 1;
    R.runs.assign((size_t)nw, {});
    R.cells = 0;
    R.hmax = 0;
    R.jmax = 0;
    for (int x = 0; x < nw; x++) {
        int y = 0;
        while (y < nh) {
            if (g[(size_t)(x + x0) * R.h + y + y0]) {
                int a = y;
                while (y < nh && g[(size_t)(x + x0) * R.h + y + y0]) y++;
                R.runs[x].push_back({a, y - 1});
                R.cells += (y - a);
                if (y - a > R.hmax) {
                    R.hmax = y - a;
                    R.jmax = x;
                }
            } else {
                y++;
            }
        }
    }
    R.ox += x0 * res;
    R.oy += y0 * res;
    R.w = nw;
    R.h = nh;
    R.colOrder.clear();
    R.colOrder.push_back(R.jmax);
    for (int k = 0; k < nw; k++) {
        int j = (k % 2 == 0) ? k / 2 : nw - 1 - k / 2;
        if (j != R.jmax) R.colOrder.push_back(j);
    }
    std::vector<uint8_t> seen((size_t)nw, 0);
    std::vector<int> co;
    co.reserve((size_t)nw);
    for (int j : R.colOrder) {
        if (!seen[j]) { seen[j] = 1; co.push_back(j); }
    }
    for (int j = 0; j < nw; j++) {
        if (!seen[j]) co.push_back(j);
    }
    R.colOrder = std::move(co);

    R.flatRuns.clear();
    R.flatRuns.reserve((size_t)nw * 2);
    for (int j : R.colOrder) {
        for (const auto& ab : R.runs[j]) {
            R.flatRuns.push_back({(int32_t)j, (int32_t)ab.first, (int32_t)(ab.second - ab.first + 1)});
        }
    }

    std::vector<uint8_t> gg((size_t)(nw + 2) * (nh + 2), 0);
    for (int x = 0; x < nw; x++) {
        for (const auto& ab : R.runs[x]) {
            for (int y = ab.first; y <= ab.second; y++) {
                gg[(size_t)(x + 1) * (nh + 2) + y + 1] = 1;
            }
        }
    }
    R.rim.clear();
    for (int x = 0; x < nw + 2; x++) {
        for (int y = 0; y < nh + 2; y++) {
            if (gg[(size_t)x * (nh + 2) + y]) continue;
            bool adj = (x > 0 && gg[(size_t)(x - 1) * (nh + 2) + y]) ||
                       (x + 1 < nw + 2 && gg[(size_t)(x + 1) * (nh + 2) + y]) ||
                       (y > 0 && gg[(size_t)x * (nh + 2) + y - 1]) ||
                       (y + 1 < nh + 2 && gg[(size_t)x * (nh + 2) + y + 1]);
            if (adj) R.rim.push_back({(int32_t)(x - 1), (int32_t)(y - 1)});
        }
    }
    R.rimSample.clear();
    if (R.rim.size() > 256) {
        size_t stride = std::max<size_t>(2, R.rim.size() / 256);
        R.rimSample.reserve(260);
        for (size_t i = 0; i < R.rim.size(); i += stride) {
            R.rimSample.push_back(R.rim[i]);
        }
    }
}

inline void rasterizePolyIntoGrid(const std::vector<P>& q,
                                  double ox, double oy, int w, int h,
                                  double res, double dil,
                                  std::vector<uint8_t>& g) {
    size_t m = q.size();
    if (m < 3) return;
    std::vector<double> ys;
    bool anySet = false;
    for (int x = 0; x < w; x++) {
        double xc = ox + (x + 0.5) * res;
        ys.clear();
        for (size_t i = 0; i < m; i++) {
            P a = q[i], b = q[(i + 1) % m];
            if ((a.x <= xc && xc < b.x) || (b.x <= xc && xc < a.x)) {
                ys.push_back(a.y + (xc - a.x) * (b.y - a.y) / (b.x - a.x));
            }
        }
        std::sort(ys.begin(), ys.end());
        for (size_t k = 0; k + 1 < ys.size(); k += 2) {
            int y0 = (int)std::ceil((ys[k] - oy) / res - 0.5);
            int y1 = (int)std::floor((ys[k + 1] - oy) / res - 0.5);
            for (int y = std::max(0, y0); y <= std::min(h - 1, y1); y++) {
                g[(size_t)x * h + y] = 1;
                anySet = true;
            }
        }
    }
    if (dil < 0.0) {
        // Interior-only silhouette mode for GLS DensityGrid (eliminates false boundary overlaps at 1.0 mm gap!)
        if (!anySet) {
            double cx = 0.0, cy = 0.0;
            for (const P& p : q) { cx += p.x; cy += p.y; }
            int gx = std::clamp((int)std::floor((cx / (double)m - ox) / res), 0, w - 1);
            int gy = std::clamp((int)std::floor((cy / (double)m - oy) / res), 0, h - 1);
            g[(size_t)gx * h + gy] = 1;
        }
        return;
    }
    for (size_t i = 0; i < m; i++) {
        P a = q[i], b = q[(i + 1) % m];
        int cx0 = std::max(0, (int)std::floor((std::min(a.x, b.x) - dil - ox) / res));
        int cx1 = std::min(w - 1, (int)std::floor((std::max(a.x, b.x) + dil - ox) / res));
        for (int x = cx0; x <= cx1; x++) {
            double X0 = ox + x * res - dil;
            double X1 = ox + (x + 1) * res + dil;
            double ylo, yhi;
            if (std::fabs(b.x - a.x) < 1e-12) {
                ylo = std::min(a.y, b.y);
                yhi = std::max(a.y, b.y);
            } else {
                double t0 = (X0 - a.x) / (b.x - a.x);
                double t1 = (X1 - a.x) / (b.x - a.x);
                if (t0 > t1) std::swap(t0, t1);
                t0 = std::max(0.0, t0);
                t1 = std::min(1.0, t1);
                if (t0 > t1) continue;
                double ya = a.y + t0 * (b.y - a.y);
                double yb = a.y + t1 * (b.y - a.y);
                ylo = std::min(ya, yb);
                yhi = std::max(ya, yb);
            }
            int cy0 = std::max(0, (int)std::floor((ylo - dil - oy) / res));
            int cy1 = std::min(h - 1, (int)std::floor((yhi + dil - oy) / res));
            for (int y = cy0; y <= cy1; y++) {
                uint8_t& cell = g[(size_t)x * h + y];
                if (cell) continue;
                double bx0 = ox + x * res, by0 = oy + y * res;
                if (segBoxDist(a, b, bx0, by0, bx0 + res, by0 + res) <= dil) cell = 1;
            }
        }
    }
}

inline void rasterizeCircleIntoGrid(P c, double radius,
                                    double ox, double oy, int w, int h,
                                    double res, double dil,
                                    std::vector<uint8_t>& g) {
    bool interiorOnly = (dil < 0.0);
    double rad = interiorOnly ? std::max(0.5 * res, radius - 0.25) : (radius + dil);
    int cx0 = std::max(0, (int)std::floor((c.x - rad - ox) / res));
    int cx1 = std::min(w - 1, (int)std::floor((c.x + rad - ox) / res));
    int cy0 = std::max(0, (int)std::floor((c.y - rad - oy) / res));
    int cy1 = std::min(h - 1, (int)std::floor((c.y + rad - oy) / res));
    bool anySet = false;
    for (int x = cx0; x <= cx1; x++) {
        double bx0 = ox + x * res;
        for (int y = cy0; y <= cy1; y++) {
            uint8_t& cell = g[(size_t)x * h + y];
            if (cell) continue;
            double by0 = oy + y * res;
            if (interiorOnly) {
                double dx = (bx0 + 0.5 * res) - c.x;
                double dy = (by0 + 0.5 * res) - c.y;
                if (dx * dx + dy * dy <= rad * rad) { cell = 1; anySet = true; }
            } else {
                if (pointBoxDist(c, bx0, by0, bx0 + res, by0 + res) <= rad) { cell = 1; anySet = true; }
            }
        }
    }
    if (interiorOnly && !anySet && w > 0 && h > 0) {
        int gx = std::clamp((int)std::floor((c.x - ox) / res), 0, w - 1);
        int gy = std::clamp((int)std::floor((c.y - oy) / res), 0, h - 1);
        g[(size_t)gx * h + gy] = 1;
    }
}

inline Rast rasterizePolyImpl(const std::vector<P>& q, double theta,
                              double minx, double maxx, double miny, double maxy,
                              double res, double dil,
                              bool lockX, int NX, bool lockY, int NY) {
    Rast R;
    R.theta = theta;
    // Small sub-pixel phase shift avoids exact 0.500 scanline ties between exact-int & rotated inputs
    const double phase = 0.00137 * res;
    double padDil = std::max(0.0, dil);
    R.ox = lockX ? (minx - 0.5) : (minx - padDil - res - phase);
    R.oy = lockY ? (miny - 0.5) : (miny - padDil - res - phase);
    R.w = lockX ? NX : (int)std::ceil((maxx - minx + 2.0 * padDil) / res) + 3;
    R.h = lockY ? NY : (int)std::ceil((maxy - miny + 2.0 * padDil) / res) + 3;
    std::vector<uint8_t> g((size_t)R.w * R.h, 0);
    rasterizePolyIntoGrid(q, R.ox, R.oy, R.w, R.h, res, dil, g);
    finalizeRast(R, g, res, !lockX, !lockY);
    return R;
}

inline Rast rasterizePoly(const Poly& T, double theta, double res, double dil,
                          double L, double W, int NX, int NY) {
    double c = std::cos(theta), s = std::sin(theta);
    std::vector<P> q(T.localVerts.size());
    double minx = 1e18, maxx = -1e18, miny = 1e18, maxy = -1e18;
    for (size_t i = 0; i < T.localVerts.size(); i++) {
        double x = T.localVerts[i].x, y = T.localVerts[i].y;
        q[i] = {c * x - s * y, s * x + c * y};
        minx = std::min(minx, q[i].x);
        maxx = std::max(maxx, q[i].x);
        miny = std::min(miny, q[i].y);
        maxy = std::max(maxy, q[i].y);
    }
    Rast R = rasterizePolyImpl(q, theta, minx, maxx, miny, maxy, res, dil, false, NX, false, NY);
    double exactW = maxx - minx;
    double exactH = maxy - miny;
    bool needX = (R.w > NX && exactW <= L + 1e-9);
    bool needY = (R.h > NY && exactH <= W + 1e-9);
    if (needX || needY) {
        R = rasterizePolyImpl(q, theta, minx, maxx, miny, maxy, res, dil, needX, NX, needY, NY);
    }
    return R;
}

inline Rast rasterizeCircleImpl(const Poly& T, double res, double dil,
                                bool lockX, int NX, bool lockY, int NY) {
    Rast R;
    double rad = T.radius + std::max(0.0, dil);
    R.ox = lockX ? (-T.radius - 0.5) : (-rad - res);
    R.oy = lockY ? (-T.radius - 0.5) : (-rad - res);
    R.w = lockX ? NX : (int)std::ceil(2.0 * rad / res) + 3;
    R.h = lockY ? NY : (int)std::ceil(2.0 * rad / res) + 3;
    std::vector<uint8_t> g((size_t)R.w * R.h, 0);
    rasterizeCircleIntoGrid({0.0, 0.0}, T.radius, R.ox, R.oy, R.w, R.h, res, dil, g);
    finalizeRast(R, g, res, !lockX, !lockY);
    return R;
}

inline Rast rasterizeCircle(const Poly& T, double res, double dil,
                            double L, double W, int NX, int NY) {
    Rast R = rasterizeCircleImpl(T, res, dil, false, NX, false, NY);
    double diam = 2.0 * T.radius;
    bool needX = (R.w > NX && diam <= L + 1e-9);
    bool needY = (R.h > NY && diam <= W + 1e-9);
    if (needX || needY) {
        R = rasterizeCircleImpl(T, res, dil, needX, NX, needY, NY);
    }
    return R;
}

inline double computeMBRAngle(const std::vector<P>& hullPts, double* outAspect = nullptr) {
    CanonicalMBR m = computeCanonicalMBR(hullPts);
    if (outAspect) *outAspect = m.aspect;
    return m.angle;
}

inline void buildRotations(const Poly& T, int typeIdx, RasterType& RT,
                           int rotLevel, double res, double dil,
                           double L, double W, int NX, int NY) {
    RT.typeIdx = typeIdx;
    RT.rots.clear();
    if (T.isCircle) {
        RT.rots.push_back(rasterizeCircle(T, res, dil, L, W, NX, NY));
        RT.nPrimary = 1;
        RT.nAxis = 1;
        return;
    }
    double aspect = 1.0;
    double base = computeMBRAngle(T.hull, &aspect);

    std::vector<double> ang;
    auto add = [&](double a, double minSep = 0.015) {
        a = std::fmod(a, 2.0 * M_PI);
        if (a < 0.0) a += 2.0 * M_PI;
        for (double b : ang) {
            double df = std::fabs(a - b);
            df = std::min(df, 2.0 * M_PI - df);
            if (df < minSep) return;
        }
        ang.push_back(a);
    };

    // 1. Primary canonical MBR angles (4, rotation-invariant!)
    for (int k = 0; k < 4; k++) add(base + k * M_PI / 2.0, 1e-5);
    RT.nPrimary = (int)ang.size();

    // 2. Longest distinct hull-edge alignment angles (up to 4, rotation-invariant!)
    if (rotLevel >= 8) {
        std::vector<std::pair<double, double>> edgeLens;
        edgeLens.reserve(T.hull.size());
        for (size_t i = 0; i < T.hull.size(); i++) {
            P a = T.hull[i], b = T.hull[(i + 1) % T.hull.size()];
            double len = dist(a, b);
            double phi = -std::atan2(b.y - a.y, b.x - a.x);
            edgeLens.push_back({len, phi});
        }
        std::sort(edgeLens.begin(), edgeLens.end(),
                  [](const auto& x, const auto& y) { return x.first > y.first; });
        for (const auto& el : edgeLens) {
            size_t before = ang.size();
            for (int k = 0; k < 4; k++) add(el.second + k * M_PI / 2.0, 0.045);
            if (ang.size() > before) break;
        }
    }
    RT.nAxis = (int)ang.size();

    // 3. Interlocking zipper tilts (+-3.2 deg) for elongated/concave pieces + diagonals (rotation-invariant!)
    if (rotLevel >= 12) {
        if (aspect > 1.75 || T.convexity < 0.92) {
            double tilt = (aspect > 3.2) ? 0.052 : 0.068;
            // Landscape-axis interlocking tilts (4 angles — crucial for tapered garment seams!)
            add(base + tilt, 0.022);
            add(base - tilt, 0.022);
            add(base + M_PI + tilt, 0.022);
            add(base + M_PI - tilt, 0.022);
            // Plus 2 diagonal angles
            add(base + M_PI * 0.25, 0.035);
            add(base + M_PI * 0.75, 0.035);
        } else {
            for (int k = 0; k < 4; k++) add(base + M_PI / 4.0 + k * M_PI / 2.0, 0.035);
        }
    }

    // 4. Additional vertical tilts & extra uniform angles when rotLevel >= 16
    if (rotLevel >= 16) {
        double tilt = (aspect > 3.2) ? 0.052 : 0.068;
        for (int k = 0; k < 4; k++) {
            add(base + k * M_PI / 2.0 + tilt, 0.022);
            add(base + k * M_PI / 2.0 - tilt, 0.022);
        }
        for (int k = 0; k < 4; k++) add(base + M_PI / 4.0 + k * M_PI / 2.0, 0.03);
    }

    if (rotLevel > 20) {
        int extra = rotLevel - (int)ang.size();
        for (int k = 0; k < extra; k++) {
            add(base + (2.0 * M_PI * k) / (double)std::max(1, extra), 0.02);
        }
    }

    size_t maxRots = (size_t)std::max(rotLevel + 2, 14);
    if (ang.size() > maxRots) ang.resize(maxRots);

    RT.rots.reserve(ang.size());
    for (double a : ang) {
        RT.rots.push_back(rasterizePoly(T, a, res, dil, L, W, NX, NY));
    }
}

inline void initRasterContext(const InputData& in, RasterContext& ctx,
                              double reqRes, int rotLevel, double dil = 0.502,
                              double xScale = 1.0) {
    ctx.res = computeEffectiveRes(in.L * xScale, in.W, reqRes);
    ctx.dil = dil;
    ctx.NX = std::clamp((int)std::floor((in.L * xScale + 1.0) / ctx.res + 1e-9), 1, 20000000);
    ctx.NY = std::clamp((int)std::floor((in.W + 1.0) / ctx.res + 1e-9), 1, 20000000);
    int realNX = std::clamp((int)std::floor((in.L + 1.0) / ctx.res + 1e-9), 1, ctx.NX);
    ctx.rTypes.resize(in.pieces.size());
    for (size_t i = 0; i < in.pieces.size(); i++) {
        buildRotations(in.pieces[i], (int)i, ctx.rTypes[i], rotLevel,
                       ctx.res, ctx.dil, in.L, in.W, realNX, ctx.NY);
    }
    ctx.sheet.init(ctx.NX, ctx.NY);
    ctx.frontier.resize(in.pieces.size());
}

struct BLFResult {
    double area = 0.0;
    double meanX = 0.0;
    int maxUsedX = -1;
    bool allPlaced = false;
    bool timedOut = false;
};

template <typename NowFn>
inline BLFResult runBLFPreparedEx(const InputData& in,
                                  const std::vector<RasterType>& rTypes,
                                  Sheet& sheet,
                                  std::vector<std::vector<std::pair<int, int>>>& frontier,
                                  const std::vector<int>& order,
                                  const BLFConfig& cfg,
                                  bool abortOnFail,
                                  int maxColsLimit,
                                  std::vector<Placed>& placed,
                                  double deadlineSec,
                                  NowFn&& nowFn) {
    BLFResult res;
    placed.clear();
    placed.reserve(order.size());
    frontier.assign(rTypes.size(), {});
    for (size_t t = 0; t < rTypes.size(); t++) {
        frontier[t].assign(rTypes[t].rots.size(), {0, 0});
    }
    res.allPlaced = true;
    double sumWX = 0.0;
    int colCap = std::min(sheet.NX, maxColsLimit);
    for (size_t idx = 0; idx < order.size(); idx++) {
        if ((idx & 63) == 0 && nowFn() >= deadlineSec) {
            res.allPlaced = false;
            res.timedOut = true;
            res.maxUsedX = sheet.maxUsedX;
            return res;
        }
        int t = order[idx];
        const Poly& T = in.pieces[t];
        const RasterType& RT = rTypes[t];
        int nr = (int)RT.rots.size();
        int bestR = -1, bx = 0, by = 0;
        double bestKey = 1e30;
        bool wantTop = (cfg.yMode == 1) || (cfg.yMode == 2 && ((idx & 1) != 0));
        int bestY = wantTop ? -1 : INT_MAX;
        for (int k = 0; k < nr; k++) {
            if (!cfg.mask.empty() && !cfg.mask[t][k]) continue;
            if ((sheet.NY > 8192 || ((k & 7) == 0 && nr >= 16)) && nowFn() >= deadlineSec) {
                res.allPlaced = false;
                res.timedOut = true;
                res.maxUsedX = sheet.maxUsedX;
                return res;
            }
            const Rast& R = RT.rots[k];
            if (R.w > colCap || R.h > sheet.NY) continue;
            double off = (cfg.crit == 1) ? R.w : (cfg.crit == 2 ? R.w * 0.5 : 0.0);
            double bonusMax = cfg.lam * std::sqrt((double)R.cells);
            int xlim = colCap - R.w;
            int ylimAt = sheet.NY + 1;
            if (bestR >= 0) {
                double xl = bestKey + bonusMax - off;
                if (xl < -1e-9) continue;
                int xlimFloor = (int)std::floor(xl + 1e-9);
                if (xlimFloor < xlim) {
                    xlim = std::max(0, xlimFloor);
                    if (!wantTop && cfg.lam == 0.0 && std::fabs(xl - xlimFloor) < 1e-9) ylimAt = bestY;
                }
            }
            auto& fr = frontier[t][k];
            if (fr.first > xlim) continue;
            int x = 0, y = 0;
            bool findTimedOut = false;
            if (sheet.findWithDeadline(R, xlim, ylimAt, x, y, fr.first, fr.second,
                                       deadlineSec, nowFn, findTimedOut)) {
                if (wantTop) {
                    y = sheet.findTopInCol(R, x, y);
                }
                double key = x + off;
                if (cfg.lam > 0.0) {
                    double cChosen = sheet.contact(R, x, y);
                    if (!wantTop) {
                        // Also check exact top-wall placement at the same column x (O(1) probe!)
                        int yTop = sheet.NY - R.h;
                        if (yTop > y && sheet.check(R, x, yTop) == 0) {
                            double cTop = sheet.contact(R, x, yTop);
                            if (cTop > cChosen + 0.04) {
                                cChosen = cTop;
                                y = yTop;
                            }
                        }
                    } else {
                        // Check bottom-wall placement at the same column x if it hugs much tighter
                        if (y > 0 && sheet.check(R, x, 0) == 0) {
                            double cBot = sheet.contact(R, x, 0);
                            if (cBot > cChosen + 0.04) {
                                cChosen = cBot;
                                y = 0;
                            }
                        }
                    }
                    key -= cfg.lam * cChosen * std::sqrt((double)R.cells);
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
                res.allPlaced = false;
                res.timedOut = true;
                res.maxUsedX = sheet.maxUsedX;
                return res;
            }
        }
        if (bestR < 0) {
            res.allPlaced = false;
            if (abortOnFail) {
                res.maxUsedX = sheet.maxUsedX;
                return res;
            }
            continue;
        }
        const Rast& chosen = RT.rots[bestR];
        sheet.place(chosen, bx, by);
        placed.push_back({t, bestR, bx, by});
        res.area += T.area;
        sumWX += T.area * (bx + 0.5 * chosen.w);
    }
    res.maxUsedX = sheet.maxUsedX;
    res.meanX = (res.area > 0.0) ? (sumWX / res.area) : 0.0;
    return res;
}

template <typename NowFn>
inline double runBLFPrepared(const InputData& in, RasterContext& ctx,
                             const std::vector<int>& order, const BLFConfig& cfg,
                             bool abortOnFail, std::vector<Placed>& placed,
                             bool& allPlaced, double deadlineSec, NowFn&& nowFn,
                             bool* timedOut = nullptr) {
    BLFResult r = runBLFPreparedEx(in, ctx.rTypes, ctx.sheet, ctx.frontier,
                                   order, cfg, abortOnFail, ctx.NX, placed, deadlineSec, nowFn);
    allPlaced = r.allPlaced;
    if (timedOut) *timedOut = r.timedOut;
    return r.area;
}

inline double runBLFPrepared(const InputData& in, RasterContext& ctx,
                             const std::vector<int>& order, const BLFConfig& cfg,
                             bool abortOnFail, std::vector<Placed>& placed,
                             bool& allPlaced) {
    auto zeroNow = []() { return 0.0; };
    return runBLFPrepared(in, ctx, order, cfg, abortOnFail, placed, allPlaced, 1e18, zeroNow, nullptr);
}

template <typename NowFn>
inline double runBLF(const InputData& in, RasterContext& ctx,
                     const std::vector<int>& order, const BLFConfig& cfg,
                     bool abortOnFail, std::vector<Placed>& placed,
                     bool& allPlaced, double deadlineSec, NowFn&& nowFn,
                     bool* timedOut = nullptr) {
    ctx.sheet.reset();
    return runBLFPrepared(in, ctx, order, cfg, abortOnFail, placed, allPlaced,
                          deadlineSec, nowFn, timedOut);
}

inline double runBLF(const InputData& in, RasterContext& ctx,
                     const std::vector<int>& order, const BLFConfig& cfg,
                     bool abortOnFail, std::vector<Placed>& placed,
                     bool& allPlaced) {
    ctx.sheet.reset();
    return runBLFPrepared(in, ctx, order, cfg, abortOnFail, placed, allPlaced);
}

inline BLFConfig makeBLFCfg(const std::vector<RasterType>& rTypes, int crit, int rotMode) {
    BLFConfig c;
    c.crit = crit;
    c.mask.resize(rTypes.size());
    for (size_t t = 0; t < rTypes.size(); t++) {
        int nr = (int)rTypes[t].rots.size();
        int np = rTypes[t].nPrimary;
        int na = rTypes[t].nAxis;
        int lim = (rotMode == 0) ? np : ((rotMode == 1) ? nr : std::min(nr, std::max(na, np + 4)));
        c.mask[t].assign((size_t)nr, 0);
        for (int k = 0; k < std::min(nr, lim); k++) c.mask[t][k] = 1;
    }
    return c;
}

inline BLFConfig makeBLFCfg(const RasterContext& ctx, int crit, int rotMode) {
    return makeBLFCfg(ctx.rTypes, crit, rotMode);
}

inline std::vector<int> makeOrder(const InputData& in, const std::vector<RasterType>& rTypes,
                                  int n, int sortMode, std::mt19937& rng, double noise) {
    size_t totalQty = 0;
    for (const auto& T : in.pieces) totalQty += (size_t)T.quantity;
    std::vector<int> order;
    order.reserve((size_t)n * totalQty);

    if (sortMode == 3) {
        // Interleaved set-by-set order (largest to smallest within each set)
        std::vector<std::pair<double, int>> oneSet;
        oneSet.reserve(totalQty);
        for (int t = 0; t < (int)in.pieces.size(); t++) {
            double k = in.pieces[t].area;
            if (noise > 0.0) {
                k *= 1.0 + noise * std::uniform_real_distribution<double>(-1.0, 1.0)(rng);
            }
            for (int c = 0; c < in.pieces[t].quantity; c++) oneSet.push_back({k, t});
        }
        std::stable_sort(oneSet.begin(), oneSet.end(),
                         [](const auto& a, const auto& b) { return a.first > b.first; });
        for (int s = 0; s < n; s++) {
            for (const auto& p : oneSet) order.push_back(p.second);
        }
        return order;
    }

    if (sortMode == 4 && n > 0 && in.pieces.size() > 1 && (size_t)n * totalQty <= 360) {
        // W-Knapsack Mixed-Column Ordering on raw singletons
        std::vector<double> hMm(in.pieces.size(), 0.0);
        std::vector<int> remCnt(in.pieces.size(), 0);
        for (size_t t = 0; t < in.pieces.size(); t++) {
            remCnt[t] = in.pieces[t].quantity * n;
            const Poly& T = in.pieces[t];
            if (T.isCircle) {
                hMm[t] = 2.0 * T.radius;
            } else {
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
                hMm[t] = std::min(x1 - x0, y1 - y0);
            }
        }
        std::vector<int> typesByArea(in.pieces.size());
        std::iota(typesByArea.begin(), typesByArea.end(), 0);
        std::stable_sort(typesByArea.begin(), typesByArea.end(), [&](int a, int b) {
            double ka = in.pieces[a].area, kb = in.pieces[b].area;
            return ka > kb;
        });
        double smallThresh = std::max(55.0, in.W * 0.055);
        while (true) {
            int anchor = -1;
            for (int t : typesByArea) {
                if (remCnt[t] > 0 && hMm[t] >= smallThresh && hMm[t] <= in.W + 1e-6) {
                    anchor = t;
                    break;
                }
            }
            if (anchor < 0) break;
            remCnt[anchor]--;
            order.push_back(anchor);
            double remW = in.W - (hMm[anchor] + 1.05);
            while (remW >= smallThresh) {
                int bestT = -1;
                double bestSc = -1e30;
                for (int t : typesByArea) {
                    if (remCnt[t] <= 0 || hMm[t] < smallThresh) continue;
                    double need = hMm[t] + 1.05;
                    if (need <= remW + 1e-6) {
                        double sc = need * 2.0 + std::sqrt(std::max(1.0, in.pieces[t].area)) * 0.1;
                        if (noise > 0.0) sc *= 1.0 + 0.5 * noise * std::uniform_real_distribution<double>(-1.0, 1.0)(rng);
                        if (sc > bestSc) { bestSc = sc; bestT = t; }
                    }
                }
                if (bestT < 0) break;
                remCnt[bestT]--;
                order.push_back(bestT);
                remW -= (hMm[bestT] + 1.05);
            }
        }
        for (int t : typesByArea) {
            while (remCnt[t]-- > 0) order.push_back(t);
        }
        return order;
    }

    std::vector<std::pair<double, int>> key;
    key.reserve((size_t)n * totalQty);
    for (int t = 0; t < (int)in.pieces.size(); t++) {
        const Poly& T = in.pieces[t];
        const Rast& R = rTypes[t].rots[0];
        double k;
        if (sortMode == 0) {
            k = T.area;
        } else if (sortMode == 1) {
            k = (double)R.w * R.h;
        } else {
            k = (double)std::max(R.w, R.h);
        }
        if (noise > 0.0) {
            k *= 1.0 + noise * std::uniform_real_distribution<double>(-1.0, 1.0)(rng);
        }
        for (int c = 0; c < T.quantity * n; c++) {
            key.push_back({k, t});
        }
    }
    std::stable_sort(key.begin(), key.end(),
                     [](const auto& a, const auto& b) { return a.first > b.first; });
    for (const auto& p : key) order.push_back(p.second);
    return order;
}

inline std::vector<int> makeOrder(const InputData& in, const RasterContext& ctx,
                                  int n, int sortMode, std::mt19937& rng, double noise) {
    return makeOrder(in, ctx.rTypes, n, sortMode, rng, noise);
}

inline std::vector<PlacedPiece> toPlacedPieces(const InputData& in,
                                               const std::vector<RasterType>& rTypes,
                                               double res,
                                               const std::vector<Placed>& placed,
                                               int setOffset = 0) {
    std::vector<int> cnt(in.pieces.size(), 0);
    std::vector<PlacedPiece> out;
    out.reserve(placed.size());
    for (const auto& p : placed) {
        const Poly& T = in.pieces[p.type];
        const Rast& R = rTypes[p.type].rots[p.rot];
        int setId = setOffset + cnt[p.type]++ / T.quantity + 1;
        double cx = -0.5 + p.x * res - R.ox;
        double cy = -0.5 + p.y * res - R.oy;
        PlacedPiece pp;
        pp.type = p.type;
        pp.set_id = setId;
        pp.setPose(T, cx, cy, R.theta);
        out.push_back(std::move(pp));
    }
    return out;
}

inline std::vector<PlacedPiece> toPlacedPieces(const InputData& in,
                                               const RasterContext& ctx,
                                               const std::vector<Placed>& placed,
                                               int setOffset = 0) {
    return toPlacedPieces(in, ctx.rTypes, ctx.res, placed, setOffset);
}

}  // namespace vainest
