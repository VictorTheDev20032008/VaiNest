#pragma once

#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace vainest {

struct P {
    double x = 0.0;
    double y = 0.0;

    P operator+(const P& o) const { return {x + o.x, y + o.y}; }
    P operator-(const P& o) const { return {x - o.x, y - o.y}; }
    P operator*(double s) const { return {x * s, y * s}; }
};

inline double dot(P a, P b) { return a.x * b.x + a.y * b.y; }
inline double cross(P a, P b) { return a.x * b.y - a.y * b.x; }
inline double cross(P o, P a, P b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); }
inline double distSq(P a, P b) {
    double dx = a.x - b.x, dy = a.y - b.y;
    return dx * dx + dy * dy;
}
inline double dist(P a, P b) { return std::hypot(a.x - b.x, a.y - b.y); }

struct BBox {
    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;

    static BBox empty() {
        return {1e30, 1e30, -1e30, -1e30};
    }

    void expand(P p) {
        if (p.x < x0) x0 = p.x;
        if (p.x > x1) x1 = p.x;
        if (p.y < y0) y0 = p.y;
        if (p.y > y1) y1 = p.y;
    }

    bool overlaps(const BBox& o, double margin = 0.0) const {
        return x1 + margin >= o.x0 && o.x1 + margin >= x0 &&
               y1 + margin >= o.y0 && o.y1 + margin >= y0;
    }

    bool contains(P p) const {
        return p.x >= x0 && p.x <= x1 && p.y >= y0 && p.y <= y1;
    }
};

inline double bboxDistSq(const BBox& a, const BBox& b) {
    double dx = 0.0;
    if (a.x1 < b.x0) dx = b.x0 - a.x1;
    else if (b.x1 < a.x0) dx = a.x0 - b.x1;
    double dy = 0.0;
    if (a.y1 < b.y0) dy = b.y0 - a.y1;
    else if (b.y1 < a.y0) dy = a.y0 - b.y1;
    return dx * dx + dy * dy;
}

inline double pointSegDistSq(P p, P a, P b) {
    double dx = b.x - a.x, dy = b.y - a.y;
    double l2 = dx * dx + dy * dy;
    double t = (l2 > 0.0) ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / l2 : 0.0;
    if (t < 0.0) t = 0.0;
    else if (t > 1.0) t = 1.0;
    double ex = a.x + t * dx - p.x;
    double ey = a.y + t * dy - p.y;
    return ex * ex + ey * ey;
}

inline double pointSegDist(P p, P a, P b) {
    return std::sqrt(pointSegDistSq(p, a, b));
}

inline double pointBoxDist(P p, double x0, double y0, double x1, double y1) {
    double dx = std::max({x0 - p.x, 0.0, p.x - x1});
    double dy = std::max({y0 - p.y, 0.0, p.y - y1});
    return std::hypot(dx, dy);
}

inline bool segsIntersect(P a, P b, P c, P d) {
    if (std::max(a.x, b.x) < std::min(c.x, d.x) - 1e-12 ||
        std::max(c.x, d.x) < std::min(a.x, b.x) - 1e-12 ||
        std::max(a.y, b.y) < std::min(c.y, d.y) - 1e-12 ||
        std::max(c.y, d.y) < std::min(a.y, b.y) - 1e-12) {
        return false;
    }
    double d1 = cross(c, d, a);
    double d2 = cross(c, d, b);
    double d3 = cross(a, b, c);
    double d4 = cross(a, b, d);
    if (((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) &&
        ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))) {
        return true;
    }
    auto onSeg = [](P p, P q, P r) {
        return std::min(p.x, q.x) - 1e-12 <= r.x && r.x <= std::max(p.x, q.x) + 1e-12 &&
               std::min(p.y, q.y) - 1e-12 <= r.y && r.y <= std::max(p.y, q.y) + 1e-12;
    };
    if (d1 == 0.0 && onSeg(c, d, a)) return true;
    if (d2 == 0.0 && onSeg(c, d, b)) return true;
    if (d3 == 0.0 && onSeg(a, b, c)) return true;
    if (d4 == 0.0 && onSeg(a, b, d)) return true;
    return false;
}

inline double segBoxDist(P a, P b, double x0, double y0, double x1, double y1) {
    auto inside = [&](P p) { return p.x >= x0 && p.x <= x1 && p.y >= y0 && p.y <= y1; };
    if (inside(a) || inside(b)) return 0.0;
    P c[4] = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
    for (int k = 0; k < 4; k++) {
        if (segsIntersect(a, b, c[k], c[(k + 1) & 3])) return 0.0;
    }
    double d = std::min(pointBoxDist(a, x0, y0, x1, y1), pointBoxDist(b, x0, y0, x1, y1));
    for (int k = 0; k < 4; k++) d = std::min(d, pointSegDist(c[k], a, b));
    return d;
}

inline double segSegDistSq(P a, P b, P c, P d) {
    if (segsIntersect(a, b, c, d)) return 0.0;
    double d1 = pointSegDistSq(a, c, d);
    double d2 = pointSegDistSq(b, c, d);
    double d3 = pointSegDistSq(c, a, b);
    double d4 = pointSegDistSq(d, a, b);
    return std::min({d1, d2, d3, d4});
}

inline double polygonAreaSigned(const std::vector<P>& v) {
    double s = 0.0;
    size_t m = v.size();
    for (size_t i = 0; i < m; i++) {
        const P& a = v[i];
        const P& b = v[(i + 1) % m];
        s += a.x * b.y - b.x * a.y;
    }
    return 0.5 * s;
}

inline std::vector<P> convexHull(std::vector<P> p) {
    std::sort(p.begin(), p.end(), [](P a, P b) {
        return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
    if (p.size() < 3) return p;
    std::vector<P> h(2 * p.size());
    size_t k = 0;
    for (size_t i = 0; i < p.size(); i++) {
        while (k >= 2 && cross(h[k - 2], h[k - 1], p[i]) <= 0.0) k--;
        h[k++] = p[i];
    }
    for (size_t i = p.size() - 1, t = k + 1; i > 0; i--) {
        while (k >= t && cross(h[k - 2], h[k - 1], p[i - 1]) <= 0.0) k--;
        h[k++] = p[i - 1];
    }
    h.resize(k - 1);
    return h;
}

struct CanonicalMBR {
    double area = 0.0;
    double angle = 0.0;
    double aspect = 1.0;
};

// Rigid-rotation-invariant minimum bounding rectangle (checks all 4 quadrants per hull edge)
inline CanonicalMBR computeCanonicalMBR(const std::vector<P>& pts) {
    CanonicalMBR out;
    if (pts.size() < 3) return out;
    std::vector<P> h = convexHull(pts);
    if (h.size() < 2) return out;

    P hc{0.0, 0.0};
    for (P p : h) { hc.x += p.x; hc.y += p.y; }
    hc.x /= (double)h.size();
    hc.y /= (double)h.size();

    double bestArea = 1e30;
    double bestTie1 = -1e30;
    double bestTie2 = -1e30;
    bool bestLand = false;

    for (size_t i = 0; i < h.size(); i++) {
        P a = h[i], b = h[(i + 1) % h.size()];
        double basePhi = -std::atan2(b.y - a.y, b.x - a.x);
        for (int q = 0; q < 4; q++) {
            double ang = basePhi + q * (M_PI * 0.5);
            double c = std::cos(ang), s = std::sin(ang);
            double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18;
            for (P p : h) {
                double x = c * p.x - s * p.y;
                double y = s * p.x + c * p.y;
                if (x < x0) x0 = x;
                if (x > x1) x1 = x;
                if (y < y0) y0 = y;
                if (y > y1) y1 = y;
            }
            double bw = x1 - x0, bh = y1 - y0;
            double area = bw * bh;
            bool land = (bw >= bh - 1e-6);
            double hcx = c * hc.x - s * hc.y;
            double hcy = s * hc.x + c * hc.y;
            double tie1 = hcx - 0.5 * (x0 + x1);
            double tie2 = hcy - 0.5 * (y0 + y1);

            double epsA = 1e-6 * std::max(1.0, bestArea);
            bool better = false;
            if (area < bestArea - epsA) {
                better = true;
            } else if (std::fabs(area - bestArea) <= epsA) {
                if (land != bestLand) {
                    better = land;
                } else if (tie1 > bestTie1 + 1e-6) {
                    better = true;
                } else if (std::fabs(tie1 - bestTie1) <= 1e-6 && tie2 > bestTie2 + 1e-6) {
                    better = true;
                }
            }
            if (better) {
                bestArea = area;
                bestLand = land;
                bestTie1 = tie1;
                bestTie2 = tie2;
                out.area = area;
                out.angle = ang;
                out.aspect = (std::min(bw, bh) > 1e-9) ? (std::max(bw, bh) / std::min(bw, bh)) : 1.0;
            }
        }
    }
    return out;
}

inline bool pointInPoly(P p, const std::vector<P>& v) {
    bool inside = false;
    size_t m = v.size();
    for (size_t i = 0, j = m - 1; i < m; j = i++) {
        const P& a = v[i];
        const P& b = v[j];
        if ((a.y > p.y) != (b.y > p.y)) {
            double xInt = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if (p.x < xInt) inside = !inside;
        }
    }
    return inside;
}

struct Poly {
    std::string id;
    int quantity = 0;
    bool isCircle = false;
    double radius = 0.0;
    std::vector<P> v;
    std::vector<P> localVerts;
    double area = 0.0;
    P G{0.0, 0.0};
    BBox localBBox;
    double maxRadius = 0.0;
    double convexity = 1.0;
    std::vector<P> hull;

    struct Edge {
        P a, b;
        BBox box;
    };
    std::vector<Edge> localEdges;

    bool finalizeGeometry() {
        if (isCircle) {
            if (!std::isfinite(radius) || radius < 1.0) return false;
            area = M_PI * radius * radius;
            G = {0.0, 0.0};
            localVerts.clear();
            localEdges.clear();
            hull.clear();
            localBBox = {-radius, -radius, radius, radius};
            maxRadius = radius;
            convexity = 1.0;
            return true;
        }
        if (v.size() < 3 || v.size() > 256) return false;
        double A2 = 0.0, cx = 0.0, cy = 0.0;
        size_t m = v.size();
        for (size_t i = 0; i < m; i++) {
            const P& a = v[i];
            const P& b = v[(i + 1) % m];
            if (!std::isfinite(a.x) || !std::isfinite(a.y)) return false;
            double cr = a.x * b.y - b.x * a.y;
            A2 += cr;
            cx += (a.x + b.x) * cr;
            cy += (a.y + b.y) * cr;
        }
        double A = 0.5 * A2;
        if (!std::isfinite(A) || std::fabs(A) <= 1e-9) return false;
        area = std::fabs(A);
        G = {cx / (6.0 * A), cy / (6.0 * A)};
        if (!std::isfinite(G.x) || !std::isfinite(G.y)) return false;

        localVerts.resize(m);
        localBBox = BBox::empty();
        maxRadius = 0.0;
        for (size_t i = 0; i < m; i++) {
            P lv = {v[i].x - G.x, v[i].y - G.y};
            localVerts[i] = lv;
            localBBox.expand(lv);
            double r = std::hypot(lv.x, lv.y);
            if (r > maxRadius) maxRadius = r;
        }
        localEdges.resize(m);
        for (size_t i = 0; i < m; i++) {
            P a = localVerts[i];
            P b = localVerts[(i + 1) % m];
            BBox eb = {std::min(a.x, b.x), std::min(a.y, b.y),
                       std::max(a.x, b.x), std::max(a.y, b.y)};
            localEdges[i] = {a, b, eb};
        }
        hull = convexHull(v);
        double hullArea = std::fabs(polygonAreaSigned(hull));
        convexity = (hullArea > 1e-12) ? std::min(1.0, area / hullArea) : 1.0;
        return true;
    }
};

struct InputData {
    double L = 6000.0;
    double W = 1500.0;
    double setArea = 0.0;
    std::vector<Poly> pieces;
};

struct PlacedPiece {
    int type = -1;
    int set_id = 0;
    double cx = 0.0;
    double cy = 0.0;
    double theta = 0.0;
    double cos_t = 1.0;
    double sin_t = 0.0;
    BBox bbox;
    std::vector<P> worldVerts;

    void rebuildFromPose(const Poly& p) {
        cos_t = std::cos(theta);
        sin_t = std::sin(theta);
        if (p.isCircle) {
            worldVerts.clear();
            bbox = {cx - p.radius, cy - p.radius, cx + p.radius, cy + p.radius};
            return;
        }
        size_t m = p.localVerts.size();
        worldVerts.resize(m);
        bbox = BBox::empty();
        for (size_t i = 0; i < m; i++) {
            const P& lv = p.localVerts[i];
            P wv = {cx + cos_t * lv.x - sin_t * lv.y,
                    cy + sin_t * lv.x + cos_t * lv.y};
            worldVerts[i] = wv;
            bbox.expand(wv);
        }
    }

    void setPose(const Poly& p, double x, double y, double ang) {
        cx = x;
        cy = y;
        theta = ang;
        rebuildFromPose(p);
    }

    void translateBy(double dx, double dy) {
        cx += dx;
        cy += dy;
        bbox.x0 += dx;
        bbox.x1 += dx;
        bbox.y0 += dy;
        bbox.y1 += dy;
        for (auto& p : worldVerts) {
            p.x += dx;
            p.y += dy;
        }
    }
};

inline double polyPolyDistSq(const std::vector<P>& A, const BBox& bA,
                             const std::vector<P>& B, const BBox& bB) {
    if (bA.overlaps(bB, 0.0)) {
        if (bB.contains(A[0]) && pointInPoly(A[0], B)) return 0.0;
        if (bA.contains(B[0]) && pointInPoly(B[0], A)) return 0.0;
    }
    double best = 1e60;
    size_t mA = A.size();
    size_t mB = B.size();
    for (size_t i = 0; i < mA; i++) {
        const P& a1 = A[i];
        const P& a2 = A[(i + 1) % mA];
        BBox ebA = {std::min(a1.x, a2.x), std::min(a1.y, a2.y),
                    std::max(a1.x, a2.x), std::max(a1.y, a2.y)};
        if (bboxDistSq(ebA, bB) >= best) continue;
        for (size_t j = 0; j < mB; j++) {
            const P& b1 = B[j];
            const P& b2 = B[(j + 1) % mB];
            BBox ebB = {std::min(b1.x, b2.x), std::min(b1.y, b2.y),
                        std::max(b1.x, b2.x), std::max(b1.y, b2.y)};
            if (bboxDistSq(ebA, ebB) >= best) continue;
            double d2 = segSegDistSq(a1, a2, b1, b2);
            if (d2 < best) {
                best = d2;
                if (best == 0.0) return 0.0;
            }
        }
    }
    return best;
}

inline double circlePolyDist(P c, double r, const std::vector<P>& V, const BBox& bV) {
    double best2 = 1e60;
    size_t m = V.size();
    for (size_t i = 0; i < m; i++) {
        const P& a = V[i];
        const P& b = V[(i + 1) % m];
        double d2 = pointSegDistSq(c, a, b);
        if (d2 < best2) best2 = d2;
    }
    double bd = std::sqrt(best2);
    if (bV.contains(c) && pointInPoly(c, V)) return -(bd + r);
    return bd - r;
}

inline double circleCircleDist(P c1, double r1, P c2, double r2) {
    return std::hypot(c1.x - c2.x, c1.y - c2.y) - r1 - r2;
}

inline double polyDist(const Poly& tA, const PlacedPiece& a,
                       const Poly& tB, const PlacedPiece& b) {
    if (tA.isCircle && tB.isCircle) {
        return circleCircleDist({a.cx, a.cy}, tA.radius, {b.cx, b.cy}, tB.radius);
    }
    if (tA.isCircle) {
        return circlePolyDist({a.cx, a.cy}, tA.radius, b.worldVerts, b.bbox);
    }
    if (tB.isCircle) {
        return circlePolyDist({b.cx, b.cy}, tB.radius, a.worldVerts, a.bbox);
    }
    return std::sqrt(polyPolyDistSq(a.worldVerts, a.bbox, b.worldVerts, b.bbox));
}

inline bool hasClearance(const Poly& tA, const PlacedPiece& a,
                         const Poly& tB, const PlacedPiece& b,
                         double minGap) {
    double minGap2 = minGap * minGap;
    if (minGap > 0.0 && bboxDistSq(a.bbox, b.bbox) >= minGap2) return true;

    if (tA.isCircle && tB.isCircle) {
        double dx = a.cx - b.cx, dy = a.cy - b.cy;
        double req = tA.radius + tB.radius + minGap;
        return dx * dx + dy * dy >= req * req;
    }
    if (tA.isCircle) {
        P c{a.cx, a.cy};
        if (b.bbox.contains(c) && pointInPoly(c, b.worldVerts)) return false;
        double req = tA.radius + minGap;
        double req2 = req * req;
        const auto& V = b.worldVerts;
        size_t m = V.size();
        for (size_t i = 0; i < m; i++) {
            if (pointSegDistSq(c, V[i], V[(i + 1) % m]) < req2) return false;
        }
        return true;
    }
    if (tB.isCircle) {
        P c{b.cx, b.cy};
        if (a.bbox.contains(c) && pointInPoly(c, a.worldVerts)) return false;
        double req = tB.radius + minGap;
        double req2 = req * req;
        const auto& V = a.worldVerts;
        size_t m = V.size();
        for (size_t i = 0; i < m; i++) {
            if (pointSegDistSq(c, V[i], V[(i + 1) % m]) < req2) return false;
        }
        return true;
    }

    const auto& A = a.worldVerts;
    const auto& B = b.worldVerts;
    if (a.bbox.overlaps(b.bbox, 0.0)) {
        if (b.bbox.contains(A[0]) && pointInPoly(A[0], B)) return false;
        if (a.bbox.contains(B[0]) && pointInPoly(B[0], A)) return false;
    }
    size_t mA = A.size();
    size_t mB = B.size();
    for (size_t i = 0; i < mA; i++) {
        const P& a1 = A[i];
        const P& a2 = A[(i + 1) % mA];
        BBox ebA = {std::min(a1.x, a2.x), std::min(a1.y, a2.y),
                    std::max(a1.x, a2.x), std::max(a1.y, a2.y)};
        if (bboxDistSq(ebA, b.bbox) >= minGap2) continue;
        for (size_t j = 0; j < mB; j++) {
            const P& b1 = B[j];
            const P& b2 = B[(j + 1) % mB];
            BBox ebB = {std::min(b1.x, b2.x), std::min(b1.y, b2.y),
                        std::max(b1.x, b2.x), std::max(b1.y, b2.y)};
            if (bboxDistSq(ebA, ebB) >= minGap2) continue;
            if (segSegDistSq(a1, a2, b1, b2) < minGap2) return false;
        }
    }
    return true;
}

inline bool fitsInSheet(const Poly& t, const PlacedPiece& p,
                        double L, double W, double eps = 0.0) {
    if (t.isCircle) {
        return p.cx - t.radius >= -eps && p.cx + t.radius <= L + eps &&
               p.cy - t.radius >= -eps && p.cy + t.radius <= W + eps;
    }
    return p.bbox.x0 >= -eps && p.bbox.x1 <= L + eps &&
           p.bbox.y0 >= -eps && p.bbox.y1 <= W + eps;
}

struct SpatialGrid {
    double L = 6000.0;
    double W = 1500.0;
    double cellSize = 100.0;
    int nx = 1;
    int ny = 1;
    std::vector<std::vector<int>> cells;
    std::vector<uint32_t> seenStamp;
    uint32_t curStamp = 0;

    void init(double L_, double W_, int numPieces) {
        L = L_;
        W = W_;
        double div = (numPieces > 2000) ? 200.0 : 60.0;
        double minCell = (numPieces > 4000) ? 10.0 : ((numPieces > 2000) ? 20.0 : 40.0);
        double raw = std::max(L, W) / div;
        cellSize = std::clamp(raw, minCell, 200.0);
        nx = std::max(1, (int)std::ceil(L / cellSize));
        ny = std::max(1, (int)std::ceil(W / cellSize));
        if (nx > 256 || ny > 256) {
            cellSize = std::max({cellSize, L / 256.0, W / 256.0});
            nx = std::min(256, std::max(1, (int)std::ceil(L / cellSize)));
            ny = std::min(256, std::max(1, (int)std::ceil(W / cellSize)));
        }
        cells.assign((size_t)nx * ny, {});
        seenStamp.assign((size_t)numPieces, 0);
        curStamp = 0;
    }

    int clampX(double x) const {
        int ix = (int)std::floor(x / cellSize);
        if (ix < 0) return 0;
        if (ix >= nx) return nx - 1;
        return ix;
    }

    int clampY(double y) const {
        int iy = (int)std::floor(y / cellSize);
        if (iy < 0) return 0;
        if (iy >= ny) return ny - 1;
        return iy;
    }

    void insertPiece(int idx, const BBox& box) {
        int x0 = clampX(box.x0), x1 = clampX(box.x1);
        int y0 = clampY(box.y0), y1 = clampY(box.y1);
        for (int ix = x0; ix <= x1; ix++) {
            for (int iy = y0; iy <= y1; iy++) {
                cells[(size_t)ix * ny + iy].push_back(idx);
            }
        }
    }

    void removePiece(int idx, const BBox& box) {
        int x0 = clampX(box.x0), x1 = clampX(box.x1);
        int y0 = clampY(box.y0), y1 = clampY(box.y1);
        for (int ix = x0; ix <= x1; ix++) {
            for (int iy = y0; iy <= y1; iy++) {
                auto& bucket = cells[(size_t)ix * ny + iy];
                for (size_t k = 0; k < bucket.size(); k++) {
                    if (bucket[k] == idx) {
                        bucket[k] = bucket.back();
                        bucket.pop_back();
                        break;
                    }
                }
            }
        }
    }

    void movePiece(int idx, const BBox& oldBox, const BBox& newBox) {
        int ox0 = clampX(oldBox.x0), ox1 = clampX(oldBox.x1);
        int oy0 = clampY(oldBox.y0), oy1 = clampY(oldBox.y1);
        int nx0 = clampX(newBox.x0), nx1 = clampX(newBox.x1);
        int ny0 = clampY(newBox.y0), ny1 = clampY(newBox.y1);
        if (ox0 == nx0 && ox1 == nx1 && oy0 == ny0 && oy1 == ny1) return;
        removePiece(idx, oldBox);
        insertPiece(idx, newBox);
    }

    void build(const std::vector<PlacedPiece>& pieces, double L_, double W_) {
        init(L_, W_, (int)pieces.size());
        for (int i = 0; i < (int)pieces.size(); i++) {
            insertPiece(i, pieces[i].bbox);
        }
    }

    void query(const BBox& box, double margin, std::vector<int>& out) {
        out.clear();
        if (seenStamp.empty()) return;
        curStamp++;
        if (curStamp == 0) {
            std::fill(seenStamp.begin(), seenStamp.end(), 0);
            curStamp = 1;
        }
        int x0 = clampX(box.x0 - margin), x1 = clampX(box.x1 + margin);
        int y0 = clampY(box.y0 - margin), y1 = clampY(box.y1 + margin);
        for (int ix = x0; ix <= x1; ix++) {
            for (int iy = y0; iy <= y1; iy++) {
                const auto& bucket = cells[(size_t)ix * ny + iy];
                for (int idx : bucket) {
                    if (seenStamp[idx] != curStamp) {
                        seenStamp[idx] = curStamp;
                        out.push_back(idx);
                    }
                }
            }
        }
    }
};

inline double fitRigidDeviation(const std::vector<P>& src, const std::vector<P>& dst) {
    if (src.size() != dst.size() || src.empty()) return 1e30;
    size_t m = src.size();
    P mp{0.0, 0.0}, mq{0.0, 0.0};
    for (size_t i = 0; i < m; i++) {
        mp.x += src[i].x; mp.y += src[i].y;
        mq.x += dst[i].x; mq.y += dst[i].y;
    }
    mp.x /= (double)m; mp.y /= (double)m;
    mq.x /= (double)m; mq.y /= (double)m;

    double sx = 0.0, sy = 0.0;
    for (size_t i = 0; i < m; i++) {
        double px = src[i].x - mp.x, py = src[i].y - mp.y;
        double qx = dst[i].x - mq.x, qy = dst[i].y - mq.y;
        sx += qx * px + qy * py;
        sy += qy * px - qx * py;
    }
    double norm = std::hypot(sx, sy);
    double c = (norm > 0.0) ? (sx / norm) : 1.0;
    double s = (norm > 0.0) ? (sy / norm) : 0.0;

    double dev = 0.0;
    for (size_t i = 0; i < m; i++) {
        double px = src[i].x - mp.x, py = src[i].y - mp.y;
        double fx = mq.x + c * px - s * py;
        double fy = mq.y + s * px + c * py;
        double d = std::hypot(fx - dst[i].x, fy - dst[i].y);
        if (!std::isfinite(d)) return 1e30;
        if (d > dev) dev = d;
    }
    return dev;
}

struct VerifyResult {
    bool valid = false;
    int nSets = 0;
    double minGap = 1e30;
    double maxRigidDev = 0.0;
    double maxX = 0.0;
    std::string error;
};

inline VerifyResult verifySolution(const InputData& in,
                                   const std::vector<PlacedPiece>& out,
                                   double minGapReq = 1.0 + 1e-6) {
    VerifyResult res;
    if (out.empty()) {
        res.valid = true;
        res.nSets = 0;
        res.maxX = 0.0;
        return res;
    }

    int numTypes = (int)in.pieces.size();
    int maxSetId = 0;
    for (size_t i = 0; i < out.size(); i++) {
        const auto& p = out[i];
        if (p.type < 0 || p.type >= numTypes) {
            res.error = "Invalid piece type index";
            return res;
        }
        if (p.set_id < 1) {
            res.error = "Invalid set_id (< 1)";
            return res;
        }
        if (p.set_id > maxSetId) maxSetId = p.set_id;
        if (!std::isfinite(p.cx) || !std::isfinite(p.cy) || !std::isfinite(p.theta)) {
            res.error = "Non-finite piece pose";
            return res;
        }
        const Poly& T = in.pieces[p.type];
        if (!T.isCircle) {
            if (p.worldVerts.size() != T.v.size()) {
                res.error = "Vertex count mismatch";
                return res;
            }
            for (const auto& wv : p.worldVerts) {
                if (!std::isfinite(wv.x) || !std::isfinite(wv.y)) {
                    res.error = "Non-finite world vertex";
                    return res;
                }
            }
            double dev = fitRigidDeviation(T.v, p.worldVerts);
            if (dev > res.maxRigidDev) res.maxRigidDev = dev;
            if (dev > 1e-6) {
                res.error = "Rigid transform deviation > 1e-6";
                return res;
            }
        }
        if (!fitsInSheet(T, p, in.L, in.W, 1e-9)) {
            res.error = "Piece outside [0, L] x [0, W]";
            return res;
        }
        if (p.bbox.x1 > res.maxX) res.maxX = p.bbox.x1;
    }

    // Set completeness check
    if ((size_t)maxSetId > out.size()) {
        res.error = "Non-contiguous or oversized set_id";
        return res;
    }
    std::vector<std::vector<int>> counts((size_t)maxSetId + 1, std::vector<int>(numTypes, 0));
    std::vector<uint8_t> hasSet((size_t)maxSetId + 1, 0);
    for (const auto& p : out) {
        hasSet[p.set_id] = 1;
        counts[p.set_id][p.type]++;
    }
    int nSets = 0;
    for (int sid = 1; sid <= maxSetId; sid++) {
        if (!hasSet[sid]) continue;
        nSets++;
        for (int t = 0; t < numTypes; t++) {
            if (counts[sid][t] != in.pieces[t].quantity) {
                res.error = "Incomplete set_id";
                return res;
            }
        }
    }

    // SpatialGrid accelerated pairwise distance verification
    SpatialGrid grid;
    grid.build(out, in.L, in.W);
    std::vector<int> neighbors;
    const bool trackWideMinGap = (out.size() <= 3000);
    const double tightTrack2 = (minGapReq + 0.02) * (minGapReq + 0.02);
    for (int i = 0; i < (int)out.size(); i++) {
        const auto& a = out[i];
        const Poly& tA = in.pieces[a.type];
        grid.query(a.bbox, minGapReq + 1e-3, neighbors);
        for (int j : neighbors) {
            if (j <= i) continue;
            const auto& b = out[j];
            const Poly& tB = in.pieces[b.type];
            double bDist2 = bboxDistSq(a.bbox, b.bbox);
            double trackThresh = std::min(res.minGap, minGapReq + 1.5);
            if (bDist2 >= trackThresh * trackThresh) continue;

            if (!hasClearance(tA, a, tB, b, minGapReq)) {
                double d = polyDist(tA, a, tB, b);
                if (!std::isfinite(d)) {
                    res.error = "Non-finite pairwise distance";
                    return res;
                }
                if (d < res.minGap) res.minGap = d;
                res.error = "Clearance violation (< minGapReq)";
                return res;
            }
            if (trackWideMinGap || bDist2 < tightTrack2) {
                double d = polyDist(tA, a, tB, b);
                if (!std::isfinite(d)) {
                    res.error = "Non-finite pairwise distance";
                    return res;
                }
                if (d < res.minGap) res.minGap = d;
                if (d < minGapReq) {
                    res.error = "Clearance violation (< minGapReq)";
                    return res;
                }
            }
        }
    }

    res.valid = true;
    res.nSets = nSets;
    return res;
}

}  // namespace vainest
