#include "gsg/delaunay.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace gsg {

namespace {

const int NONE = -1;

inline double cross(double ax, double ay, double bx, double by, double cx, double cy) {
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

inline double circumradius2(double ax, double ay, double bx, double by, double cx, double cy) {
    double dx = bx - ax, dy = by - ay, ex = cx - ax, ey = cy - ay;
    double bl = dx * dx + dy * dy, cl = ex * ex + ey * ey, d = dx * ey - dy * ex;
    if (d == 0) return std::numeric_limits<double>::infinity();
    double x = (ey * bl - dy * cl) * 0.5 / d, y = (dx * cl - ex * bl) * 0.5 / d;
    return x * x + y * y;
}

inline void circumcenter(double ax, double ay, double bx, double by, double cx, double cy, double& ox, double& oy) {
    double dx = bx - ax, dy = by - ay, ex = cx - ax, ey = cy - ay;
    double bl = dx * dx + dy * dy, cl = ex * ex + ey * ey, d = dx * ey - dy * ex;
    ox = ax + (ey * bl - dy * cl) * 0.5 / d;
    oy = ay + (dx * cl - ex * bl) * 0.5 / d;
}

// > 0 when p lies inside the circumcircle of the counter-clockwise triangle a, b, c.
inline double incircle(double ax, double ay, double bx, double by, double cx, double cy, double px, double py) {
    double dx = ax - px, dy = ay - py, ex = bx - px, ey = by - py, fx = cx - px, fy = cy - py;
    double ap = dx * dx + dy * dy, bp = ex * ex + ey * ey, cp = fx * fx + fy * fy;
    return dx * (ey * cp - bp * fy) - dy * (ex * cp - bp * fx) + ap * (ex * fy - ey * fx);
}

inline double pseudo_angle(double dx, double dy) {
    double p = dx / (std::fabs(dx) + std::fabs(dy));
    return (dy > 0 ? 3.0 - p : 1.0 + p) / 4.0;
}

class Sweep {
public:
    const std::vector<double>& c;
    std::vector<int> tri, half;
    std::vector<int> hull_prev, hull_next, hull_tri, hash;
    int hull_start = 0, hash_size = 0;
    double cx = 0, cy = 0;
    std::vector<int> stack;

    explicit Sweep(const std::vector<double>& coords) : c(coords) {}

    int key(double x, double y) const {
        return (int)std::floor(pseudo_angle(x - cx, y - cy) * hash_size) % hash_size;
    }
    void link(int a, int b) {
        half[a] = b;
        if (b != NONE) half[b] = a;
    }
    int add(int i0, int i1, int i2, int a, int b, int cc) {
        int t = (int)tri.size();
        tri.push_back(i0); tri.push_back(i1); tri.push_back(i2);
        half.push_back(NONE); half.push_back(NONE); half.push_back(NONE);
        link(t, a); link(t + 1, b); link(t + 2, cc);
        return t;
    }
    double X(int i) const { return c[2 * i]; }
    double Y(int i) const { return c[2 * i + 1]; }

    int legalize(int a) {
        int ar = 0;
        size_t sp = 0;
        stack.clear();
        for (;;) {
            int b = half[a];
            int a0 = a - a % 3;
            ar = a0 + (a + 2) % 3;
            if (b == NONE) {
                if (sp == 0) break;
                a = stack[--sp];
                stack.pop_back();
                continue;
            }
            int b0 = b - b % 3;
            int al = a0 + (a + 1) % 3;
            int bl = b0 + (b + 2) % 3;
            int p0 = tri[ar], pr = tri[a], pl = tri[al], p1 = tri[bl];
            bool illegal = incircle(X(p0), Y(p0), X(pr), Y(pr), X(pl), Y(pl), X(p1), Y(p1)) > 0;
            if (illegal) {
                tri[a] = p1;
                tri[b] = p0;
                int hbl = half[bl];
                if (hbl == NONE) {  // edge swapped on the other side of the hull: fix the reference
                    int e = hull_start;
                    do {
                        if (hull_tri[e] == bl) { hull_tri[e] = a; break; }
                        e = hull_prev[e];
                    } while (e != hull_start);
                }
                link(a, hbl);
                link(b, half[ar]);
                link(ar, bl);
                int br = b0 + (b + 1) % 3;
                stack.push_back(br);
                ++sp;
            } else {
                if (sp == 0) break;
                a = stack[--sp];
                stack.pop_back();
            }
        }
        return ar;
    }

    std::vector<int> run() {
        const int n = (int)(c.size() / 2);
        if (n < 3) return {};
        double minx = 1e300, miny = 1e300, maxx = -1e300, maxy = -1e300;
        for (int i = 0; i < n; ++i) {
            minx = std::min(minx, X(i)); maxx = std::max(maxx, X(i));
            miny = std::min(miny, Y(i)); maxy = std::max(maxy, Y(i));
        }
        double mx = (minx + maxx) / 2, my = (miny + maxy) / 2;
        int i0 = 0, i1 = NONE, i2 = NONE;
        double best = 1e300;
        for (int i = 0; i < n; ++i) {
            double d = (X(i) - mx) * (X(i) - mx) + (Y(i) - my) * (Y(i) - my);
            if (d < best) { best = d; i0 = i; }
        }
        best = 1e300;
        for (int i = 0; i < n; ++i) {
            if (i == i0) continue;
            double d = (X(i) - X(i0)) * (X(i) - X(i0)) + (Y(i) - Y(i0)) * (Y(i) - Y(i0));
            if (d < best && d > 0) { best = d; i1 = i; }
        }
        if (i1 == NONE) return {};
        double min_r = std::numeric_limits<double>::infinity();
        for (int i = 0; i < n; ++i) {
            if (i == i0 || i == i1) continue;
            double r = circumradius2(X(i0), Y(i0), X(i1), Y(i1), X(i), Y(i));
            if (r < min_r) { min_r = r; i2 = i; }
        }
        if (!(min_r < std::numeric_limits<double>::infinity())) return {};  // all collinear
        if (cross(X(i0), Y(i0), X(i1), Y(i1), X(i2), Y(i2)) < 0) std::swap(i1, i2);
        circumcenter(X(i0), Y(i0), X(i1), Y(i1), X(i2), Y(i2), cx, cy);

        std::vector<double> dist(n);
        for (int i = 0; i < n; ++i) dist[i] = (X(i) - cx) * (X(i) - cx) + (Y(i) - cy) * (Y(i) - cy);
        std::vector<int> ids(n);
        std::iota(ids.begin(), ids.end(), 0);
        std::sort(ids.begin(), ids.end(), [&](int a, int b) { return dist[a] < dist[b] || (dist[a] == dist[b] && a < b); });

        hash_size = (int)std::ceil(std::sqrt((double)n));
        hash.assign(hash_size, NONE);
        hull_prev.assign(n, NONE);
        hull_next.assign(n, NONE);
        hull_tri.assign(n, NONE);
        hull_start = i0;
        // hull is counter-clockwise: i0 -> i1 -> i2 -> i0
        hull_next[i0] = hull_prev[i2] = i1;
        hull_next[i1] = hull_prev[i0] = i2;
        hull_next[i2] = hull_prev[i1] = i0;
        hull_tri[i0] = 0; hull_tri[i1] = 1; hull_tri[i2] = 2;
        hash[key(X(i0), Y(i0))] = i0;
        hash[key(X(i1), Y(i1))] = i1;
        hash[key(X(i2), Y(i2))] = i2;
        tri.reserve(3 * (2 * n));
        half.reserve(3 * (2 * n));
        add(i0, i1, i2, NONE, NONE, NONE);

        double xp = 0, yp = 0;
        const double EPS = 1e-12;
        for (int k = 0; k < n; ++k) {
            int i = ids[k];
            double x = X(i), y = Y(i);
            if (k > 0 && std::fabs(x - xp) <= EPS && std::fabs(y - yp) <= EPS) continue;
            xp = x; yp = y;
            if (i == i0 || i == i1 || i == i2) continue;
            int start = 0;
            int kk = key(x, y);
            for (int j = 0; j < hash_size; ++j) {
                start = hash[(kk + j) % hash_size];
                if (start != NONE && start != hull_next[start]) break;
            }
            start = hull_prev[start];
            int e = start, q;
            // find an edge e -> next(e) visible from the point (point on its right side)
            while (q = hull_next[e], !(cross(X(e), Y(e), X(q), Y(q), x, y) < 0)) {
                e = q;
                if (e == start) { e = NONE; break; }
            }
            if (e == NONE) continue;  // near-duplicate point
            int t = add(e, i, hull_next[e], NONE, NONE, hull_tri[e]);
            hull_tri[i] = legalize(t + 2);
            hull_tri[e] = t;
            int nn = hull_next[e];
            while (q = hull_next[nn], cross(X(nn), Y(nn), X(q), Y(q), x, y) < 0) {
                t = add(nn, i, q, hull_tri[i], NONE, hull_tri[nn]);
                hull_tri[i] = legalize(t + 2);
                hull_next[nn] = nn;  // removed
                nn = q;
            }
            if (e == start) {
                while (q = hull_prev[e], cross(X(q), Y(q), X(e), Y(e), x, y) < 0) {
                    t = add(q, i, e, NONE, hull_tri[e], hull_tri[q]);
                    legalize(t + 2);
                    hull_tri[q] = t;
                    hull_next[e] = e;  // removed
                    e = q;
                }
            }
            hull_start = hull_prev[i] = e;
            hull_next[e] = hull_prev[nn] = i;
            hull_next[i] = nn;
            hash[key(x, y)] = i;
            hash[key(X(e), Y(e))] = e;
        }
        return tri;
    }
};

}  // namespace

std::vector<int> delaunay(const std::vector<double>& coords) {
    Sweep s(coords);
    return s.run();
}

}  // namespace gsg
