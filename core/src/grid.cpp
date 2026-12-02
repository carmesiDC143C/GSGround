#include "gsg/grid.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

namespace gsg {

static const double INF = std::numeric_limits<double>::infinity();

void parallel_for(size_t n, const std::function<void(size_t, size_t)>& fn, size_t min_chunk) {
    unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    size_t nt = std::min<size_t>(hw, (n + min_chunk - 1) / std::max<size_t>(min_chunk, 1));
    if (nt <= 1) { if (n) fn(0, n); return; }
    std::vector<std::thread> th;
    size_t per = (n + nt - 1) / nt;
    for (size_t t = 0; t < nt; ++t) {
        size_t b = t * per, e = std::min(n, b + per);
        if (b >= e) break;
        th.emplace_back([&fn, b, e] { fn(b, e); });
    }
    for (auto& t : th) t.join();
}

// ------------------------------------------------------------------ Grid2D
Grid2D::Grid2D(const std::vector<double>& xyz, double cell_, int pad) : cell(cell_) {
    double mnx = INF, mny = INF, mxx = -INF, mxy = -INF;
    for (size_t i = 0; i < xyz.size(); i += 3) {
        mnx = std::min(mnx, xyz[i]); mxx = std::max(mxx, xyz[i]);
        mny = std::min(mny, xyz[i + 1]); mxy = std::max(mxy, xyz[i + 1]);
    }
    if (xyz.empty()) mnx = mny = mxx = mxy = 0;
    x0 = mnx - pad * cell;
    y0 = mny - pad * cell;
    double ex = (mxx + pad * cell - x0) / cell, ey = (mxy + pad * cell - y0) / cell;
    if (ex * ey > 4e8) throw std::runtime_error("Grid too large; increase the cell size.");
    nx = (int)std::ceil(ex) + 1;
    ny = (int)std::ceil(ey) + 1;
}

void Grid2D::index(double x, double y, int& iy, int& ix) const {
    double fx = std::nearbyint((x - x0) / cell), fy = std::nearbyint((y - y0) / cell);
    ix = (int)std::min<double>(std::max(0.0, fx), nx - 1);
    iy = (int)std::min<double>(std::max(0.0, fy), ny - 1);
}

double Grid2D::sample(const ImgD& g, double x, double y) const {
    double fx = std::min(std::max((x - x0) / cell, 0.0), nx - 1.000001);
    double fy = std::min(std::max((y - y0) / cell, 0.0), ny - 1.000001);
    if (nx == 1) fx = 0;
    if (ny == 1) fy = 0;
    int ix = (int)fx, iy = (int)fy;
    double tx = fx - ix, ty = fy - iy;
    int ix1 = std::min(ix + 1, nx - 1), iy1 = std::min(iy + 1, ny - 1);
    return (g(iy, ix) * (1 - tx) + g(iy, ix1) * tx) * (1 - ty) + (g(iy1, ix) * (1 - tx) + g(iy1, ix1) * tx) * ty;
}

// ------------------------------------------------------------------ EDT (Felzenszwalb & Huttenlocher)
void edt(const ImgB& f, std::vector<double>* dist, std::vector<int>* nearest) {
    const int ny = f.ny, nx = f.nx;
    const size_t N = (size_t)ny * nx;
    std::vector<double> g(N, INF);
    std::vector<int> gy(N, -1);
    parallel_for((size_t)nx, [&](size_t b, size_t e) {
        for (size_t x = b; x < e; ++x) {
            int last = -1;
            for (int y = 0; y < ny; ++y) {
                size_t i = (size_t)y * nx + x;
                if (f.a[i]) last = y;
                if (last >= 0) { g[i] = double(y - last) * (y - last); gy[i] = last; }
            }
            last = -1;
            for (int y = ny - 1; y >= 0; --y) {
                size_t i = (size_t)y * nx + x;
                if (f.a[i]) last = y;
                if (last >= 0) {
                    double d = double(last - y) * (last - y);
                    if (d < g[i]) { g[i] = d; gy[i] = last; }
                }
            }
        }
    }, 16);
    if (dist) dist->assign(N, INF);
    if (nearest) nearest->assign(N, -1);
    parallel_for((size_t)ny, [&](size_t b, size_t e) {
        std::vector<int> v(nx);
        std::vector<double> z(nx + 1);
        for (size_t y = b; y < e; ++y) {
            const double* fr = g.data() + y * nx;
            int k = -1;
            for (int q = 0; q < nx; ++q) {
                if (!(fr[q] < INF)) continue;
                if (k < 0) { k = 0; v[0] = q; z[0] = -INF; z[1] = INF; continue; }
                double s;
                for (;;) {  // z[0] = -inf, so k never drops below 0
                    int p = v[k];
                    s = ((fr[q] + double(q) * q) - (fr[p] + double(p) * p)) / (2.0 * q - 2.0 * p);
                    if (s <= z[k]) { --k; continue; }
                    break;
                }
                ++k; v[k] = q; z[k] = s; z[k + 1] = INF;
            }
            if (k < 0) continue;
            int j = 0;
            for (int x = 0; x < nx; ++x) {
                while (z[j + 1] < x) ++j;
                int p = v[j];
                double d = double(x - p) * (x - p) + fr[p];
                size_t i = y * nx + x;
                if (dist) (*dist)[i] = std::sqrt(d);
                if (nearest) (*nearest)[i] = gy[y * nx + p] * nx + p;
            }
        }
    }, 16);
}

ImgD nearest_fill(const ImgD& g, const ImgB& valid) {
    bool all = true, any = false;
    for (auto v : valid.a) { all &= v != 0; any |= v != 0; }
    if (all) return g;
    if (!any) throw std::runtime_error("No data to fill from");
    std::vector<int> nn;
    edt(valid, nullptr, &nn);
    ImgD out(g.ny, g.nx);
    for (size_t i = 0; i < out.size(); ++i) out.a[i] = g.a[nn[i]];
    return out;
}

// ------------------------------------------------------------------ binary ops
ImgB fill_holes(const ImgB& m) {
    const int ny = m.ny, nx = m.nx;
    ImgB reached(ny, nx, 0);
    std::vector<int> stack;
    auto push = [&](int y, int x) {
        size_t i = (size_t)y * nx + x;
        if (!m.a[i] && !reached.a[i]) { reached.a[i] = 1; stack.push_back((int)i); }
    };
    for (int x = 0; x < nx; ++x) { push(0, x); push(ny - 1, x); }
    for (int y = 0; y < ny; ++y) { push(y, 0); push(y, nx - 1); }
    while (!stack.empty()) {
        int i = stack.back(); stack.pop_back();
        int y = i / nx, x = i % nx;
        if (y > 0) push(y - 1, x);
        if (y < ny - 1) push(y + 1, x);
        if (x > 0) push(y, x - 1);
        if (x < nx - 1) push(y, x + 1);
    }
    ImgB out(ny, nx);
    for (size_t i = 0; i < out.size(); ++i) out.a[i] = (m.a[i] || !reached.a[i]) ? 1 : 0;
    return out;
}

int label(const ImgB& m, ImgI& lab) {
    const int ny = m.ny, nx = m.nx;
    lab = ImgI(ny, nx, 0);
    int n = 0;
    std::vector<int> stack;
    for (size_t s = 0; s < m.size(); ++s) {
        if (!m.a[s] || lab.a[s]) continue;
        ++n;
        lab.a[s] = n;
        stack.push_back((int)s);
        while (!stack.empty()) {
            int i = stack.back(); stack.pop_back();
            int y = i / nx, x = i % nx;
            int nb[4] = {y > 0 ? i - nx : -1, y < ny - 1 ? i + nx : -1, x > 0 ? i - 1 : -1, x < nx - 1 ? i + 1 : -1};
            for (int j : nb)
                if (j >= 0 && m.a[j] && !lab.a[j]) { lab.a[j] = n; stack.push_back(j); }
        }
    }
    return n;
}

ImgB remove_small(const ImgB& m, double min_cells) {
    ImgI lab;
    int n = label(m, lab);
    if (n == 0) return m;
    std::vector<size_t> sz(n + 1, 0);
    for (int l : lab.a) if (l) ++sz[l];
    ImgB out(m.ny, m.nx, 0);
    for (size_t i = 0; i < m.size(); ++i) out.a[i] = lab.a[i] && (double)sz[lab.a[i]] >= min_cells;
    return out;
}

ImgB dilate_cross(const ImgB& m, int iterations) {
    ImgB cur = m;
    for (int it = 0; it < iterations; ++it) {
        ImgB out(cur.ny, cur.nx, 0);
        for (int y = 0; y < cur.ny; ++y)
            for (int x = 0; x < cur.nx; ++x)
                out(y, x) = cur(y, x) || (y > 0 && cur(y - 1, x)) || (y < cur.ny - 1 && cur(y + 1, x)) ||
                            (x > 0 && cur(y, x - 1)) || (x < cur.nx - 1 && cur(y, x + 1));
        cur.a.swap(out.a);
    }
    return cur;
}

ImgB erode_cross(const ImgB& m, int iterations) {
    ImgB cur = m;
    for (int it = 0; it < iterations; ++it) {
        ImgB out(cur.ny, cur.nx, 0);
        for (int y = 0; y < cur.ny; ++y)
            for (int x = 0; x < cur.nx; ++x)
                out(y, x) = cur(y, x) && y > 0 && cur(y - 1, x) && y < cur.ny - 1 && cur(y + 1, x) && x > 0 &&
                            cur(y, x - 1) && x < cur.nx - 1 && cur(y, x + 1);
        cur.a.swap(out.a);
    }
    return cur;
}

// ------------------------------------------------------------------ grey morphology (disk)
namespace {

// van Herk / Gil-Werman sliding min (or max) of window 2w+1, nearest padding.
template <bool MIN>
void sliding(const double* in, int n, int w, double* out, std::vector<double>& P, std::vector<double>& G,
             std::vector<double>& H) {
    if (w == 0) { std::copy(in, in + n, out); return; }
    const int k = 2 * w + 1, L = n + 2 * w;
    P.resize(L); G.resize(L); H.resize(L);
    for (int i = 0; i < L; ++i) P[i] = in[std::min(std::max(i - w, 0), n - 1)];
    auto op = [](double a, double b) { return MIN ? std::min(a, b) : std::max(a, b); };
    for (int i = 0; i < L; ++i) G[i] = (i % k == 0) ? P[i] : op(G[i - 1], P[i]);
    for (int i = L - 1; i >= 0; --i) H[i] = (i % k == k - 1 || i == L - 1) ? P[i] : op(H[i + 1], P[i]);
    for (int x = 0; x < n; ++x) out[x] = op(H[x], G[x + k - 1]);
}

template <bool MIN>
ImgD morph_disk(const ImgD& g, int r) {
    const int ny = g.ny, nx = g.nx;
    ImgD out(ny, nx, MIN ? INF : -INF);
    ImgD R(ny, nx);
    for (int dy = 0; dy <= r; ++dy) {
        int w = (int)std::floor(std::sqrt((double)r * r - (double)dy * dy) + 1e-9);
        parallel_for((size_t)ny, [&](size_t b, size_t e) {
            std::vector<double> P, G, H;
            for (size_t y = b; y < e; ++y) sliding<MIN>(&g.a[y * nx], nx, w, &R.a[y * nx], P, G, H);
        }, 8);
        parallel_for((size_t)ny, [&](size_t b, size_t e) {
            for (size_t y = b; y < e; ++y) {
                int ya = std::min((int)y + dy, ny - 1), yb = std::max((int)y - dy, 0);
                double* o = &out.a[y * nx];
                const double* ra = &R.a[(size_t)ya * nx];
                const double* rb = &R.a[(size_t)yb * nx];
                for (int x = 0; x < nx; ++x) {
                    if (MIN) o[x] = std::min(o[x], std::min(ra[x], rb[x]));
                    else o[x] = std::max(o[x], std::max(ra[x], rb[x]));
                }
            }
        }, 8);
    }
    return out;
}

}  // namespace

ImgD grey_erode_disk(const ImgD& g, int r) { return morph_disk<true>(g, r); }
ImgD grey_dilate_disk(const ImgD& g, int r) { return morph_disk<false>(g, r); }

// ------------------------------------------------------------------ neighbour sums
void neighbor_mean(const ImgD& h, ImgD& out) {
    const int ny = h.ny, nx = h.nx;
    out = ImgD(ny, nx);
    parallel_for((size_t)ny, [&](size_t b, size_t e) {
        for (size_t yy = b; yy < e; ++yy) {
            int y = (int)yy;
            const double* up = &h.a[(size_t)std::max(y - 1, 0) * nx];
            const double* dn = &h.a[(size_t)std::min(y + 1, ny - 1) * nx];
            const double* row = &h.a[(size_t)y * nx];
            double* o = &out.a[(size_t)y * nx];
            for (int x = 0; x < nx; ++x)
                o[x] = 0.25 * (up[x] + dn[x] + row[std::max(x - 1, 0)] + row[std::min(x + 1, nx - 1)]);
        }
    }, 64);
}

void neighbor_wsum(const ImgD& h, const ImgD& w, ImgD& s, ImgD& c) {
    const int ny = h.ny, nx = h.nx;
    s = ImgD(ny, nx, 0.0);
    c = ImgD(ny, nx, 0.0);
    parallel_for((size_t)ny, [&](size_t b, size_t e) {
        for (size_t yy = b; yy < e; ++yy) {
            int y = (int)yy;
            for (int x = 0; x < nx; ++x) {
                double ss = 0, cc = 0;
                if (y > 0) { double ww = w(y - 1, x); ss += ww * h(y - 1, x); cc += ww; }
                if (y < ny - 1) { double ww = w(y + 1, x); ss += ww * h(y + 1, x); cc += ww; }
                if (x > 0) { double ww = w(y, x - 1); ss += ww * h(y, x - 1); cc += ww; }
                if (x < nx - 1) { double ww = w(y, x + 1); ss += ww * h(y, x + 1); cc += ww; }
                s(y, x) = ss;
                c(y, x) = cc;
            }
        }
    }, 64);
}

// ------------------------------------------------------------------ inpaint
static ImgD blocksum2(const ImgD& a) {
    ImgD o((a.ny + 1) / 2, (a.nx + 1) / 2, 0.0);
    for (int y = 0; y < a.ny; ++y)
        for (int x = 0; x < a.nx; ++x) o(y / 2, x / 2) += a(y, x);
    return o;
}

ImgD inpaint(const ImgD& h, const ImgB& known, const ImgB& domain, int iters) {
    const int ny = h.ny, nx = h.nx;
    ImgB unknown(ny, nx, 0);
    bool any = false;
    for (size_t i = 0; i < h.size(); ++i) { unknown.a[i] = domain.a[i] && !known.a[i]; any |= unknown.a[i] != 0; }
    if (!any) return h;
    ImgD out = h;
    if (std::min(ny, nx) > 8) {
        ImgB notu(ny, nx);
        for (size_t i = 0; i < h.size(); ++i) notu.a[i] = !unknown.a[i];
        std::vector<double> d;
        edt(notu, &d, nullptr);
        double mx = 0;
        for (size_t i = 0; i < d.size(); ++i) if (unknown.a[i]) mx = std::max(mx, d[i]);
        if (mx > 4) {
            ImgD kf(ny, nx), hk(ny, nx), df(ny, nx);
            for (size_t i = 0; i < h.size(); ++i) {
                kf.a[i] = known.a[i] ? 1.0 : 0.0;
                hk.a[i] = known.a[i] ? h.a[i] : 0.0;
                df.a[i] = domain.a[i] ? 1.0 : 0.0;
            }
            ImgD kc = blocksum2(kf), hc = blocksum2(hk), dc = blocksum2(df);
            ImgB kcb(kc.ny, kc.nx), dcb(kc.ny, kc.nx);
            for (size_t i = 0; i < kc.size(); ++i) {
                hc.a[i] /= std::max(kc.a[i], 1.0);
                kcb.a[i] = kc.a[i] > 0;
                dcb.a[i] = dc.a[i] > 0;
            }
            ImgD hc2 = inpaint(hc, kcb, dcb, iters);
            for (int y = 0; y < ny; ++y)
                for (int x = 0; x < nx; ++x)
                    if (unknown(y, x)) out(y, x) = hc2(y / 2, x / 2);
        }
    }
    ImgD w(ny, nx);
    for (size_t i = 0; i < w.size(); ++i) w.a[i] = domain.a[i] ? 1.0 : 0.0;
    ImgD s, c;
    for (int it = 0; it < iters; ++it) {
        neighbor_wsum(out, w, s, c);
        for (size_t i = 0; i < out.size(); ++i)
            if (unknown.a[i] && c.a[i] > 0) out.a[i] = s.a[i] / c.a[i];
    }
    return out;
}

}  // namespace gsg
