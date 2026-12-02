// Ground points -> robust 2.5D heightfield with hole filling, concave boundary and smoothing.
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

#include "gsg/pipeline.h"

namespace gsg {

static void report(const Progress& pr, double f, const std::string& m) {
    if (pr && !pr(f, m)) throw Cancelled();
}

// Alpha-shape approximation: morphological closing of radius r (cells), via distance transforms.
static ImgB closing_edt(const ImgB& mask, double r) {
    if (r <= 0) return mask;
    int pad = (int)std::ceil(r) + 2;
    int ny = mask.ny + 2 * pad, nx = mask.nx + 2 * pad;
    ImgB m(ny, nx, 0);
    for (int y = 0; y < mask.ny; ++y)
        for (int x = 0; x < mask.nx; ++x) m(y + pad, x + pad) = mask(y, x);
    std::vector<double> d;
    edt(m, &d, nullptr);
    ImgB notgrown(ny, nx);
    for (size_t i = 0; i < d.size(); ++i) notgrown.a[i] = !(d[i] <= r);
    edt(notgrown, &d, nullptr);
    ImgB out(mask.ny, mask.nx);
    for (int y = 0; y < mask.ny; ++y)
        for (int x = 0; x < mask.nx; ++x)
            out(y, x) = (d[(size_t)(y + pad) * nx + x + pad] > r) || mask(y, x);
    return out;
}

static void smooth(ImgD& h, const ImgB& domain, const Params& p) {
    if (p.smooth_mode == SMOOTH_NONE || p.smooth_iterations <= 0 || p.smooth_strength <= 0) return;
    const int ny = h.ny, nx = h.nx;
    ImgD w(ny, nx);
    for (size_t i = 0; i < w.size(); ++i) w.a[i] = domain.a[i] ? 1.0 : 0.0;
    double sig2 = 2.0 * p.smooth_edge_height * p.smooth_edge_height;
    ImgD s, c;
    for (int it = 0; it < p.smooth_iterations; ++it) {
        if (p.smooth_mode == SMOOTH_LAPLACIAN) {
            neighbor_wsum(h, w, s, c);
        } else {
            s = ImgD(ny, nx, 0.0);
            c = ImgD(ny, nx, 0.0);
            parallel_for((size_t)ny, [&](size_t b, size_t e) {
                for (size_t yy = b; yy < e; ++yy) {
                    int y = (int)yy;
                    for (int x = 0; x < nx; ++x) {
                        double hv = h(y, x), ss = 0, cc = 0;
                        const int nb[4][2] = {{y - 1, x}, {y + 1, x}, {y, x - 1}, {y, x + 1}};
                        for (auto& q : nb) {
                            // h is edge-padded, w zero-padded (outside cells have no weight)
                            if (q[0] < 0 || q[0] >= ny || q[1] < 0 || q[1] >= nx) continue;
                            double hn = h(q[0], q[1]);
                            double ww = w(q[0], q[1]) * std::exp(-((hn - hv) * (hn - hv)) / sig2);
                            ss += ww * hn;
                            cc += ww;
                        }
                        s(y, x) = ss;
                        c(y, x) = cc;
                    }
                }
            }, 64);
        }
        for (size_t i = 0; i < h.size(); ++i)
            if (domain.a[i] && c.a[i] > 1e-6) h.a[i] += p.smooth_strength * (s.a[i] / c.a[i] - h.a[i]);
    }
}

Heightfield build_heightfield(const std::vector<double>& gxyz, const std::vector<float>& grgb, const Params& p,
                              const Progress& progress) {
    size_t n = gxyz.size() / 3;
    if (n < 3) throw std::runtime_error("Fewer than 3 ground points. Loosen 'Height above ground' or check the up axis.");
    Heightfield hf;
    hf.grid = Grid2D(gxyz, p.cell_size, 2);
    const Grid2D& g = hf.grid;
    const int ny = g.ny, nx = g.nx;
    const size_t N = (size_t)ny * nx;

    // median height per cell
    std::vector<int> lin(n);
    for (size_t i = 0; i < n; ++i) {
        int iy, ix;
        g.index(gxyz[3 * i], gxyz[3 * i + 1], iy, ix);
        lin[i] = iy * nx + ix;
    }
    std::vector<uint32_t> order(n);
    std::iota(order.begin(), order.end(), 0u);
    std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
        return lin[a] < lin[b] || (lin[a] == lin[b] && gxyz[3 * a + 2] < gxyz[3 * b + 2]);
    });
    ImgD med(ny, nx, 0.0);
    hf.density = ImgI(ny, nx, 0);
    std::vector<double> rgbsum(3 * N, 0.0);
    for (size_t s = 0; s < n;) {
        size_t e = s;
        while (e < n && lin[order[e]] == lin[order[s]]) ++e;
        size_t cnt = e - s;
        double lo = gxyz[3 * order[s + (cnt - 1) / 2] + 2], hi = gxyz[3 * order[s + cnt / 2] + 2];
        int cell = lin[order[s]];
        med.a[cell] = 0.5 * (lo + hi);
        hf.density.a[cell] = (int)cnt;
        for (size_t j = s; j < e; ++j)
            for (int k = 0; k < 3; ++k) rgbsum[3 * cell + k] += grgb[3 * order[j] + k];
        s = e;
    }
    ImgB measured(ny, nx);
    bool any = false;
    for (size_t i = 0; i < N; ++i) { measured.a[i] = hf.density.a[i] >= p.min_points_per_cell; any |= measured.a[i] != 0; }
    if (!any) throw std::runtime_error("No heightfield cell has enough ground points. Lower 'Min points per cell'.");
    report(progress, 0.2, "Median heights");

    // boundary
    double r_alpha = p.boundary_alpha / g.cell;
    ImgB hull = r_alpha > 0 ? closing_edt(measured, r_alpha) : measured;
    std::vector<double> dist;
    std::vector<int> nearest;
    edt(measured, &dist, &nearest);
    double fr = std::max(p.fill_radius, g.cell);
    ImgB domain(ny, nx);
    for (size_t i = 0; i < N; ++i) domain.a[i] = hull.a[i] && dist[i] * g.cell <= fr;
    if (p.fill_interior) domain = fill_holes(domain);
    domain = remove_small(domain, 4);
    report(progress, 0.4, "Boundary");

    ImgD h0(ny, nx);
    for (size_t i = 0; i < N; ++i) h0.a[i] = med.a[nearest[i]];
    hf.h = inpaint(h0, measured, domain);
    report(progress, 0.6, "Filled holes");
    smooth(hf.h, domain, p);
    report(progress, 0.8, "Smoothed");

    hf.rgb.resize(3 * N);
    for (size_t i = 0; i < N; ++i) {
        int j = nearest[i];
        double cnt = std::max(1, hf.density.a[j]);
        for (int k = 0; k < 3; ++k) hf.rgb[3 * i + k] = (float)(rgbsum[3 * j + k] / cnt);
    }
    hf.measured = ImgB(ny, nx);
    for (size_t i = 0; i < N; ++i) hf.measured.a[i] = measured.a[i] && domain.a[i];
    hf.domain = std::move(domain);
    return hf;
}

}  // namespace gsg
