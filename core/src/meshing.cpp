// Heightfield -> triangle mesh (full grid or adaptive), per-vertex data, exclusion outlines.
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <stdexcept>
#include <unordered_map>

#include "gsg/delaunay.h"
#include "gsg/pipeline.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace gsg {

namespace {

struct Tri { int a, b, c; };

void grid_faces(const Heightfield& hf, std::vector<int>& iy, std::vector<int>& ix, std::vector<Tri>& faces) {
    const ImgB& dom = hf.domain;
    const int ny = dom.ny, nx = dom.nx;
    ImgI vid(ny, nx, -1);
    for (int y = 0; y < ny; ++y)
        for (int x = 0; x < nx; ++x)
            if (dom(y, x)) { vid(y, x) = (int)iy.size(); iy.push_back(y); ix.push_back(x); }
    const ImgD& h = hf.h;
    for (int y = 0; y + 1 < ny; ++y)
        for (int x = 0; x + 1 < nx; ++x) {
            int a = vid(y, x), b = vid(y, x + 1), c = vid(y + 1, x), d = vid(y + 1, x + 1);
            int cnt = (a >= 0) + (b >= 0) + (c >= 0) + (d >= 0);
            if (cnt == 4) {
                // split along the flatter diagonal so curbs and steps stay crisp
                bool ad = std::fabs(h(y, x) - h(y + 1, x + 1)) <= std::fabs(h(y, x + 1) - h(y + 1, x));
                if (ad) { faces.push_back({a, b, d}); faces.push_back({a, d, c}); }
                else { faces.push_back({a, b, c}); faces.push_back({b, d, c}); }
            } else if (cnt == 3) {
                if (c < 0) faces.push_back({a, b, d});
                else if (b < 0) faces.push_back({a, d, c});
                else if (d < 0) faces.push_back({a, b, c});
                else faces.push_back({b, d, c});
            }
        }
}

void adaptive_faces(const Heightfield& hf, int n_target, double adaptivity, int seed, std::vector<int>& oy,
                    std::vector<int>& ox, std::vector<Tri>& faces) {
    const ImgB& dom = hf.domain;
    const int ny = dom.ny, nx = dom.nx;
    size_t n_dom = 0;
    for (auto v : dom.a) n_dom += v != 0;
    double ratio = std::max(1.0, (double)n_dom / std::max(n_target, 16));
    int s = std::max(1, (int)std::lround(std::sqrt(ratio)));
    ImgB chosen(ny, nx, 0);
    // boundary: one cell per s*s block so the outline survives decimation
    ImgB er = erode_cross(dom);
    std::set<long long> blocks;
    for (int y = 0; y < ny; ++y)
        for (int x = 0; x < nx; ++x)
            if (dom(y, x) && !er(y, x)) {
                long long k = (long long)(y / s) * (nx / s + 1) + x / s;
                if (blocks.insert(k).second) chosen(y, x) = 1;
            }
    // uniform lattice
    double n_uniform = (1.0 - adaptivity) * n_target;
    if (n_uniform >= 1) {
        int su = std::max(1, (int)std::lround(std::sqrt((double)n_dom / std::max(n_uniform, 1.0))));
        for (int y = 0; y < ny; y += su)
            for (int x = 0; x < nx; x += su)
                if (dom(y, x)) chosen(y, x) = 1;
    }
    // curvature-driven part: weighted sampling without replacement (Efraimidis-Spirakis)
    long long nchosen = 0;
    for (auto v : chosen.a) nchosen += v;
    long long remaining = n_target - nchosen;
    if (remaining > 0) {
        const ImgD& h = hf.h;
        std::vector<int> cand;
        std::vector<double> w;
        double sum = 0;
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) {
                if (!dom(y, x) || chosen(y, x)) continue;
                double c = h(y, x);
                double lap = (h(std::max(y - 1, 0), x) - c) + (h(std::min(y + 1, ny - 1), x) - c) +
                             (h(y, std::max(x - 1, 0)) - c) + (h(y, std::min(x + 1, nx - 1)) - c);
                lap = std::fabs(lap) / hf.grid.cell;
                cand.push_back(y * nx + x);
                w.push_back(lap);
                sum += lap;
            }
        if (!cand.empty()) {
            double floor_w = 1e-3 * (sum / cand.size() + 1e-9);
            std::mt19937_64 rng((uint64_t)seed);
            std::uniform_real_distribution<double> U(1e-300, 1.0);
            std::vector<double> key(cand.size());
            for (size_t i = 0; i < cand.size(); ++i) key[i] = std::log(U(rng)) / (w[i] + floor_w);
            size_t k = (size_t)std::min<long long>(remaining, (long long)cand.size());
            std::vector<size_t> ord(cand.size());
            std::iota(ord.begin(), ord.end(), (size_t)0);
            std::nth_element(ord.begin(), ord.begin() + (k - 1), ord.end(), [&](size_t a, size_t b) { return key[a] > key[b]; });
            for (size_t i = 0; i < k; ++i) chosen.a[cand[ord[i]]] = 1;
        }
    }
    std::vector<int> iy, ix;
    for (int y = 0; y < ny; ++y)
        for (int x = 0; x < nx; ++x)
            if (chosen(y, x)) { iy.push_back(y); ix.push_back(x); }
    std::vector<double> pts(2 * iy.size());
    for (size_t i = 0; i < iy.size(); ++i) { pts[2 * i] = ix[i]; pts[2 * i + 1] = iy[i]; }
    std::vector<int> tri = delaunay(pts);
    // keep triangles whose interior lies inside the domain
    static const double W[7][3] = {{1 / 3., 1 / 3., 1 / 3.}, {0.5, 0.5, 0}, {0, 0.5, 0.5}, {0.5, 0, 0.5},
                                   {2 / 3., 1 / 6., 1 / 6.}, {1 / 6., 2 / 3., 1 / 6.}, {1 / 6., 1 / 6., 2 / 3.}};
    std::vector<int> remap(iy.size(), -1);
    std::vector<Tri> kept;
    for (size_t t = 0; t + 2 < tri.size(); t += 3) {
        bool ok = true;
        for (auto& wt : W) {
            double qx = 0, qy = 0;
            for (int k = 0; k < 3; ++k) { qx += wt[k] * pts[2 * tri[t + k]]; qy += wt[k] * pts[2 * tri[t + k] + 1]; }
            int gx = (int)std::nearbyint(qx), gy = (int)std::nearbyint(qy);
            if (gx < 0 || gy < 0 || gx >= nx || gy >= ny || !dom(gy, gx)) { ok = false; break; }
        }
        if (ok) kept.push_back({tri[t], tri[t + 1], tri[t + 2]});
    }
    for (auto& f : kept) remap[f.a] = remap[f.b] = remap[f.c] = 1;
    int nv = 0;
    for (size_t i = 0; i < remap.size(); ++i)
        if (remap[i] > 0) { remap[i] = nv++; oy.push_back(iy[i]); ox.push_back(ix[i]); }
    for (auto& f : kept) faces.push_back({remap[f.a], remap[f.b], remap[f.c]});
}

// Uniform quad lattice over the heightfield. Spacing s (in cells, >= 1) is chosen so the quad
// count is close to target (s = 1 is the full-resolution grid). A vertex exists where its nearest
// cell is in the domain; a quad exists when its 4 corners and its centre are in the domain, so the
// boundary is a clean staircase of whole quads and no triangle is ever needed.
void quad_lattice(const Heightfield& hf, long long target, std::vector<double>& fy, std::vector<double>& fx,
                  std::vector<int>& quads) {
    const ImgB& dom = hf.domain;
    const int ny = dom.ny, nx = dom.nx;
    size_t n_dom = 0;
    for (auto v : dom.a) n_dom += v != 0;
    double s = 1.0;
    if (target > 0 && (double)target < (double)n_dom) s = std::sqrt((double)n_dom / (double)target);
    const int lx = (int)std::floor((nx - 1) / s) + 1, ly = (int)std::floor((ny - 1) / s) + 1;
    auto in = [&](double y, double x) {
        int iy = (int)std::nearbyint(y), ix = (int)std::nearbyint(x);
        return iy >= 0 && ix >= 0 && iy < ny && ix < nx && dom(iy, ix);
    };
    std::vector<uint8_t> valid((size_t)lx * ly);
    for (int j = 0; j < ly; ++j)
        for (int i = 0; i < lx; ++i) valid[(size_t)j * lx + i] = in(j * s, i * s);
    std::vector<int> vid((size_t)lx * ly, -1);
    auto id = [&](int j, int i) -> int {
        int& v = vid[(size_t)j * lx + i];
        if (v < 0) { v = (int)fx.size(); fx.push_back(i * s); fy.push_back(j * s); }
        return v;
    };
    for (int j = 0; j + 1 < ly; ++j)
        for (int i = 0; i + 1 < lx; ++i) {
            if (!valid[(size_t)j * lx + i] || !valid[(size_t)j * lx + i + 1] || !valid[(size_t)(j + 1) * lx + i] ||
                !valid[(size_t)(j + 1) * lx + i + 1] || !in((j + 0.5) * s, (i + 0.5) * s))
                continue;
            // CCW seen from +Z: (i,j) -> (i+1,j) -> (i+1,j+1) -> (i,j+1)
            quads.push_back(id(j, i));
            quads.push_back(id(j, i + 1));
            quads.push_back(id(j + 1, i + 1));
            quads.push_back(id(j + 1, i));
        }
}

double bilinear_index(const ImgD& h, double y, double x) {
    int iy = std::min((int)y, h.ny - 1), ix = std::min((int)x, h.nx - 1);
    int iy1 = std::min(iy + 1, h.ny - 1), ix1 = std::min(ix + 1, h.nx - 1);
    double ty = y - iy, tx = x - ix;
    return (h(iy, ix) * (1 - tx) + h(iy, ix1) * tx) * (1 - ty) + (h(iy1, ix) * (1 - tx) + h(iy1, ix1) * tx) * ty;
}

double percentile(std::vector<double> v, double q) {
    if (v.empty()) return 1.0;
    std::sort(v.begin(), v.end());
    double pos = q / 100.0 * (v.size() - 1);
    size_t i = (size_t)std::floor(pos);
    size_t j = std::min(i + 1, v.size() - 1);
    return v[i] + (v[j] - v[i]) * (pos - i);
}

void to_ply(const Mat3& R, double u, const double a[3], double* out) {
    // aligned -> PLY frame: R^T a, then meters -> PLY units
    for (int j = 0; j < 3; ++j) out[j] = (R[j] * a[0] + R[3 + j] * a[1] + R[6 + j] * a[2]) / u;
}

}  // namespace

MeshResult build_mesh(const Heightfield& hf, const Params& p, const Mat3& R, double units_to_m) {
    size_t n_dom = 0;
    for (auto v : hf.domain.a) n_dom += v != 0;
    long long full_faces = 2LL * (long long)n_dom;
    std::vector<int> iy, ix;  // nearest cell of each vertex
    std::vector<Tri> faces;
    std::vector<int> quads;
    const Grid2D& g = hf.grid;
    std::vector<double> v;
    if (p.quads) {
        std::vector<double> fy, fx;
        quad_lattice(hf, p.target_faces, fy, fx, quads);
        v.resize(3 * fx.size());
        for (size_t i = 0; i < fx.size(); ++i) {
            v[3 * i] = g.x0 + fx[i] * g.cell;
            v[3 * i + 1] = g.y0 + fy[i] * g.cell;
            v[3 * i + 2] = bilinear_index(hf.h, fy[i], fx[i]);
            iy.push_back(std::min((int)std::nearbyint(fy[i]), g.ny - 1));
            ix.push_back(std::min((int)std::nearbyint(fx[i]), g.nx - 1));
        }
        for (size_t q = 0; q + 3 < quads.size(); q += 4) {
            int a = quads[q], b = quads[q + 1], c = quads[q + 2], d = quads[q + 3];  // CCW
            // split along the flatter diagonal; the diagonal is always edge 2 of both triangles
            if (std::fabs(v[3 * a + 2] - v[3 * c + 2]) <= std::fabs(v[3 * b + 2] - v[3 * d + 2])) {
                faces.push_back({a, b, c});
                faces.push_back({c, d, a});
            } else {
                faces.push_back({d, a, b});
                faces.push_back({b, c, d});
            }
        }
    } else {
        if (p.target_faces <= 0 || p.target_faces >= full_faces) grid_faces(hf, iy, ix, faces);
        else adaptive_faces(hf, std::max(16, p.target_faces / 2), p.adaptivity, p.seed, iy, ix, faces);
        v.resize(3 * iy.size());
        for (size_t i = 0; i < iy.size(); ++i) { v[3 * i] = g.cx(ix[i]); v[3 * i + 1] = g.cy(iy[i]); v[3 * i + 2] = hf.h(iy[i], ix[i]); }
    }
    const size_t V = iy.size(), F = faces.size();
    std::vector<double> vn(3 * V, 0.0);
    double area = 0;
    for (auto& f : faces) {
        const double *A = &v[3 * f.a], *B = &v[3 * f.b], *C = &v[3 * f.c];
        double e1[3] = {B[0] - A[0], B[1] - A[1], B[2] - A[2]}, e2[3] = {C[0] - A[0], C[1] - A[1], C[2] - A[2]};
        double n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
        if (n[2] < 0 && !p.quads) { std::swap(f.b, f.c); for (double& x : n) x = -x; }  // CCW seen from +Z
        area += 0.5 * std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        for (int k = 0; k < 3; ++k) { vn[3 * f.a + k] += n[k]; vn[3 * f.b + k] += n[k]; vn[3 * f.c + k] += n[k]; }
    }
    for (size_t i = 0; i < V; ++i) {
        double* n = &vn[3 * i];
        double ln = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        if (ln > 0) { n[0] /= ln; n[1] /= ln; n[2] /= ln; }
        else { n[0] = n[1] = 0; n[2] = 1; }
        if (p.surface_offset != 0)
            for (int k = 0; k < 3; ++k) v[3 * i + k] += n[k] * p.surface_offset;
    }
    MeshResult m;
    m.verts.resize(3 * V);
    m.faces.resize(3 * F);
    m.color.resize(3 * V);
    m.slope_mask.resize(V);
    m.confidence.resize(V);
    m.uv.resize(2 * V);
    std::vector<double> dens;
    for (size_t i = 0; i < hf.measured.size(); ++i) if (hf.measured.a[i]) dens.push_back(hf.density.a[i]);
    double ref = std::max(percentile(dens, 90), 1e-9);
    double span = std::max(p.slope_mask_max - p.slope_mask_min, 1e-6);
    double mnx = 1e300, mny = 1e300, mxx = -1e300, mxy = -1e300;
    for (size_t i = 0; i < V; ++i) {
        mnx = std::min(mnx, v[3 * i]); mxx = std::max(mxx, v[3 * i]);
        mny = std::min(mny, v[3 * i + 1]); mxy = std::max(mxy, v[3 * i + 1]);
    }
    double ext = std::max(std::max(mxx - mnx, mxy - mny), 1e-9);
    for (size_t i = 0; i < V; ++i) {
        double ang = std::acos(std::min(1.0, std::max(-1.0, vn[3 * i + 2]))) * 180.0 / M_PI;
        m.slope_mask[i] = (float)std::min(1.0, std::max(0.0, (p.slope_mask_max - ang) / span));
        size_t cell = (size_t)iy[i] * g.nx + ix[i];
        m.confidence[i] = hf.measured.a[cell] ? (float)std::min(1.0, std::max(0.0, hf.density.a[cell] / ref)) : 0.f;
        for (int k = 0; k < 3; ++k) m.color[3 * i + k] = hf.rgb[3 * cell + k];
        m.uv[2 * i] = (float)((v[3 * i] - mnx) / ext);
        m.uv[2 * i + 1] = (float)((v[3 * i + 1] - mny) / ext);
        to_ply(R, units_to_m, &v[3 * i], &m.verts[3 * i]);
    }
    for (size_t f = 0; f < F; ++f) { m.faces[3 * f] = faces[f].a; m.faces[3 * f + 1] = faces[f].b; m.faces[3 * f + 2] = faces[f].c; }
    m.quads = std::move(quads);
    m.stats["quads"] = (double)m.num_quads();
    m.stats["vertices"] = (double)V;
    m.stats["faces"] = (double)F;
    m.stats["area_m2"] = area;
    return m;
}

// =================================================================== exclusion outlines
static ImgB obstacle_mask(const Heightfield& hf, const std::vector<double>& xyz, const std::vector<double>& dz,
                          const Params& p) {
    const Grid2D& g = hf.grid;
    ImgB m(g.ny, g.nx, 0);
    for (size_t i = 0; i < dz.size(); ++i) {
        if (dz[i] < p.exclusion_min_height || dz[i] > p.exclusion_max_height) continue;
        double x = xyz[3 * i], y = xyz[3 * i + 1];
        if (x < g.x0 || y < g.y0) continue;
        int iy, ix;
        g.index(x, y, iy, ix);
        m(iy, ix) = 1;
    }
    ImgB closed = erode_cross(dilate_cross(m, 2), 2);
    for (size_t i = 0; i < m.size(); ++i) m.a[i] = m.a[i] || closed.a[i];
    if (p.exclusion_grow > 0) {
        std::vector<double> d;
        edt(m, &d, nullptr);
        for (size_t i = 0; i < m.size(); ++i) m.a[i] = d[i] * g.cell <= p.exclusion_grow;
    }
    m = fill_holes(m);
    return remove_small(m, p.exclusion_min_area / (g.cell * g.cell) - 1e-9);
}

std::vector<std::vector<std::array<double, 2>>> trace_outlines(const ImgB& mask) {
    const int ny = mask.ny + 2, nx = mask.nx + 2;
    auto M = [&](int r, int c) -> bool {
        r -= 1; c -= 1;
        return r >= 0 && c >= 0 && r < mask.ny && c < mask.nx && mask(r, c);
    };
    struct E { int x0, y0, x1, y1; };
    std::vector<E> edges;
    // horizontal edges at y = r between pixel rows r-1 and r
    for (int r = 1; r < ny; ++r)
        for (int c = 0; c < nx; ++c)
            if (M(r, c) != M(r - 1, c)) {
                if (M(r, c)) edges.push_back({c, r, c + 1, r});
                else edges.push_back({c + 1, r, c, r});
            }
    // vertical edges at x = c between pixel columns c-1 and c
    for (int r = 0; r < ny; ++r)
        for (int c = 1; c < nx; ++c)
            if (M(r, c) != M(r, c - 1)) {
                if (M(r, c)) edges.push_back({c, r + 1, c, r});
                else edges.push_back({c, r, c, r + 1});
            }
    std::unordered_map<long long, std::vector<int>> nxt;
    auto key = [&](int x, int y) { return (long long)y * (nx + 2) + x; };
    for (size_t i = 0; i < edges.size(); ++i) nxt[key(edges[i].x0, edges[i].y0)].push_back((int)i);
    std::vector<uint8_t> used(edges.size(), 0);
    std::vector<std::vector<std::array<double, 2>>> loops;
    for (size_t i0 = 0; i0 < edges.size(); ++i0) {
        if (used[i0]) continue;
        std::vector<std::array<double, 2>> loop;
        int i = (int)i0;
        while (!used[i]) {
            used[i] = 1;
            const E& e = edges[i];
            loop.push_back({(double)e.x0 - 1.0, (double)e.y0 - 1.0});
            int nexti = -1;
            auto it = nxt.find(key(e.x1, e.y1));
            if (it != nxt.end())
                for (int j : it->second) if (!used[j]) { nexti = j; break; }
            if (nexti < 0) break;
            i = nexti;
        }
        if (loop.size() >= 4) loops.push_back(std::move(loop));
    }
    return loops;
}

static std::vector<std::array<double, 2>> dp_open(const std::vector<std::array<double, 2>>& a, double tol) {
    if (a.size() < 3) return a;
    std::vector<uint8_t> keep(a.size(), 0);
    keep.front() = keep.back() = 1;
    std::vector<std::pair<size_t, size_t>> st{{0, a.size() - 1}};
    while (!st.empty()) {
        auto [i, j] = st.back();
        st.pop_back();
        if (j <= i + 1) continue;
        double sx = a[i][0], sy = a[i][1], ex = a[j][0] - sx, ey = a[j][1] - sy;
        double L = std::hypot(ex, ey);
        double best = -1;
        size_t bk = i;
        for (size_t k = i; k <= j; ++k) {
            double d = L > 1e-12 ? std::fabs(ex * (a[k][1] - sy) - ey * (a[k][0] - sx)) / L
                                 : std::hypot(a[k][0] - sx, a[k][1] - sy);
            if (d > best) { best = d; bk = k; }
        }
        if (best > tol && bk != i && bk != j) {
            keep[bk] = 1;
            st.push_back({i, bk});
            st.push_back({bk, j});
        }
    }
    std::vector<std::array<double, 2>> out;
    for (size_t k = 0; k < a.size(); ++k) if (keep[k]) out.push_back(a[k]);
    return out;
}

std::vector<std::array<double, 2>> simplify_closed(const std::vector<std::array<double, 2>>& pts, double tol) {
    if (tol <= 0 || pts.size() < 5) return pts;
    size_t far = 0;
    double fd = -1;
    for (size_t i = 0; i < pts.size(); ++i) {
        double d = std::hypot(pts[i][0] - pts[0][0], pts[i][1] - pts[0][1]);
        if (d > fd) { fd = d; far = i; }
    }
    std::vector<std::array<double, 2>> A(pts.begin(), pts.begin() + far + 1);
    std::vector<std::array<double, 2>> B(pts.begin() + far, pts.end());
    B.push_back(pts[0]);
    auto a = dp_open(A, tol), b = dp_open(B, tol);
    std::vector<std::array<double, 2>> out(a.begin(), a.end() - 1);
    out.insert(out.end(), b.begin(), b.end() - 1);
    return out;
}

std::vector<std::vector<double>> build_exclusion(const Heightfield& hf, const std::vector<double>& ng_xyz,
                                                 const std::vector<double>& ng_dz, const Params& p, const Mat3& R,
                                                 double units_to_m) {
    ImgB mask = obstacle_mask(hf, ng_xyz, ng_dz, p);
    const Grid2D& g = hf.grid;
    std::vector<std::vector<double>> out;
    for (auto& loop : trace_outlines(mask)) {
        std::vector<std::array<double, 2>> xy(loop.size());
        for (size_t i = 0; i < loop.size(); ++i)
            xy[i] = {g.x0 + (loop[i][0] - 0.5) * g.cell, g.y0 + (loop[i][1] - 0.5) * g.cell};
        xy = simplify_closed(xy, std::max(p.exclusion_simplify, 0.0));
        if (xy.size() < 3) continue;
        std::vector<double> s(3 * xy.size());
        for (size_t i = 0; i < xy.size(); ++i) {
            double a[3] = {xy[i][0], xy[i][1], g.sample(hf.h, xy[i][0], xy[i][1]) + p.surface_offset};
            to_ply(R, units_to_m, a, &s[3 * i]);
        }
        out.push_back(std::move(s));
    }
    return out;
}

}  // namespace gsg
