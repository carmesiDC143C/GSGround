// Cleaning, up-axis alignment and ground classification (CSF / PMF + colour hint).
#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>

#include "gsg/pipeline.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace gsg {

static const double INF = std::numeric_limits<double>::infinity();

static void report(const Progress& pr, double f, const std::string& m) {
    if (pr && !pr(f, m)) throw Cancelled();
}

// =================================================================== clean
void voxel_downsample(CleanCloud& c, double size) {
    size_t n = c.size();
    if (!n) return;
    double mn[3] = {INF, INF, INF};
    for (size_t i = 0; i < n; ++i)
        for (int k = 0; k < 3; ++k) mn[k] = std::min(mn[k], c.xyz[3 * i + k]);
    // per-axis cell indices, clamped so a far-away splat can't overflow; points are grouped by
    // sorting the index triples, so there is no combined key that could wrap around
    std::vector<int64_t> kk(3 * n);
    for (size_t i = 0; i < n; ++i)
        for (int k = 0; k < 3; ++k) {
            double v = std::floor((c.xyz[3 * i + k] - mn[k]) / size);
            kk[3 * i + k] = (int64_t)std::min(v, 4.0e18);
        }
    std::vector<uint32_t> order(n);
    std::iota(order.begin(), order.end(), 0u);
    auto same = [&](uint32_t a, uint32_t b) {
        return kk[3 * a] == kk[3 * b] && kk[3 * a + 1] == kk[3 * b + 1] && kk[3 * a + 2] == kk[3 * b + 2];
    };
    std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
        for (int k = 0; k < 3; ++k)
            if (kk[3 * a + k] != kk[3 * b + k]) return kk[3 * a + k] < kk[3 * b + k];
        return false;
    });
    CleanCloud out;
    out.xyz.reserve(c.xyz.size() / 4);
    out.rgb.reserve(c.rgb.size() / 4);
    for (size_t s = 0; s < n;) {
        size_t e = s;
        double sx[3] = {0, 0, 0}, sc[3] = {0, 0, 0};
        while (e < n && same(order[e], order[s])) {
            uint32_t i = order[e];
            for (int k = 0; k < 3; ++k) { sx[k] += c.xyz[3 * i + k]; sc[k] += c.rgb[3 * i + k]; }
            ++e;
        }
        double cnt = (double)(e - s);
        for (int k = 0; k < 3; ++k) { out.xyz.push_back(sx[k] / cnt); out.rgb.push_back((float)(sc[k] / cnt)); }
        s = e;
    }
    out.n_read = c.n_read; out.n_opacity = c.n_opacity; out.n_range = c.n_range; out.relaxed = c.relaxed;
    c = std::move(out);
}

namespace {

// Static 3D k-d tree for k-nearest-neighbour queries.
class KDTree {
public:
    explicit KDTree(const std::vector<double>& xyz) : p_(xyz.data()), n_(xyz.size() / 3), idx_(n_) {
        std::iota(idx_.begin(), idx_.end(), 0u);
        nodes_.reserve(2 * n_ / LEAF + 2);
        build(0, n_);
    }
    // k nearest (including the query point itself if it is in the tree). Returns squared distances.
    void knn(const double* q, int k, double* d2, uint32_t* id) const {
        for (int i = 0; i < k; ++i) { d2[i] = INF; id[i] = 0; }
        search(0, q, k, d2, id);
    }

private:
    static const size_t LEAF = 12;
    struct Node { uint32_t b, e; int axis; double split; int left, right; };
    const double* p_;
    size_t n_;
    std::vector<uint32_t> idx_;
    std::vector<Node> nodes_;

    int build(size_t b, size_t e) {
        int id = (int)nodes_.size();
        nodes_.push_back({(uint32_t)b, (uint32_t)e, -1, 0, -1, -1});
        if (e - b <= LEAF) return id;
        double lo[3] = {INF, INF, INF}, hi[3] = {-INF, -INF, -INF};
        for (size_t i = b; i < e; ++i)
            for (int k = 0; k < 3; ++k) {
                double v = p_[3 * idx_[i] + k];
                lo[k] = std::min(lo[k], v); hi[k] = std::max(hi[k], v);
            }
        int ax = 0;
        for (int k = 1; k < 3; ++k) if (hi[k] - lo[k] > hi[ax] - lo[ax]) ax = k;
        if (hi[ax] - lo[ax] <= 0) return id;  // all identical: leaf
        size_t m = (b + e) / 2;
        std::nth_element(idx_.begin() + b, idx_.begin() + m, idx_.begin() + e,
                         [&](uint32_t a, uint32_t c) { return p_[3 * a + ax] < p_[3 * c + ax]; });
        nodes_[id].axis = ax;
        nodes_[id].split = p_[3 * idx_[m] + ax];
        int l = build(b, m);
        int r = build(m, e);
        nodes_[id].left = l;
        nodes_[id].right = r;
        return id;
    }
    void search(int ni, const double* q, int k, double* d2, uint32_t* id) const {
        const Node& nd = nodes_[ni];
        if (nd.axis < 0) {
            for (uint32_t i = nd.b; i < nd.e; ++i) {
                uint32_t j = idx_[i];
                double dx = p_[3 * j] - q[0], dy = p_[3 * j + 1] - q[1], dz = p_[3 * j + 2] - q[2];
                double d = dx * dx + dy * dy + dz * dz;
                if (d < d2[k - 1]) {
                    int s = k - 1;
                    while (s > 0 && d2[s - 1] > d) { d2[s] = d2[s - 1]; id[s] = id[s - 1]; --s; }
                    d2[s] = d; id[s] = j;
                }
            }
            return;
        }
        double diff = q[nd.axis] - nd.split;
        int near = diff < 0 ? nd.left : nd.right, far = diff < 0 ? nd.right : nd.left;
        search(near, q, k, d2, id);
        if (diff * diff < d2[k - 1]) search(far, q, k, d2, id);
    }
};

}  // namespace

std::vector<uint8_t> statistical_inliers(const std::vector<double>& xyz, int k, double std_mult,
                                         const Progress& progress) {
    size_t n = xyz.size() / 3;
    KDTree tree(xyz);
    std::vector<double> mean_d(n);
    const size_t chunk = 1 << 18;
    for (size_t s = 0; s < n; s += chunk) {
        size_t e = std::min(n, s + chunk);
        parallel_for(e - s, [&](size_t b, size_t f) {
            std::vector<double> d2(k + 1);
            std::vector<uint32_t> id(k + 1);
            for (size_t i = s + b; i < s + f; ++i) {
                tree.knn(&xyz[3 * i], k + 1, d2.data(), id.data());
                double sum = 0;
                for (int j = 1; j <= k; ++j) sum += std::sqrt(d2[j]);
                mean_d[i] = sum / k;
            }
        }, 1024);
        report(progress, 0.4 + 0.6 * (double)e / n, "Outlier filter");
    }
    double mu = 0, var = 0;
    for (double d : mean_d) mu += d;
    mu /= std::max<size_t>(n, 1);
    for (double d : mean_d) var += (d - mu) * (d - mu);
    double sd = std::sqrt(var / std::max<size_t>(n, 1));
    std::vector<uint8_t> keep(n);
    for (size_t i = 0; i < n; ++i) keep[i] = mean_d[i] <= mu + std_mult * sd;
    return keep;
}

// Drops gross far-away splats (floaters thousands of times farther out than the scene, or
// near-float-max garbage) that would otherwise wreck the voxel grid and every later bounding box.
// Keeps everything within the 1st-99th percentile box grown by 10x its size on each side.
static void remove_far_points(CleanCloud& c) {
    const size_t n = c.size();
    if (n < 100) return;
    double lo[3], hi[3];
    std::vector<double> v(n);
    for (int k = 0; k < 3; ++k) {
        for (size_t i = 0; i < n; ++i) v[i] = c.xyz[3 * i + k];
        size_t a = n / 100, b = n - 1 - n / 100;
        std::nth_element(v.begin(), v.begin() + a, v.end());
        double pa = v[a];
        std::nth_element(v.begin(), v.begin() + b, v.end());
        double pb = v[b];
        double span = std::max(pb - pa, 1e-6);
        lo[k] = pa - 10 * span;
        hi[k] = pb + 10 * span;
    }
    size_t m = 0;
    for (size_t i = 0; i < n; ++i) {
        const double* x = &c.xyz[3 * i];
        if (x[0] < lo[0] || x[0] > hi[0] || x[1] < lo[1] || x[1] > hi[1] || x[2] < lo[2] || x[2] > hi[2]) continue;
        for (int k = 0; k < 3; ++k) { c.xyz[3 * m + k] = x[k]; c.rgb[3 * m + k] = c.rgb[3 * i + k]; }
        ++m;
    }
    c.xyz.resize(3 * m);
    c.rgb.resize(3 * m);
}

CleanCloud clean(const SplatCloud& cloud, const Params& p, const Progress& progress) {
    const double u = p.ply_units_to_meters;
    CleanCloud c;
    size_t n = cloud.size();
    c.xyz.reserve(3 * n);
    c.rgb.reserve(3 * n);
    // The opacity/size filter only removes the odd floater. If it would throw away most of the
    // capture, the file stores opacity or scale differently (or the units are off), so relax it:
    // first drop the size test, then the opacity test too.
    for (int pass = 0; pass < 3; ++pass) {
        const bool useSize = pass == 0 && p.max_splat_scale > 0 && cloud.is_splat;
        const bool useOpacity = pass < 2;
        c.xyz.clear();
        c.rgb.clear();
        for (size_t i = 0; i < n; ++i) {
            if (useOpacity && cloud.opacity[i] < p.min_opacity) continue;
            if (useSize && cloud.scale[i] * u > p.max_splat_scale) continue;
            for (int k = 0; k < 3; ++k) { c.xyz.push_back(cloud.xyz[3 * i + k] * u); c.rgb.push_back(cloud.rgb[3 * i + k]); }
        }
        if (c.size() >= n / 5) break;
        c.relaxed = pass + 1;
    }
    c.n_read = n;
    c.n_opacity = c.size();
    report(progress, 0.2, "Opacity/size filter kept " + std::to_string(c.size()) + " of " + std::to_string(n));
    if (c.size() == 0)
        throw std::runtime_error("Opacity/size filter removed every splat. Lower 'Min opacity' or raise 'Max splat size'.");
    remove_far_points(c);
    c.n_range = c.size();
    if (p.voxel_size > 0) {
        // never let the voxel grid be coarser than 1/200 of the capture: with wrong units a
        // 5 cm voxel can swallow a whole tabletop-sized cloud
        double mn[3] = {INF, INF, INF}, mx[3] = {-INF, -INF, -INF};
        for (size_t i = 0; i < c.size(); ++i)
            for (int k = 0; k < 3; ++k) { mn[k] = std::min(mn[k], c.xyz[3 * i + k]); mx[k] = std::max(mx[k], c.xyz[3 * i + k]); }
        const double diag = std::sqrt((mx[0] - mn[0]) * (mx[0] - mn[0]) + (mx[1] - mn[1]) * (mx[1] - mn[1]) + (mx[2] - mn[2]) * (mx[2] - mn[2]));
        const double vs = diag > 0 ? std::min(p.voxel_size, diag / 200) : p.voxel_size;
        voxel_downsample(c, vs);
        report(progress, 0.4, "Voxel downsample -> " + std::to_string(c.size()) + " points");
    }
    if (p.outlier_filter && c.size() > (size_t)p.outlier_k + 1) {
        auto keep = statistical_inliers(c.xyz, p.outlier_k, p.outlier_std, progress);
        CleanCloud o;
        for (size_t i = 0; i < keep.size(); ++i)
            if (keep[i])
                for (int k = 0; k < 3; ++k) { o.xyz.push_back(c.xyz[3 * i + k]); o.rgb.push_back(c.rgb[3 * i + k]); }
        o.n_read = c.n_read; o.n_opacity = c.n_opacity; o.n_range = c.n_range; o.n_voxel = c.size(); o.relaxed = c.relaxed;
        c = std::move(o);
        report(progress, 1.0, "Outlier filter -> " + std::to_string(c.size()) + " points");
    }
    if (!c.n_voxel) c.n_voxel = c.size();
    c.n_outlier = c.size();
    return c;
}

// =================================================================== up axis
Mat3 rotation_to_z(const double up[3]) {
    double ln = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    double a[3] = {up[0] / ln, up[1] / ln, up[2] / ln};
    double v[3] = {a[1], -a[0], 0.0};  // a x (0,0,1)
    double c = a[2];
    double vn = std::sqrt(v[0] * v[0] + v[1] * v[1]);
    if (vn < 1e-12) {
        if (c > 0) return {1, 0, 0, 0, 1, 0, 0, 0, 1};
        return {1, 0, 0, 0, -1, 0, 0, 0, -1};
    }
    double vx[9] = {0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0};
    double vx2[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            double s = 0;
            for (int k = 0; k < 3; ++k) s += vx[3 * i + k] * vx[3 * k + j];
            vx2[3 * i + j] = s;
        }
    Mat3 R;
    for (int i = 0; i < 9; ++i) R[i] = (i % 4 == 0 ? 1.0 : 0.0) + vx[i] + vx2[i] / (1.0 + c);
    return R;
}

// Smallest-eigenvalue eigenvector of a symmetric 3x3 matrix (Jacobi rotations).
static void smallest_eigvec(const double C[9], double out[3]) {
    double a[3][3], V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) a[i][j] = C[3 * i + j];
    for (int sweep = 0; sweep < 50; ++sweep) {
        double off = std::fabs(a[0][1]) + std::fabs(a[0][2]) + std::fabs(a[1][2]);
        if (off < 1e-15) break;
        for (int p = 0; p < 2; ++p)
            for (int q = p + 1; q < 3; ++q) {
                if (std::fabs(a[p][q]) < 1e-300) continue;
                double th = (a[q][q] - a[p][p]) / (2 * a[p][q]);
                double t = (th >= 0 ? 1.0 : -1.0) / (std::fabs(th) + std::sqrt(th * th + 1));
                double c = 1 / std::sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < 3; ++k) {
                    double akp = a[k][p], akq = a[k][q];
                    a[k][p] = c * akp - s * akq; a[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < 3; ++k) {
                    double apk = a[p][k], aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk; a[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < 3; ++k) {
                    double vkp = V[k][p], vkq = V[k][q];
                    V[k][p] = c * vkp - s * vkq; V[k][q] = s * vkp + c * vkq;
                }
            }
    }
    int m = 0;
    for (int i = 1; i < 3; ++i) if (a[i][i] < a[m][m]) m = i;
    for (int k = 0; k < 3; ++k) out[k] = V[k][m];
}

static void pca_normal(const std::vector<std::array<double, 3>>& pts, double n[3], double mean[3]) {
    mean[0] = mean[1] = mean[2] = 0;
    for (auto& p : pts) for (int k = 0; k < 3; ++k) mean[k] += p[k];
    for (int k = 0; k < 3; ++k) mean[k] /= std::max<size_t>(pts.size(), 1);
    double C[9] = {0};
    for (auto& p : pts) {
        double d[3] = {p[0] - mean[0], p[1] - mean[1], p[2] - mean[2]};
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) C[3 * i + j] += d[i] * d[j];
    }
    smallest_eigvec(C, n);
}

void detect_up(const std::vector<double>& xyz, unsigned seed, double out[3]) {
    std::mt19937_64 rng(seed);
    size_t n = xyz.size() / 3;
    size_t m = std::min<size_t>(n, 200000);
    std::vector<size_t> pick(n);
    std::iota(pick.begin(), pick.end(), (size_t)0);
    for (size_t i = 0; i < m; ++i) {
        std::uniform_int_distribution<size_t> d(i, n - 1);
        std::swap(pick[i], pick[d(rng)]);
    }
    std::vector<std::array<double, 3>> sub(m);
    double lo[3] = {INF, INF, INF}, hi[3] = {-INF, -INF, -INF};
    for (size_t i = 0; i < m; ++i)
        for (int k = 0; k < 3; ++k) {
            sub[i][k] = xyz[3 * pick[i] + k];
            lo[k] = std::min(lo[k], sub[i][k]); hi[k] = std::max(hi[k], sub[i][k]);
        }
    double n0[3], mean[3];
    pca_normal(sub, n0, mean);
    double diag = std::sqrt((hi[0] - lo[0]) * (hi[0] - lo[0]) + (hi[1] - lo[1]) * (hi[1] - lo[1]) + (hi[2] - lo[2]) * (hi[2] - lo[2]));
    double thr = std::max(0.03, 0.005 * diag);
    long best = -1;
    double bn[3] = {n0[0], n0[1], n0[2]}, bp[3] = {mean[0], mean[1], mean[2]};
    std::uniform_int_distribution<size_t> any(0, m - 1);
    for (int it = 0; it < 300; ++it) {
        const auto& a = sub[any(rng)];
        const auto& b = sub[any(rng)];
        const auto& d = sub[any(rng)];
        double u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {d[0] - a[0], d[1] - a[1], d[2] - a[2]};
        double nn[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
        double ln = std::sqrt(nn[0] * nn[0] + nn[1] * nn[1] + nn[2] * nn[2]);
        if (ln < 1e-12) continue;
        for (double& x : nn) x /= ln;
        if (std::fabs(nn[0] * n0[0] + nn[1] * n0[1] + nn[2] * n0[2]) < 0.707) continue;
        long inl = 0;
        for (auto& p : sub)
            if (std::fabs((p[0] - a[0]) * nn[0] + (p[1] - a[1]) * nn[1] + (p[2] - a[2]) * nn[2]) < thr) ++inl;
        if (inl > best) {
            best = inl;
            for (int k = 0; k < 3; ++k) { bn[k] = nn[k]; bp[k] = a[k]; }
        }
    }
    std::vector<std::array<double, 3>> inliers;
    for (auto& p : sub)
        if (std::fabs((p[0] - bp[0]) * bn[0] + (p[1] - bp[1]) * bn[1] + (p[2] - bp[2]) * bn[2]) < thr) inliers.push_back(p);
    if (inliers.size() > 10) pca_normal(inliers, bn, bp);
    size_t above = 0;
    for (auto& p : sub)
        if ((p[0] - bp[0]) * bn[0] + (p[1] - bp[1]) * bn[1] + (p[2] - bp[2]) * bn[2] > 0) ++above;
    if (above < m / 2.0) for (double& x : bn) x = -x;
    for (int k = 0; k < 3; ++k) out[k] = bn[k];
}

Mat3 up_rotation(const std::vector<double>& xyz, const Params& p) {
    static const double axes[6][3] = {{0, 0, 1}, {0, 0, -1}, {0, 1, 0}, {0, -1, 0}, {1, 0, 0}, {-1, 0, 0}};
    double up[3];
    if (p.up_axis == UP_AUTO) detect_up(xyz, (unsigned)p.seed, up);
    else for (int k = 0; k < 3; ++k) up[k] = axes[p.up_axis][k];
    return rotation_to_z(up);
}

// =================================================================== CSF
static ImgD cell_min(const Grid2D& g, const std::vector<double>& xyz) {
    ImgD m(g.ny, g.nx, INF);
    for (size_t i = 0; i < xyz.size(); i += 3) {
        int iy, ix;
        g.index(xyz[i], xyz[i + 1], iy, ix);
        double& v = m(iy, ix);
        v = std::min(v, xyz[i + 2]);
    }
    return m;
}

static ImgB finite_mask(const ImgD& g) {
    ImgB m(g.ny, g.nx);
    for (size_t i = 0; i < g.size(); ++i) m.a[i] = std::isfinite(g.a[i]);
    return m;
}

static ImgD maxpool2(const ImgD& a) {
    int ny = (a.ny + 1) / 2, nx = (a.nx + 1) / 2;
    ImgD o(ny, nx, -INF);
    for (int y = 0; y < ny; ++y)
        for (int x = 0; x < nx; ++x)
            for (int dy = 0; dy < 2; ++dy)
                for (int dx = 0; dx < 2; ++dx) {
                    int yy = std::min(2 * y + dy, a.ny - 1), xx = std::min(2 * x + dx, a.nx - 1);
                    o(y, x) = std::max(o(y, x), a(yy, xx));
                }
    return o;
}

// Per rigidness level: max upward curvature (1/m) the cloth can take.
static const double RIGIDNESS_CURVATURE[4] = {0.0, 0.12, 0.05, 0.01};

void csf_surface(const std::vector<double>& xyz, const Params& p, Grid2D& grid, ImgD& surf, const Progress& progress) {
    grid = Grid2D(xyz, p.cloth_resolution);
    ImgD ihv = cell_min(grid, xyz);
    ihv = nearest_fill(ihv, finite_mask(ihv));
    double kappa = RIGIDNESS_CURVATURE[std::min(3, std::max(1, p.cloth_rigidness))];
    std::vector<ImgD> pyr{ihv};
    while (std::min(pyr.back().ny, pyr.back().nx) > 32 && pyr.size() < 8) pyr.push_back(maxpool2(pyr.back()));
    ImgD h = pyr.back();
    int nlev = (int)pyr.size();
    ImgD nb;
    for (int lev = nlev - 1; lev >= 0; --lev) {
        const ImgD& target = pyr[lev];
        if (h.ny != target.ny || h.nx != target.nx) {
            ImgD up(target.ny, target.nx);
            for (int y = 0; y < target.ny; ++y)
                for (int x = 0; x < target.nx; ++x) up(y, x) = h(y / 2, x / 2);
            h = std::move(up);
        }
        for (size_t i = 0; i < h.size(); ++i) h.a[i] = std::min(h.a[i], target.a[i]);
        double cell = grid.cell * std::pow(2.0, lev);
        double c = kappa * cell * cell;
        int iters = lev == 0 ? p.cloth_iterations : 200;
        double f0 = (double)(nlev - 1 - lev) / nlev, f1 = f0 + 1.0 / nlev;
        for (int it = 0; it < iters; ++it) {
            neighbor_mean(h, nb);
            double delta = 0;
            for (size_t i = 0; i < h.size(); ++i) {
                double v = std::min(target.a[i], nb.a[i] + c);
                delta = std::max(delta, std::fabs(v - h.a[i]));
                h.a[i] = v;
            }
            if (delta < 1e-4) break;
            if (it % 50 == 0) report(progress, f0 + (f1 - f0) * it / iters, "Cloth relaxation, iteration " + std::to_string(it));
        }
    }
    surf = std::move(h);
}

// =================================================================== PMF
void pmf_surface(const std::vector<double>& xyz, const Params& p, Grid2D& grid, ImgD& out, const Progress& progress) {
    grid = Grid2D(xyz, p.cloth_resolution);
    ImgD zmin = cell_min(grid, xyz);
    ImgB valid = finite_mask(zmin);
    ImgD surf = nearest_fill(zmin, valid);
    ImgB flagged(grid.ny, grid.nx, 0);
    int w_prev = 1, k = 0;
    int max_w = std::max(3, (int)std::ceil(p.pmf_max_window / grid.cell));
    for (;;) {
        int w = 2 * (1 << k) + 1;
        if (w > max_w * 2 + 1) break;
        int r = w / 2;
        ImgD opened = grey_dilate_disk(grey_erode_disk(surf, r), r);
        double dh = p.pmf_slope * (w - w_prev) * grid.cell + p.ground_tolerance;
        for (size_t i = 0; i < surf.size(); ++i)
            if (surf.a[i] - opened.a[i] > dh) flagged.a[i] = 1;
        surf = std::move(opened);
        w_prev = w;
        ++k;
        report(progress, std::min(1.0, (double)w / (2 * max_w + 1)), "Morphological window " + std::to_string(w * grid.cell) + " m");
    }
    ImgB ground(grid.ny, grid.nx);
    bool any = false;
    for (size_t i = 0; i < ground.size(); ++i) { ground.a[i] = valid.a[i] && !flagged.a[i]; any |= ground.a[i] != 0; }
    if (!any) ground = valid;
    ImgB ones(grid.ny, grid.nx, 1);
    out = inpaint(nearest_fill(zmin, ground), ground, ones);
}

// =================================================================== colour
static double band(double x, double lo, double hi, double soft) {
    return std::min(1.0, std::max(0.0, std::min((x - lo + soft) / soft, (hi + soft - x) / soft)));
}

float ground_color_score(const float c[3], bool grass, bool earth, bool asphalt) {
    double r = c[0], g = c[1], b = c[2];
    double mx = std::max(r, std::max(g, b)), mn = std::min(r, std::min(g, b)), d = mx - mn;
    double v = mx, s = mx > 1e-6 ? d / std::max(mx, 1e-6) : 0.0;
    double hue = 0;
    if (d > 1e-6) {
        if (mx == r) hue = std::fmod(60 * ((g - b) / d) + 360.0, 360.0);
        else if (mx == g) hue = 60 * ((b - r) / d) + 120;
        else hue = 60 * ((r - g) / d) + 240;
    }
    double score = 0;
    if (grass) score = std::max(score, band(hue, 65, 160, 20) * band(s, 0.15, 1.0, 0.1) * band(v, 0.08, 0.9, 0.1));
    if (earth) score = std::max(score, band(hue, 15, 55, 12) * band(s, 0.12, 0.75, 0.1) * band(v, 0.12, 0.9, 0.1));
    if (asphalt) score = std::max(score, band(s, -1, 0.15, 0.08) * band(v, 0.06, 0.75, 0.1));
    return (float)score;
}

// =================================================================== classify
void classify_points(const std::vector<double>& xyz, const std::vector<float>& rgb, const Params& p,
                     std::vector<uint8_t>& ground, std::vector<double>& dz, const Progress& progress) {
    Grid2D grid;
    ImgD surf;
    if (p.method == METHOD_PMF) pmf_surface(xyz, p, grid, surf, progress);
    else csf_surface(xyz, p, grid, surf, progress);
    size_t n = xyz.size() / 3;
    ground.assign(n, 0);
    dz.assign(n, 0.0);
    ImgD slope;
    bool use_slope = p.max_slope_deg < 89.9;
    if (use_slope) {
        slope = ImgD(grid.ny, grid.nx, 0.0);
        const double c = grid.cell;
        for (int y = 0; y < grid.ny; ++y)
            for (int x = 0; x < grid.nx; ++x) {
                double gx = 0, gy = 0;
                if (grid.nx > 1) {
                    if (x == 0) gx = (surf(y, 1) - surf(y, 0)) / c;
                    else if (x == grid.nx - 1) gx = (surf(y, x) - surf(y, x - 1)) / c;
                    else gx = (surf(y, x + 1) - surf(y, x - 1)) / (2 * c);
                }
                if (grid.ny > 1) {
                    if (y == 0) gy = (surf(1, x) - surf(0, x)) / c;
                    else if (y == grid.ny - 1) gy = (surf(y, x) - surf(y - 1, x)) / c;
                    else gy = (surf(y + 1, x) - surf(y - 1, x)) / (2 * c);
                }
                slope(y, x) = std::atan(std::hypot(gx, gy)) * 180.0 / M_PI;
            }
    }
    parallel_for(n, [&](size_t b, size_t e) {
        for (size_t i = b; i < e; ++i) {
            double x = xyz[3 * i], y = xyz[3 * i + 1];
            double d = xyz[3 * i + 2] - grid.sample(surf, x, y);
            dz[i] = d;
            double tol = p.ground_tolerance;
            if (p.color_weight > 0) {
                float sc = ground_color_score(&rgb[3 * i], p.color_grass, p.color_earth, p.color_asphalt);
                tol *= std::pow(2.0, p.color_weight * (2.0 * sc - 1.0));
            }
            bool g = std::fabs(d) <= tol;
            if (g && use_slope) {
                int iy, ix;
                grid.index(x, y, iy, ix);
                g = slope(iy, ix) <= p.max_slope_deg;
            }
            ground[i] = g;
        }
    });
}

}  // namespace gsg
