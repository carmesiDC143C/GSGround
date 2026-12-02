#include "gsg/pipeline.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <functional>
#include <numeric>
#include <random>
#include <stdexcept>

namespace gsg {

size_t Classified::ground_count() const {
    size_t n = 0;
    for (auto g : ground) n += g;
    return n;
}

static std::string hash_text(const std::string& s) {
    // FNV-1a 64, hex. Keys only need to differ when inputs differ.
    uint64_t h = 1469598103934665603ULL;
    for (unsigned char c : s) { h ^= c; h *= 1099511628211ULL; }
    char b[32];
    std::snprintf(b, sizeof b, "%016llx", (unsigned long long)h);
    return std::string(b) + ":" + std::to_string(s.size());
}

std::array<std::string, 5> Pipeline::keys(const Params& p) const {
    std::array<std::string, 5> k;
    k[0] = hash_text("load|" + file_stamp(p.ply_path));
    k[1] = hash_text(k[0] + "|clean|" + p.stage_text("clean") + "u=" + std::to_string(p.ply_units_to_meters));
    k[2] = hash_text(k[1] + "|classify|" + p.stage_text("classify") + "seed=" + std::to_string(p.seed));
    k[3] = hash_text(k[2] + "|surface|" + p.stage_text("surface"));
    k[4] = hash_text(k[3] + "|mesh|" + p.stage_text("mesh"));
    return k;
}

bool Pipeline::cached(const Params& p, int stage) const {
    auto k = keys(p);
    const void* ptr[5] = {load_.get(), clean_.get(), cls_.get(), srf_.get(), mesh_.get()};
    return ptr[stage] && k_[stage] == k[stage];
}

void Pipeline::clear() {
    load_.reset(); clean_.reset(); cls_.reset(); srf_.reset(); mesh_.reset();
    for (auto& k : k_) k.clear();
}

void Pipeline::release_raw() { load_.reset(); k_[0].clear(); }

Progress Pipeline::sub(const char* stage, double lo, double hi) {
    Progress outer = progress;
    std::string tag = std::string("[") + stage + "] ";
    return [outer, tag, lo, hi](double f, const std::string& m) -> bool {
        if (!outer) return true;
        return outer(lo + (hi - lo) * std::min(1.0, std::max(0.0, f)), tag + m);
    };
}

template <class F>
static double timed(F&& f) {
    auto t = std::chrono::steady_clock::now();
    f();
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
}

const SplatCloud& Pipeline::load(const Params& p) {
    auto k = keys(p);
    if (load_ && k_[0] == k[0]) return *load_;
    if (!file_exists(p.ply_path)) throw std::runtime_error("PLY not found: " + p.ply_path);
    auto pr = sub("load", 0.0, 0.15);
    timings["load"] = timed([&] { load_ = std::make_unique<SplatCloud>(read_splat_ply(p.ply_path, pr)); });
    k_[0] = k[0];
    log.push_back("load: " + std::to_string(load_->size()) + " splats");
    return *load_;
}

const CleanCloud& Pipeline::cleaned(const Params& p) {
    auto k = keys(p);
    if (clean_ && k_[1] == k[1]) return *clean_;
    const SplatCloud& c = load(p);
    auto pr = sub("clean", 0.15, 0.35);
    timings["clean"] = timed([&] { clean_ = std::make_unique<CleanCloud>(clean(c, p, pr)); });
    k_[1] = k[1];
    return *clean_;
}

const Classified& Pipeline::classified(const Params& p) {
    auto k = keys(p);
    if (cls_ && k_[2] == k[2]) return *cls_;
    const CleanCloud& c = cleaned(p);
    auto pr = sub("classify", 0.35, 0.7);
    timings["classify"] = timed([&] {
        auto out = std::make_unique<Classified>();
        out->R = up_rotation(c.xyz, p);
        const Mat3& R = out->R;
        size_t n = c.size();
        out->xyz.resize(3 * n);
        parallel_for(n, [&](size_t b, size_t e) {
            for (size_t i = b; i < e; ++i) {
                const double* x = &c.xyz[3 * i];
                for (int r = 0; r < 3; ++r) out->xyz[3 * i + r] = R[3 * r] * x[0] + R[3 * r + 1] * x[1] + R[3 * r + 2] * x[2];
            }
        });
        out->rgb = c.rgb;
        classify_points(out->xyz, out->rgb, p, out->ground, out->dz, pr);
        pr(1.0, std::to_string(out->ground_count()) + " ground / " + std::to_string(n) + " points");
        cls_ = std::move(out);
    });
    k_[2] = k[2];
    return *cls_;
}

const Heightfield& Pipeline::surface(const Params& p) {
    auto k = keys(p);
    if (srf_ && k_[3] == k[3]) return *srf_;
    const Classified& c = classified(p);
    auto pr = sub("surface", 0.7, 0.85);
    timings["surface"] = timed([&] {
        std::vector<double> gx;
        std::vector<float> gc;
        size_t ng = c.ground_count();
        gx.reserve(3 * ng);
        gc.reserve(3 * ng);
        for (size_t i = 0; i < c.size(); ++i)
            if (c.ground[i])
                for (int k2 = 0; k2 < 3; ++k2) { gx.push_back(c.xyz[3 * i + k2]); gc.push_back(c.rgb[3 * i + k2]); }
        srf_ = std::make_unique<Heightfield>(build_heightfield(gx, gc, p, pr));
    });
    k_[3] = k[3];
    return *srf_;
}

const MeshResult& Pipeline::mesh(const Params& p) {
    p.validate();
    timings.clear();
    auto k = keys(p);
    if (mesh_ && k_[4] == k[4]) return *mesh_;
    const Heightfield& hf = surface(p);
    const Classified& c = classified(p);
    auto pr = sub("mesh", 0.85, 1.0);
    timings["mesh"] = timed([&] {
        auto m = std::make_unique<MeshResult>(build_mesh(hf, p, c.R, p.ply_units_to_meters));
        pr(0.7, std::to_string(m->num_faces()) + " faces");
        if (p.make_exclusion) {
            std::vector<double> nx, ndz;
            for (size_t i = 0; i < c.size(); ++i) {
                if (c.ground[i]) continue;
                const double* x = &c.xyz[3 * i];
                nx.insert(nx.end(), x, x + 3);
                // height above the final ground surface, not the cloth
                ndz.push_back(x[2] - hf.grid.sample(hf.h, x[0], x[1]));
            }
            m->exclusion = build_exclusion(hf, nx, ndz, p, c.R, p.ply_units_to_meters);
        }
        m->stats["exclusion_splines"] = (double)m->exclusion.size();
        m->stats["ground_points"] = (double)c.ground_count();
        m->stats["points_after_clean"] = (double)c.size();
        const CleanCloud& cc = cleaned(p);
        m->stats["splats_read"] = (double)cc.n_read;
        m->stats["after_opacity"] = (double)cc.n_opacity;
        m->stats["after_range"] = (double)cc.n_range;
        m->stats["after_voxel"] = (double)cc.n_voxel;
        m->stats["after_outliers"] = (double)cc.n_outlier;
        m->stats["filter_relaxed"] = (double)cc.relaxed;
        pr(1.0, "Done");
        mesh_ = std::move(m);
    });
    k_[4] = k[4];
    return *mesh_;
}

PreviewPoints Pipeline::preview(const Params& p, size_t max_points, unsigned seed) {
    const Classified& c = classified(p);
    size_t n = c.size();
    std::vector<size_t> idx(n);
    std::iota(idx.begin(), idx.end(), (size_t)0);
    if (n > max_points) {
        std::mt19937_64 rng(seed);
        for (size_t i = 0; i < max_points; ++i) {
            std::uniform_int_distribution<size_t> d(i, n - 1);
            std::swap(idx[i], idx[d(rng)]);
        }
        idx.resize(max_points);
        std::sort(idx.begin(), idx.end());
    }
    PreviewPoints out;
    out.xyz.resize(3 * idx.size());
    out.ground.resize(idx.size());
    out.rgb.resize(3 * idx.size());
    const Mat3& R = c.R;
    const double u = p.ply_units_to_meters;
    for (size_t j = 0; j < idx.size(); ++j) {
        const double* a = &c.xyz[3 * idx[j]];
        for (int k = 0; k < 3; ++k) {
            out.xyz[3 * j + k] = (R[k] * a[0] + R[3 + k] * a[1] + R[6 + k] * a[2]) / u;
            out.rgb[3 * j + k] = c.rgb[3 * idx[j] + k];
        }
        out.ground[j] = c.ground[idx[j]];
    }
    return out;
}

}  // namespace gsg
