// End-to-end checks of the core library on synthetic captures with known ground truth.
// Same checks as the Python tool's tests/test_pipeline.py.
// Usage: gsg_tests [workdir] [presets_dir]
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <sstream>
#include <set>
#include <string>

#include "gsg/delaunay.h"
#include "gsg/pipeline.h"
#include "synthetic.h"

using namespace gsg;

static std::vector<std::string> failures;

static void check(const std::string& name, bool ok, const std::string& detail = "") {
    std::printf("  [%s] %s %s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.c_str());
    if (!ok) failures.push_back(name);
}

static std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

using ToZup = std::function<void(const double*, double*)>;

static void delaunay_tests() {
    std::printf("\n== Delaunay\n");
    for (int mode = 0; mode < 2; ++mode) {
        std::mt19937 rng(7);
        std::uniform_real_distribution<double> U(0, 100);
        std::vector<double> c;
        if (mode == 0) for (int i = 0; i < 3000; ++i) { c.push_back(U(rng)); c.push_back(U(rng)); }
        else for (int y = 0; y < 40; ++y) for (int x = 0; x < 50; ++x) { c.push_back(x); c.push_back(y); }
        auto t = delaunay(c);
        size_t n = c.size() / 2, T = t.size() / 3;
        bool ccw = true;
        double area = 0;
        for (size_t i = 0; i < T; ++i) {
            const double *a = &c[2 * t[3 * i]], *b = &c[2 * t[3 * i + 1]], *d = &c[2 * t[3 * i + 2]];
            double cr = (b[0] - a[0]) * (d[1] - a[1]) - (b[1] - a[1]) * (d[0] - a[0]);
            ccw &= cr > 0;
            area += 0.5 * cr;
        }
        // empty circumcircle on a sample of triangles
        int bad = 0;
        for (size_t i = 0; i < T; i += std::max<size_t>(1, T / 300)) {
            const double *a = &c[2 * t[3 * i]], *b = &c[2 * t[3 * i + 1]], *d = &c[2 * t[3 * i + 2]];
            for (size_t j = 0; j < n; ++j) {
                double px = c[2 * j], py = c[2 * j + 1];
                double dx = a[0] - px, dy = a[1] - py, ex = b[0] - px, ey = b[1] - py, fx = d[0] - px, fy = d[1] - py;
                double ap = dx * dx + dy * dy, bp = ex * ex + ey * ey, cp = fx * fx + fy * fy;
                double det = dx * (ey * cp - bp * fy) - dy * (ex * cp - bp * fx) + ap * (ex * fy - ey * fx);
                if (det > 1e-6) ++bad;
            }
        }
        std::string tag = mode == 0 ? "random" : "grid";
        check("delaunay " + tag + " all CCW", ccw && T > 0, "(" + std::to_string(T) + " tris)");
        check("delaunay " + tag + " empty circumcircles", bad == 0, "(" + std::to_string(bad) + " violations)");
        if (mode == 1) check("delaunay grid covers hull", std::fabs(area - 49.0 * 39.0) < 1e-6, fmt("(area %.3f)", area));
        if (mode == 1) check("delaunay grid triangle count", T == 2 * 49 * 39, "(" + std::to_string(T) + ")");
    }
}

static void write_scene(const synth::Scene& s, const std::string& path) {
    std::vector<double> ls(s.size());
    for (size_t i = 0; i < s.size(); ++i) ls[i] = std::log(s.scale[i]);
    write_splat_ply(path, s.xyz, s.rgb, s.opacity, ls);
}

static void eval_run(const std::string& tag, const Params& p, const std::vector<unsigned char>& labels, const ToZup& to_zup,
                     Pipeline* keep = nullptr) {
    const char* methods[] = {"csf", "pmf"};
    std::printf("\n== %s: method=%s up=%s\n", tag.c_str(), methods[p.method], choices("up_axis")[p.up_axis].c_str());
    Pipeline local;
    Pipeline& pipe = keep ? *keep : local;
    auto t0 = std::chrono::steady_clock::now();
    const MeshResult& m = pipe.mesh(p);
    double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("  verts=%zu faces=%zu splines=%zu ground=%g/%g  (%.1fs:", m.num_verts(), m.num_faces(), m.exclusion.size(),
                m.stats.at("ground_points"), m.stats.at("points_after_clean"), dt);
    for (auto& kv : pipe.timings) std::printf(" %s %.2f", kv.first.c_str(), kv.second);
    std::printf(")\n");

    // classification quality: rerun without voxel/outlier so points map 1:1 to labels
    Params q = p;
    q.voxel_size = 0;
    q.outlier_filter = false;
    Pipeline qp;
    const Classified& cl = qp.classified(q);
    const SplatCloud& cloud = qp.load(q);
    std::vector<unsigned char> truth;
    for (size_t i = 0; i < cloud.size(); ++i) {
        if (cloud.opacity[i] < q.min_opacity) continue;
        if (cloud.scale[i] * q.ply_units_to_meters > q.max_splat_scale) continue;
        truth.push_back(labels[i]);
    }
    if (truth.size() != cl.size()) { check("label mapping", false, "size mismatch"); return; }
    double tp = 0, pp = 0, tt = 0;
    for (size_t i = 0; i < truth.size(); ++i) { tp += cl.ground[i] && truth[i]; pp += cl.ground[i]; tt += truth[i]; }
    double prec = tp / std::max(pp, 1.0), rec = tp / std::max(tt, 1.0);
    check("ground precision >= 0.98", prec >= 0.98, fmt("(%.4f)", prec));
    check("ground recall >= 0.95", rec >= 0.95, fmt("(%.4f)", rec));

    size_t V = m.num_verts();
    std::vector<double> v(3 * V), err(V);
    for (size_t i = 0; i < V; ++i) {
        to_zup(&m.verts[3 * i], &v[3 * i]);
        err[i] = v[3 * i + 2] - synth::terrain(v[3 * i], v[3 * i + 1]);
    }
    double se = 0, maxe = -1e9;
    size_t ne = 0, under = 0;
    double under_max = 0;
    double mnx = 1e9, mxx = -1e9, mny = 1e9, mxy = -1e9;
    const double* B = synth::BUILDING;
    for (size_t i = 0; i < V; ++i) {
        double x = v[3 * i], y = v[3 * i + 1];
        if (std::fabs(x - 25) > 0.6) { se += err[i] * err[i]; ++ne; }
        maxe = std::max(maxe, err[i]);
        if (x > B[0] + 1 && x < B[1] - 1 && y > B[2] + 1 && y < B[3] - 1) { ++under; under_max = std::max(under_max, std::fabs(err[i])); }
        mnx = std::min(mnx, x); mxx = std::max(mxx, x); mny = std::min(mny, y); mxy = std::max(mxy, y);
    }
    double rmse = std::sqrt(se / std::max<size_t>(ne, 1));
    check("mesh height RMSE < 5 cm", rmse < 0.05, fmt("(%.2f cm)", rmse * 100));
    check("hole under building filled", under > 0, "(" + std::to_string(under) + " verts)");
    if (under) check("filled area stays at ground level (< 15 cm)", under_max < 0.15, fmt("(max %.1f cm)", under_max * 100));
    check("mesh stays inside capture (<= 60.5 m)", mxx - mnx <= 60.5 && mxy - mny <= 60.5, fmt("(%.2f", mxx - mnx) + fmt(" x %.2f)", mxy - mny));
    check("no roof (z < terrain + 0.5)", maxe < 0.5, fmt("(max %.2f m)", maxe));
    size_t up = 0;
    for (size_t f = 0; f < m.num_faces(); ++f) {
        const double *a = &v[3 * m.faces[3 * f]], *b = &v[3 * m.faces[3 * f + 1]], *c = &v[3 * m.faces[3 * f + 2]];
        double nz = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        up += nz > 0;
    }
    double upf = (double)up / std::max<size_t>(m.num_faces(), 1);
    check("all faces point up", upf > 0.999, fmt("(%.4f)", upf));
    size_t nfaces = m.is_quad() ? m.num_quads() : m.num_faces();
    if (p.target_faces)
        check("face count near target", nfaces >= 0.6 * p.target_faces && nfaces <= 1.3 * p.target_faces,
              "(" + std::to_string(nfaces) + (m.is_quad() ? " quads)" : " tris)"));
    if (p.quads) {
        // every quad is split into exactly 2 triangles that share the quad diagonal as edge 2
        bool ok = m.is_quad() && m.num_faces() == 2 * m.num_quads();
        for (size_t q = 0; ok && q < m.num_quads(); ++q) {
            const int* t1 = &m.faces[6 * q];
            const int* t2 = t1 + 3;
            const int* Q = &m.quads[4 * q];
            std::set<int> qs(Q, Q + 4), ts(t1, t1 + 3);
            ts.insert(t2, t2 + 3);
            ok = qs == ts && qs.size() == 4 && ((t1[2] == t2[0] && t1[0] == t2[2]));
        }
        check("all faces are quads (diagonal hidden as edge 2)", ok, "(" + std::to_string(m.num_quads()) + " quads)");
    }
    std::vector<std::array<double, 2>> objs = {{(B[0] + B[1]) / 2, (B[2] + B[3]) / 2}};
    for (auto& t : synth::TREES) objs.push_back({t[0], t[1]});
    for (auto& c : synth::CARS) objs.push_back({c[0], c[1]});
    std::vector<std::array<double, 2>> cents;
    for (auto& s : m.exclusion) {
        double cx = 0, cy = 0;
        size_t n = s.size() / 3;
        for (size_t i = 0; i < n; ++i) { double z[3]; to_zup(&s[3 * i], z); cx += z[0]; cy += z[1]; }
        cents.push_back({cx / n, cy / n});
    }
    int found = 0;
    for (auto& o : objs) {
        bool f = false;
        for (auto& c : cents) f |= std::hypot(c[0] - o[0], c[1] - o[1]) < 2.0;
        found += f;
    }
    check("exclusion outline per object", found == (int)objs.size(),
          "(" + std::to_string(found) + "/" + std::to_string(objs.size()) + " objects, " + std::to_string(cents.size()) + " splines)");
}

int main(int argc, char** argv) {
    std::string wd = argc > 1 ? argv[1] : "gsg_test";
    std::string presets = argc > 2 ? argv[2] : "";
    std::filesystem::create_directories(wd);

    delaunay_tests();

    std::printf("\nGenerating synthetic captures...\n");
    synth::Scene s = synth::make();
    std::string zup = wd + "/zup_m.ply", raw = wd + "/raw_negY_cm.ply";
    write_scene(s, zup);
    synth::Scene r = s;
    synth::to_raw(r);
    write_scene(r, raw);
    std::printf("  %zu splats\n", s.size());

    ToZup ident = [](const double* a, double* b) { b[0] = a[0]; b[1] = a[1]; b[2] = a[2]; };
    ToZup from_raw = [](const double* a, double* b) { b[0] = a[0] / 100; b[1] = a[2] / 100; b[2] = -a[1] / 100; };

    Params p;
    p.ply_path = zup;
    Pipeline pipe;
    eval_run("Z-up meters, CSF, defaults", p, s.label, ident, &pipe);

    // cache: changing a mesh-only param must not re-run classification
    Params p2 = p;
    p2.target_faces = 50000;
    auto t = std::chrono::steady_clock::now();
    const MeshResult& m2 = pipe.mesh(p2);
    double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
    std::string ran;
    for (auto& kv : pipe.timings) ran += kv.first + " ";
    check("cache: mesh-only change re-runs only mesh", pipe.timings.size() == 1 && pipe.timings.count("mesh"), "(" + ran + fmt("%.2fs)", dt));
    size_t n2 = m2.is_quad() ? m2.num_quads() : m2.num_faces();
    check("decimation hits target", n2 >= 30000 && n2 <= 65000, "(" + std::to_string(n2) + ")");

    Params pm = p; pm.method = METHOD_PMF;
    eval_run("Z-up meters, PMF", pm, s.label, ident);
    Params pr; pr.ply_path = raw; pr.ply_units_to_meters = 0.01; pr.up_axis = UP_NEG_Y;
    eval_run("raw -Y up, cm, explicit axis", pr, s.label, from_raw);
    Params pa = pr; pa.up_axis = UP_AUTO;
    eval_run("raw -Y up, cm, auto axis", pa, s.label, from_raw);
    Params pg = p; pg.target_faces = 0; pg.color_weight = 0.5; pg.cell_size = 0.25;
    eval_run("full-res quad grid + color hint", pg, s.label, ident);
    {   // far floaters / float-max garbage must not collapse the voxel grid
        synth::Scene f = s;
        const double far[4][3] = {{3e38, 1, 1}, {-3e38, -2e37, 5}, {1e7, 1e7, 1e7}, {0, 0, -2e6}};
        for (auto& q : far) {
            f.xyz.insert(f.xyz.end(), q, q + 3);
            f.rgb.insert(f.rgb.end(), {0.5, 0.5, 0.5});
            f.opacity.push_back(0.9);
            f.scale.push_back(0.01);
            f.label.push_back(0);
        }
        std::string fp = wd + "/floaters.ply";
        write_scene(f, fp);
        Params pf = p; pf.ply_path = fp;
        Pipeline pp;
        const MeshResult& mf = pp.mesh(pf);
        double kept = mf.stats.at("points_after_clean"), rd = mf.stats.at("splats_read");
        std::printf("\n[far floaters] read %.0f, range %.0f, voxel %.0f, clean %.0f\n", rd, mf.stats.at("after_range"),
                    mf.stats.at("after_voxel"), kept);
        check("far floaters don't collapse the cloud", kept > 0.2 * s.size() && mf.num_faces() > 1000,
              "(" + std::to_string((size_t)kept) + " points, " + std::to_string(mf.num_faces()) + " faces)");
    }
    {   // a file whose scales aren't log-encoded must not lose the whole capture to the size filter
        synth::Scene f = s;
        for (auto& v : f.scale) v = std::exp(1.5);  // written as log -> 1.5, read back as exp(1.5) = 4.5 m
        std::string fp = wd + "/bigscale.ply";
        write_scene(f, fp);
        Params pf = p; pf.ply_path = fp;
        Pipeline pp;
        const MeshResult& mf = pp.mesh(pf);
        check("size filter relaxes instead of dropping everything",
              mf.stats.at("filter_relaxed") >= 1 && mf.stats.at("points_after_clean") > 0.2 * s.size() && mf.num_faces() > 1000,
              "(" + std::to_string((size_t)mf.stats.at("points_after_clean")) + " points)");
    }
    {   // units off by 100x (meters file read as cm): the voxel grid must not collapse the cloud
        Params pu = p; pu.ply_units_to_meters = 0.01;
        Pipeline pp;
        const CleanCloud& cc = pp.cleaned(pu);
        check("wrong units don't collapse the voxel grid", cc.size() > 10000, "(" + std::to_string(cc.size()) + " points)");
    }
    Params pt = p; pt.quads = false;
    eval_run("triangles (adaptive Delaunay)", pt, s.label, ident);
    Params pt0 = pt; pt0.target_faces = 0; pt0.cell_size = 0.25;
    eval_run("triangles (full-res grid)", pt0, s.label, ident);

    std::printf("\n== Presets and JSON\n");
    for (auto& pre : builtin_presets()) {
        try { Params q = p; q.apply_json(pre.json); check(std::string("builtin preset ") + pre.name + " loads", true); }
        catch (std::exception& e) { check(std::string("builtin preset ") + pre.name + " loads", false, e.what()); }
    }
    if (!presets.empty()) {
        for (auto& f : std::filesystem::directory_iterator(presets)) {
            std::ifstream in(f.path());
            std::stringstream ss;
            ss << in.rdbuf();
            try { Params q = p; q.apply_json(ss.str()); check("preset file " + f.path().filename().string() + " loads", true); }
            catch (std::exception& e) { check("preset file " + f.path().filename().string() + " loads", false, e.what()); }
        }
    }
    {
        Params a = p; a.up_axis = UP_NEG_Y; a.cell_size = 0.37; a.color_grass = false;
        Params b; b.apply_json(a.to_json(true));
        check("JSON round trip", b.to_json(true) == a.to_json(true));
        bool threw = false;
        try { Params c; c.apply_json("{\"cell_size\": 99}"); } catch (std::exception&) { threw = true; }
        check("JSON rejects out-of-range values", threw);
    }

    if (failures.empty()) std::printf("\nALL CHECKS PASSED\n");
    else {
        std::printf("\nFAILED:");
        for (auto& f : failures) std::printf(" %s;", f.c_str());
        std::printf("\n");
    }
    return failures.empty() ? 0 : 1;
}
