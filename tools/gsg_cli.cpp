// Command-line front end to the core: splat PLY -> ground mesh OBJ. Handy for testing a
// capture outside 3ds Max and for comparing settings.
//
//   gsg_cli input.ply output.obj [--scene "Flat urban"|"Natural terrain"|"Indoor floor"]
//           [--params settings.json] [--up +Z|-Z|+Y|-Y|+X|-X|auto] [--units 0.01] [--faces 200000]
//
// The OBJ has per-vertex colours (v x y z r g b), planar UVs, and the exclusion outlines as
// separate polyline objects. Coordinates are in PLY units and the PLY frame.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

#include "gsg/pipeline.h"

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s input.ply output.obj [--scene NAME] [--params file.json] [--up AXIS] [--units M] [--faces N]\n", argv[0]);
        return 2;
    }
    gsg::Params p;
    p.ply_path = argv[1];
    std::string out = argv[2];
    try {
        for (int i = 3; i + 1 < argc; i += 2) {
            std::string k = argv[i], v = argv[i + 1];
            if (k == "--scene") {
                bool found = false;
                for (auto& pr : gsg::builtin_presets())
                    if (v == pr.name) { p.apply_json(pr.json); found = true; }
                if (!found) throw std::invalid_argument("unknown scene type: " + v);
            } else if (k == "--params") {
                std::ifstream f(v);
                std::stringstream ss;
                ss << f.rdbuf();
                p.apply_json(ss.str());
            } else if (k == "--up") {
                p.apply_json("{\"up_axis\": \"" + v + "\"}");
            } else if (k == "--units") {
                p.ply_units_to_meters = std::stod(v);
            } else if (k == "--faces") {
                p.target_faces = std::stoi(v);
            } else {
                throw std::invalid_argument("unknown option " + k);
            }
        }
        gsg::Pipeline pipe;
        pipe.progress = [](double f, const std::string& m) {
            std::fprintf(stderr, "\r%3d%% %-70.70s", (int)(f * 100), m.c_str());
            return true;
        };
        auto t = std::chrono::steady_clock::now();
        const gsg::MeshResult& m = pipe.mesh(p);
        double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
        std::fprintf(stderr, "\n");
        std::ofstream f(out);
        f << "# GS Ground core output\no GS_Ground\n";
        for (size_t i = 0; i < m.num_verts(); ++i)
            f << "v " << m.verts[3 * i] << ' ' << m.verts[3 * i + 1] << ' ' << m.verts[3 * i + 2] << ' ' << m.color[3 * i]
              << ' ' << m.color[3 * i + 1] << ' ' << m.color[3 * i + 2] << '\n';
        for (size_t i = 0; i < m.num_verts(); ++i) f << "vt " << m.uv[2 * i] << ' ' << m.uv[2 * i + 1] << '\n';
        if (m.is_quad()) {
            for (size_t i = 0; i < m.num_quads(); ++i) {
                f << 'f';
                for (int k = 0; k < 4; ++k) { int a = m.quads[4 * i + k] + 1; f << ' ' << a << '/' << a; }
                f << '\n';
            }
        } else {
            for (size_t i = 0; i < m.num_faces(); ++i) {
                int a = m.faces[3 * i] + 1, b = m.faces[3 * i + 1] + 1, c = m.faces[3 * i + 2] + 1;
                f << "f " << a << '/' << a << ' ' << b << '/' << b << ' ' << c << '/' << c << '\n';
            }
        }
        size_t base = m.num_verts();
        for (size_t s = 0; s < m.exclusion.size(); ++s) {
            const auto& loop = m.exclusion[s];
            size_t n = loop.size() / 3;
            f << "o GS_Ground_Exclusion_" << s << '\n';
            for (size_t i = 0; i < n; ++i) f << "v " << loop[3 * i] << ' ' << loop[3 * i + 1] << ' ' << loop[3 * i + 2] << '\n';
            f << 'l';
            for (size_t i = 0; i <= n; ++i) f << ' ' << base + 1 + (i % n);
            f << '\n';
            base += n;
        }
        std::printf(m.is_quad() ? "%zu triangles in quads," : "%zu faces, %zu vertices, %zu exclusion outlines, %.0f of %.0f points ground (%.1f s) -> %s\n",
                    m.num_faces(), m.num_verts(), m.exclusion.size(), m.stats.at("ground_points"),
                    m.stats.at("points_after_clean"), dt, out.c_str());
    } catch (const std::exception& e) {
        std::fprintf(stderr, "\nerror: %s\n", e.what());
        return 1;
    }
    return 0;
}
