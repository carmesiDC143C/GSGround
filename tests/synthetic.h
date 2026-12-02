// Synthetic Gaussian-splat capture with known ground truth (port of the Python tests).
// Scene (meters, Z up): 60x60 m sloped terrain with a hill and a 0.5 m terrace step,
// asphalt road strip, a 10x10x6 m building (no ground visible under it), 6 trees
// (trunk + canopy), 3 cars, floaters (low opacity) and sky blobs (huge scale), noise.
#pragma once

#include <cmath>
#include <random>
#include <vector>

namespace synth {

static const double BUILDING[4] = {5.0, 15.0, 5.0, 15.0};
static const double TREES[6][2] = {{-15, -10}, {-20, 12}, {-5, 20}, {18, -18}, {22, 5}, {-22, -22}};
static const double CARS[3][2] = {{-8, -2}, {0, -15}, {12, 22}};

inline double terrain(double x, double y) {
    double z = 0.05 * x + 0.02 * y + 2.0 * std::exp(-((x + 12) * (x + 12) + (y - 15) * (y - 15)) / 60.0);
    return z + (x > 25 ? 0.5 : 0.0);
}

struct Scene {
    std::vector<double> xyz, rgb, opacity, scale;
    std::vector<unsigned char> label;  // 1 = ground
    size_t size() const { return opacity.size(); }
    void add(double x, double y, double z, double r, double g, double b, bool ground, double op = 0.9, double sc = 0.03) {
        xyz.insert(xyz.end(), {x, y, z});
        rgb.insert(rgb.end(), {std::min(1.0, std::max(0.0, r)), std::min(1.0, std::max(0.0, g)), std::min(1.0, std::max(0.0, b))});
        label.push_back(ground);
        opacity.push_back(op);
        scale.push_back(sc);
    }
};

inline Scene make(int n_ground = 600000, unsigned seed = 0) {
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> U(0, 1);
    std::normal_distribution<double> N(0, 1);
    auto uni = [&](double a, double b) { return a + (b - a) * U(rng); };
    Scene s;
    for (int i = 0; i < n_ground; ++i) {
        double x = uni(-30, 30), y = uni(-30, 30);
        if (x > BUILDING[0] && x < BUILDING[1] && y > BUILDING[2] && y < BUILDING[3]) continue;
        double z = terrain(x, y) + 0.01 * N(rng);
        bool road = std::fabs(y + 5) < 3;
        double r = road ? 0.3 : 0.3, g = road ? 0.3 : 0.55, b = road ? 0.32 : 0.2;
        s.add(x, y, z, r + 0.04 * N(rng), g + 0.04 * N(rng), b + 0.04 * N(rng), true);
    }
    double bx0 = BUILDING[0], bx1 = BUILDING[1], by0 = BUILDING[2], by1 = BUILDING[3];
    double base = terrain(bx1, by1);
    for (int i = 0; i < 60000; ++i) {
        double t = U(rng), h = uni(0, 6);
        int side = (int)(U(rng) * 4) % 4;
        double wx = side < 2 ? bx0 + t * 10 : (side == 2 ? bx0 : bx1);
        double wy = side == 0 ? by0 : side == 1 ? by1 : by0 + t * 10;
        s.add(wx, wy, terrain(wx, wy) + h, 0.8, 0.78, 0.75, false);
    }
    for (int i = 0; i < 30000; ++i) s.add(uni(bx0, bx1), uni(by0, by1), base + 6, 0.5, 0.2, 0.15, false);
    for (auto& t : TREES) {
        double g = terrain(t[0], t[1]);
        for (int i = 0; i < 3000; ++i) {
            double a = uni(0, 2 * M_PI), hh = uni(0, 3);
            s.add(t[0] + 0.2 * std::cos(a), t[1] + 0.2 * std::sin(a), g + hh, 0.35, 0.22, 0.1, false);
        }
        for (int i = 0; i < 15000; ++i) {
            double v[3] = {N(rng), N(rng), N(rng)};
            double ln = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            double r = 2.5 * uni(0.7, 1.0) / ln;
            s.add(t[0] + v[0] * r, t[1] + v[1] * r, g + 5 + v[2] * r, 0.2, 0.5, 0.15, false);
        }
    }
    for (auto& c : CARS) {
        double g = terrain(c[0], c[1]);
        for (int i = 0; i < 8000; ++i)
            s.add(uni(c[0] - 2.2, c[0] + 2.2), uni(c[1] - 0.9, c[1] + 0.9), g + uni(0.3, 1.5), 0.6, 0.1, 0.1, false);
    }
    for (int i = 0; i < 20000; ++i)
        s.add(uni(-30, 30), uni(-30, 30), uni(1, 15), U(rng), U(rng), U(rng), false, 0.03);
    for (int i = 0; i < 5000; ++i) s.add(uni(-60, 60), uni(-60, 60), uni(20, 40), 0.6, 0.7, 0.9, false, 0.9, 3.0);
    return s;
}

// Z-up meters -> raw 3DGS-style -Y up, centimeters.
inline void to_raw(Scene& s, double units = 100.0) {
    for (size_t i = 0; i < s.size(); ++i) {
        double x = s.xyz[3 * i], y = s.xyz[3 * i + 1], z = s.xyz[3 * i + 2];
        s.xyz[3 * i] = x * units;
        s.xyz[3 * i + 1] = -z * units;
        s.xyz[3 * i + 2] = y * units;
        s.scale[i] *= units;
    }
}

}  // namespace synth
