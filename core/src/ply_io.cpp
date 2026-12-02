#include "gsg/ply_io.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace gsg {

namespace {

const double SH_C0 = 0.28209479177387814;

enum PType { T_I8, T_U8, T_I16, T_U16, T_I32, T_U32, T_F32, T_F64 };

int type_size(PType t) {
    switch (t) {
        case T_I8: case T_U8: return 1;
        case T_I16: case T_U16: return 2;
        case T_I32: case T_U32: case T_F32: return 4;
        default: return 8;
    }
}

PType parse_type(const std::string& s) {
    static const std::map<std::string, PType> m = {
        {"char", T_I8}, {"int8", T_I8}, {"uchar", T_U8}, {"uint8", T_U8},
        {"short", T_I16}, {"int16", T_I16}, {"ushort", T_U16}, {"uint16", T_U16},
        {"int", T_I32}, {"int32", T_I32}, {"uint", T_U32}, {"uint32", T_U32},
        {"float", T_F32}, {"float32", T_F32}, {"double", T_F64}, {"float64", T_F64}};
    auto it = m.find(s);
    if (it == m.end()) throw std::runtime_error("PLY: unknown property type '" + s + "'");
    return it->second;
}

double decode(const unsigned char* p, PType t, bool swap) {
    unsigned char b[8];
    int n = type_size(t);
    if (swap) { for (int i = 0; i < n; ++i) b[i] = p[n - 1 - i]; }
    else std::memcpy(b, p, n);
    switch (t) {
        case T_I8: { int8_t v; std::memcpy(&v, b, 1); return v; }
        case T_U8: return b[0];
        case T_I16: { int16_t v; std::memcpy(&v, b, 2); return v; }
        case T_U16: { uint16_t v; std::memcpy(&v, b, 2); return v; }
        case T_I32: { int32_t v; std::memcpy(&v, b, 4); return v; }
        case T_U32: { uint32_t v; std::memcpy(&v, b, 4); return v; }
        case T_F32: { float v; std::memcpy(&v, b, 4); return v; }
        default: { double v; std::memcpy(&v, b, 8); return v; }
    }
}

bool host_little() { uint16_t x = 1; unsigned char c; std::memcpy(&c, &x, 1); return c == 1; }

fs::path upath(const std::string& utf8) {
#if defined(__cpp_char8_t)
    return fs::path(std::u8string(utf8.begin(), utf8.end()));
#else
    return fs::u8path(utf8);
#endif
}

struct Prop { std::string name; PType type; int offset; };

}  // namespace

bool file_exists(const std::string& path) {
    std::error_code ec;
    return !path.empty() && fs::is_regular_file(upath(path), ec);
}

std::string file_stamp(const std::string& path) {
    std::error_code ec;
    fs::path p = upath(path);
    if (path.empty() || !fs::is_regular_file(p, ec)) return "";
    auto sz = fs::file_size(p, ec);
    auto t = fs::last_write_time(p, ec).time_since_epoch().count();
    std::ostringstream o;
    o << fs::absolute(p, ec).u8string().c_str() << '|' << sz << '|' << (long long)t;
    return o.str();
}

SplatCloud read_splat_ply(const std::string& path, const Progress& progress) {
    std::ifstream f(upath(path), std::ios::binary);
    if (!f) throw std::runtime_error("Cannot open PLY: " + path);
    std::string line;
    std::getline(f, line);
    if (line.rfind("ply", 0) != 0) throw std::runtime_error(path + " is not a PLY file");
    std::string fmt;
    size_t count = 0;
    bool in_vertex = false, seen_vertex = false;
    std::vector<Prop> props;
    int stride = 0;
    for (;;) {
        if (!std::getline(f, line)) throw std::runtime_error("PLY header has no end_header");
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::istringstream ls(line);
        std::string tok;
        ls >> tok;
        if (tok == "format") ls >> fmt;
        else if (tok == "element") {
            std::string name;
            size_t n = 0;
            ls >> name >> n;
            in_vertex = name == "vertex";
            if (in_vertex) {
                if (seen_vertex) throw std::runtime_error("PLY: multiple vertex elements");
                seen_vertex = true;
                count = n;
            } else if (!seen_vertex) {
                throw std::runtime_error("PLY: the vertex element must come first");
            }
        } else if (tok == "property" && in_vertex) {
            std::string type, name;
            ls >> type;
            if (type == "list") throw std::runtime_error("PLY: list properties on vertices are not supported");
            ls >> name;
            PType t = parse_type(type);
            props.push_back({name, t, stride});
            stride += type_size(t);
        } else if (tok == "end_header") {
            break;
        }
    }
    auto find = [&](const char* n) -> int {
        for (size_t i = 0; i < props.size(); ++i) if (props[i].name == n) return (int)i;
        return -1;
    };
    const char* wanted_names[] = {"x", "y", "z", "opacity", "scale_0", "scale_1", "scale_2",
                                  "f_dc_0", "f_dc_1", "f_dc_2", "red", "green", "blue", "alpha"};
    enum { X, Y, Z, OP, S0, S1, S2, D0, D1, D2, R, G, B, A, NW };
    int idx[NW];
    for (int i = 0; i < NW; ++i) idx[i] = find(wanted_names[i]);
    if (idx[X] < 0 || idx[Y] < 0 || idx[Z] < 0) throw std::runtime_error("PLY vertex element has no x/y/z");

    // raw values per wanted column
    std::vector<std::vector<float>> col(NW);
    for (int i = 0; i < NW; ++i) if (idx[i] >= 0) col[i].resize(count);

    if (fmt == "ascii") {
        std::vector<double> row(props.size());
        for (size_t r = 0; r < count; ++r) {
            for (size_t c = 0; c < props.size(); ++c)
                if (!(f >> row[c])) throw std::runtime_error("PLY: truncated ascii data");
            for (int i = 0; i < NW; ++i) if (idx[i] >= 0) col[i][r] = (float)row[idx[i]];
            if (progress && (r & 0xFFFFF) == 0 && !progress((double)r / std::max<size_t>(count, 1), "Reading PLY"))
                throw Cancelled();
        }
    } else {
        bool little = fmt == "binary_little_endian";
        if (!little && fmt != "binary_big_endian") throw std::runtime_error("PLY: unknown format '" + fmt + "'");
        bool swap = little != host_little();
        const size_t chunk = 1 << 18;
        std::vector<unsigned char> buf(chunk * (size_t)stride);
        for (size_t s = 0; s < count; s += chunk) {
            size_t n = std::min(chunk, count - s);
            f.read((char*)buf.data(), (std::streamsize)(n * stride));
            if ((size_t)f.gcount() != n * stride) throw std::runtime_error("PLY truncated");
            for (int i = 0; i < NW; ++i) {
                if (idx[i] < 0) continue;
                const Prop& p = props[idx[i]];
                float* out = col[i].data() + s;
                const unsigned char* src = buf.data() + p.offset;
                if (p.type == T_F32 && !swap) {
                    for (size_t r = 0; r < n; ++r) std::memcpy(out + r, src + r * stride, 4);
                } else {
                    for (size_t r = 0; r < n; ++r) out[r] = (float)decode(src + r * stride, p.type, swap);
                }
            }
            if (progress && !progress((double)(s + n) / std::max<size_t>(count, 1), "Reading PLY")) throw Cancelled();
        }
    }

    SplatCloud c;
    c.is_splat = idx[OP] >= 0 && idx[S0] >= 0;
    c.xyz.resize(3 * count);
    c.opacity.resize(count);
    c.scale.assign(count, 0.f);
    c.rgb.resize(3 * count);
    float amax = 0;
    if (idx[OP] < 0 && idx[A] >= 0) for (float a : col[A]) amax = std::max(amax, a);
    float cmax = 0;
    if (idx[D0] < 0 && idx[R] >= 0)
        for (int k : {R, G, B}) for (float v : col[k]) cmax = std::max(cmax, v);
    size_t m = 0;
    for (size_t r = 0; r < count; ++r) {
        float x = col[X][r], y = col[Y][r], z = col[Z][r];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
        c.xyz[3 * m] = x; c.xyz[3 * m + 1] = y; c.xyz[3 * m + 2] = z;
        if (idx[OP] >= 0) c.opacity[m] = (float)(1.0 / (1.0 + std::exp(-(double)col[OP][r])));
        else if (idx[A] >= 0) c.opacity[m] = amax > 1.f ? col[A][r] / 255.f : col[A][r];
        else c.opacity[m] = 1.f;
        if (idx[S0] >= 0) {
            float s = col[S0][r];
            if (idx[S1] >= 0) s = std::max(s, col[S1][r]);
            if (idx[S2] >= 0) s = std::max(s, col[S2][r]);
            c.scale[m] = std::exp(s);
        }
        for (int k = 0; k < 3; ++k) {
            double v = 0.5;
            if (idx[D0] >= 0 && idx[D0 + k] >= 0) v = col[D0 + k][r] * SH_C0 + 0.5;
            else if (idx[R + k] >= 0) v = cmax > 1.f ? col[R + k][r] / 255.0 : col[R + k][r];
            c.rgb[3 * m + k] = (float)std::min(1.0, std::max(0.0, v));
        }
        ++m;
    }
    c.xyz.resize(3 * m); c.opacity.resize(m); c.scale.resize(m); c.rgb.resize(3 * m);
    return c;
}

void write_splat_ply(const std::string& path, const std::vector<double>& xyz, const std::vector<double>& rgb,
                     const std::vector<double>& opacity, const std::vector<double>& log_scale) {
    size_t n = opacity.size();
    std::vector<std::string> fields = {"x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2"};
    for (int i = 0; i < 45; ++i) fields.push_back("f_rest_" + std::to_string(i));
    for (const char* s : {"opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"}) fields.push_back(s);
    std::ofstream f(upath(path), std::ios::binary);
    if (!f) throw std::runtime_error("Cannot write " + path);
    f << "ply\nformat binary_little_endian 1.0\nelement vertex " << n << "\n";
    for (auto& s : fields) f << "property float " << s << "\n";
    f << "end_header\n";
    std::vector<float> row(fields.size());
    bool swap = !host_little();
    for (size_t i = 0; i < n; ++i) {
        std::fill(row.begin(), row.end(), 0.f);
        for (int k = 0; k < 3; ++k) {
            row[k] = (float)xyz[3 * i + k];
            row[6 + k] = (float)((rgb[3 * i + k] - 0.5) / SH_C0);
        }
        double o = std::min(1 - 1e-6, std::max(1e-6, opacity[i]));
        size_t base = 9 + 45;
        row[base] = (float)std::log(o / (1 - o));
        row[base + 1] = row[base + 2] = row[base + 3] = (float)log_scale[i];
        row[base + 4] = 1.f;
        if (swap)
            for (auto& v : row) { unsigned char b[4]; std::memcpy(b, &v, 4); std::swap(b[0], b[3]); std::swap(b[1], b[2]); std::memcpy(&v, b, 4); }
        f.write((const char*)row.data(), (std::streamsize)(row.size() * 4));
    }
}

}  // namespace gsg
