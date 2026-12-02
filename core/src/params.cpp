#include "gsg/params.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>
#include <stdexcept>

#include "presets_data.inc"

namespace gsg {

const std::vector<std::string>& choices(const std::string& param) {
    static const std::map<std::string, std::vector<std::string>> table = {
        {"up_axis", {"+Z", "-Z", "+Y", "-Y", "+X", "-X", "auto"}},
        {"method", {"csf", "pmf"}},
        {"smooth_mode", {"none", "laplacian", "bilateral"}},
    };
    static const std::vector<std::string> empty;
    auto it = table.find(param);
    return it == table.end() ? empty : it->second;
}

const std::vector<Preset>& builtin_presets() {
    static const std::vector<Preset> p = {
        {"Flat urban", presets_data::flat_urban},
        {"Natural terrain", presets_data::natural_terrain},
        {"Indoor floor", presets_data::indoor_floor},
    };
    return p;
}

// ------------------------------------------------------------------ tiny flat-JSON reader
namespace {

struct JVal {
    enum Kind { NUM, BOOL, STR, NUL } kind = NUL;
    double num = 0;
    bool b = false;
    std::string str;
};

class JParser {
public:
    explicit JParser(const std::string& s) : s_(s) {}
    std::map<std::string, JVal> object() {
        std::map<std::string, JVal> out;
        ws();
        expect('{');
        ws();
        if (peek() == '}') { ++i_; return out; }
        for (;;) {
            ws();
            std::string key = string();
            ws();
            expect(':');
            ws();
            out[key] = value();
            ws();
            if (peek() == ',') { ++i_; continue; }
            expect('}');
            break;
        }
        return out;
    }

private:
    const std::string& s_;
    size_t i_ = 0;
    char peek() const { return i_ < s_.size() ? s_[i_] : '\0'; }
    void ws() { while (i_ < s_.size() && std::isspace((unsigned char)s_[i_])) ++i_; }
    [[noreturn]] void fail(const char* what) const {
        throw std::invalid_argument(std::string("JSON: ") + what + " at offset " + std::to_string(i_));
    }
    void expect(char c) { if (peek() != c) fail((std::string("expected '") + c + "'").c_str()); ++i_; }
    std::string string() {
        expect('"');
        std::string out;
        while (i_ < s_.size() && s_[i_] != '"') {
            char c = s_[i_++];
            if (c == '\\' && i_ < s_.size()) {
                char e = s_[i_++];
                switch (e) {
                    case 'n': out += '\n'; break;
                    case 't': out += '\t'; break;
                    case 'r': out += '\r'; break;
                    case 'b': out += '\b'; break;
                    case 'f': out += '\f'; break;
                    case 'u': {
                        if (i_ + 4 > s_.size()) fail("bad \\u escape");
                        unsigned cp = (unsigned)std::strtoul(s_.substr(i_, 4).c_str(), nullptr, 16);
                        i_ += 4;
                        if (cp < 0x80) out += (char)cp;
                        else if (cp < 0x800) { out += (char)(0xC0 | (cp >> 6)); out += (char)(0x80 | (cp & 0x3F)); }
                        else { out += (char)(0xE0 | (cp >> 12)); out += (char)(0x80 | ((cp >> 6) & 0x3F)); out += (char)(0x80 | (cp & 0x3F)); }
                        break;
                    }
                    default: out += e;
                }
            } else {
                out += c;
            }
        }
        expect('"');
        return out;
    }
    JVal value() {
        JVal v;
        char c = peek();
        if (c == '"') { v.kind = JVal::STR; v.str = string(); return v; }
        if (s_.compare(i_, 4, "true") == 0) { i_ += 4; v.kind = JVal::BOOL; v.b = true; return v; }
        if (s_.compare(i_, 5, "false") == 0) { i_ += 5; v.kind = JVal::BOOL; v.b = false; return v; }
        if (s_.compare(i_, 4, "null") == 0) { i_ += 4; return v; }
        if (c == '-' || c == '+' || c == '.' || std::isdigit((unsigned char)c)) {
            const char* start = s_.c_str() + i_;
            char* end = nullptr;
            v.num = std::strtod(start, &end);
            if (end == start) fail("bad number");
            i_ += (size_t)(end - start);
            v.kind = JVal::NUM;
            return v;
        }
        fail("unsupported value (only flat objects of numbers, booleans and strings)");
    }
};

std::string jesc(const std::string& s) {
    std::string o;
    for (char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if (c == '\n') o += "\\n";
        else if ((unsigned char)c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); o += b; }
        else o += c;
    }
    return o;
}

std::string num(double v) {
    char b[64];
    std::snprintf(b, sizeof b, "%.17g", v);
    // prefer short forms when exact
    for (int prec = 1; prec < 17; ++prec) {
        char t[64];
        std::snprintf(t, sizeof t, "%.*g", prec, v);
        if (std::strtod(t, nullptr) == v) return t;
    }
    return b;
}

template <class T>
void set_num(T& field, const JVal& v, const char* name) {
    if (v.kind == JVal::NUM) field = (T)v.num;
    else if (v.kind == JVal::BOOL) field = (T)(v.b ? 1 : 0);
    else throw std::invalid_argument(std::string(name) + ": expected a number");
}

void set_choice(int& field, const JVal& v, const char* name) {
    const std::vector<std::string> ch = choices(name);
    if (v.kind == JVal::STR) {
        for (size_t i = 0; i < ch.size(); ++i)
            if (ch[i] == v.str) { field = (int)i; return; }
        throw std::invalid_argument(std::string(name) + ": unknown choice '" + v.str + "'");
    }
    set_num(field, v, name);
}

}  // namespace

// ------------------------------------------------------------------ Params
void Params::validate() const {
#define GSG_VAL(t, n, d, s, lo, hi)                                                                  \
    if ((double)n < (double)(lo) || (double)n > (double)(hi) || std::isnan((double)n))               \
        throw std::invalid_argument(std::string(#n " = ") + num((double)n) + " is outside [" + num(lo) + \
                                    ", " + num(hi) + "]");
    GSG_PARAM_LIST(GSG_VAL)
#undef GSG_VAL
    if (exclusion_max_height <= exclusion_min_height)
        throw std::invalid_argument("exclusion_max_height must be greater than exclusion_min_height");
}

std::string Params::to_json(bool include_source) const {
    std::ostringstream o;
    o << "{\n";
    bool first = true;
    auto key = [&](const char* k) { o << (first ? "" : ",\n") << "  \"" << k << "\": "; first = false; };
    if (include_source) { key("ply_path"); o << '"' << jesc(ply_path) << '"'; }
#define GSG_JF(n) key(#n); o << num(n);
#define GSG_JI(n) key(#n); o << n;
#define GSG_JB(n) key(#n); o << (n ? "true" : "false");
#define GSG_JC(n) key(#n); o << '"' << choices(#n)[n] << '"';
#define GSG_JS(t, n, d, s, lo, hi) GSG_J##t(n)
    GSG_PARAM_LIST(GSG_JS)
#undef GSG_JS
#undef GSG_JF
#undef GSG_JI
#undef GSG_JB
#undef GSG_JC
    o << "\n}\n";
    return o.str();
}

void Params::apply_json(const std::string& json) {
    auto obj = JParser(json).object();
    Params p = *this;
    auto it = obj.find("ply_path");
    if (it != obj.end() && it->second.kind == JVal::STR) p.ply_path = it->second.str;
#define GSG_AF(n) set_num(p.n, v, #n);
#define GSG_AI(n) set_num(p.n, v, #n);
#define GSG_AB(n) { double t = p.n; set_num(t, v, #n); p.n = t != 0; }
#define GSG_AC(n) set_choice(p.n, v, #n);
#define GSG_AS(t, n, d, s, lo, hi) \
    if ((it = obj.find(#n)) != obj.end()) { const JVal& v = it->second; GSG_A##t(n) }
    GSG_PARAM_LIST(GSG_AS)
#undef GSG_AS
#undef GSG_AF
#undef GSG_AI
#undef GSG_AB
#undef GSG_AC
    p.validate();
    *this = p;
}

std::string Params::stage_text(const std::string& stage) const {
    std::ostringstream o;
#define GSG_ST(t, n, d, s, lo, hi) if (stage == #s) o << #n "=" << num((double)n) << ';';
    GSG_PARAM_LIST(GSG_ST)
#undef GSG_ST
    return o.str();
}

}  // namespace gsg
