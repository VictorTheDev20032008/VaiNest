// nester.cpp - Spec-hardened 2D fabric-cutting nesting solver (IT Hackathon 2026)

#include "geom.hpp"
#include "raster.hpp"
#include "compact.hpp"
#include "tiling.hpp"
#include "search.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace vainest;

namespace {

// ============================================================================
// Hardened JSON Parser & Serializer
// ============================================================================
struct JV {
    enum T { NUL, NUM, STR, ARR, OBJ, BOOL } t = NUL;
    double num = 0.0;
    std::string str;
    std::vector<JV> arr;
    std::vector<std::pair<std::string, JV>> obj;

    const JV* get(const std::string& k) const {
        for (const auto& p : obj) {
            if (p.first == k) return &p.second;
        }
        return nullptr;
    }
};

struct JP {
    const std::string& s;
    size_t i = 0;
    std::string err;

    explicit JP(const std::string& s_) : s(s_) {}

    void ws() {
        while (i < s.size() &&
               (s[i] == ' ' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) {
            i++;
        }
    }

    static bool appendUtf8(std::string& out, uint32_t cp) {
        if (cp <= 0x7Fu) {
            out.push_back((char)cp);
        } else if (cp <= 0x7FFu) {
            out.push_back((char)(0xC0u | (cp >> 6)));
            out.push_back((char)(0x80u | (cp & 0x3Fu)));
        } else if (cp <= 0xFFFFu) {
            out.push_back((char)(0xE0u | (cp >> 12)));
            out.push_back((char)(0x80u | ((cp >> 6) & 0x3Fu)));
            out.push_back((char)(0x80u | (cp & 0x3Fu)));
        } else if (cp <= 0x10FFFFu) {
            out.push_back((char)(0xF0u | (cp >> 18)));
            out.push_back((char)(0x80u | ((cp >> 12) & 0x3Fu)));
            out.push_back((char)(0x80u | ((cp >> 6) & 0x3Fu)));
            out.push_back((char)(0x80u | (cp & 0x3Fu)));
        } else {
            return false;
        }
        return true;
    }

    bool parseHex4(uint32_t& out) {
        if (i + 4 > s.size()) return false;
        uint32_t v = 0;
        for (int k = 0; k < 4; k++) {
            char c = s[i++];
            v <<= 4;
            if (c >= '0' && c <= '9') v |= (uint32_t)(c - '0');
            else if (c >= 'a' && c <= 'f') v |= (uint32_t)(10 + c - 'a');
            else if (c >= 'A' && c <= 'F') v |= (uint32_t)(10 + c - 'A');
            else return false;
        }
        out = v;
        return true;
    }

    bool parseString(std::string& out) {
        out.clear();
        if (i >= s.size() || s[i] != '"') {
            err = "Expected '\"'";
            return false;
        }
        i++;
        while (i < s.size()) {
            unsigned char uc = (unsigned char)s[i++];
            if (uc == '"') return true;
            if (uc < 0x20) {
                err = "Unescaped control char in JSON string";
                return false;
            }
            if (uc != '\\') {
                out.push_back((char)uc);
                continue;
            }
            if (i >= s.size()) {
                err = "Unterminated escape sequence";
                return false;
            }
            char esc = s[i++];
            switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    uint32_t cp = 0;
                    if (!parseHex4(cp)) {
                        err = "Invalid \\uXXXX escape";
                        return false;
                    }
                    if (cp >= 0xD800u && cp <= 0xDBFFu) {
                        if (i + 2 <= s.size() && s[i] == '\\' && s[i + 1] == 'u') {
                            i += 2;
                            uint32_t lo = 0;
                            if (!parseHex4(lo) || lo < 0xDC00u || lo > 0xDFFFu) {
                                err = "Invalid UTF-16 surrogate pair";
                                return false;
                            }
                            cp = 0x10000u + (((cp - 0xD800u) << 10) | (lo - 0xDC00u));
                        }
                    }
                    if (!appendUtf8(out, cp)) {
                        err = "Invalid Unicode code point";
                        return false;
                    }
                    break;
                }
                default:
                    err = "Unknown JSON escape sequence";
                    return false;
            }
        }
        err = "Unterminated JSON string";
        return false;
    }

    bool parseNumber(double& out) {
        size_t start = i;
        if (i >= s.size()) {
            err = "Unexpected EOF in number";
            return false;
        }
        if (s[i] == '-') i++;
        if (i >= s.size()) {
            err = "Malformed JSON number";
            return false;
        }
        if (s[i] == '0') {
            i++;
            if (i < s.size() && s[i] >= '0' && s[i] <= '9') {
                err = "Leading zero in JSON number";
                return false;
            }
        } else if (s[i] >= '1' && s[i] <= '9') {
            while (i < s.size() && s[i] >= '0' && s[i] <= '9') i++;
        } else {
            err = "Malformed JSON number";
            return false;
        }
        if (i < s.size() && s[i] == '.') {
            i++;
            if (i >= s.size() || s[i] < '0' || s[i] > '9') {
                err = "Malformed fraction in JSON number";
                return false;
            }
            while (i < s.size() && s[i] >= '0' && s[i] <= '9') i++;
        }
        if (i < s.size() && (s[i] == 'e' || s[i] == 'E')) {
            i++;
            if (i < s.size() && (s[i] == '+' || s[i] == '-')) i++;
            if (i >= s.size() || s[i] < '0' || s[i] > '9') {
                err = "Malformed exponent in JSON number";
                return false;
            }
            while (i < s.size() && s[i] >= '0' && s[i] <= '9') i++;
        }
        std::string token = s.substr(start, i - start);
        char* endPtr = nullptr;
        double val = std::strtod(token.c_str(), &endPtr);
        if (endPtr != token.c_str() + token.size() || !std::isfinite(val)) {
            err = "Number out of range or non-finite";
            return false;
        }
        out = val;
        return true;
    }

    bool parseValue(JV& v, int depth = 0) {
        if (depth > 128) {
            err = "JSON nesting depth exceeded";
            return false;
        }
        ws();
        if (i >= s.size()) {
            err = "Unexpected end of JSON";
            return false;
        }
        char c = s[i];
        if (c == '{') {
            v = JV{};
            v.t = JV::OBJ;
            i++;
            ws();
            if (i < s.size() && s[i] == '}') {
                i++;
                return true;
            }
            while (true) {
                ws();
                std::string k;
                if (!parseString(k)) return false;
                ws();
                if (i >= s.size() || s[i] != ':') {
                    err = "Expected ':' in JSON object";
                    return false;
                }
                i++;
                JV val;
                if (!parseValue(val, depth + 1)) return false;
                v.obj.push_back({std::move(k), std::move(val)});
                ws();
                if (i >= s.size()) {
                    err = "Unterminated JSON object";
                    return false;
                }
                if (s[i] == ',') {
                    i++;
                    continue;
                }
                if (s[i] == '}') {
                    i++;
                    return true;
                }
                err = "Expected ',' or '}' in JSON object";
                return false;
            }
        } else if (c == '[') {
            v = JV{};
            v.t = JV::ARR;
            i++;
            ws();
            if (i < s.size() && s[i] == ']') {
                i++;
                return true;
            }
            while (true) {
                JV elem;
                if (!parseValue(elem, depth + 1)) return false;
                v.arr.push_back(std::move(elem));
                ws();
                if (i >= s.size()) {
                    err = "Unterminated JSON array";
                    return false;
                }
                if (s[i] == ',') {
                    i++;
                    continue;
                }
                if (s[i] == ']') {
                    i++;
                    return true;
                }
                err = "Expected ',' or ']' in JSON array";
                return false;
            }
        } else if (c == '"') {
            v = JV{};
            v.t = JV::STR;
            return parseString(v.str);
        } else if (c == 't') {
            if (s.compare(i, 4, "true") != 0) {
                err = "Invalid literal";
                return false;
            }
            i += 4;
            v = JV{};
            v.t = JV::BOOL;
            v.num = 1.0;
            return true;
        } else if (c == 'f') {
            if (s.compare(i, 5, "false") != 0) {
                err = "Invalid literal";
                return false;
            }
            i += 5;
            v = JV{};
            v.t = JV::BOOL;
            v.num = 0.0;
            return true;
        } else if (c == 'n') {
            if (s.compare(i, 4, "null") != 0) {
                err = "Invalid literal";
                return false;
            }
            i += 4;
            v = JV{};
            v.t = JV::NUL;
            return true;
        } else if (c == '-' || (c >= '0' && c <= '9')) {
            v = JV{};
            v.t = JV::NUM;
            return parseNumber(v.num);
        }
        err = "Unexpected character in JSON";
        return false;
    }

    bool parseRoot(JV& root) {
        if (!parseValue(root, 0)) return false;
        ws();
        if (i != s.size()) {
            err = "Trailing characters after JSON root";
            return false;
        }
        return true;
    }
};

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 4);
    for (unsigned char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", (unsigned)c);
                    out += buf;
                } else {
                    out.push_back((char)c);
                }
        }
    }
    return out;
}

// ============================================================================
// Input Loading & Validation
// ============================================================================
bool loadInputData(const std::string& path, InputData& in, std::string& err) {
    std::ifstream fin(path, std::ios::binary);
    if (!fin) {
        err = "Cannot open input file: " + path;
        return false;
    }
    std::ostringstream ss;
    ss << fin.rdbuf();
    std::string text = ss.str();
    // Tolerate a UTF-8 BOM (e.g. files saved by Windows Notepad / PowerShell)
    if (text.size() >= 3 && (unsigned char)text[0] == 0xEF && (unsigned char)text[1] == 0xBB &&
        (unsigned char)text[2] == 0xBF) {
        text.erase(0, 3);
    }

    JP jp(text);
    JV root;
    if (!jp.parseRoot(root)) {
        err = "Invalid JSON: " + jp.err;
        return false;
    }
    if (root.t != JV::OBJ) {
        err = "Root JSON must be an object";
        return false;
    }

    in.L = 6000.0;
    in.W = 1500.0;
    if (const JV* jL = root.get("L")) {
        if (jL->t != JV::NUL) {
            if (jL->t != JV::NUM || !std::isfinite(jL->num) || jL->num <= 0.0) {
                err = "Invalid sheet length L";
                return false;
            }
            in.L = jL->num;
        }
    }
    if (const JV* jW = root.get("W")) {
        if (jW->t != JV::NUL) {
            if (jW->t != JV::NUM || !std::isfinite(jW->num) || jW->num <= 0.0) {
                err = "Invalid sheet width W";
                return false;
            }
            in.W = jW->num;
        }
    }

    const JV* jPieces = root.get("pieces");
    if (!jPieces || jPieces->t != JV::ARR || jPieces->arr.empty()) {
        err = "Missing or empty 'pieces' array";
        return false;
    }

    in.pieces.clear();
    in.setArea = 0.0;
    for (size_t idx = 0; idx < jPieces->arr.size(); idx++) {
        const JV& pj = jPieces->arr[idx];
        if (pj.t != JV::OBJ) {
            err = "Piece entry is not an object";
            return false;
        }
        const JV* jId = pj.get("id");
        if (!jId || jId->t != JV::STR) {
            err = "Piece missing string 'id'";
            return false;
        }
        for (const auto& prev : in.pieces) {
            if (prev.id == jId->str) {
                err = "Duplicate piece id: " + jId->str;
                return false;
            }
        }
        const JV* jQty = pj.get("quantity");
        if (!jQty || jQty->t != JV::NUM || !std::isfinite(jQty->num) ||
            jQty->num < 1.0 || jQty->num > 1000000.0 ||
            std::fabs(jQty->num - std::round(jQty->num)) > 1e-9) {
            err = "Invalid 'quantity' for piece " + jId->str;
            return false;
        }

        Poly T;
        T.id = jId->str;
        T.quantity = (int)std::llround(jQty->num);

        const JV* jRad = pj.get("radius");
        const JV* jVerts = pj.get("vertices");
        bool hasRad = (jRad != nullptr && jRad->t != JV::NUL);
        bool hasVerts = (jVerts != nullptr && jVerts->t != JV::NUL);
        if (hasRad == hasVerts) {
            err = "Piece must define exactly one of 'radius' or 'vertices': " + T.id;
            return false;
        }
        if (hasRad) {
            if (jRad->t != JV::NUM || !std::isfinite(jRad->num) || jRad->num < 1.0) {
                err = "Invalid circle 'radius' for piece " + T.id;
                return false;
            }
            T.isCircle = true;
            T.radius = jRad->num;
        } else {
            if (jVerts->t != JV::ARR || jVerts->arr.size() < 3 || jVerts->arr.size() > 256) {
                err = "Invalid 'vertices' count (must be 3..256) for piece " + T.id;
                return false;
            }
            T.v.reserve(jVerts->arr.size());
            for (const auto& vp : jVerts->arr) {
                if (vp.t != JV::ARR || vp.arr.size() != 2 ||
                    vp.arr[0].t != JV::NUM || vp.arr[1].t != JV::NUM ||
                    !std::isfinite(vp.arr[0].num) || !std::isfinite(vp.arr[1].num)) {
                    err = "Invalid vertex coordinate for piece " + T.id;
                    return false;
                }
                T.v.push_back({vp.arr[0].num, vp.arr[1].num});
            }
        }
        if (!T.finalizeGeometry()) {
            err = "Degenerate or invalid geometry for piece " + T.id;
            return false;
        }
        in.setArea += T.area * T.quantity;
        in.pieces.push_back(std::move(T));
    }
    return true;
}

// ============================================================================
// CLI Parsing
// ============================================================================
struct CLIOptions {
    std::string inputPath;
    std::string outputPath;
    double timeLimit = 110.0;
    double res = 1.0;
    int seed = 1;
    int threads = 0;  // 0 = auto (min(6, hw_threads))
    int rotLevel = 12;
    int maxEvals = 0;
    bool fastTiebreak = false;
    bool quiet = false;
    bool showHelp = false;
    int onlyCrit = -1;
    int onlyRm = 1;
    double onlyLam = 0.0;
};

void printUsage(const char* prog) {
    std::fprintf(
        stderr,
        "Usage: %s <input.json> <output.json> [options]\n"
        "Options:\n"
        "  --time S       Time budget in seconds (default: 110)\n"
        "  --seed K       RNG seed (default: 1)\n"
        "  --threads T    Worker threads (default: auto, up to 6)\n"
        "  --res R        Raster resolution in mm (default: 1.0)\n"
        "  --rot N        Rotation count level (default: 12)\n"
        "  --max-evals N    Deterministic evaluation cap (0 = time-governed)\n"
        "  --fast-tiebreak  Enable conservative early stop once converged\n"
        "  --quiet          Suppress stderr JSON summary\n"
        "  --help, -h       Show this help message\n",
        prog);
}

bool parseDoubleStrict(const char* s, double& out) {
    if (!s || !*s) return false;
    char* endPtr = nullptr;
    double v = std::strtod(s, &endPtr);
    if (endPtr == s || *endPtr != '\0' || !std::isfinite(v)) return false;
    out = v;
    return true;
}

bool parseIntStrict(const char* s, int& out) {
    if (!s || !*s) return false;
    char* endPtr = nullptr;
    long long v = std::strtoll(s, &endPtr, 10);
    if (endPtr == s || *endPtr != '\0' || v < -2147483648LL || v > 2147483647LL) return false;
    out = (int)v;
    return true;
}

bool parseCLI(int argc, char** argv, CLIOptions& opt, std::string& err) {
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--help" || a == "-h") {
            opt.showHelp = true;
            return true;
        }
    }
    if (argc < 3) {
        err = "Usage: " + std::string(argv[0]) +
              " <input.json> <output.json> [--time S] [--seed K] [--threads T] [--res R] [--rot N] [--max-evals N] [--quiet] [--help]";
        return false;
    }
    opt.inputPath = argv[1];
    opt.outputPath = argv[2];
    for (int i = 3; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--time") {
            if (i + 1 >= argc || !parseDoubleStrict(argv[++i], opt.timeLimit) || opt.timeLimit <= 0.0) {
                err = "Invalid --time value (must be > 0)";
                return false;
            }
        } else if (a == "--res") {
            if (i + 1 >= argc || !parseDoubleStrict(argv[++i], opt.res) || opt.res <= 0.0) {
                err = "Invalid --res value (must be > 0)";
                return false;
            }
        } else if (a == "--seed") {
            if (i + 1 >= argc || !parseIntStrict(argv[++i], opt.seed)) {
                err = "Invalid --seed value";
                return false;
            }
        } else if (a == "--threads") {
            if (i + 1 >= argc || !parseIntStrict(argv[++i], opt.threads) || opt.threads < 1) {
                err = "Invalid --threads value (must be >= 1)";
                return false;
            }
        } else if (a == "--rot") {
            if (i + 1 >= argc || !parseIntStrict(argv[++i], opt.rotLevel) || opt.rotLevel < 1) {
                err = "Invalid --rot value (must be >= 1)";
                return false;
            }
        } else if (a == "--max-evals") {
            if (i + 1 >= argc || !parseIntStrict(argv[++i], opt.maxEvals) || opt.maxEvals < 1) {
                err = "Invalid --max-evals value (must be >= 1)";
                return false;
            }
        } else if (a == "--fast-tiebreak") {
            opt.fastTiebreak = true;
        } else if (a == "--quiet") {
            opt.quiet = true;
        } else if (a == "--only") {
            if (i + 3 >= argc ||
                !parseIntStrict(argv[i + 1], opt.onlyCrit) ||
                !parseIntStrict(argv[i + 2], opt.onlyRm) ||
                !parseDoubleStrict(argv[i + 3], opt.onlyLam) ||
                opt.onlyCrit < 0 || opt.onlyCrit > 2) {
                err = "Invalid --only arguments";
                return false;
            }
            i += 3;
        } else {
            err = "Unknown CLI flag: " + a;
            return false;
        }
    }
    return true;
}

double nowSec() {
    using namespace std::chrono;
    static const auto t0 = steady_clock::now();
    return duration<double>(steady_clock::now() - t0).count();
}

bool writeOutputJson(const std::string& path,
                     const InputData& in,
                     const std::vector<PlacedPiece>& layout,
                     std::string& err) {
    FILE* fo = std::fopen(path.c_str(), "w");
    if (!fo) {
        err = "Cannot open output file for writing: " + path;
        return false;
    }

    std::fprintf(fo, "{\"placements\": [");
    bool first = true;
    for (const auto& p : layout) {
        const Poly& T = in.pieces[p.type];
        std::string escapedId = jsonEscape(T.id);
        std::fprintf(fo, "%s\n{\"set_id\": %d, \"piece_id\": \"%s\", ",
                     first ? "" : ",", p.set_id, escapedId.c_str());
        first = false;
        if (T.isCircle) {
            if (!std::isfinite(p.cx) || !std::isfinite(p.cy)) {
                std::fclose(fo);
                err = "Non-finite circle center during serialization";
                return false;
            }
            std::fprintf(fo, "\"center\": [%.10f, %.10f]}", p.cx, p.cy);
        } else {
            std::fprintf(fo, "\"vertices\": [");
            for (size_t i = 0; i < p.worldVerts.size(); i++) {
                double wx = p.worldVerts[i].x;
                double wy = p.worldVerts[i].y;
                if (!std::isfinite(wx) || !std::isfinite(wy)) {
                    std::fclose(fo);
                    err = "Non-finite vertex during serialization";
                    return false;
                }
                std::fprintf(fo, "%s[%.10f, %.10f]", i ? ", " : "", wx, wy);
            }
            std::fprintf(fo, "]}");
        }
    }
    std::fprintf(fo, "\n]}\n");
    bool ok = (std::ferror(fo) == 0);
    std::fclose(fo);
    if (!ok) {
        err = "I/O error writing output file: " + path;
    }
    return ok;
}

}  // namespace

int main(int argc, char** argv) {
    nowSec();
    CLIOptions opt;
    std::string err;
    if (!parseCLI(argc, argv, opt, err)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 2;
    }
    if (opt.showHelp) {
        printUsage(argv[0]);
        return 0;
    }

    InputData in;
    if (!loadInputData(opt.inputPath, in, err)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 1;
    }

    int effectiveThreads = opt.threads;
    if (effectiveThreads <= 0) {
        unsigned int hw = std::thread::hardware_concurrency();
        effectiveThreads = (hw > 0) ? std::clamp((int)hw, 1, 6) : 1;
    }

    SearchOptions sopt;
    sopt.timeLimit = opt.timeLimit;
    sopt.res = opt.res;
    sopt.seed = opt.seed;
    sopt.threads = effectiveThreads;
    sopt.rotLevel = opt.rotLevel;
    sopt.maxEvals = opt.maxEvals;
    sopt.fastTiebreak = opt.fastTiebreak;
    sopt.onlyCrit = opt.onlyCrit;
    sopt.onlyRm = opt.onlyRm;
    sopt.onlyLam = opt.onlyLam;

    SearchOutput sout = solvePortfolio(in, sopt, nowSec);

    std::vector<PlacedPiece> verifiedVec;
    int outN = 0;
    double maxXAfter = 0.0;
    if (sout.verify.valid) {
        verifiedVec = std::move(sout.layout);
        outN = sout.verify.nSets;
        maxXAfter = sout.maxXAfter;
    } else {
        std::fprintf(stderr, "Self-verification rejected layout (%s); emitting empty layout\n",
                     sout.verify.error.c_str());
        verifiedVec.clear();
        outN = 0;
    }

    if (!writeOutputJson(opt.outputPath, in, verifiedVec, err)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 1;
    }

    double used = outN * in.setArea;
    if (!opt.quiet) {
        double mg = (sout.verify.minGap < 1e20) ? sout.verify.minGap : -1.0;
        std::fprintf(stderr,
                     "{\"n\": %d, \"ub\": %d, \"WA\": %.4f, \"util\": %.5f, \"evals\": %d, "
                     "\"threads\": %d, \"t_prep\": %.3f, \"time\": %.3f, \"res\": %.3f, "
                     "\"max_x_before\": %.4f, \"max_x_after\": %.4f, \"min_gap\": %.6f}\n",
                     outN, sout.ub, in.L * in.W - used, used / (in.L * in.W), sout.evals,
                     effectiveThreads, sout.tPrep, nowSec(), sout.effRes,
                     sout.maxXBefore, maxXAfter, mg);
    }
    return 0;
}
