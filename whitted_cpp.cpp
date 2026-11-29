// This program renders 3D models on a checkerboard plane with a Whitted ray tracer.

#ifdef _WIN32
#define _CRT_SECURE_NO_WARNINGS
#include <winsock2.h>
#include <ws2tcpip.h>
using SocketHandle = SOCKET;
inline void close_sock(SocketHandle s) { closesocket(s); }
#else
#include <arpa/inet.h>
#include <csignal>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
using SocketHandle = int;
static constexpr SocketHandle INVALID_SOCKET = -1;
static constexpr int SOCKET_ERROR = -1;
inline void close_sock(SocketHandle s) { close(s); }
#endif
#include "aws_s3_auth.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <list>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

static constexpr float PI_F = 3.14159265f;
static constexpr int FRAME_W = 480;
static constexpr int FRAME_H = 270;
static constexpr int MAX_BOUNCES = 2;
static constexpr int BVH_STACK = 64;
static constexpr int BVH_DEPTH = 32;
static constexpr size_t MAX_TRIS = 100000;
static constexpr size_t MAX_BODY = 16u * 1024u * 1024u;
static constexpr int MAX_MODELS = 32;
static constexpr size_t MAX_NAME_LEN = 64;
static const char* MODEL_DIR = "models";

struct Vec3 { float x, y, z; };
inline Vec3 v3(float x, float y, float z) { return {x, y, z}; }
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(Vec3 a, Vec3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
// Returns the dot product of two vectors.
inline float vdot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
// Returns the cross product of two vectors.
inline Vec3 vcross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
// Normalizes a vector to unit length.
inline Vec3 vunit(Vec3 v) { float l = std::sqrt(vdot(v, v)); return l > 1e-8f ? v * (1.0f / l) : v3(0, 1, 0); }
// Reflects a ray direction across a surface normal.
inline Vec3 vreflect(Vec3 d, Vec3 n) { return d - n * (2.0f * vdot(d, n)); }

struct AABB { Vec3 lo, hi; };
struct Tri { Vec3 a, b, c, n; };
struct BvhNode { AABB box; int left, right, first, count; };
struct BvhTask { int node, start, count, depth; };

// Expands a bounding box to include a point.
inline void aabb_grow(AABB& bx, Vec3 p) {
    bx.lo = v3(std::min(bx.lo.x, p.x), std::min(bx.lo.y, p.y), std::min(bx.lo.z, p.z));
    bx.hi = v3(std::max(bx.hi.x, p.x), std::max(bx.hi.y, p.y), std::max(bx.hi.z, p.z));
}

// Tests whether a ray intersects a bounding box.
inline bool hit_aabb(const AABB& bx, Vec3 ro, Vec3 inv, float tmax) {
    float t0 = 0.002f, t1 = tmax;
    const float lo[3] = {bx.lo.x, bx.lo.y, bx.lo.z}, hi[3] = {bx.hi.x, bx.hi.y, bx.hi.z};
    const float o[3] = {ro.x, ro.y, ro.z}, iv[3] = {inv.x, inv.y, inv.z};
    for (int i = 0; i < 3; ++i) {
        float a = (lo[i] - o[i]) * iv[i], b = (hi[i] - o[i]) * iv[i];
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a); t1 = std::min(t1, b);
        if (t1 < t0) return false;
    }
    return true;
}

// Tests whether a ray hits a triangle and returns the distance.
inline bool hit_tri(const Tri& tr, Vec3 ro, Vec3 rd, float tmin, float tmax, float& out_t) {
    Vec3 e1 = tr.b - tr.a, e2 = tr.c - tr.a, pv = vcross(rd, e2);
    float det = vdot(e1, pv);
    if (std::fabs(det) < 1e-7f) return false;
    float idet = 1.0f / det;
    Vec3 tv = ro - tr.a;
    float u = vdot(tv, pv) * idet;
    if (u < 0.0f || u > 1.0f) return false;
    Vec3 qv = vcross(tv, e1);
    float v = vdot(rd, qv) * idet;
    if (v < 0.0f || u + v > 1.0f) return false;
    float t = vdot(e2, qv) * idet;
    if (t < tmin || t > tmax) return false;
    out_t = t;
    return true;
}

// Centers, scales, and places the mesh on the ground plane.
static void fit_mesh_to_plane(std::vector<Tri>& tris) {
    AABB bx = {v3(1e20f, 1e20f, 1e20f), v3(-1e20f, -1e20f, -1e20f)};
    for (const auto& t : tris) { aabb_grow(bx, t.a); aabb_grow(bx, t.b); aabb_grow(bx, t.c); }
    Vec3 ext = bx.hi - bx.lo;
    float sc = 2.2f / std::max({ext.x, ext.y, ext.z, 1e-4f});
    float cx = 0.5f * (bx.lo.x + bx.hi.x), cz = 0.5f * (bx.lo.z + bx.hi.z);
    for (auto& t : tris) {
        auto m = [&](Vec3 p) { return v3((p.x - cx) * sc, (p.y - bx.lo.y) * sc, (p.z - cz) * sc); };
        t.a = m(t.a); t.b = m(t.b); t.c = m(t.c);
        t.n = vunit(vcross(t.b - t.a, t.c - t.a));
    }
}

// Builds a box hierarchy iteratively with an explicit stack.
// Splits each node at the median triangle on the longest axis.
static void build_bvh(std::vector<Tri>& tris, std::vector<BvhNode>& nodes) {
    nodes.clear();
    if (tris.empty()) return;
    nodes.reserve(tris.size() * 2);
    nodes.push_back({{}, -1, -1, 0, 0});
    BvhTask stk[BVH_STACK]{};
    int sp = 0;
    stk[sp++] = {0, 0, static_cast<int>(tris.size()), 0};
    while (sp > 0) {
        BvhTask cur = stk[--sp];
        AABB bx = {v3(1e20f, 1e20f, 1e20f), v3(-1e20f, -1e20f, -1e20f)};
        for (int i = 0; i < cur.count; ++i) {
            const Tri& t = tris[static_cast<size_t>(cur.start + i)];
            aabb_grow(bx, t.a); aabb_grow(bx, t.b); aabb_grow(bx, t.c);
        }
        nodes[static_cast<size_t>(cur.node)].box = bx;
        if (cur.count <= 4 || cur.depth >= BVH_DEPTH || sp + 2 >= BVH_STACK) {
            nodes[static_cast<size_t>(cur.node)].first = cur.start;
            nodes[static_cast<size_t>(cur.node)].count = cur.count;
            continue;
        }
        Vec3 e = bx.hi - bx.lo;
        int ax = (e.y > e.x && e.y > e.z) ? 1 : (e.z > e.x ? 2 : 0);
        int mid = cur.start + cur.count / 2;
        std::nth_element(tris.begin() + cur.start, tris.begin() + mid, tris.begin() + cur.start + cur.count,
                         [ax](const Tri& u, const Tri& w) {
                             float ua = ax == 0 ? u.a.x + u.b.x + u.c.x : (ax == 1 ? u.a.y + u.b.y + u.c.y : u.a.z + u.b.z + u.c.z);
                             float wa = ax == 0 ? w.a.x + w.b.x + w.c.x : (ax == 1 ? w.a.y + w.b.y + w.c.y : w.a.z + w.b.z + w.c.z);
                             return ua < wa;
                         });
        int l = static_cast<int>(nodes.size()); nodes.push_back({{}, -1, -1, 0, 0});
        int r = static_cast<int>(nodes.size()); nodes.push_back({{}, -1, -1, 0, 0});
        nodes[static_cast<size_t>(cur.node)].left = l;
        nodes[static_cast<size_t>(cur.node)].right = r;
        stk[sp++] = {r, mid, cur.start + cur.count - mid, cur.depth + 1};
        stk[sp++] = {l, cur.start, mid - cur.start, cur.depth + 1};
    }
}

// Traverses the box hierarchy with a fixed stack.
// Skips distant boxes and tests leaf triangles for the closest hit.
static bool hit_bvh(const std::vector<Tri>& tris, const std::vector<BvhNode>& nodes,
                    Vec3 ro, Vec3 rd, float& best_t, Vec3& out_n) {
    if (nodes.empty()) return false;
    Vec3 inv = v3(std::fabs(rd.x) > 1e-8f ? 1.0f / rd.x : 1e8f,
                  std::fabs(rd.y) > 1e-8f ? 1.0f / rd.y : 1e8f,
                  std::fabs(rd.z) > 1e-8f ? 1.0f / rd.z : 1e8f);
    int stk[BVH_STACK]{};
    int sp = 0;
    stk[sp++] = 0;
    bool hit = false;
    while (sp > 0) {
        const BvhNode& nd = nodes[static_cast<size_t>(stk[--sp])];
        if (!hit_aabb(nd.box, ro, inv, best_t)) continue;
        if (nd.count > 0) {
            for (int i = 0; i < nd.count; ++i) {
                float t = 0.0f;
                const Tri& tr = tris[static_cast<size_t>(nd.first + i)];
                if (hit_tri(tr, ro, rd, 0.002f, best_t, t)) { best_t = t; out_n = tr.n; hit = true; }
            }
        } else if (sp + 2 <= BVH_STACK) {
            if (nd.left >= 0) stk[sp++] = nd.left;
            if (nd.right >= 0) stk[sp++] = nd.right;
        }
    }
    return hit;
}

// Generates triangle faces for the initial sphere.
static void make_sphere(std::vector<Tri>& tris) {
    tris.clear();
    const int rings = 16, segs = 28;
    auto pt = [&](int r, int s) {
        float ph = PI_F * static_cast<float>(r) / rings, th = 2.0f * PI_F * static_cast<float>(s) / segs;
        return v3(std::sin(ph) * std::cos(th), std::cos(ph) + 1.0f, std::sin(ph) * std::sin(th));
    };
    for (int r = 0; r < rings; ++r) {
        for (int s = 0; s < segs; ++s) {
            Vec3 a = pt(r, s), b = pt(r + 1, s), c = pt(r + 1, s + 1), d = pt(r, s + 1);
            if (r > 0) tris.push_back({a, b, d, vunit(vcross(b - a, d - a))});
            if (r < rings - 1) tris.push_back({b, c, d, vunit(vcross(c - b, d - b))});
        }
    }
}

// Computes shadow occlusion, diffuse light, and Phong highlights at a hit point.
static Vec3 shade_phong(const std::vector<Tri>& tris, const std::vector<BvhNode>& nodes,
                        Vec3 pos, Vec3 n, Vec3 rd, Vec3 col, float shine, Vec3 light_pos) {
    Vec3 to_l = light_pos - pos;
    float dist = std::sqrt(vdot(to_l, to_l));
    Vec3 ldir = dist > 1e-6f ? to_l * (1.0f / dist) : v3(0, 1, 0);
    float st = dist;
    Vec3 sn{};
    if (hit_bvh(tris, nodes, pos + n * 0.003f, ldir, st, sn)) return col * 0.20f;
    float diff = std::max(0.0f, vdot(n, ldir));
    float spec = std::pow(std::max(0.0f, vdot(n, vunit(ldir - rd))), shine) * 0.55f;
    return col * (0.20f + 0.82f * diff) + v3(spec, spec, spec);
}

// Traces one ray through mirror bounces up to max_bounces.
// Shades the checkerboard floor, plastic, mirror, or gold surfaces.
// Returns the sky gradient when a ray misses all geometry.
static Vec3 trace_whitted(const std::vector<Tri>& tris, const std::vector<BvhNode>& nodes,
                          int mat_idx, Vec3 light_pos, Vec3 ro, Vec3 rd, int max_bounces) {
    Vec3 out = v3(0, 0, 0), weight = v3(1, 1, 1);
    for (int b = 0; b <= max_bounces; ++b) {
        float best_t = 1e9f;
        Vec3 mn{};
        bool hm = hit_bvh(tris, nodes, ro, rd, best_t, mn);
        bool hp = false;
        if (std::fabs(rd.y) > 1e-5f) {
            float pt = -ro.y / rd.y;
            if (pt > 0.002f && pt < best_t && std::fabs(ro.x + rd.x * pt) < 50.0f && std::fabs(ro.z + rd.z * pt) < 50.0f) {
                best_t = pt; hp = true; hm = false;
            }
        }
        if (!hm && !hp) {
            float t = std::clamp(0.5f * (rd.y + 1.0f), 0.0f, 1.0f);
            Vec3 sky = v3(0.76f, 0.86f, 0.96f) * (1.0f - t) + v3(0.14f, 0.30f, 0.58f) * t;
            return out + weight * sky;
        }
        Vec3 p = ro + rd * best_t;
        if (hp) {
            int cx = static_cast<int>(std::floor(p.x * 1.1f)), cz = static_cast<int>(std::floor(p.z * 1.1f));
            Vec3 pc = ((cx + cz) & 1) ? v3(0.84f, 0.86f, 0.90f) : v3(0.16f, 0.18f, 0.23f);
            Vec3 loc = shade_phong(tris, nodes, p, v3(0, 1, 0), rd, pc, 24.0f, light_pos);
            if (b == max_bounces) return out + weight * loc;
            out = out + weight * loc * 0.78f;
            weight = weight * 0.22f;
            ro = p + v3(0, 0.003f, 0);
            rd = vunit(vreflect(rd, v3(0, 1, 0)));
            continue;
        }
        Vec3 n = vdot(rd, mn) < 0.0f ? mn : mn * -1.0f;
        if (mat_idx == 0) {
            return out + weight * shade_phong(tris, nodes, p, n, rd, v3(0.86f, 0.28f, 0.24f), 40.0f, light_pos);
        }
        if (mat_idx == 1) {
            if (b == max_bounces) return out + weight * shade_phong(tris, nodes, p, n, rd, v3(0.88f, 0.90f, 0.94f), 96.0f, light_pos);
            weight = weight * 0.94f;
            ro = p + n * 0.003f;
            rd = vunit(vreflect(rd, n));
            continue;
        }
        Vec3 loc = shade_phong(tris, nodes, p, n, rd, v3(0.98f, 0.78f, 0.32f), 80.0f, light_pos);
        if (b == max_bounces) return out + weight * loc;
        out = out + weight * loc * 0.30f;
        weight = weight * v3(0.98f, 0.78f, 0.32f) * 0.70f;
        ro = p + n * 0.003f;
        rd = vunit(vreflect(rd, n));
    }
    return out;
}

static constexpr Vec3 LIGHT_POS = {3.5f, 5.2f, 3.5f};

struct Engine {
    std::mutex mtx;
    int max_bounces = 2, mat_index = 1, frame_id = 0;
    float yaw = 0.45f, pitch = 0.30f, cam_dist = 5.2f;
    double last_ms = 0.0;
    std::string model_name = "Default Sphere";
    std::vector<Tri> tris;
    std::vector<BvhNode> nodes;
    std::vector<uint8_t> rgba;

    // Initializes the default sphere and renders the first frame.
    Engine() : rgba(static_cast<size_t>(FRAME_W * FRAME_H * 4), 255) {
        make_sphere(tris);
        fit_mesh_to_plane(tris);
        build_bvh(tris, nodes);
        render_locked();
    }

    // Renders all image rows across CPU threads with an atomic counter.
    // Converts each linear RGB pixel to 8-bit sRGB bytes.
    void render_locked() {
        auto t0 = std::chrono::steady_clock::now();
        Vec3 target = v3(0, 1.0f, 0);
        Vec3 cam = target + v3(cam_dist * std::cos(pitch) * std::sin(yaw),
                               cam_dist * std::sin(pitch),
                               cam_dist * std::cos(pitch) * std::cos(yaw));
        Vec3 fwd = vunit(target - cam), right = vunit(vcross(fwd, v3(0, 1, 0))), up = vcross(right, fwd);
        float hh = std::tan(46.0f * PI_F / 360.0f), hw = (static_cast<float>(FRAME_W) / FRAME_H) * hh;
        std::atomic<int> next_y{0};
        int nt = static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
        auto work = [&]() {
            while (true) {
                int y = next_y.fetch_add(1);
                if (y >= FRAME_H) break;
                float v = 1.0f - ((static_cast<float>(y) + 0.5f) / FRAME_H) * 2.0f;
                for (int x = 0; x < FRAME_W; ++x) {
                    float u = ((static_cast<float>(x) + 0.5f) / FRAME_W) * 2.0f - 1.0f;
                    Vec3 c = trace_whitted(tris, nodes, mat_index, LIGHT_POS, cam,
                                           vunit(fwd + right * (u * hw) + up * (v * hh)), max_bounces);
                    size_t i = static_cast<size_t>(y * FRAME_W + x) * 4u;
                    auto g = [](float f) {
                        return static_cast<uint8_t>(std::clamp(static_cast<int>(std::pow(std::clamp(f, 0.0f, 1.0f), 1.0f / 2.2f) * 255.0f + 0.5f), 0, 255));
                    };
                    rgba[i] = g(c.x); rgba[i + 1] = g(c.y); rgba[i + 2] = g(c.z); rgba[i + 3] = 255;
                }
            }
        };
        std::vector<std::thread> pool;
        for (int i = 0; i < nt; ++i) pool.emplace_back(work);
        for (auto& th : pool) th.join();
        ++frame_id;
        last_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }

    // Formats the engine status as an HTML table.
    std::string stats_html() {
        std::lock_guard<std::mutex> lk(mtx);
        const char* mn[3] = {"Plastic", "Mirror", "Gold"};
        int fps = last_ms > 0.0 ? static_cast<int>(1000.0 / last_ms + 0.5) : 0;
        std::ostringstream os;
        os << "<table id='stats-panel'>"
           << "<tr><td>Model</td><td>" << model_name << "</td></tr>"
           << "<tr><td>Triangles</td><td>" << tris.size() << "</td></tr>"
           << "<tr><td>Material</td><td>" << mn[std::clamp(mat_index, 0, 2)] << "</td></tr>"
           << "<tr><td>Bounces</td><td>" << max_bounces << "</td></tr>"
           << "<tr><td>Render</td><td>" << static_cast<int>(last_ms + 0.5) << " ms (" << fps << " fps)</td></tr>"
           << "</table>";
        return os.str();
    }
};

static Engine LOCAL_ENGINE;
static constexpr size_t MAX_CACHED_ENGINES = 16;
static std::mutex USERS_MTX;
static std::list<std::string> USER_LRU;
static std::unordered_map<std::string, std::shared_ptr<Engine>> USER_ENGINES;

static std::shared_ptr<Engine> get_user_engine(const std::string& user) {
    if (user.empty() || user == "local") return std::shared_ptr<Engine>(&LOCAL_ENGINE, [](Engine*) {});
    std::lock_guard<std::mutex> lk(USERS_MTX);
    auto it = USER_ENGINES.find(user);
    if (it != USER_ENGINES.end()) {
        USER_LRU.remove(user);
        USER_LRU.push_front(user);
        return it->second;
    }
    if (USER_ENGINES.size() >= MAX_CACHED_ENGINES) {
        std::string evict = USER_LRU.back();
        USER_LRU.pop_back();
        USER_ENGINES.erase(evict);
    }
    auto eng = std::make_shared<Engine>();
    USER_LRU.push_front(user);
    USER_ENGINES[user] = eng;
    return eng;
}

#ifndef _WIN32
static aws::S3Client S3;
static std::string SESSION_SECRET;
static constexpr int SESSION_TTL = 7 * 24 * 3600;

static void init_auth_and_s3() {
    const char* b = std::getenv("S3_BUCKET");
    const char* r = std::getenv("AWS_REGION");
    if (b && *b) S3.bucket = b;
    S3.region = (r && *r) ? r : "ap-southeast-2";
    const char* sec = std::getenv("SESSION_SECRET");
    if (sec && *sec) {
        SESSION_SECRET = sec;
        return;
    }
    std::ifstream in(".secret", std::ios::binary);
    if (in) {
        std::getline(in, SESSION_SECRET);
        while (!SESSION_SECRET.empty() && (SESSION_SECRET.back() == '\r' || SESSION_SECRET.back() == '\n')) SESSION_SECRET.pop_back();
    }
    if (SESSION_SECRET.empty()) {
        SESSION_SECRET = aws::random_hex(32);
        std::ofstream out(".secret", std::ios::binary | std::ios::trunc);
        if (out) out << SESSION_SECRET;
    }
}

static std::string sanitize_user(const std::string& raw) {
    std::string out;
    for (char ch : raw) {
        char lc = (ch >= 'A' && ch <= 'Z') ? static_cast<char>(ch - 'A' + 'a') : ch;
        if ((lc >= 'a' && lc <= 'z') || (lc >= '0' && lc <= '9') || lc == '_' || lc == '-') {
            if (out.size() < 32) out.push_back(lc);
        }
    }
    return out.size() >= 2 ? out : "";
}

static std::string sign_session(const std::string& user) {
    int64_t exp = static_cast<int64_t>(std::time(nullptr)) + SESSION_TTL;
    std::string payload = user + "." + std::to_string(exp);
    return payload + "." + aws::hmac_sha256_hex(SESSION_SECRET, payload);
}

static std::string verify_session(const std::string& tok) {
    size_t d1 = tok.find('.');
    if (d1 == std::string::npos) return "";
    size_t d2 = tok.find('.', d1 + 1);
    if (d2 == std::string::npos) return "";
    std::string user = sanitize_user(tok.substr(0, d1));
    std::string exp_s = tok.substr(d1 + 1, d2 - d1 - 1);
    std::string sig = tok.substr(d2 + 1);
    if (user.empty()) return "";
    int64_t exp = std::strtoll(exp_s.c_str(), nullptr, 10);
    if (exp < static_cast<int64_t>(std::time(nullptr))) return "";
    std::string expected = aws::hmac_sha256_hex(SESSION_SECRET, tok.substr(0, d2));
    return aws::const_time_eq(sig, expected) ? user : "";
}

static std::string cookie_get(const std::string& hdr, const std::string& name) {
    std::string pat = name + "=";
    size_t pos = hdr.find(pat);
    while (pos != std::string::npos) {
        if (pos == 0 || hdr[pos - 1] == ' ' || hdr[pos - 1] == ';') {
            size_t start = pos + pat.size();
            size_t end = hdr.find(';', start);
            std::string val = (end == std::string::npos) ? hdr.substr(start) : hdr.substr(start, end - start);
            while (!val.empty() && (val.back() == ' ' || val.back() == '\r' || val.back() == '\n')) val.pop_back();
            return val;
        }
        pos = hdr.find(pat, pos + 1);
    }
    return "";
}
#endif

// Extracts one value from a URL-encoded request body.
static std::string get_param(const std::string& body, const char* key) {
    size_t pos = 0, klen = std::strlen(key);
    while (pos < body.size()) {
        size_t amp = body.find('&', pos);
        if (amp == std::string::npos) amp = body.size();
        size_t eq = body.find('=', pos);
        if (eq != std::string::npos && eq < amp && eq - pos == klen && std::memcmp(&body[pos], key, klen) == 0)
            return body.substr(eq + 1, amp - eq - 1);
        pos = amp + 1;
    }
    return "";
}

// Separates the route path from the query string.
static void split_query(const std::string& full, std::string& route, std::string& query) {
    size_t q = full.find('?');
    route = (q == std::string::npos) ? full : full.substr(0, q);
    query = (q == std::string::npos) ? "" : full.substr(q + 1);
}

// Filters a model name to safe characters and rejects traversal paths.
static std::string sanitize_model_name(const std::string& raw) {
    if (raw.empty() || raw[0] == '.' || raw.find("..") != std::string::npos) return "";
    std::string out;
    for (size_t i = 0; i < raw.size() && out.size() < MAX_NAME_LEN; ++i) {
        char ch = raw[i];
        bool ok = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                  (ch >= '0' && ch <= '9') || ch == '.' || ch == '_' || ch == '-';
        if (ok) out.push_back(ch);
    }
    return (!out.empty() && out[0] != '.') ? out : "";
}

// Saves a validated triangle buffer into the local model directory.
static bool save_library_model(const std::string& name, const std::vector<uint8_t>& data) {
    if (name.empty() || data.size() < 36 || data.size() % 36 != 0 || data.size() / 36 > MAX_TRIS) return false;
    std::error_code ec;
    std::filesystem::create_directories(MODEL_DIR, ec);
    if (ec) return false;
    int count = 0;
    for (auto it = std::filesystem::directory_iterator(MODEL_DIR, ec); !ec && it != std::filesystem::directory_iterator(); ++it) {
        if (it->is_regular_file() && ++count >= MAX_MODELS && it->path().filename().string() != name) return false;
    }
    std::ofstream f(std::string(MODEL_DIR) + "/" + name, std::ios::binary | std::ios::trunc);
    if (!f) return false;
    f.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
    return static_cast<bool>(f);
}

// Loads a stored triangle buffer from the local model directory.
static bool load_library_model(const std::string& name, std::vector<uint8_t>& out) {
    if (name.empty()) return false;
    std::ifstream f(std::string(MODEL_DIR) + "/" + name, std::ios::binary | std::ios::ate);
    if (!f) return false;
    std::streamsize sz = f.tellg();
    if (sz < 36 || static_cast<size_t>(sz) > MAX_BODY || sz % 36 != 0) return false;
    f.seekg(0);
    out.resize(static_cast<size_t>(sz));
    return static_cast<bool>(f.read(reinterpret_cast<char*>(out.data()), sz));
}

// Builds the scrollable model library HTML from S3 (when enabled) or local filenames.
static std::string library_html(const std::string& user) {
#ifndef _WIN32
    if (S3.enabled()) {
        std::vector<std::string> raw_names;
        S3.list_keys("models/" + user + "/", MAX_MODELS, raw_names);
        std::vector<std::string> names;
        for (const auto& rn : raw_names) {
            std::string s = sanitize_model_name(rn);
            if (!s.empty()) names.push_back(s);
        }
        if (names.empty()) return "<div class='lib-empty'>No stored models</div>";
        std::ostringstream os;
        for (const auto& n : names) os << "<button type='button' class='lib-item' onclick=\"loadLibraryModel('" << n << "')\">" << n << "</button>";
        return os.str();
    }
#endif
    (void)user;
    std::error_code ec;
    std::filesystem::create_directories(MODEL_DIR, ec);
    std::vector<std::string> names;
    for (auto it = std::filesystem::directory_iterator(MODEL_DIR, ec); !ec && it != std::filesystem::directory_iterator(); ++it) {
        if (!it->is_regular_file()) continue;
        std::string safe = sanitize_model_name(it->path().filename().string());
        if (!safe.empty()) names.push_back(safe);
        if (static_cast<int>(names.size()) >= MAX_MODELS) break;
    }
    std::sort(names.begin(), names.end());
    if (names.empty()) return "<div class='lib-empty'>No stored models</div>";
    std::ostringstream os;
    for (const auto& n : names) {
        os << "<button type='button' class='lib-item' onclick=\"loadLibraryModel('" << n << "')\">" << n << "</button>";
    }
    return os.str();
}

struct HttpReq {
    std::string meth;
    std::string path;
    std::string cookie;
    bool accept_gzip = false;
    bool keep_alive = true;
    std::vector<uint8_t> body;
};

static std::string to_lower_ascii(std::string s) {
    for (char& c : s) if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    return s;
}

// Sends an HTTP/1.1 response with optional gzip compression and keep-alive.
static void send_http(SocketHandle c, const char* st, const char* ct, const void* d, size_t len,
                      const char* ex = nullptr, bool keep_alive = true, bool try_gzip = false) {
    const void* payload = d;
    size_t plen = len;
#ifndef _WIN32
    std::vector<uint8_t> gz;
    bool is_gz = false;
    if (try_gzip && len > 1024) {
        gz = aws::gzip_compress(d, len);
        if (!gz.empty() && gz.size() < len) {
            payload = gz.data();
            plen = gz.size();
            is_gz = true;
        }
    }
#endif
    std::ostringstream h;
    h << "HTTP/1.1 " << st << "\r\nContent-Type: " << ct << "\r\nContent-Length: " << plen
      << "\r\nAccess-Control-Allow-Origin: *\r\nAccess-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
      << "Access-Control-Allow-Headers: Content-Type, HX-Request, HX-Target, HX-Current-URL, HX-Trigger\r\n"
      << "Access-Control-Allow-Private-Network: true\r\nAccess-Control-Expose-Headers: HX-Trigger\r\n"
      << "Cache-Control: no-store\r\nConnection: " << (keep_alive ? "keep-alive" : "close") << "\r\n";
#ifndef _WIN32
    if (is_gz) h << "Content-Encoding: gzip\r\n";
#endif
    if (ex) h << ex;
    h << "\r\n";
    std::string hs = h.str();
    if (send(c, hs.data(), static_cast<int>(hs.size()), 0) <= 0) return;
    const char* p = static_cast<const char*>(payload);
    for (size_t s = 0; s < plen;) {
        int n = send(c, p + s, static_cast<int>(std::min<size_t>(plen - s, 65536)), 0);
        if (n <= 0) break;
        s += static_cast<size_t>(n);
    }
}

// Reads one HTTP request from a keep-alive buffer, preserving pipelined tail bytes.
static bool read_req(SocketHandle c, std::string& rx_buf, HttpReq& req) {
    req = HttpReq{};
    char buf[4096];
    size_t he = std::string::npos;
    while ((he = rx_buf.find("\r\n\r\n")) == std::string::npos) {
        if (rx_buf.size() > 32768) return false;
        int n = recv(c, buf, sizeof(buf), 0);
        if (n <= 0) return false;
        rx_buf.append(buf, static_cast<size_t>(n));
    }
    std::string hdr = rx_buf.substr(0, he);
    std::string lhdr = to_lower_ascii(hdr);
    size_t cl = 0, cp = lhdr.find("content-length:");
    if (cp != std::string::npos) cl = static_cast<size_t>(std::strtoul(lhdr.c_str() + cp + 15, nullptr, 10));
    if (cl > MAX_BODY) return false;
    size_t need = he + 4 + cl;
    while (rx_buf.size() < need) {
        int n = recv(c, buf, sizeof(buf), 0);
        if (n <= 0) return false;
        rx_buf.append(buf, static_cast<size_t>(n));
    }
    req.body.assign(rx_buf.begin() + static_cast<std::ptrdiff_t>(he + 4),
                    rx_buf.begin() + static_cast<std::ptrdiff_t>(need));
    rx_buf.erase(0, need);

    std::istringstream ls(hdr);
    std::string ver;
    ls >> req.meth >> req.path >> ver;
    req.keep_alive = (ver != "HTTP/1.0");
    if (lhdr.find("connection: close") != std::string::npos) req.keep_alive = false;
    size_t ae = lhdr.find("accept-encoding:");
    if (ae != std::string::npos) {
        size_t aee = lhdr.find('\n', ae);
        if (lhdr.substr(ae, aee == std::string::npos ? std::string::npos : aee - ae).find("gzip") != std::string::npos)
            req.accept_gzip = true;
    }
    size_t ck = lhdr.find("cookie:");
    if (ck != std::string::npos) {
        size_t cke = hdr.find('\n', ck);
        req.cookie = hdr.substr(ck + 7, cke == std::string::npos ? std::string::npos : cke - (ck + 7));
    }
    return !req.meth.empty() && !req.path.empty();
}

// Routes GET and POST requests over HTTP/1.1 keep-alive for UI, auth, S3 library, and rendering.
static void handle_client(SocketHandle c) {
    std::string rx_buf;
    HttpReq req;
    while (read_req(c, rx_buf, req)) {
        std::string path, query;
        split_query(req.path, path, query);
        std::string bstr(reinterpret_cast<const char*>(req.body.data()), req.body.size());
        bool ka = req.keep_alive;
        bool gz = req.accept_gzip;

        if (req.meth == "OPTIONS") {
            send_http(c, "204 No Content", "text/plain", "", 0, nullptr, ka, false);
        } else if (req.meth == "GET" && (path == "/" || path == "/index.html")) {
            std::ifstream f("whitted_viewer.html", std::ios::binary);
            std::ostringstream ss; ss << f.rdbuf();
            std::string s = ss.str();
            send_http(c, "200 OK", "text/html; charset=utf-8", s.data(), s.size(), nullptr, ka, gz);
#ifndef _WIN32
        } else if (req.meth == "GET" && path == "/api/me") {
            std::string u = S3.enabled() ? verify_session(cookie_get(req.cookie, "whitted_session")) : "local";
            if (u.empty()) {
                send_http(c, "401 Unauthorized", "application/json; charset=utf-8", "{\"user\":null}", 13, nullptr, ka, false);
            } else {
                std::string j = "{\"user\":\"" + u + "\"}";
                send_http(c, "200 OK", "application/json; charset=utf-8", j.data(), j.size(), nullptr, ka, false);
            }
        } else if (req.meth == "POST" && path == "/api/register" && S3.enabled()) {
            std::string u = sanitize_user(aws::json_get_str(bstr, "username"));
            std::string pw = aws::json_get_str(bstr, "password");
            if (u.empty() || pw.size() < 4) {
                std::string e = "{\"error\":\"Username >=2 chars [a-z0-9_-], password >=4 chars\"}";
                send_http(c, "400 Bad Request", "application/json; charset=utf-8", e.data(), e.size(), nullptr, ka, false);
            } else {
                std::string existing; long code = 0;
                if (S3.get_object("users/" + u + ".json", existing, code) && code == 200) {
                    std::string e = "{\"error\":\"Username already exists\"}";
                    send_http(c, "409 Conflict", "application/json; charset=utf-8", e.data(), e.size(), nullptr, ka, false);
                } else {
                    std::string salt = aws::random_hex(16);
                    std::string rec = "{\"salt\":\"" + salt + "\",\"pw_hash\":\"" + aws::pbkdf2_hex(pw, salt) + "\"}";
                    long pcode = 0;
                    S3.put_object("users/" + u + ".json", rec.data(), rec.size(), "application/json", pcode);
                    std::string hdr = "Set-Cookie: whitted_session=" + sign_session(u) + "; HttpOnly; Path=/; SameSite=Lax; Max-Age=" + std::to_string(SESSION_TTL) + "\r\n";
                    std::string j = "{\"user\":\"" + u + "\"}";
                    send_http(c, "200 OK", "application/json; charset=utf-8", j.data(), j.size(), hdr.c_str(), ka, false);
                }
            }
        } else if (req.meth == "POST" && path == "/api/login" && S3.enabled()) {
            std::string u = sanitize_user(aws::json_get_str(bstr, "username"));
            std::string pw = aws::json_get_str(bstr, "password");
            std::string rec; long code = 0;
            if (u.empty() || pw.empty() || !S3.get_object("users/" + u + ".json", rec, code) || code != 200) {
                std::string e = "{\"error\":\"Wrong username or password\"}";
                send_http(c, "401 Unauthorized", "application/json; charset=utf-8", e.data(), e.size(), nullptr, ka, false);
            } else {
                std::string salt = aws::json_get_str(rec, "salt");
                std::string pwh = aws::json_get_str(rec, "pw_hash");
                if (!aws::const_time_eq(aws::pbkdf2_hex(pw, salt), pwh)) {
                    std::string e = "{\"error\":\"Wrong username or password\"}";
                    send_http(c, "401 Unauthorized", "application/json; charset=utf-8", e.data(), e.size(), nullptr, ka, false);
                } else {
                    std::string hdr = "Set-Cookie: whitted_session=" + sign_session(u) + "; HttpOnly; Path=/; SameSite=Lax; Max-Age=" + std::to_string(SESSION_TTL) + "\r\n";
                    std::string j = "{\"user\":\"" + u + "\"}";
                    send_http(c, "200 OK", "application/json; charset=utf-8", j.data(), j.size(), hdr.c_str(), ka, false);
                }
            }
        } else if (req.meth == "POST" && path == "/api/logout") {
            std::string hdr = "Set-Cookie: whitted_session=; HttpOnly; Path=/; SameSite=Lax; Max-Age=0\r\n";
            send_http(c, "200 OK", "application/json; charset=utf-8", "{\"ok\":true}", 11, hdr.c_str(), ka, false);
#endif
        } else {
            std::string user = "local";
#ifndef _WIN32
            if (S3.enabled()) {
                user = verify_session(cookie_get(req.cookie, "whitted_session"));
                if (user.empty()) {
                    send_http(c, "401 Unauthorized", "text/plain", "Unauthorized", 12, nullptr, ka, false);
                    if (!ka) break;
                    continue;
                }
            }
#endif
            auto eng = get_user_engine(user);
            if (req.meth == "GET" && path == "/api/stats") {
                std::string s = eng->stats_html();
                send_http(c, "200 OK", "text/html; charset=utf-8", s.data(), s.size(), nullptr, ka, false);
            } else if (req.meth == "GET" && path == "/api/library") {
                std::string h = library_html(user);
                send_http(c, "200 OK", "text/html; charset=utf-8", h.data(), h.size(), nullptr, ka, false);
            } else if (req.meth == "GET" && path == "/api/library/get") {
                std::string name = sanitize_model_name(get_param(query, "name"));
#ifndef _WIN32
                if (S3.enabled()) {
                    std::string data; long code = 0;
                    if (!name.empty() && S3.get_object("models/" + user + "/" + name, data, code) && code == 200) {
                        send_http(c, "200 OK", "application/octet-stream", data.data(), data.size(), nullptr, ka, gz);
                    } else {
                        send_http(c, "404 Not Found", "text/plain", "Not found", 9, nullptr, ka, false);
                    }
                } else
#endif
                {
                    std::vector<uint8_t> model_data;
                    if (load_library_model(name, model_data)) {
                        send_http(c, "200 OK", "application/octet-stream", model_data.data(), model_data.size(), nullptr, ka, gz);
                    } else {
                        send_http(c, "404 Not Found", "text/plain", "Not found", 9, nullptr, ka, false);
                    }
                }
            } else if (req.meth == "POST" && path == "/api/library/save") {
                std::string name = sanitize_model_name(get_param(query, "name"));
                bool ok = (!name.empty() && req.body.size() >= 36 && req.body.size() % 36 == 0 && req.body.size() / 36 <= MAX_TRIS);
#ifndef _WIN32
                if (S3.enabled() && ok) {
                    long pcode = 0;
                    ok = S3.put_object("models/" + user + "/" + name, req.body.data(), req.body.size(), "application/octet-stream", pcode) && pcode == 200;
                } else if (ok) {
                    ok = save_library_model(name, req.body);
                }
#else
                if (ok) ok = save_library_model(name, req.body);
#endif
                std::string h = library_html(user);
                send_http(c, ok ? "200 OK" : "400 Bad Request", "text/html; charset=utf-8", h.data(), h.size(), nullptr, ka, false);
            } else if (req.meth == "GET" && path == "/api/frame.bin") {
                std::vector<uint8_t> out;
                {
                    std::lock_guard<std::mutex> lk(eng->mtx);
                    out.resize(12 + eng->rgba.size());
                    int32_t hdr[3] = {FRAME_W, FRAME_H, eng->frame_id};
                    std::memcpy(out.data(), hdr, 12);
                    std::memcpy(out.data() + 12, eng->rgba.data(), eng->rgba.size());
                }
                send_http(c, "200 OK", "application/octet-stream", out.data(), out.size(), nullptr, ka, gz);
            } else if (req.meth == "POST" && path == "/api/camera") {
                bool want_frame = (get_param(query, "frame") == "1");
                std::vector<uint8_t> out;
                {
                    std::lock_guard<std::mutex> lk(eng->mtx);
                    std::string y = get_param(bstr, "yaw"), p = get_param(bstr, "pitch"), d = get_param(bstr, "dist");
                    if (!y.empty()) eng->yaw = std::stof(y);
                    if (!p.empty()) eng->pitch = std::clamp(std::stof(p), 0.04f, 1.45f);
                    if (!d.empty()) eng->cam_dist = std::clamp(std::stof(d), 2.0f, 14.0f);
                    eng->render_locked();
                    if (want_frame) {
                        out.resize(12 + eng->rgba.size());
                        int32_t hdr[3] = {FRAME_W, FRAME_H, eng->frame_id};
                        std::memcpy(out.data(), hdr, 12);
                        std::memcpy(out.data() + 12, eng->rgba.data(), eng->rgba.size());
                    }
                }
                if (want_frame) {
                    send_http(c, "200 OK", "application/octet-stream", out.data(), out.size(), nullptr, ka, gz);
                } else {
                    send_http(c, "200 OK", "text/plain", "ok", 2, "HX-Trigger: frameReady\r\n", ka, false);
                }
            } else if (req.meth == "POST" && path == "/api/camera/reset") {
                { std::lock_guard<std::mutex> lk(eng->mtx); eng->yaw = 0.45f; eng->pitch = 0.30f; eng->cam_dist = 5.2f; eng->render_locked(); }
                std::string r = eng->stats_html();
                send_http(c, "200 OK", "text/html; charset=utf-8", r.data(), r.size(), "HX-Trigger: frameReady\r\n", ka, false);
            } else if (req.meth == "POST" && path == "/api/bounces") {
                { std::lock_guard<std::mutex> lk(eng->mtx); std::string b = get_param(bstr, "bounces"); if (!b.empty()) eng->max_bounces = std::clamp(std::stoi(b), 0, MAX_BOUNCES); eng->render_locked(); }
                std::string r = eng->stats_html();
                send_http(c, "200 OK", "text/html; charset=utf-8", r.data(), r.size(), "HX-Trigger: frameReady\r\n", ka, false);
            } else if (req.meth == "POST" && path == "/api/material") {
                { std::lock_guard<std::mutex> lk(eng->mtx); std::string m = get_param(bstr, "mat_index"); if (!m.empty()) eng->mat_index = std::clamp(std::stoi(m), 0, 2); eng->render_locked(); }
                std::string r = eng->stats_html();
                send_http(c, "200 OK", "text/html; charset=utf-8", r.data(), r.size(), "HX-Trigger: frameReady\r\n", ka, false);
            } else if (req.meth == "POST" && path == "/api/import") {
                bool ok = (req.body.size() >= 36 && req.body.size() % 36 == 0 && req.body.size() / 36 <= MAX_TRIS);
                if (ok) {
                    std::string name = sanitize_model_name(get_param(query, "name"));
                    size_t n = req.body.size() / 36;
                    std::vector<Tri> loaded(n);
                    for (size_t i = 0; i < n; ++i) {
                        float f[9]{};
                        std::memcpy(f, req.body.data() + i * 36, 36);
                        loaded[i] = {v3(f[0], f[1], f[2]), v3(f[3], f[4], f[5]), v3(f[6], f[7], f[8]), v3(0, 1, 0)};
                    }
                    fit_mesh_to_plane(loaded);
                    std::vector<BvhNode> bvh;
                    build_bvh(loaded, bvh);
                    std::lock_guard<std::mutex> lk(eng->mtx);
                    eng->tris = std::move(loaded);
                    eng->nodes = std::move(bvh);
                    eng->model_name = name.empty() ? "Imported glTF" : name;
                    eng->render_locked();
                }
                std::string r = eng->stats_html();
                send_http(c, ok ? "200 OK" : "400 Bad Request", "text/html; charset=utf-8", r.data(), r.size(), ok ? "HX-Trigger: frameReady\r\n" : nullptr, ka, false);
            } else {
                send_http(c, "404 Not Found", "text/plain", "Not found", 9, nullptr, ka, false);
            }
        }
        if (!ka) break;
    }
    close_sock(c);
}

// Starts the HTTP/1.1 keep-alive server and spawns a thread for each client.
int main() {
#ifdef _WIN32
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return 1;
    uint16_t port = 8766;
    uint32_t bind_ip = INADDR_LOOPBACK;
#else
    std::signal(SIGPIPE, SIG_IGN);
    curl_global_init(CURL_GLOBAL_DEFAULT);
    init_auth_and_s3();
    const char* penv = std::getenv("PORT");
    uint16_t port = (penv && *penv) ? static_cast<uint16_t>(std::atoi(penv)) : 8766;
    uint32_t bind_ip = (penv && *penv) ? INADDR_ANY : INADDR_LOOPBACK;
#endif
    SocketHandle srv = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (srv == INVALID_SOCKET) {
#ifdef _WIN32
        WSACleanup();
#endif
        return 1;
    }
    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family = AF_INET; addr.sin_addr.s_addr = htonl(bind_ip); addr.sin_port = htons(port);
    if (bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR || listen(srv, 64) == SOCKET_ERROR) {
        close_sock(srv);
#ifdef _WIN32
        WSACleanup();
#endif
        return 1;
    }
    std::cout << "Whitted C++ Server listening on port " << port << "\n" << std::flush;
    while (true) {
        SocketHandle c = accept(srv, nullptr, nullptr);
        if (c != INVALID_SOCKET) {
#ifndef _WIN32
            int nd = 1;
            setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));
#endif
            std::thread(handle_client, c).detach();
        }
    }
    return 0;
}
