// This program renders 3D models on a checkerboard plane with a Whitted ray tracer.

#define _CRT_SECURE_NO_WARNINGS
#include <winsock2.h>
#include <ws2tcpip.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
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

static Engine ENGINE;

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

// Builds the scrollable model library HTML from stored filenames.
static std::string library_html() {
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

// Sends an HTTP response with CORS headers and its body over a socket.
static void send_http(SOCKET c, const char* st, const char* ct, const void* d, size_t len, const char* ex = nullptr) {
    std::ostringstream h;
    h << "HTTP/1.1 " << st << "\r\nContent-Type: " << ct << "\r\nContent-Length: " << len
      << "\r\nAccess-Control-Allow-Origin: *\r\nAccess-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
      << "Access-Control-Allow-Headers: Content-Type, HX-Request, HX-Target, HX-Current-URL, HX-Trigger\r\n"
      << "Access-Control-Allow-Private-Network: true\r\nAccess-Control-Expose-Headers: HX-Trigger\r\n"
      << "Cache-Control: no-store\r\nConnection: close\r\n" << (ex ? ex : "") << "\r\n";
    std::string hs = h.str();
    if (send(c, hs.data(), static_cast<int>(hs.size()), 0) <= 0) return;
    const char* p = static_cast<const char*>(d);
    for (size_t s = 0; s < len;) {
        int n = send(c, p + s, static_cast<int>(std::min<size_t>(len - s, 65536)), 0);
        if (n <= 0) break;
        s += static_cast<size_t>(n);
    }
}

// Reads HTTP headers and the request body from a client socket.
static bool read_req(SOCKET c, std::string& meth, std::string& path, std::vector<uint8_t>& body) {
    std::string raw;
    char buf[4096];
    size_t he = std::string::npos;
    for (int i = 0; i < 32 && (he = raw.find("\r\n\r\n")) == std::string::npos; ++i) {
        int n = recv(c, buf, sizeof(buf), 0);
        if (n <= 0) return false;
        raw.append(buf, static_cast<size_t>(n));
    }
    if (he == std::string::npos) return false;
    std::string hdr = raw.substr(0, he);
    size_t cl = 0, cp = hdr.find("Content-Length:");
    if (cp == std::string::npos) cp = hdr.find("content-length:");
    if (cp != std::string::npos) cl = static_cast<size_t>(std::strtoul(hdr.c_str() + cp + 15, nullptr, 10));
    if (cl > MAX_BODY) return false;
    body.assign(raw.begin() + static_cast<std::ptrdiff_t>(he + 4), raw.end());
    while (body.size() < cl) {
        int n = recv(c, buf, sizeof(buf), 0);
        if (n <= 0) break;
        body.insert(body.end(), buf, buf + std::min(static_cast<size_t>(n), cl - body.size()));
    }
    std::istringstream ls(hdr);
    ls >> meth >> path;
    return !meth.empty() && !path.empty();
}

// Routes GET and POST requests for rendering, camera, materials, and model imports.
static void handle_client(SOCKET c) {
    std::string meth, full_path, path, query;
    std::vector<uint8_t> body;
    if (!read_req(c, meth, full_path, body)) { closesocket(c); return; }
    split_query(full_path, path, query);
    std::string bstr(reinterpret_cast<const char*>(body.data()), body.size());

    if (meth == "OPTIONS") {
        send_http(c, "204 No Content", "text/plain", "", 0);
    } else if (meth == "GET" && (path == "/" || path == "/index.html")) {
        std::ifstream f("whitted_viewer.html", std::ios::binary);
        std::ostringstream ss; ss << f.rdbuf();
        std::string s = ss.str();
        send_http(c, "200 OK", "text/html; charset=utf-8", s.data(), s.size());
    } else if (meth == "GET" && path == "/api/stats") {
        std::string s = ENGINE.stats_html();
        send_http(c, "200 OK", "text/html; charset=utf-8", s.data(), s.size());
    } else if (meth == "GET" && path == "/api/library") {
        std::string h = library_html();
        send_http(c, "200 OK", "text/html; charset=utf-8", h.data(), h.size());
    } else if (meth == "GET" && path == "/api/library/get") {
        std::vector<uint8_t> model_data;
        std::string name = sanitize_model_name(get_param(query, "name"));
        if (load_library_model(name, model_data)) {
            send_http(c, "200 OK", "application/octet-stream", model_data.data(), model_data.size());
        } else {
            send_http(c, "404 Not Found", "text/plain", "Not found", 9);
        }
    } else if (meth == "POST" && path == "/api/library/save") {
        std::string name = sanitize_model_name(get_param(query, "name"));
        bool ok = save_library_model(name, body);
        std::string h = library_html();
        send_http(c, ok ? "200 OK" : "400 Bad Request", "text/html; charset=utf-8", h.data(), h.size());
    } else if (meth == "GET" && path == "/api/frame.bin") {
        std::vector<uint8_t> out;
        {
            std::lock_guard<std::mutex> lk(ENGINE.mtx);
            out.resize(12 + ENGINE.rgba.size());
            int32_t hdr[3] = {FRAME_W, FRAME_H, ENGINE.frame_id};
            std::memcpy(out.data(), hdr, 12);
            std::memcpy(out.data() + 12, ENGINE.rgba.data(), ENGINE.rgba.size());
        }
        send_http(c, "200 OK", "application/octet-stream", out.data(), out.size());
    } else if (meth == "POST" && path == "/api/camera") {
        std::lock_guard<std::mutex> lk(ENGINE.mtx);
        std::string y = get_param(bstr, "yaw"), p = get_param(bstr, "pitch"), d = get_param(bstr, "dist");
        if (!y.empty()) ENGINE.yaw = std::stof(y);
        if (!p.empty()) ENGINE.pitch = std::clamp(std::stof(p), 0.04f, 1.45f);
        if (!d.empty()) ENGINE.cam_dist = std::clamp(std::stof(d), 2.0f, 14.0f);
        ENGINE.render_locked();
        send_http(c, "200 OK", "text/plain", "ok", 2, "HX-Trigger: frameReady\r\n");
    } else if (meth == "POST" && path == "/api/camera/reset") {
        { std::lock_guard<std::mutex> lk(ENGINE.mtx); ENGINE.yaw = 0.45f; ENGINE.pitch = 0.30f; ENGINE.cam_dist = 5.2f; ENGINE.render_locked(); }
        std::string r = ENGINE.stats_html();
        send_http(c, "200 OK", "text/html; charset=utf-8", r.data(), r.size(), "HX-Trigger: frameReady\r\n");
    } else if (meth == "POST" && path == "/api/bounces") {
        { std::lock_guard<std::mutex> lk(ENGINE.mtx); std::string b = get_param(bstr, "bounces"); if (!b.empty()) ENGINE.max_bounces = std::clamp(std::stoi(b), 0, MAX_BOUNCES); ENGINE.render_locked(); }
        std::string r = ENGINE.stats_html();
        send_http(c, "200 OK", "text/html; charset=utf-8", r.data(), r.size(), "HX-Trigger: frameReady\r\n");
    } else if (meth == "POST" && path == "/api/material") {
        { std::lock_guard<std::mutex> lk(ENGINE.mtx); std::string m = get_param(bstr, "mat_index"); if (!m.empty()) ENGINE.mat_index = std::clamp(std::stoi(m), 0, 2); ENGINE.render_locked(); }
        std::string r = ENGINE.stats_html();
        send_http(c, "200 OK", "text/html; charset=utf-8", r.data(), r.size(), "HX-Trigger: frameReady\r\n");
    } else if (meth == "POST" && path == "/api/import") {
        bool ok = (body.size() >= 36 && body.size() % 36 == 0 && body.size() / 36 <= MAX_TRIS);
        if (ok) {
            std::string name = sanitize_model_name(get_param(query, "name"));
            size_t n = body.size() / 36;
            std::vector<Tri> loaded(n);
            for (size_t i = 0; i < n; ++i) {
                float f[9]{};
                std::memcpy(f, body.data() + i * 36, 36);
                loaded[i] = {v3(f[0], f[1], f[2]), v3(f[3], f[4], f[5]), v3(f[6], f[7], f[8]), v3(0, 1, 0)};
            }
            fit_mesh_to_plane(loaded);
            std::vector<BvhNode> bvh;
            build_bvh(loaded, bvh);
            std::lock_guard<std::mutex> lk(ENGINE.mtx);
            ENGINE.tris = std::move(loaded);
            ENGINE.nodes = std::move(bvh);
            ENGINE.model_name = name.empty() ? "Imported glTF" : name;
            ENGINE.render_locked();
        }
        std::string r = ENGINE.stats_html();
        send_http(c, ok ? "200 OK" : "400 Bad Request", "text/html; charset=utf-8", r.data(), r.size(), ok ? "HX-Trigger: frameReady\r\n" : nullptr);
    } else {
        send_http(c, "404 Not Found", "text/plain", "Not found", 9);
    }
    closesocket(c);
}

// Starts the local HTTP server and spawns a thread for each client.
int main() {
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return 1;
    SOCKET srv = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (srv == INVALID_SOCKET) { WSACleanup(); return 1; }
    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family = AF_INET; addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); addr.sin_port = htons(8766);
    if (bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR || listen(srv, 16) == SOCKET_ERROR) {
        closesocket(srv); WSACleanup(); return 1;
    }
    std::cout << "Whitted C++ Raytracer running at http://127.0.0.1:8766/\n" << std::flush;
    while (true) {
        SOCKET c = accept(srv, nullptr, nullptr);
        if (c != INVALID_SOCKET) std::thread(handle_client, c).detach();
    }
    return 0;
}
