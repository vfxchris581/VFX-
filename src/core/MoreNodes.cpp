// More of Houdini's everyday SOPs.
//   Geometry: Platonic Solids, Curve, Resample, Carve, Sweep, Revolve, Mirror, Bend (bend / twist /
//             taper), Divide (triangulate), Clean, Match Size, Ray
//   Attributes: Attribute Noise, Attribute Randomize, Attribute Promote, Attribute Transfer,
//             Attribute Blur, Connectivity, Measure, Sort, Rest Position, Point Velocity, Group Create
#include "Node.h"
#include "Noise.h"
#include "Ops.h"
#include "Volume.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <map>
#include <numeric>
#include <sstream>
#include <unordered_map>

namespace hd {
namespace {

ParmDef F(const char* n, const char* l, float d, float mn = 0, float mx = 1, const char* help = "") {
    ParmDef p; p.name = n; p.label = l; p.type = ParmType::Float; p.def[0] = d; p.min = mn; p.max = mx; p.help = help; return p;
}
ParmDef I(const char* n, const char* l, int d, int mn = 0, int mx = 10, const char* help = "") {
    ParmDef p; p.name = n; p.label = l; p.type = ParmType::Int; p.def[0] = float(d); p.min = float(mn); p.max = float(mx); p.help = help; return p;
}
ParmDef V(const char* n, const char* l, Vec3 d, float mn = -1, float mx = 1, const char* help = "") {
    ParmDef p; p.name = n; p.label = l; p.type = ParmType::Vec3; p.def[0] = d.x; p.def[1] = d.y; p.def[2] = d.z; p.min = mn; p.max = mx; p.help = help; return p;
}
ParmDef M(const char* n, const char* l, std::vector<std::string> items, int d = 0) {
    ParmDef p; p.name = n; p.label = l; p.type = ParmType::Menu; p.menu = std::move(items); p.def[0] = float(d); return p;
}
ParmDef T(const char* n, const char* l, bool d, const char* help = "") {
    ParmDef p; p.name = n; p.label = l; p.type = ParmType::Toggle; p.def[0] = d ? 1.f : 0.f; p.help = help; return p;
}
ParmDef S(const char* n, const char* l, const char* d = "", const char* help = "") {
    ParmDef p; p.name = n; p.label = l; p.type = ParmType::String; p.defStr = d; p.help = help; return p;
}
const char* kGroupHelp = "Numbers (0-5 8), or an expression (@P.y > 0, @mygroup); empty = everything";

// ------------------------------------------------------------------ shared helpers

// Builds an orthonormal frame around a unit vector.
void basis(const Vec3& a, Vec3& u, Vec3& w) {
    Vec3 h = std::fabs(a.y) < 0.9f ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
    u = normalize(cross(h, a));
    if (std::fabs(a.y) < 0.9f) u = normalize(cross(a, cross(h, a))); // u closest to "up"
    w = cross(a, u);
}

// Rodrigues rotation of v about unit axis k by angle (radians).
Vec3 rotateAbout(const Vec3& v, const Vec3& k, float ang) {
    float c = std::cos(ang), s = std::sin(ang);
    return v * c + cross(k, v) * s + k * (dot(k, v) * (1 - c));
}

// Points of prim i in order.
std::vector<int> primPts(const Geometry& g, size_t i) {
    std::vector<int> r(size_t(g.prims[i].count));
    for (int k = 0; k < g.prims[i].count; ++k) r[size_t(k)] = g.primVertex(int(i), k);
    return r;
}

// Copies attribute layouts (not values) from src into dst for both classes.
void copyLayout(const Geometry& src, Geometry& dst) {
    for (auto c : {AttribClass::Point, AttribClass::Prim})
        for (auto& [name, a] : src.attribs(c)) {
            Attrib na; na.tuple = a.tuple; std::copy(a.defaults, a.defaults + 3, na.defaults);
            dst.attribs(c)[name] = na;
        }
}
// Appends a point to dst that blends points a and b of src (t from a to b).
int lerpPoint(const Geometry& src, int a, int b, float t, Geometry& dst) {
    int id = int(dst.P.size());
    dst.P.push_back(lerp(src.P[size_t(a)], src.P[size_t(b)], t));
    for (auto& [name, at] : src.pointAttribs) {
        Attrib& o = dst.pointAttribs[name];
        for (int k = 0; k < at.tuple; ++k) {
            float va = at.data[size_t(a) * size_t(at.tuple) + size_t(k)], vb = at.data[size_t(b) * size_t(at.tuple) + size_t(k)];
            o.data.push_back(va + (vb - va) * t);
        }
    }
    return id;
}

// Simple triangle BVH for ray casts (Ray node).
struct TriBvh {
    struct Tri { Vec3 a, b, c; int prim; };
    struct NodeB { Vec3 mn, mx; int l = -1, r = -1, first = 0, count = 0; };
    std::vector<Tri> tris;
    std::vector<NodeB> nodes;
    std::vector<int> order;
    void build(const Geometry& g) {
        for (size_t i = 0; i < g.numPrims(); ++i) {
            const Prim& p = g.prims[i];
            if (!p.closed || p.count < 3) continue;
            for (int k = 1; k + 1 < p.count; ++k)
                tris.push_back({g.P[size_t(g.primVertex(int(i), 0))], g.P[size_t(g.primVertex(int(i), k))], g.P[size_t(g.primVertex(int(i), k + 1))], int(i)});
        }
        order.resize(tris.size());
        std::iota(order.begin(), order.end(), 0);
        if (tris.empty()) return;
        nodes.push_back(NodeB());
        struct Job { int n, lo, hi; };
        std::vector<Job> st{{0, 0, int(tris.size())}};
        std::vector<Vec3> cen(tris.size());
        for (size_t i = 0; i < tris.size(); ++i) cen[i] = tris[i].a + tris[i].b + tris[i].c;
        while (!st.empty()) {
            Job j = st.back(); st.pop_back();
            Vec3 mn(1e30f), mx(-1e30f), cmn(1e30f), cmx(-1e30f);
            for (int i = j.lo; i < j.hi; ++i) {
                const Tri& t = tris[size_t(order[size_t(i)])];
                for (const Vec3& p : {t.a, t.b, t.c}) { mn = vmin(mn, p); mx = vmax(mx, p); }
                cmn = vmin(cmn, cen[size_t(order[size_t(i)])]); cmx = vmax(cmx, cen[size_t(order[size_t(i)])]);
            }
            nodes[size_t(j.n)].mn = mn; nodes[size_t(j.n)].mx = mx;
            Vec3 e = cmx - cmn;
            int ax = e.x > e.y ? (e.x > e.z ? 0 : 2) : (e.y > e.z ? 1 : 2);
            if (j.hi - j.lo <= 4 || e[ax] <= 0) { nodes[size_t(j.n)].first = j.lo; nodes[size_t(j.n)].count = j.hi - j.lo; continue; }
            int mid = (j.lo + j.hi) / 2;
            std::nth_element(order.begin() + j.lo, order.begin() + mid, order.begin() + j.hi, [&](int a, int b) { return cen[size_t(a)][ax] < cen[size_t(b)][ax]; });
            int l = int(nodes.size());
            nodes.push_back(NodeB()); nodes.push_back(NodeB());
            nodes[size_t(j.n)].l = l; nodes[size_t(j.n)].r = l + 1;
            st.push_back({l, j.lo, mid}); st.push_back({l + 1, mid, j.hi});
        }
    }
    // nearest hit with t in (0, tmax]; returns t or -1
    float hit(const Vec3& o, const Vec3& d, float tmax, int& prim) const {
        if (nodes.empty()) return -1;
        float best = tmax;
        prim = -1;
        Vec3 inv(1.f / d.x, 1.f / d.y, 1.f / d.z);
        int stack[96], sp = 0;
        stack[sp++] = 0;
        while (sp) {
            const NodeB& n = nodes[size_t(stack[--sp])];
            float t0 = 0, t1 = best;
            bool in = true;
            for (int a = 0; a < 3 && in; ++a) {
                float ta = (n.mn[a] - o[a]) * inv[a], tb = (n.mx[a] - o[a]) * inv[a];
                if (ta > tb) std::swap(ta, tb);
                t0 = std::max(t0, ta); t1 = std::min(t1, tb);
                in = t0 <= t1;
            }
            if (!in) continue;
            if (n.l < 0) {
                for (int i = n.first; i < n.first + n.count; ++i) {
                    const Tri& t = tris[size_t(order[size_t(i)])];
                    Vec3 e1 = t.b - t.a, e2 = t.c - t.a, pv = cross(d, e2);
                    float det = dot(e1, pv);
                    if (std::fabs(det) < 1e-20f) continue;
                    float id = 1 / det;
                    Vec3 tv = o - t.a;
                    float u = dot(tv, pv) * id;
                    if (u < 0 || u > 1) continue;
                    Vec3 qv = cross(tv, e1);
                    float v = dot(d, qv) * id;
                    if (v < 0 || u + v > 1) continue;
                    float tt = dot(e2, qv) * id;
                    if (tt > 1e-6f && tt < best) { best = tt; prim = t.prim; }
                }
                continue;
            }
            if (sp < 94) { stack[sp++] = n.l; stack[sp++] = n.r; }
        }
        return prim >= 0 ? best : -1;
    }
};

// Polyline arc lengths: cumulative length at each vertex (closed adds the closing edge at the end).
std::vector<float> arcLengths(const Geometry& g, const std::vector<int>& pts, bool closed) {
    std::vector<float> s(pts.size() + (closed ? 1 : 0), 0.f);
    for (size_t k = 1; k < s.size(); ++k) s[k] = s[k - 1] + length(g.P[size_t(pts[k % pts.size()])] - g.P[size_t(pts[k - 1])]);
    return s;
}

// Parallel-transport frames along a polyline (tangent, normal, binormal per point).
void curveFrames(const std::vector<Vec3>& p, bool closed, std::vector<Vec3>& T, std::vector<Vec3>& N, std::vector<Vec3>& B) {
    const size_t n = p.size();
    T.assign(n, Vec3(0, 0, 1)); N.assign(n, Vec3(1, 0, 0)); B.assign(n, Vec3(0, 1, 0));
    if (n < 2) return;
    for (size_t i = 0; i < n; ++i) {
        Vec3 a = (i > 0 || closed) ? p[i] - p[(i + n - 1) % n] : Vec3(0);
        Vec3 b = (i + 1 < n || closed) ? p[(i + 1) % n] - p[i] : Vec3(0);
        Vec3 t = (length(a) > 0 ? normalize(a) : Vec3(0)) + (length(b) > 0 ? normalize(b) : Vec3(0));
        T[i] = length(t) > 1e-8f ? normalize(t) : (i ? T[i - 1] : Vec3(0, 0, 1));
    }
    // first normal: perpendicular to the tangent, as close to "up" as possible
    Vec3 up = std::fabs(T[0].y) < 0.95f ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
    B[0] = normalize(up - T[0] * dot(up, T[0]));
    N[0] = cross(B[0], T[0]);
    for (size_t i = 1; i < n; ++i) {
        Vec3 axis = cross(T[i - 1], T[i]);
        float s = length(axis);
        Vec3 b = B[i - 1];
        if (s > 1e-7f) b = rotateAbout(b, axis / s, std::atan2(s, dot(T[i - 1], T[i])));
        b = normalize(b - T[i] * dot(b, T[i]));
        B[i] = b;
        N[i] = cross(B[i], T[i]);
    }
}

// Ear-clipping triangulation of one polygon (indices into pts). Returns triangles as index triples.
std::vector<std::array<int, 3>> earClip(const Geometry& g, const std::vector<int>& pts) {
    std::vector<std::array<int, 3>> out;
    const size_t n = pts.size();
    if (n < 3) return out;
    if (n == 3) { out.push_back({pts[0], pts[1], pts[2]}); return out; }
    Vec3 nrm(0);
    for (size_t i = 0; i < n; ++i) nrm += cross(g.P[size_t(pts[i])], g.P[size_t(pts[(i + 1) % n])]);
    if (length(nrm) < 1e-20f) { for (size_t k = 1; k + 1 < n; ++k) out.push_back({pts[0], pts[k], pts[k + 1]}); return out; }
    nrm = normalize(nrm);
    Vec3 u, w;
    basis(nrm, u, w);
    std::vector<std::pair<float, float>> q(n);
    for (size_t i = 0; i < n; ++i) q[i] = {dot(g.P[size_t(pts[i])], u), dot(g.P[size_t(pts[i])], w)};
    auto cross2 = [&](size_t a, size_t b, size_t c) {
        return (q[b].first - q[a].first) * (q[c].second - q[a].second) - (q[b].second - q[a].second) * (q[c].first - q[a].first);
    };
    // orientation of the 2D polygon
    float area = 0;
    for (size_t i = 0; i < n; ++i) area += q[i].first * q[(i + 1) % n].second - q[(i + 1) % n].first * q[i].second;
    const float sign = area >= 0 ? 1.f : -1.f;
    std::vector<size_t> idx(n);
    std::iota(idx.begin(), idx.end(), 0);
    int guard = 0;
    while (idx.size() > 3 && guard++ < int(n * n)) {
        bool clipped = false;
        for (size_t k = 0; k < idx.size(); ++k) {
            size_t a = idx[(k + idx.size() - 1) % idx.size()], b = idx[k], c = idx[(k + 1) % idx.size()];
            if (cross2(a, b, c) * sign <= 0) continue; // reflex
            bool inside = false;
            for (size_t m : idx) {
                if (m == a || m == b || m == c) continue;
                if (cross2(a, b, m) * sign >= 0 && cross2(b, c, m) * sign >= 0 && cross2(c, a, m) * sign >= 0) { inside = true; break; }
            }
            if (inside) continue;
            out.push_back({pts[a], pts[b], pts[c]});
            idx.erase(idx.begin() + long(k));
            clipped = true;
            break;
        }
        if (!clipped) break; // degenerate: fan the rest
    }
    for (size_t k = 1; k + 1 < idx.size(); ++k) out.push_back({pts[idx[0]], pts[idx[k]], pts[idx[k + 1]]});
    return out;
}

// Spatial hash of points for neighbour queries.
struct PointHash {
    float cell = 1;
    std::unordered_map<int64_t, std::vector<int>> map;
    static int64_t key(int x, int y, int z) { return (int64_t(x) * 73856093) ^ (int64_t(y) * 19349663) ^ (int64_t(z) * 83492791); }
    void build(const std::vector<Vec3>& P, float c) {
        cell = std::max(c, 1e-6f);
        for (size_t i = 0; i < P.size(); ++i)
            map[key(int(std::floor(P[i].x / cell)), int(std::floor(P[i].y / cell)), int(std::floor(P[i].z / cell)))].push_back(int(i));
    }
    template <class Fn> void near(const Vec3& p, Fn&& fn) const {
        int x = int(std::floor(p.x / cell)), y = int(std::floor(p.y / cell)), z = int(std::floor(p.z / cell));
        for (int dz = -1; dz <= 1; ++dz)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    auto it = map.find(key(x + dx, y + dy, z + dz));
                    if (it != map.end()) for (int j : it->second) fn(j);
                }
    }
};

Attrib& ensureAttrib(Geometry& g, AttribClass cls, const std::string& name, int tuple) {
    if (Attrib* a = g.findAttrib(cls, name)) return *a;
    return g.addAttrib(cls, name, tuple);
}
int defaultTuple(const std::string& name) {
    return name == "P" || name == "N" || name == "Cd" || name == "v" || name == "uv" || name == "rest" || name == "up" ? 3 : 1;
}

// Reads or writes "P" through the same interface as other point attributes.
struct AttrAccess {
    Geometry& g;
    AttribClass cls;
    std::string name;
    Attrib* a = nullptr;
    bool isP = false;
    AttrAccess(Geometry& geo, AttribClass c, const std::string& n, int tupleIfNew) : g(geo), cls(c), name(n) {
        isP = n == "P" && c == AttribClass::Point;
        if (!isP) a = &ensureAttrib(g, c, n, tupleIfNew);
    }
    size_t count() const { return isP ? g.numPoints() : (cls == AttribClass::Point ? g.numPoints() : g.numPrims()); }
    int tuple() const { return isP ? 3 : a->tuple; }
    Vec3 get(size_t i) const { return isP ? g.P[i] : a->getV(i); }
    void set(size_t i, const Vec3& v) { if (isP) g.P[i] = v; else a->setV(i, v); }
};

// Output-size guard: settings that would create absurd amounts of geometry get a clear error instead of
// running the machine out of memory.
constexpr double kMaxNewPoints = 4e6;
bool tooBig(CookContext& c, double pts, const char* fix) {
    if (pts <= kMaxNewPoints) return false;
    c.error("This would create " + std::to_string(int64_t(pts)) + " points (the limit is 4 million). " + fix);
    return true;
}

// ------------------------------------------------------------------ geometry nodes

void cookPlatonic(CookContext& c) {
    Geometry& g = c.out;
    const int type = c.i("type");
    const float r = c.f("radius");
    const Vec3 ctr = c.v("t");
    std::vector<Vec3> v;
    std::vector<std::vector<int>> faces;
    const float phi = (1 + std::sqrt(5.f)) / 2;
    std::vector<Vec3> ico = {{-1, phi, 0}, {1, phi, 0}, {-1, -phi, 0}, {1, -phi, 0}, {0, -1, phi}, {0, 1, phi},
                             {0, -1, -phi}, {0, 1, -phi}, {phi, 0, -1}, {phi, 0, 1}, {-phi, 0, -1}, {-phi, 0, 1}};
    // faces of a convex vertex set whose faces are triangles: triples of mutually nearest neighbours
    auto triFaces = [](const std::vector<Vec3>& p) {
        float e = 1e30f;
        for (size_t i = 0; i < p.size(); ++i)
            for (size_t j = i + 1; j < p.size(); ++j) e = std::min(e, length(p[i] - p[j]));
        std::vector<std::vector<int>> f;
        auto adj = [&](size_t i, size_t j) { return std::fabs(length(p[i] - p[j]) - e) < e * 1e-3f; };
        for (size_t i = 0; i < p.size(); ++i)
            for (size_t j = i + 1; j < p.size(); ++j)
                for (size_t k = j + 1; k < p.size(); ++k)
                    if (adj(i, j) && adj(j, k) && adj(i, k)) f.push_back({int(i), int(j), int(k)});
        return f;
    };
    if (type == 0) { v = {{1, 1, 1}, {1, -1, -1}, {-1, 1, -1}, {-1, -1, 1}}; faces = triFaces(v); }
    else if (type == 1) {
        for (int i = 0; i < 8; ++i) v.push_back(Vec3(i & 1 ? 1.f : -1.f, i & 2 ? 1.f : -1.f, i & 4 ? 1.f : -1.f));
        faces = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
    } else if (type == 2) { v = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}; faces = triFaces(v); }
    else if (type == 3) { v = ico; faces = triFaces(v); }
    else {
        // dodecahedron: the dual of the icosahedron (a vertex per icosahedron face, a face per vertex)
        auto ifaces = triFaces(ico);
        for (auto& f : ifaces) v.push_back(normalize(ico[size_t(f[0])] + ico[size_t(f[1])] + ico[size_t(f[2])]));
        for (size_t vi = 0; vi < ico.size(); ++vi) {
            std::vector<int> around;
            for (size_t fi = 0; fi < ifaces.size(); ++fi)
                if (std::find(ifaces[fi].begin(), ifaces[fi].end(), int(vi)) != ifaces[fi].end()) around.push_back(int(fi));
            Vec3 a = normalize(ico[vi]), u, w;
            basis(a, u, w);
            std::sort(around.begin(), around.end(), [&](int x, int y) {
                return std::atan2(dot(v[size_t(x)], w), dot(v[size_t(x)], u)) < std::atan2(dot(v[size_t(y)], w), dot(v[size_t(y)], u));
            });
            faces.push_back(around);
        }
    }
    for (auto& p : v) g.addPoint(ctr + normalize(p) * r);
    for (auto f : faces) {
        // outward winding
        Vec3 cen(0), n(0);
        for (int i : f) cen += g.P[size_t(i)];
        cen = cen / float(f.size());
        for (size_t k = 0; k < f.size(); ++k) n += cross(g.P[size_t(f[k])] - cen, g.P[size_t(f[(k + 1) % f.size()])] - cen);
        if (dot(n, cen - ctr) < 0) std::reverse(f.begin(), f.end());
        g.addPrim(f);
    }
}

bool parseCoords(const std::string& s, std::vector<Vec3>& out, std::string& err) {
    std::string t = s;
    for (char& ch : t) if (ch == ',' || ch == ';' || ch == '\n' || ch == '\t') ch = ' ';
    std::istringstream is(t);
    std::vector<float> nums;
    std::string tok;
    while (is >> tok) {
        char* end = nullptr;
        float f = std::strtof(tok.c_str(), &end);
        if (!end || *end) { err = "Not a number: " + tok; return false; }
        nums.push_back(f);
    }
    if (nums.size() % 3) { err = "Give x y z for each point (the count isn't a multiple of 3)"; return false; }
    for (size_t i = 0; i + 2 < nums.size(); i += 3) out.push_back({nums[i], nums[i + 1], nums[i + 2]});
    return true;
}

void cookCurve(CookContext& c) {
    std::vector<Vec3> pts;
    std::string err;
    if (!parseCoords(c.s("coords"), pts, err)) { c.error(err); return; }
    if (pts.size() < 2) { c.error("A curve needs at least two points"); return; }
    std::vector<int> ids;
    for (auto& p : pts) ids.push_back(c.out.addPoint(p));
    c.out.addPrim(ids, c.b("closed"));
}

void cookResample(CookContext& c) {
    const Geometry& in = c.input(0);
    Geometry& g = c.out;
    copyLayout(in, g);
    g.packed = in.packed;
    const bool byCount = c.i("mode") == 1;
    const float seg = std::max(1e-4f, c.f("length"));
    const int segsWanted = std::max(1, c.i("segments"));
    {
        double est = 0;
        for (size_t pi = 0; pi < in.numPrims(); ++pi) {
            auto pts = primPts(in, pi);
            if (pts.size() < 2) continue;
            est += byCount ? segsWanted + 1 : arcLengths(in, pts, in.prims[pi].closed).back() / seg + 2;
        }
        if (tooBig(c, est, "Raise Length.")) return;
    }
    Attrib& cu = g.addAttrib(AttribClass::Point, "curveu", 1);
    (void)cu;
    for (size_t pi = 0; pi < in.numPrims(); ++pi) {
        const Prim& pr = in.prims[pi];
        std::vector<int> pts = primPts(in, pi);
        if (pts.size() < 2) continue;
        auto s = arcLengths(in, pts, pr.closed);
        const float total = s.back();
        if (total <= 0) continue;
        int nseg = byCount ? segsWanted : std::max(1, int(std::ceil(total / seg - 1e-4f)));
        const int npts = pr.closed ? nseg : nseg + 1;
        std::vector<int> ids;
        size_t e = 1;
        for (int k = 0; k < npts; ++k) {
            float target = total * float(k) / float(nseg);
            while (e + 1 < s.size() && s[e] < target) ++e;
            float len = s[e] - s[e - 1];
            float t = len > 0 ? (target - s[e - 1]) / len : 0.f;
            int id = lerpPoint(in, pts[e - 1], pts[e % pts.size()], std::clamp(t, 0.f, 1.f), g);
            ids.push_back(id);
        }
        g.syncAttribSizes();
        for (int k = 0; k < npts; ++k) g.pointAttribs["curveu"].setF(size_t(ids[size_t(k)]), float(k) / float(nseg));
        g.addPrim(ids, pr.closed);
        for (auto& [name, a] : in.primAttribs) g.primAttribs[name].appendFrom(a, pi);
    }
    g.syncAttribSizes();
}

void cookCarve(CookContext& c) {
    const Geometry& in = c.input(0);
    Geometry& g = c.out;
    copyLayout(in, g);
    float u0 = std::clamp(c.f("first"), 0.f, 1.f), u1 = std::clamp(c.f("second"), 0.f, 1.f);
    if (u1 < u0) std::swap(u0, u1);
    for (size_t pi = 0; pi < in.numPrims(); ++pi) {
        std::vector<int> pts = primPts(in, pi);
        if (pts.size() < 2) continue;
        const bool closed = in.prims[pi].closed;
        if (closed) pts.push_back(pts[0]); // carved closed shapes become open curves
        auto s = arcLengths(in, pts, false);
        const float total = s.back();
        if (total <= 0 || u1 - u0 <= 0) continue;
        const float a = u0 * total, b = u1 * total;
        std::vector<int> ids;
        auto at = [&](float target) {
            size_t e = 1;
            while (e + 1 < s.size() && s[e] < target) ++e;
            float len = s[e] - s[e - 1];
            return lerpPoint(in, pts[e - 1], pts[e], len > 0 ? std::clamp((target - s[e - 1]) / len, 0.f, 1.f) : 0.f, g);
        };
        ids.push_back(at(a));
        for (size_t k = 1; k + 1 < s.size(); ++k)
            if (s[k] > a + 1e-6f && s[k] < b - 1e-6f) ids.push_back(lerpPoint(in, pts[k], pts[k], 0, g));
        ids.push_back(at(b));
        g.addPrim(ids, false);
        for (auto& [name, at2] : in.primAttribs) g.primAttribs[name].appendFrom(at2, pi);
    }
    g.syncAttribSizes();
}

void cookSweep(CookContext& c) {
    // input 0: backbone curves; input 1 (optional): cross-section in the XY plane
    const Geometry& bb = c.input(0);
    Geometry& g = c.out;
    std::vector<Vec3> section;
    bool sectionClosed = true;
    const int shape = c.i("shape");
    const float radius = c.f("radius");
    const int div = std::max(2, c.i("divisions"));
    if (c.hasInput(1) && c.input(1).numPrims() > 0) {
        const Geometry& cs = c.input(1);
        for (int k = 0; k < cs.prims[0].count; ++k) section.push_back(cs.P[size_t(cs.primVertex(0, k))]);
        sectionClosed = cs.prims[0].closed;
    } else if (shape == 0) {
        for (int k = 0; k < div; ++k) { float a = 2 * kPi * float(k) / float(div); section.push_back(Vec3(std::cos(a), std::sin(a), 0) * radius); }
    } else if (shape == 1) {
        section = {{-radius, -radius, 0}, {radius, -radius, 0}, {radius, radius, 0}, {-radius, radius, 0}};
    } else {
        section = {{-radius, 0, 0}, {radius, 0, 0}};
        sectionClosed = false;
    }
    if (section.size() < 2) { c.error("The cross-section needs at least two points"); return; }
    const float taper = c.f("taper"), twist = radians(c.f("twist"));
    const bool caps = c.b("caps") && sectionClosed;
    if (tooBig(c, double(bb.numVertices()) * double(section.size()), "Use fewer Divisions or resample the backbone more coarsely.")) return;
    Attrib& uv = g.addAttrib(AttribClass::Point, "uv", 3);
    (void)uv;
    for (size_t pi = 0; pi < bb.numPrims(); ++pi) {
        std::vector<int> pts = primPts(bb, pi);
        if (pts.size() < 2) continue;
        const bool closed = bb.prims[pi].closed;
        std::vector<Vec3> P;
        for (int id : pts) P.push_back(bb.P[size_t(id)]);
        std::vector<Vec3> Tn, Nn, Bn;
        curveFrames(P, closed, Tn, Nn, Bn);
        auto s = arcLengths(bb, pts, closed);
        const float total = std::max(1e-8f, s.back());
        const size_t ns = section.size();
        const int base = int(g.P.size());
        for (size_t i = 0; i < P.size(); ++i) {
            float u = s[i] / total;
            float sc = 1 + (taper - 1) * u;
            float ang = twist * u;
            for (size_t k = 0; k < ns; ++k) {
                Vec3 q = section[k];
                float x = q.x * std::cos(ang) - q.y * std::sin(ang), y = q.x * std::sin(ang) + q.y * std::cos(ang);
                int id = g.addPoint(P[i] + (Nn[i] * x + Bn[i] * y) * sc);
                g.syncAttribSizes();
                g.pointAttribs["uv"].setV(size_t(id), Vec3(float(k) / float(sectionClosed ? ns : ns - 1), u, 0));
            }
        }
        const size_t rows = P.size();
        const size_t ringEdges = sectionClosed ? ns : ns - 1;
        const size_t spanEdges = closed ? rows : rows - 1;
        for (size_t i = 0; i < spanEdges; ++i)
            for (size_t k = 0; k < ringEdges; ++k) {
                int a = base + int(i * ns + k), b = base + int(i * ns + (k + 1) % ns);
                int cc = base + int(((i + 1) % rows) * ns + (k + 1) % ns), d = base + int(((i + 1) % rows) * ns + k);
                g.addPrim({a, b, cc, d}); // outward for a counter-clockwise section
            }
        if (caps && !closed) {
            std::vector<int> c0, c1;
            for (size_t k = 0; k < ns; ++k) { c0.push_back(base + int(ns - 1 - k)); c1.push_back(base + int((rows - 1) * ns + k)); }
            g.addPrim(c0);
            g.addPrim(c1);
        }
    }
    g.syncAttribSizes();
}

void cookRevolve(CookContext& c) {
    const Geometry& in = c.input(0);
    Geometry& g = c.out;
    const Vec3 o = c.v("origin");
    Vec3 axis = c.v("axis");
    if (length(axis) < 1e-8f) { c.error("The axis must not be zero"); return; }
    axis = normalize(axis);
    const int div = std::max(3, c.i("divisions"));
    const float a0 = radians(c.f("start")), a1 = radians(c.f("end"));
    const bool full = std::fabs(std::fabs(a1 - a0) - 2 * kPi) < 1e-3f;
    const int rings = full ? div : div + 1;
    if (tooBig(c, double(in.numVertices()) * rings, "Use fewer Divisions.")) return;
    Attrib& uv = g.addAttrib(AttribClass::Point, "uv", 3);
    (void)uv;
    for (size_t pi = 0; pi < in.numPrims(); ++pi) {
        std::vector<int> pts = primPts(in, pi);
        const bool closed = in.prims[pi].closed;
        if (pts.size() < 2) continue;
        const int base = int(g.P.size());
        const size_t n = pts.size();
        for (int r = 0; r < rings; ++r) {
            float ang = a0 + (a1 - a0) * float(r) / float(div);
            for (size_t k = 0; k < n; ++k) {
                Vec3 p = in.P[size_t(pts[k])] - o;
                int id = g.addPoint(o + rotateAbout(p, axis, ang));
                g.syncAttribSizes();
                g.pointAttribs["uv"].setV(size_t(id), Vec3(float(r) / float(div), float(k) / float(closed ? n : n - 1), 0));
            }
        }
        const size_t edges = closed ? n : n - 1;
        for (int r = 0; r < div; ++r)
            for (size_t k = 0; k < edges; ++k) {
                int r1 = (r + 1) % rings;
                int a = base + int(size_t(r) * n + k), b = base + int(size_t(r) * n + (k + 1) % n);
                int cc = base + int(size_t(r1) * n + (k + 1) % n), d = base + int(size_t(r1) * n + k);
                g.addPrim({a, b, cc, d});
            }
    }
    g.syncAttribSizes();
    if (c.b("reverse"))
        for (auto& p : g.prims) std::reverse(g.vertices.begin() + p.start, g.vertices.begin() + p.start + p.count);
}

void cookMirror(CookContext& c) {
    const Geometry& in = c.input(0);
    Vec3 n = c.v("dir");
    if (length(n) < 1e-8f) { c.error("The direction must not be zero"); return; }
    n = normalize(n);
    const Vec3 o = c.v("origin");
    Geometry m = in;
    for (auto& p : m.P) p = p - n * (2 * dot(p - o, n));
    auto flipVec = [&](Attrib* a) { if (a && a->tuple == 3) for (size_t i = 0; i < a->count(); ++i) { Vec3 v = a->getV(i); a->setV(i, v - n * (2 * dot(v, n))); } };
    for (const char* nm : {"N", "v", "up"}) { flipVec(m.findAttrib(AttribClass::Point, nm)); flipVec(m.findAttrib(AttribClass::Prim, nm)); }
    for (auto& p : m.prims) if (p.closed) std::reverse(m.vertices.begin() + p.start, m.vertices.begin() + p.start + p.count);
    if (c.b("keep")) {
        c.out = in;
        c.out.merge(m);
        float fuse = c.f("fuse");
        if (fuse > 0) c.out = fusePoints(c.out, fuse);
    } else c.out = m;
}

void cookBend(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    const int mode = c.i("mode");
    const Vec3 o = c.v("origin");
    Vec3 a = c.v("dir");
    if (length(a) < 1e-8f) { c.error("The capture direction must not be zero"); return; }
    a = normalize(a);
    const float L = std::max(1e-5f, c.f("length"));
    Vec3 up = c.v("up");
    up = up - a * dot(up, a);
    if (length(up) < 1e-6f) { Vec3 w; basis(a, up, w); }
    up = normalize(up);
    const Vec3 w = cross(a, up);
    const float ang = radians(c.f("angle"));
    const float taper = c.f("taper");
    for (auto& p : g.P) {
        Vec3 d = p - o;
        float s = dot(d, a), y = dot(d, up), z = dot(d, w);
        float t = std::clamp(s / L, 0.f, 1.f);
        if (mode == 1) { // twist
            p = o + rotateAbout(d, a, ang * t);
        } else if (mode == 2) { // taper
            float k = 1 + (taper - 1) * t;
            p = o + a * s + up * (y * k) + w * (z * k);
        } else { // bend
            if (s <= 0 || std::fabs(ang) < 1e-6f) continue;
            const float R = L / ang;
            const float phi = ang * std::min(s, L) / L;
            const float r = R - y;
            Vec3 q = o + up * R + (a * std::sin(phi) - up * std::cos(phi)) * r + w * z;
            if (s > L) q += (a * std::cos(ang) + up * std::sin(ang)) * (s - L);
            p = q;
        }
    }
    // normals no longer match: recompute where they exist
    if (g.findAttrib(AttribClass::Point, "N")) g.computePointNormals();
}

void cookDivide(CookContext& c) {
    const Geometry& in = c.input(0);
    Geometry& g = c.out;
    g.P = in.P;
    g.pointAttribs = in.pointAttribs;
    for (auto& [name, a] : in.primAttribs) { Attrib na; na.tuple = a.tuple; std::copy(a.defaults, a.defaults + 3, na.defaults); g.primAttribs[name] = na; }
    g.packed = in.packed;
    g.volumes = in.volumes;
    for (size_t pi = 0; pi < in.numPrims(); ++pi) {
        auto pts = primPts(in, pi);
        if (!in.prims[pi].closed || pts.size() <= 3) {
            g.addPrim(pts, in.prims[pi].closed);
            for (auto& [name, a] : in.primAttribs) g.primAttribs[name].appendFrom(a, pi);
            continue;
        }
        for (auto& t : earClip(in, pts)) {
            g.addPrim({t[0], t[1], t[2]});
            for (auto& [name, a] : in.primAttribs) g.primAttribs[name].appendFrom(a, pi);
        }
    }
}

void cookClean(CookContext& c) {
    Geometry g = c.input(0);
    if (c.b("fuse")) g = fusePoints(g, std::max(0.f, c.f("dist")));
    // repeated consecutive points, then too-small polygons
    std::vector<int> keep;
    std::vector<int> verts;
    std::vector<Prim> prims;
    for (size_t pi = 0; pi < g.numPrims(); ++pi) {
        auto pts = primPts(g, pi);
        std::vector<int> v;
        for (size_t k = 0; k < pts.size(); ++k)
            if (v.empty() || v.back() != pts[k]) v.push_back(pts[k]);
        if (g.prims[pi].closed && v.size() > 1 && v.front() == v.back()) v.pop_back();
        bool ok = g.prims[pi].closed ? v.size() >= 3 : v.size() >= 2;
        if (ok && g.prims[pi].closed && c.b("degenerate")) {
            Vec3 n(0);
            for (size_t k = 0; k < v.size(); ++k) n += cross(g.P[size_t(v[k])], g.P[size_t(v[(k + 1) % v.size()])]);
            ok = length(n) > 1e-12f;
        }
        if (!ok) continue;
        keep.push_back(int(pi));
        Prim np = g.prims[pi];
        np.start = int(verts.size());
        np.count = int(v.size());
        verts.insert(verts.end(), v.begin(), v.end());
        prims.push_back(np);
    }
    for (auto& [name, a] : g.primAttribs) {
        Attrib na; na.tuple = a.tuple; std::copy(a.defaults, a.defaults + 3, na.defaults);
        for (int k : keep) na.appendFrom(a, size_t(k));
        a = std::move(na);
    }
    g.vertices.swap(verts);
    g.prims.swap(prims);
    if (c.b("unused")) g.removeUnusedPoints();
    c.out = std::move(g);
}

void cookMatchSize(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    if (g.numPoints() == 0 && g.packed.empty()) return;
    Vec3 mn, mx;
    g.bounds(mn, mx);
    Vec3 tmn, tmx;
    if (c.hasInput(1)) c.input(1).bounds(tmn, tmx);
    else { tmn = c.v("t") - c.v("size") * 0.5f; tmx = c.v("t") + c.v("size") * 0.5f; }
    Vec3 ext = mx - mn, text = tmx - tmn;
    float s = 1;
    if (c.b("scale")) {
        float k = 1e30f;
        for (int a = 0; a < 3; ++a) if (ext[a] > 1e-8f && text[a] > 1e-8f) k = std::min(k, text[a] / ext[a]);
        if (k < 1e29f) s = k;
    }
    // justify: 0 centre, 1 min, 2 max per axis
    const int jx = c.i("justx"), jy = c.i("justy"), jz = c.i("justz");
    int just[3] = {jx, jy, jz};
    Vec3 from, to;
    for (int a = 0; a < 3; ++a) {
        from[a] = just[a] == 0 ? (mn[a] + mx[a]) * 0.5f : just[a] == 1 ? mn[a] : mx[a];
        to[a] = just[a] == 0 ? (tmn[a] + tmx[a]) * 0.5f : just[a] == 1 ? tmn[a] : tmx[a];
    }
    Mat4 m = Mat4::translate(to) * Mat4::scale(Vec3(s)) * Mat4::translate(-from);
    g.transform(m);
}

void cookRay(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    if (!c.hasInput(1)) { c.error("Wire the surface to project onto into the second input"); return; }
    TriBvh bvh;
    bvh.build(c.input(1));
    const bool useN = c.i("dirmode") == 1;
    const Attrib* N = g.findAttrib(AttribClass::Point, "N");
    if (useN && !N) { c.error("The points have no N (add a Normal node, or use a direction vector)"); return; }
    Vec3 dir = c.v("dir");
    const bool both = c.b("both");
    const float maxd = c.f("maxdist") > 0 ? c.f("maxdist") : 1e30f;
    Attrib& hd = g.addAttrib(AttribClass::Point, "hitdist", 1, Vec3(-1));
    Attrib& hp = g.addAttrib(AttribClass::Point, "hitprim", 1, Vec3(-1));
    std::vector<char> sel;
    std::string err;
    if (!selectElements(g, AttribClass::Point, c.s("group"), c.frame(), c.fps(), sel, err)) { c.error(err); return; }
    int missed = 0;
    for (size_t i = 0; i < g.numPoints(); ++i) {
        if (!sel[i]) continue;
        Vec3 d = useN ? N->getV(i) : dir;
        if (length(d) < 1e-8f) continue;
        d = normalize(d);
        int prim = -1, prim2 = -1;
        float t = bvh.hit(g.P[i], d, maxd, prim);
        if (both) {
            float t2 = bvh.hit(g.P[i], -d, maxd, prim2);
            if (t2 >= 0 && (t < 0 || t2 < t)) { t = -t2; prim = prim2; }
        }
        if (prim < 0) { ++missed; continue; }
        g.P[i] += d * t;
        hd.setF(i, std::fabs(t));
        hp.setF(i, float(prim));
    }
    if (missed) c.warning(std::to_string(missed) + " points missed the surface and stayed where they were.");
}

// ------------------------------------------------------------------ attribute nodes

AttribClass clsOf(int i) { return i == 1 ? AttribClass::Prim : AttribClass::Point; }

void cookAttribNoise(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    const std::string name = c.s("name").empty() ? "P" : c.s("name");
    const AttribClass cls = clsOf(c.i("class"));
    const int tupleNew = c.i("components") == 0 ? defaultTuple(name) : (c.i("components") == 1 ? 1 : 3);
    AttrAccess acc(g, cls, name, tupleNew);
    std::vector<char> sel;
    std::string err;
    if (!selectElements(g, cls, c.s("group"), c.frame(), c.fps(), sel, err)) { c.error(err); return; }
    const float amp = c.f("amp");
    const Vec3 freq = c.v("freq"), off = c.v("offset");
    const int type = c.i("type"), op = c.i("op");
    const float t = c.time() * c.f("speed");
    const bool alongN = c.b("alongn") && name == "P";
    const Attrib* N = alongN ? g.findAttrib(AttribClass::Point, "N") : nullptr;
    std::vector<Vec3> nrm;
    if (alongN && !N) { Geometry tmp = g; tmp.computePointNormals(); N = nullptr; nrm.resize(g.numPoints()); const Attrib* tn = tmp.findAttrib(AttribClass::Point, "N"); for (size_t i = 0; i < nrm.size(); ++i) nrm[i] = tn->getV(i); }
    for (size_t i = 0; i < acc.count(); ++i) {
        if (!sel[i]) continue;
        Vec3 pos = cls == AttribClass::Point ? g.P[i] : g.primCenter(int(i));
        Vec3 q = Vec3(pos.x * freq.x, pos.y * freq.y, pos.z * freq.z) + off + Vec3(0, t, 0);
        Vec3 n;
        if (acc.tuple() == 3 && !alongN) {
            n = type == 1 ? Vec3(std::fabs(perlin3(q.x, q.y, q.z)), std::fabs(perlin3(q.x + 31.4f, q.y, q.z)), std::fabs(perlin3(q.x, q.y + 17.1f, q.z)))
                          : vnoise3(q);
        } else {
            float f = type == 1 ? std::fabs(perlin3(q.x, q.y, q.z)) : fbm3(q, 4);
            n = Vec3(f);
        }
        n = n * amp;
        if (alongN) n = (N ? N->getV(i) : nrm[i]) * n.x;
        Vec3 cur = acc.get(i);
        if (op == 0) acc.set(i, cur + n);
        else if (op == 1) acc.set(i, n);
        else acc.set(i, Vec3(cur.x * (1 + n.x), cur.y * (1 + n.y), cur.z * (1 + n.z)));
    }
}

void cookAttribRandomize(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    const std::string name = c.s("name").empty() ? "Cd" : c.s("name");
    const AttribClass cls = clsOf(c.i("class"));
    const int tupleNew = c.i("components") == 0 ? defaultTuple(name) : (c.i("components") == 1 ? 1 : 3);
    AttrAccess acc(g, cls, name, tupleNew);
    std::vector<char> sel;
    std::string err;
    if (!selectElements(g, cls, c.s("group"), c.frame(), c.fps(), sel, err)) { c.error(err); return; }
    const Vec3 mn = c.v("min"), mx = c.v("max");
    const int dist = c.i("distribution");
    const uint32_t seed = uint32_t(c.i("seed")) * 2654435761u;
    // a per-element id that survives reordering when there is one
    const Attrib* id = g.findAttrib(cls, "id");
    for (size_t i = 0; i < acc.count(); ++i) {
        if (!sel[i]) continue;
        uint32_t k = (id ? uint32_t(int(id->getF(i))) : uint32_t(i)) * 3u + seed;
        Vec3 r(hashRandom(k * 1013u + 1u), hashRandom(k * 1013u + 2u), hashRandom(k * 1013u + 3u));
        Vec3 v;
        if (dist == 1) { // direction: on the unit sphere
            float z = 2 * r.x - 1, a = 2 * kPi * r.y, s = std::sqrt(std::max(0.f, 1 - z * z));
            v = Vec3(s * std::cos(a), s * std::sin(a), z) * (mn.x + (mx.x - mn.x) * r.z);
        } else if (dist == 2) { // colour: random hue, saturation and value in the ranges
            float h = r.x * 6, sat = mn.y + (mx.y - mn.y) * r.y, val = mn.z + (mx.z - mn.z) * r.z;
            int hi = int(h) % 6;
            float f = h - std::floor(h), p = val * (1 - sat), q = val * (1 - sat * f), t = val * (1 - sat * (1 - f));
            Vec3 rgb[6] = {{val, t, p}, {q, val, p}, {p, val, t}, {p, q, val}, {t, p, val}, {val, p, q}};
            v = rgb[hi];
        } else v = mn + Vec3((mx.x - mn.x) * r.x, (mx.y - mn.y) * r.y, (mx.z - mn.z) * r.z);
        if (acc.tuple() == 1) v = Vec3(mn.x + (mx.x - mn.x) * r.x);
        acc.set(i, v);
    }
}

void cookAttribPromote(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    const std::string name = c.s("name");
    const AttribClass from = clsOf(c.i("from")), to = from == AttribClass::Point ? AttribClass::Prim : AttribClass::Point;
    const Attrib* src = g.findAttrib(from, name);
    if (name == "P" && from == AttribClass::Point) {
        // P to prims: the centre
        Attrib& o = g.addAttrib(AttribClass::Prim, c.s("newname").empty() ? "center" : c.s("newname"), 3);
        for (size_t i = 0; i < g.numPrims(); ++i) o.setV(i, g.primCenter(int(i)));
        return;
    }
    if (!src) { c.warning("No " + std::string(from == AttribClass::Point ? "point" : "primitive") + " attribute '" + name + "'"); return; }
    const Attrib s = *src;
    const std::string outName = c.s("newname").empty() ? name : c.s("newname");
    const int method = c.i("method"); // 0 average, 1 min, 2 max, 3 sum, 4 first
    const size_t nTo = to == AttribClass::Point ? g.numPoints() : g.numPrims();
    std::vector<Vec3> acc(nTo, Vec3(0));
    std::vector<int> cnt(nTo, 0);
    auto fold = [&](size_t dst, const Vec3& v) {
        if (cnt[dst] == 0) acc[dst] = v;
        else if (method == 0 || method == 3) acc[dst] += v;
        else if (method == 1) acc[dst] = vmin(acc[dst], v);
        else if (method == 2) acc[dst] = vmax(acc[dst], v);
        ++cnt[dst];
    };
    for (size_t pi = 0; pi < g.numPrims(); ++pi)
        for (int k = 0; k < g.prims[pi].count; ++k) {
            size_t pt = size_t(g.primVertex(int(pi), k));
            if (from == AttribClass::Point) fold(pi, s.getV(pt));
            else fold(pt, s.getV(pi));
        }
    if (c.b("delete")) g.removeAttrib(from, name);
    Attrib& o = g.addAttrib(to, outName, s.tuple, Vec3(s.defaults[0], s.defaults[1], s.defaults[2]));
    for (size_t i = 0; i < nTo; ++i) {
        if (!cnt[i]) continue;
        Vec3 v = method == 0 ? acc[i] / float(cnt[i]) : acc[i];
        o.setV(i, v);
    }
}

void cookAttribTransfer(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    if (!c.hasInput(1)) { c.error("Wire the geometry to copy attributes from into the second input"); return; }
    const Geometry& src = c.input(1);
    const float maxd = std::max(1e-5f, c.f("dist"));
    const float blend = std::clamp(c.f("blend"), 0.f, 1.f);
    std::vector<std::string> names;
    {
        std::istringstream is(c.s("names"));
        std::string n;
        while (is >> n) {
            if (n == "*") { for (auto& [k, a] : src.pointAttribs) names.push_back(k); }
            else names.push_back(n);
        }
    }
    std::vector<const Attrib*> sa;
    std::vector<Attrib*> da;
    for (auto& n : names) {
        const Attrib* a = src.findAttrib(AttribClass::Point, n);
        if (!a) { c.warning("The second input has no point attribute '" + n + "'"); continue; }
        sa.push_back(a);
        Attrib* d = g.findAttrib(AttribClass::Point, n);
        if (!d) d = &g.addAttrib(AttribClass::Point, n, a->tuple, Vec3(a->defaults[0], a->defaults[1], a->defaults[2]));
        da.push_back(d);
    }
    if (sa.empty()) return;
    PointHash ph;
    ph.build(src.P, maxd);
    int touched = 0;
    for (size_t i = 0; i < g.numPoints(); ++i) {
        float best = maxd;
        int bj = -1;
        ph.near(g.P[i], [&](int j) { float d = length(src.P[size_t(j)] - g.P[i]); if (d < best) { best = d; bj = j; } });
        if (bj < 0) continue;
        // full strength out to (1 - blend) of the distance, fading to nothing at the distance
        float w = 1;
        float edge = maxd * (1 - blend);
        if (best > edge) w = blend > 0 ? 1 - (best - edge) / (maxd - edge) : 0.f;
        w = w * w * (3 - 2 * w);
        for (size_t k = 0; k < sa.size(); ++k) da[k]->setV(i, lerp(da[k]->getV(i), sa[k]->getV(size_t(bj)), w));
        ++touched;
    }
    (void)touched;
}

// point neighbours along polygon edges
std::vector<std::vector<int>> pointNeighbours(const Geometry& g) {
    std::vector<std::vector<int>> nb(g.numPoints());
    for (size_t pi = 0; pi < g.numPrims(); ++pi) {
        const Prim& p = g.prims[pi];
        const int ne = p.closed ? p.count : p.count - 1;
        for (int k = 0; k < ne; ++k) {
            int a = g.primVertex(int(pi), k), b = g.primVertex(int(pi), (k + 1) % p.count);
            if (a == b) continue;
            nb[size_t(a)].push_back(b);
            nb[size_t(b)].push_back(a);
        }
    }
    for (auto& v : nb) { std::sort(v.begin(), v.end()); v.erase(std::unique(v.begin(), v.end()), v.end()); }
    return nb;
}

void cookAttribBlur(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    const std::string name = c.s("name").empty() ? "Cd" : c.s("name");
    if (name != "P" && !g.findAttrib(AttribClass::Point, name)) { c.warning("No point attribute '" + name + "'"); return; }
    AttrAccess acc(g, AttribClass::Point, name, 1);
    auto nb = pointNeighbours(g);
    const int iters = std::max(0, c.i("iterations"));
    const float step = std::clamp(c.f("step"), 0.f, 1.f);
    std::vector<Vec3> cur(g.numPoints()), next;
    for (size_t i = 0; i < cur.size(); ++i) cur[i] = acc.get(i);
    for (int it = 0; it < iters; ++it) {
        next = cur;
        for (size_t i = 0; i < cur.size(); ++i) {
            if (nb[i].empty()) continue;
            Vec3 avg(0);
            for (int j : nb[i]) avg += cur[size_t(j)];
            avg = avg / float(nb[i].size());
            next[i] = cur[i] + (avg - cur[i]) * step;
        }
        cur.swap(next);
    }
    for (size_t i = 0; i < cur.size(); ++i) acc.set(i, cur[i]);
}

void cookConnectivity(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    const std::string name = c.s("name").empty() ? "class" : c.s("name");
    std::vector<int> parent(g.numPoints());
    std::iota(parent.begin(), parent.end(), 0);
    std::function<int(int)> root = [&](int x) { while (parent[size_t(x)] != x) { parent[size_t(x)] = parent[size_t(parent[size_t(x)])]; x = parent[size_t(x)]; } return x; };
    for (size_t pi = 0; pi < g.numPrims(); ++pi)
        for (int k = 1; k < g.prims[pi].count; ++k) {
            int a = root(g.primVertex(int(pi), 0)), b = root(g.primVertex(int(pi), k));
            if (a != b) parent[size_t(std::max(a, b))] = std::min(a, b);
        }
    std::map<int, int> classOf;
    std::vector<int> pc(g.numPoints());
    for (size_t i = 0; i < g.numPoints(); ++i) {
        int r = root(int(i));
        auto it = classOf.find(r);
        if (it == classOf.end()) it = classOf.emplace(r, int(classOf.size())).first;
        pc[i] = it->second;
    }
    if (c.i("class") == 1) {
        Attrib& a = g.addAttrib(AttribClass::Prim, name, 1);
        for (size_t pi = 0; pi < g.numPrims(); ++pi) a.setF(pi, g.prims[pi].count ? float(pc[size_t(g.primVertex(int(pi), 0))]) : -1.f);
    } else {
        Attrib& a = g.addAttrib(AttribClass::Point, name, 1);
        for (size_t i = 0; i < g.numPoints(); ++i) a.setF(i, float(pc[i]));
    }
}

void cookMeasure(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    const int type = c.i("type");
    static const char* names[] = {"area", "perimeter", "length"};
    const std::string name = c.s("name").empty() ? names[std::clamp(type, 0, 2)] : c.s("name");
    Attrib& a = g.addAttrib(AttribClass::Prim, name, 1);
    double total = 0;
    for (size_t pi = 0; pi < g.numPrims(); ++pi) {
        float v = 0;
        const Prim& p = g.prims[pi];
        if (type == 0) v = p.closed && p.count >= 3 ? g.primArea(int(pi)) : 0.f;
        else {
            auto pts = primPts(g, pi);
            bool closed = type == 1 ? p.closed : false;
            v = arcLengths(g, pts, closed).back();
        }
        a.setF(pi, v);
        total += v;
    }
    (void)total;
}

void cookSort(CookContext& c) {
    const Geometry& in = c.input(0);
    const AttribClass cls = clsOf(c.i("class"));
    const size_t n = cls == AttribClass::Point ? in.numPoints() : in.numPrims();
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    const int key = c.i("key");
    auto pos = [&](int i) { return cls == AttribClass::Point ? in.P[size_t(i)] : in.primCenter(i); };
    if (key <= 2) std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return pos(a)[key] < pos(b)[key]; });
    else if (key == 3) {
        const Vec3 p = c.v("point");
        std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return length(pos(a) - p) < length(pos(b) - p); });
    } else if (key == 4) {
        const uint32_t seed = uint32_t(c.i("seed"));
        std::vector<float> r(n);
        for (size_t i = 0; i < n; ++i) r[i] = hashRandom(uint32_t(i) * 7919u + seed * 104729u + 1u);
        std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return r[size_t(a)] < r[size_t(b)]; });
    } else if (key == 5) {
        const Attrib* a = in.findAttrib(cls, c.s("attrib"));
        if (!a) { c.error("No attribute '" + c.s("attrib") + "' to sort by"); return; }
        std::stable_sort(order.begin(), order.end(), [&](int x, int y) { return a->getF(size_t(x)) < a->getF(size_t(y)); });
    }
    if (c.b("reverse")) std::reverse(order.begin(), order.end());
    Geometry& g = c.out;
    if (cls == AttribClass::Point) {
        std::vector<int> newIndex(n);
        for (size_t k = 0; k < n; ++k) newIndex[size_t(order[k])] = int(k);
        g = in;
        for (size_t k = 0; k < n; ++k) g.P[k] = in.P[size_t(order[k])];
        for (auto& [name, a] : g.pointAttribs) {
            const Attrib& s = in.pointAttribs.at(name);
            for (size_t k = 0; k < n; ++k) a.setV(k, s.getV(size_t(order[k])));
            if (a.tuple != 1 && a.tuple != 3)
                for (size_t k = 0; k < n; ++k)
                    for (int t = 0; t < a.tuple; ++t) a.data[k * size_t(a.tuple) + size_t(t)] = s.data[size_t(order[k]) * size_t(a.tuple) + size_t(t)];
        }
        for (int& v : g.vertices) v = newIndex[size_t(v)];
    } else {
        g.P = in.P;
        g.pointAttribs = in.pointAttribs;
        g.packed = in.packed;
        g.volumes = in.volumes;
        for (auto& [name, a] : in.primAttribs) { Attrib na; na.tuple = a.tuple; std::copy(a.defaults, a.defaults + 3, na.defaults); g.primAttribs[name] = na; }
        for (int pi : order) {
            g.addPrim(primPts(in, size_t(pi)), in.prims[size_t(pi)].closed);
            for (auto& [name, a] : in.primAttribs) g.primAttribs[name].appendFrom(a, size_t(pi));
        }
    }
}

void cookRest(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    Attrib& r = g.addAttrib(AttribClass::Point, c.s("name").empty() ? "rest" : c.s("name"), 3);
    for (size_t i = 0; i < g.numPoints(); ++i) r.setV(i, g.P[i]);
    if (const Attrib* N = g.findAttrib(AttribClass::Point, "N"); N && c.b("restn")) {
        Attrib copy = *N;
        Attrib& rn = g.addAttrib(AttribClass::Point, "restN", 3);
        for (size_t i = 0; i < g.numPoints(); ++i) rn.setV(i, copy.getV(i));
    }
}

void cookPointVelocity(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    Attrib& v = g.addAttrib(AttribClass::Point, "v", 3);
    const float f = c.frame(), fps = c.fps();
    Geometry prev, next;
    const bool hasPrev = c.inputAtFrame(0, f - 1, prev) && prev.numPoints() == g.numPoints();
    const bool hasNext = c.inputAtFrame(0, f + 1, next) && next.numPoints() == g.numPoints();
    if (!hasPrev && !hasNext) { c.warning("The point count changes from frame to frame, so velocity can't be measured: v is 0."); return; }
    for (size_t i = 0; i < g.numPoints(); ++i) {
        Vec3 d;
        if (hasPrev && hasNext) d = (next.P[i] - prev.P[i]) * (0.5f * fps);
        else if (hasNext) d = (next.P[i] - g.P[i]) * fps;
        else d = (g.P[i] - prev.P[i]) * fps;
        v.setV(i, d * c.f("scale"));
    }
}

void cookGroupCreate(CookContext& c) {
    c.out = c.input(0);
    Geometry& g = c.out;
    const std::string name = c.s("name");
    if (name.empty()) { c.error("Give the group a name"); return; }
    const AttribClass cls = clsOf(c.i("class"));
    const size_t n = cls == AttribClass::Point ? g.numPoints() : g.numPrims();
    std::vector<char> in(n, 0);
    const int method = c.i("method");
    auto pos = [&](size_t i) { return cls == AttribClass::Point ? g.P[i] : g.primCenter(int(i)); };
    if (method == 0) {
        const Vec3 mn = c.v("bmin"), mx = c.v("bmax");
        for (size_t i = 0; i < n; ++i) { Vec3 p = pos(i); in[i] = p.x >= mn.x && p.y >= mn.y && p.z >= mn.z && p.x <= mx.x && p.y <= mx.y && p.z <= mx.z; }
    } else if (method == 1) {
        std::string err;
        if (!selectElements(g, cls, c.s("expr"), c.frame(), c.fps(), in, err)) { c.error(err); return; }
    } else if (method == 2) {
        Vec3 d = c.v("ndir");
        if (length(d) < 1e-8f) { c.error("The direction must not be zero"); return; }
        d = normalize(d);
        const float cosA = std::cos(radians(c.f("angle")));
        Geometry tmp;
        const Attrib* N = g.findAttrib(cls, "N");
        if (!N && cls == AttribClass::Point) { tmp = g; tmp.computePointNormals(); N = tmp.findAttrib(AttribClass::Point, "N"); }
        for (size_t i = 0; i < n; ++i) {
            Vec3 nn = N ? N->getV(i) : g.primNormal(int(i));
            in[i] = length(nn) > 0 && dot(normalize(nn), d) >= cosA;
        }
    } else {
        const float pct = std::clamp(c.f("percent"), 0.f, 100.f) / 100.f;
        const uint32_t seed = uint32_t(c.i("seed"));
        for (size_t i = 0; i < n; ++i) in[i] = hashRandom(uint32_t(i) * 2654435761u + seed * 97u + 7u) < pct;
    }
    if (c.b("invert")) for (auto& b : in) b = !b;
    Attrib& a = g.addAttrib(cls, name, 1);
    size_t count = 0;
    for (size_t i = 0; i < n; ++i) { a.setF(i, in[i] ? 1.f : 0.f); count += in[i]; }
    (void)count;
}

} // namespace

void registerMoreNodes(std::vector<NodeType>& types) {
    auto add = [&](const char* name, const char* label, const char* cat, int minIn, int maxIn, std::vector<std::string> labels,
                   std::vector<ParmDef> parms, const char* desc, void (*cook)(CookContext&), bool timeDep = false) {
        NodeType t;
        t.name = name; t.label = label; t.category = cat;
        t.minInputs = minIn; t.maxInputs = maxIn; t.inputLabels = std::move(labels);
        t.parms = std::move(parms); t.description = desc; t.cook = cook; t.timeDependent = timeDep;
        types.push_back(std::move(t));
    };
    const std::vector<std::string> cls = {"Points", "Primitives"};
    const std::vector<std::string> comps = {"Automatic", "1 (float)", "3 (vector)"};

    add("platonic", "Platonic Solids", "Generators", 0, 0, {},
        {M("type", "Solid", {"Tetrahedron", "Cube", "Octahedron", "Icosahedron", "Dodecahedron"}, 3), F("radius", "Radius", 1, 0.01f, 5),
         V("t", "Center", Vec3(0), -10, 10)},
        "The five regular solids, with their corners on a sphere.", cookPlatonic);
    add("curve", "Curve", "Generators", 0, 0, {},
        {S("coords", "Points", "0,0,0  1,0.5,0  2,0,0  3,0.5,0", "x,y,z for each point, separated by spaces"), T("closed", "Closed", false)},
        "A polyline (or closed polygon) through the points you type.", cookCurve);
    add("resample", "Resample", "Modifiers", 1, 1, {"Curves or polygons"},
        {M("mode", "Method", {"Maximum Segment Length", "Number of Segments"}), F("length", "Length", 0.1f, 0.001f, 2), I("segments", "Segments", 10, 1, 200)},
        "Re-spaces the points of curves evenly. Adds curveu (0 at the start, 1 at the end).", cookResample);
    add("carve", "Carve", "Modifiers", 1, 1, {"Curves"},
        {F("first", "First U", 0, 0, 1), F("second", "Second U", 1, 0, 1)},
        "Trims curves to the part between two positions along them (0 = start, 1 = end).", cookCarve);
    add("sweep", "Sweep", "Modifiers", 1, 2, {"Backbone curves", "Cross-section (optional, in the XY plane)"},
        {M("shape", "Shape (without a cross-section)", {"Round Tube", "Square Tube", "Ribbon"}), F("radius", "Radius", 0.1f, 0.001f, 2),
         I("divisions", "Divisions", 12, 3, 64), F("taper", "Scale at End", 1, 0, 4), F("twist", "Twist (degrees)", 0, -720, 720),
         T("caps", "End Caps", true)},
        "Extrudes a cross-section along curves: tubes, ribbons, cables, pipes. Adds uv.", cookSweep);
    add("revolve", "Revolve", "Modifiers", 1, 1, {"Profile curve"},
        {V("origin", "Origin", Vec3(0), -10, 10), V("axis", "Axis", Vec3(0, 1, 0)), I("divisions", "Divisions", 24, 3, 128),
         F("start", "Start Angle", 0, -360, 360), F("end", "End Angle", 360, -360, 360), T("reverse", "Reverse Normals", false)},
        "Spins a profile curve around an axis (vases, bottles, wheels). Adds uv.", cookRevolve);
    add("mirror", "Mirror", "Modifiers", 1, 1, {"Geometry"},
        {V("origin", "Origin", Vec3(0), -10, 10), V("dir", "Direction (plane normal)", Vec3(1, 0, 0)), T("keep", "Keep Original", true),
         F("fuse", "Fuse Distance", 0.001f, 0, 0.1f, "Welds points on the mirror plane (0 = off)")},
        "Mirrors geometry across a plane; normals and winding are flipped so it shades correctly.", cookMirror);
    add("bend", "Bend", "Deformers", 1, 1, {"Geometry"},
        {M("mode", "Mode", {"Bend", "Twist", "Taper"}), V("origin", "Capture Origin", Vec3(0), -10, 10), V("dir", "Capture Direction", Vec3(0, 1, 0)),
         F("length", "Capture Length", 2, 0.01f, 20), V("up", "Bend Toward", Vec3(1, 0, 0)), F("angle", "Bend / Twist Angle", 90, -720, 720),
         F("taper", "Taper Scale", 0.5f, 0, 4)},
        "Bends, twists or tapers geometry along a direction over a length.", cookBend);
    add("divide", "Divide", "Modifiers", 1, 1, {"Geometry"}, {},
        "Triangulates polygons (concave ones too). Curves are left alone.", cookDivide);
    add("clean", "Clean", "Modifiers", 1, 1, {"Geometry"},
        {T("fuse", "Fuse Points", true), F("dist", "Fuse Distance", 0.0001f, 0, 0.1f), T("degenerate", "Remove Degenerate Polygons", true),
         T("unused", "Remove Unused Points", true)},
        "Tidies geometry: welds duplicate points, removes repeated points, zero-area polygons and stray points.", cookClean);
    add("matchsize", "Match Size", "Modifiers", 1, 2, {"Geometry", "Match to (optional)"},
        {V("t", "Box Center", Vec3(0, 0.5f, 0), -10, 10), V("size", "Box Size", Vec3(1), 0, 10), T("scale", "Scale to Fit", false),
         M("justx", "Justify X", {"Center", "Min", "Max"}), M("justy", "Justify Y", {"Center", "Min", "Max"}, 1), M("justz", "Justify Z", {"Center", "Min", "Max"})},
        "Moves (and optionally scales) geometry into a box, or onto another geometry. By default it sits it on the ground at the origin.", cookMatchSize);
    add("ray", "Ray", "Modifiers", 2, 2, {"Points to project", "Surface to hit"},
        {S("group", "Group", "", kGroupHelp), M("dirmode", "Direction", {"Vector", "Point Normal (N)"}), V("dir", "Vector", Vec3(0, -1, 0)),
         T("both", "Both Directions", false), F("maxdist", "Max Distance (0 = any)", 0, 0, 100)},
        "Projects points along a direction onto a surface (drop objects onto terrain, shrink-wrap). Adds hitdist and hitprim.", cookRay);

    add("attribnoise", "Attribute Noise", "Attributes", 1, 1, {"Geometry"},
        {S("name", "Attribute", "P"), M("class", "Class", cls), M("components", "Components (new)", comps), S("group", "Group", "", kGroupHelp),
         M("op", "Operation", {"Add", "Set", "Multiply"}), M("type", "Noise", {"Smooth (fBm)", "Billowy (turbulence)"}), F("amp", "Amplitude", 0.2f, 0, 5),
         V("freq", "Frequency", Vec3(2), 0, 20), V("offset", "Offset", Vec3(0), -10, 10), F("speed", "Animation Speed", 0, 0, 5),
         T("alongn", "Along Normal (for P)", true)},
        "Adds noise to any attribute: displace P, vary Cd, roughen... Animate with Speed.", cookAttribNoise, true);
    add("attribrandomize", "Attribute Randomize", "Attributes", 1, 1, {"Geometry"},
        {S("name", "Attribute", "Cd"), M("class", "Class", cls), M("components", "Components (new)", comps), S("group", "Group", "", kGroupHelp),
         M("distribution", "Distribution", {"Uniform (between min and max)", "Direction (length from min.x to max.x)", "Color (hue; min/max y = saturation, z = value)"}),
         V("min", "Min", Vec3(0), -10, 10), V("max", "Max", Vec3(1), -10, 10), I("seed", "Seed", 0, 0, 1000)},
        "A random value per point or primitive (by id when there is one, so it stays put).", cookAttribRandomize);
    add("attribpromote", "Attribute Promote", "Attributes", 1, 1, {"Geometry"},
        {S("name", "Attribute", "Cd"), M("from", "From", cls), M("method", "Method", {"Average", "Minimum", "Maximum", "Sum", "First"}),
         S("newname", "New Name (optional)"), T("delete", "Delete Original", true)},
        "Moves an attribute between points and primitives (point -> prim averages the prim's points).", cookAttribPromote);
    add("attribtransfer", "Attribute Transfer", "Attributes", 2, 2, {"Geometry to receive", "Geometry to copy from"},
        {S("names", "Attributes", "Cd", "Point attribute names separated by spaces, or *"), F("dist", "Distance", 0.5f, 0.001f, 10),
         F("blend", "Blend Width", 0.5f, 0, 1, "Fraction of the distance over which it fades out")},
        "Copies point attributes from nearby points of the second input (fading with distance).", cookAttribTransfer);
    add("attribblur", "Attribute Blur", "Attributes", 1, 1, {"Geometry"},
        {S("name", "Attribute", "Cd"), I("iterations", "Iterations", 10, 0, 200), F("step", "Step Size", 0.5f, 0, 1)},
        "Smooths a point attribute over the surface (or P, which relaxes the shape).", cookAttribBlur);
    add("connectivity", "Connectivity", "Attributes", 1, 1, {"Geometry"},
        {M("class", "Class", cls), S("name", "Attribute", "class")},
        "Numbers the separate connected pieces (0, 1, 2...).", cookConnectivity);
    add("measure", "Measure", "Attributes", 1, 1, {"Geometry"},
        {M("type", "Measure", {"Area", "Perimeter", "Length (curves)"}), S("name", "Attribute (default by type)")},
        "Writes each primitive's area, perimeter or curve length to an attribute.", cookMeasure);
    add("sort", "Sort", "Attributes", 1, 1, {"Geometry"},
        {M("class", "Class", cls), M("key", "Sort By", {"X", "Y", "Z", "Distance to Point", "Random", "Attribute"}), V("point", "Point", Vec3(0), -10, 10),
         I("seed", "Seed", 0, 0, 1000), S("attrib", "Attribute"), T("reverse", "Reverse", false)},
        "Reorders points or primitives (by position, distance, randomly or by an attribute).", cookSort);
    add("rest", "Rest Position", "Attributes", 1, 1, {"Geometry"}, {S("name", "Attribute", "rest"), T("restn", "Also restN", false)},
        "Stores the current positions in rest, so textures and noise stick to deforming objects.", cookRest);
    add("pointvelocity", "Point Velocity", "Attributes", 1, 1, {"Animated geometry"}, {F("scale", "Scale", 1, 0, 5)},
        "Measures v from how points move between frames (for motion blur and as solver input).", cookPointVelocity, true);
    add("groupcreate", "Group Create", "Attributes", 1, 1, {"Geometry"},
        {S("name", "Group Name", "group1"), M("class", "Class", cls), M("method", "Method", {"Bounding Box", "Expression", "Normal Direction", "Random"}),
         V("bmin", "Box Min", Vec3(-0.5f), -10, 10), V("bmax", "Box Max", Vec3(0.5f), -10, 10), S("expr", "Expression", "@P.y > 0"),
         V("ndir", "Normal Direction", Vec3(0, 1, 0)), F("angle", "Spread Angle", 30, 0, 180), F("percent", "Percent", 50, 0, 100),
         I("seed", "Seed", 0, 0, 1000), T("invert", "Invert", false)},
        "Makes a named group (an attribute that is 1 inside it). Use it in other nodes' Group fields as @name.", cookGroupCreate);
}

} // namespace hd
