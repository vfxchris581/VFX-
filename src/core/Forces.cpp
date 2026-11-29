#include "Forces.h"
#include "Node.h"
#include "Noise.h"
#include <algorithm>
#include <cmath>

namespace hd {

namespace {

ParmDef F(const char* n, const char* l, float d, float mn = 0, float mx = 1, const char* help = "") {
    ParmDef p; p.name = n; p.label = l; p.type = ParmType::Float; p.def[0] = d; p.min = mn; p.max = mx; p.help = help; return p;
}
ParmDef V(const char* n, const char* l, Vec3 d, float mn = -1, float mx = 1, const char* help = "") {
    ParmDef p; p.name = n; p.label = l; p.type = ParmType::Vec3; p.def[0] = d.x; p.def[1] = d.y; p.def[2] = d.z; p.min = mn; p.max = mx; p.help = help; return p;
}
ParmDef M(const char* n, const char* l, std::vector<std::string> items, int d = 0) {
    ParmDef p; p.name = n; p.label = l; p.type = ParmType::Menu; p.menu = std::move(items); p.def[0] = float(d); return p;
}

float falloffScale(int mode, float d, float radius) {
    radius = std::max(radius, 1e-4f);
    switch (mode) {
    case 1: return d <= radius ? 1.f : (radius * radius) / (d * d);
    case 2: { if (d >= radius) return 0.f; float x = 1 - d / radius; return x * x * (3 - 2 * x); }
    default: return 1.f;
    }
}

// Writes one force as a point with attributes, after the input's forces.
void addForcePoint(CookContext& c, const Force& f) {
    Geometry& g = c.out;
    g.clear();
    if (c.hasInput(0)) {
        // keep the chain's forces; anything else wired in is dropped
        const Geometry& in = c.input(0);
        if (in.findAttrib(AttribClass::Point, "forcetype")) { g.P = in.P; g.pointAttribs = in.pointAttribs; }
        else if (!in.empty()) c.warning("The input has no forces: chain force nodes (Gravity, Wind...) into each other.");
    }
    auto& a = g.pointAttribs;
    auto ensure = [&](const char* name, int tuple) {
        if (!g.findAttrib(AttribClass::Point, name)) g.addAttrib(AttribClass::Point, name, tuple);
    };
    ensure("forcetype", 1); ensure("forcedir", 3); ensure("forcestrength", 1); ensure("forceradius", 1);
    ensure("forcefreq", 1); ensure("forcespeed", 1); ensure("forcenoise", 1); ensure("forceair", 1);
    ensure("forcefalloff", 1); ensure("forcesuction", 1);
    int i = g.addPoint(f.p);
    a["forcetype"].setF(size_t(i), float(int(f.type)));
    a["forcedir"].setV(size_t(i), f.dir);
    a["forcestrength"].setF(size_t(i), f.strength);
    a["forceradius"].setF(size_t(i), f.radius);
    a["forcefreq"].setF(size_t(i), f.freq);
    a["forcespeed"].setF(size_t(i), f.speed);
    a["forcenoise"].setF(size_t(i), f.noise);
    a["forceair"].setF(size_t(i), f.air);
    a["forcefalloff"].setF(size_t(i), float(f.falloff));
    a["forcesuction"].setF(size_t(i), f.suction);
}

} // namespace

bool ForceField::hasGravity() const {
    for (auto& f : forces) if (f.type == ForceType::Gravity) return true;
    return false;
}

Vec3 ForceField::gravity() const {
    Vec3 g(0);
    for (auto& f : forces) if (f.type == ForceType::Gravity) g += f.dir;
    return g;
}

bool ForceField::varies() const {
    for (auto& f : forces) if (f.type != ForceType::Gravity) return true;
    return false;
}

Vec3 ForceField::accel(const Vec3& p, const Vec3& v, float t, bool withGravity) const {
    Vec3 a(0);
    for (const Force& f : forces) {
        switch (f.type) {
        case ForceType::Gravity:
            if (withGravity) a += f.dir;
            break;
        case ForceType::Wind: {
            Vec3 w = f.dir;
            if (f.noise != 0) w += vnoise3(p * f.freq + Vec3(t * f.speed, 0, t * f.speed * 0.7f)) * f.noise;
            a += (w - v) * f.air;
            break;
        }
        case ForceType::Drag:
            a -= v * f.air;
            break;
        case ForceType::CurlNoise:
            a += curlNoise3(p * f.freq + Vec3(0, t * f.speed, 0)) * f.strength;
            break;
        case ForceType::Attract: {
            Vec3 d = f.p - p;
            float len = length(d);
            if (len > 1e-5f) a += d / len * (f.strength * falloffScale(f.falloff, len, f.radius));
            break;
        }
        case ForceType::Vortex: {
            Vec3 axis = length(f.dir) > 1e-8f ? normalize(f.dir) : Vec3(0, 1, 0);
            Vec3 r = p - f.p;
            Vec3 radial = r - axis * dot(r, axis); // from the axis to the point
            float d = length(radial);
            if (d > 1e-5f) {
                float s = falloffScale(f.falloff, d, f.radius);
                // a swirling velocity field: things are steered toward spinning at Spin Speed and drifting
                // in at Pull Speed (steering rather than pushing, so they orbit instead of being flung out)
                const Vec3 tdir = cross(axis, radial / d), rdir = radial / d;
                a += tdir * ((f.strength * s - dot(v, tdir)) * f.air);
                a -= rdir * ((f.suction * s + dot(v, rdir)) * f.air);
            }
            break;
        }
        }
    }
    return a;
}

bool isForceType(const std::string& t) {
    return t == "gravity" || t == "popwind" || t == "popdrag" || t == "popcurlnoise" || t == "popattract" || t == "popvortex";
}

const char* const kForcesInputLabel = "Forces (Gravity, Wind, Drag, Curl Noise, Attract, Vortex nodes)";

ForceField solverForces(CookContext& c, int idx, float frame) {
    if (!c.hasInput(idx)) return ForceField();
    if (c.inputIsAnimated(idx)) {
        Geometry g;
        if (c.inputAtFrame(idx, frame, g)) return readForces(g);
    }
    return readForces(c.input(idx));
}

ForceField readForces(const Geometry& g) {
    ForceField ff;
    const Attrib* t = g.findAttrib(AttribClass::Point, "forcetype");
    if (!t) return ff;
    auto get = [&](const char* name) { return g.findAttrib(AttribClass::Point, name); };
    const Attrib *dir = get("forcedir"), *st = get("forcestrength"), *rad = get("forceradius"), *fr = get("forcefreq"), *sp = get("forcespeed"),
                 *nz = get("forcenoise"), *air = get("forceair"), *fo = get("forcefalloff"), *su = get("forcesuction");
    for (size_t i = 0; i < g.numPoints(); ++i) {
        int type = int(std::lround(t->getF(i)));
        if (type < 1 || type > 6) continue;
        Force f;
        f.type = ForceType(type);
        f.p = g.P[i];
        if (dir) f.dir = dir->getV(i);
        if (st) f.strength = st->getF(i);
        if (rad) f.radius = rad->getF(i);
        if (fr) f.freq = fr->getF(i);
        if (sp) f.speed = sp->getF(i);
        if (nz) f.noise = nz->getF(i);
        if (air) f.air = air->getF(i);
        if (fo) f.falloff = int(std::lround(fo->getF(i)));
        if (su) f.suction = su->getF(i);
        ff.forces.push_back(f);
    }
    return ff;
}

void registerForceNodes(std::vector<NodeType>& types) {
    auto add = [&](NodeType t) {
        t.category = "Simulation";
        t.minInputs = 0;
        t.maxInputs = 1;
        t.inputLabels = {"Forces (optional: chain force nodes)"};
        types.push_back(std::move(t));
    };
    {
        NodeType t; t.name = "gravity"; t.label = "Gravity Force";
        t.description = "Pulls everything down (or along any direction). Wire into a solver's Forces input: it replaces the solver's own gravity.";
        t.parms = {V("force", "Force", Vec3(0, -9.80665f, 0), -20, 20, "Acceleration in m/s^2; Earth is 9.81 down")};
        t.cook = [](CookContext& c) { Force f; f.type = ForceType::Gravity; f.dir = c.v("force"); addForcePoint(c, f); };
        add(t);
    }
    {
        NodeType t; t.name = "popwind"; t.label = "Wind Force";
        t.description = "Pushes things toward the wind's velocity, with optional gusts. Air Resistance sets how quickly they catch up.";
        t.parms = {V("wind", "Wind Velocity", Vec3(2, 0, 0), -20, 20), F("air", "Air Resistance", 1, 0, 10, "How quickly things reach the wind's speed (1/s)"),
                   F("noise", "Gust Amplitude", 0, 0, 10, "Varying wind on top of the steady velocity"), F("freq", "Gust Frequency", 0.5f, 0.01f, 5),
                   F("speed", "Gust Speed", 1, 0, 5)};
        t.cook = [](CookContext& c) {
            Force f; f.type = ForceType::Wind; f.dir = c.v("wind"); f.air = std::max(0.f, c.f("air"));
            f.noise = c.f("noise"); f.freq = c.f("freq"); f.speed = c.f("speed");
            addForcePoint(c, f);
        };
        add(t);
    }
    {
        NodeType t; t.name = "popdrag"; t.label = "Drag Force";
        t.description = "Slows things down in proportion to their speed (air or water resistance).";
        t.parms = {F("air", "Air Resistance", 0.5f, 0, 10, "Fraction of velocity lost per second (roughly)")};
        t.cook = [](CookContext& c) { Force f; f.type = ForceType::Drag; f.air = std::max(0.f, c.f("air")); addForcePoint(c, f); };
        add(t);
    }
    {
        NodeType t; t.name = "popcurlnoise"; t.label = "Curl Noise Force";
        t.description = "Swirling, divergence-free turbulence (smoke-like motion without clumping).";
        t.parms = {F("amp", "Amplitude", 3, 0, 20, "Strength (m/s^2)"), F("freq", "Frequency", 0.8f, 0.01f, 10, "Higher: smaller swirls"),
                   F("speed", "Pulse Speed", 0.5f, 0, 5, "How fast the pattern changes over time")};
        t.cook = [](CookContext& c) {
            Force f; f.type = ForceType::CurlNoise; f.strength = c.f("amp"); f.freq = c.f("freq"); f.speed = c.f("speed");
            addForcePoint(c, f);
        };
        add(t);
    }
    {
        NodeType t; t.name = "popattract"; t.label = "Attract Force";
        t.description = "Pulls toward a point (negative strength pushes away).";
        t.parms = {V("pos", "Goal Position", Vec3(0, 1, 0), -10, 10), F("strength", "Strength", 5, -50, 50),
                   M("falloff", "Falloff", {"None", "Inverse Square (beyond radius)", "Only Inside Radius"}, 1), F("radius", "Radius", 1, 0.01f, 10)};
        t.cook = [](CookContext& c) {
            Force f; f.type = ForceType::Attract; f.p = c.v("pos"); f.strength = c.f("strength"); f.falloff = c.i("falloff"); f.radius = c.f("radius");
            addForcePoint(c, f);
        };
        add(t);
    }
    {
        NodeType t; t.name = "popvortex"; t.label = "Vortex Force";
        t.description = "Spins things around an axis, like a tornado or whirlpool (steers them to a swirling speed).";
        t.parms = {V("center", "Center", Vec3(0), -10, 10), V("axis", "Axis", Vec3(0, 1, 0), -1, 1), F("strength", "Spin Speed", 5, -50, 50, "Speed around the axis (m/s)"),
                   F("suction", "Pull Speed", 0, -20, 20, "Speed in toward the axis (negative pushes out)"),
                   F("air", "Grip", 1, 0, 10, "How quickly things take on the swirl (1/s)"),
                   M("falloff", "Falloff", {"None", "Inverse Square (beyond radius)", "Only Inside Radius"}, 1), F("radius", "Radius", 1, 0.01f, 10)};
        t.cook = [](CookContext& c) {
            Force f; f.type = ForceType::Vortex; f.p = c.v("center"); f.dir = c.v("axis"); f.strength = c.f("strength");
            f.suction = c.f("suction"); f.air = std::max(0.f, c.f("air")); f.falloff = c.i("falloff"); f.radius = c.f("radius");
            addForcePoint(c, f);
        };
        add(t);
    }
}

} // namespace hd
