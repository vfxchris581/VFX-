// Force nodes (Houdini's Gravity Force and POP forces) and the force field the solvers evaluate.
//
// A force node outputs one point per force (its position, plus attributes describing it). Force
// nodes chain: each passes its input's forces through and adds its own, so Gravity -> Wind ->
// Curl Noise wired into a solver's Forces input applies all three. A Gravity force replaces the
// solver's own Gravity parameter; the other forces add to what the solver already does.
#pragma once
#include "Math.h"
#include <string>
#include <vector>

namespace hd {

class Geometry;
class CookContext;
struct NodeType;

enum class ForceType { Gravity = 1, Wind, Drag, CurlNoise, Attract, Vortex };

struct Force {
    ForceType type = ForceType::Gravity;
    Vec3 p{0};          // position (attract, vortex)
    Vec3 dir{0, -1, 0}; // gravity vector / wind velocity / vortex axis
    float strength = 1;
    float radius = 1;
    float freq = 1, speed = 0; // curl noise, wind noise
    float noise = 0;           // wind gusts (velocity amplitude)
    float air = 1;             // wind / drag air resistance (1/s)
    int falloff = 0;           // attract / vortex: 0 none, 1 inverse square, 2 inside radius only
    float suction = 0;         // vortex: pull toward the axis
};

struct ForceField {
    std::vector<Force> forces;
    bool hasGravity() const;
    Vec3 gravity() const; // sum of the gravity forces
    bool empty() const { return forces.empty(); }
    // Acceleration at position p moving at v, at time t (seconds). withGravity = false leaves the
    // Gravity forces out (for solvers that handle gravity themselves, like Pyro's buoyancy).
    Vec3 accel(const Vec3& p, const Vec3& v, float t, bool withGravity = true) const;
    // True if any force depends on position or velocity (otherwise accel is the same everywhere).
    bool varies() const;
};

// Reads the forces a chain of force nodes produced. Geometry without force points gives no forces.
ForceField readForces(const Geometry& g);

// For solvers: the forces wired into input `idx`, evaluated at `frame` (animated force parameters work).
ForceField solverForces(CookContext& c, int idx, float frame);
// The label solvers give their Forces input.
extern const char* const kForcesInputLabel;

// True for the force node types (gravity, popwind, popdrag, popcurlnoise, popattract, popvortex).
bool isForceType(const std::string& type);
void registerForceNodes(std::vector<NodeType>& types);

} // namespace hd
