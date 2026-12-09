#ifndef FABRIK_SOLVER_H_
#define FABRIK_SOLVER_H_

#include <glm/mat3x3.hpp>
#include <glm/vec3.hpp>

namespace GLOO {

// Local rotation of one joint relative to its parent, in radians.
// Applied as glm::quat(glm::vec3(rx, ry, rz)).
struct EulerAngle {
  float rx, ry, rz;
};

// Inclusive range of that local rotation.
struct AngleLimit {
  float rx_min, rx_max;
  float ry_min, ry_max;
  float rz_min, rz_max;
};

// Two-bone limb. `upper` is the mid joint's local offset from the root
// joint (shoulder or hip). `lower` is the end effector's local offset
// from the mid joint (elbow or knee). Both are parent-local and fixed.
struct FabrikLimb {
  glm::vec3 upper;
  glm::vec3 lower;
  AngleLimit root_limit;
  AngleLimit mid_limit;
  // 0 = x, 1 = y, 2 = z. The mid joint bends about this one local axis.
  int hinge_axis;
};

struct FabrikResult {
  EulerAngle root;
  EulerAngle mid;
  // Distance, in world pixels, between the end joint and the click on screen.
  float error;
  bool reachable;
  // Forward/backward passes run before the chain was within tolerance,
  // or the full budget when it never got there.
  int iterations;
};

// The click supplies x and y. Depth is the limb root's own z, so the solver
// has one 3D target instead of a free z. parent_rotation maps the limb's
// parent frame into the world.
struct ScreenTarget {
  glm::mat3 parent_rotation;
  glm::vec3 root_world;
  float x;
  float y;
};

// Moves the two-bone chain so its end joint lands on the click when some
// xyz rotation inside the limits can do that. Otherwise it minimizes the
// on-screen distance.
FabrikResult SolveFabrik(const FabrikLimb& limb, const EulerAngle& root_angle,
                         const EulerAngle& mid_angle,
                         const ScreenTarget& target);

}  // namespace GLOO

#endif
