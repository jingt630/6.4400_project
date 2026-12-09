#include "FabrikSolver.hpp"

#include <cmath>

#include <glm/gtc/quaternion.hpp>

namespace GLOO {
namespace {

float Clamp(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

glm::quat Quat(const EulerAngle& angle) {
  return glm::quat(glm::vec3(angle.rx, angle.ry, angle.rz));
}

void ClampAngle(EulerAngle& angle, const AngleLimit& limit) {
  angle.rx = Clamp(angle.rx, limit.rx_min, limit.rx_max);
  angle.ry = Clamp(angle.ry, limit.ry_min, limit.ry_max);
  angle.rz = Clamp(angle.rz, limit.rz_min, limit.rz_max);
}

float& Component(EulerAngle& angle, int axis) {
  if (axis == 0) return angle.rx;
  if (axis == 1) return angle.ry;
  return angle.rz;
}

float MinComponent(const AngleLimit& limit, int axis) {
  if (axis == 0) return limit.rx_min;
  if (axis == 1) return limit.ry_min;
  return limit.rz_min;
}

float MaxComponent(const AngleLimit& limit, int axis) {
  if (axis == 0) return limit.rx_max;
  if (axis == 1) return limit.ry_max;
  return limit.rz_max;
}

// Twist is the local axis the bone lies along. It does not aim the bone.
int TwistAxis(const glm::vec3& offset) {
  glm::vec3 a = glm::abs(offset);
  if (a.x >= a.y && a.x >= a.z) return 0;
  if (a.y >= a.z) return 1;
  return 2;
}

glm::vec3 BoneEnd(const EulerAngle& root, const EulerAngle& mid,
                  const glm::vec3& upper, const glm::vec3& lower) {
  glm::quat root_q = Quat(root);
  return root_q * (upper + Quat(mid) * lower);
}

// Signed bend of `desired` away from `rest`, about one local axis.
float HingeAngle(const glm::vec3& rest, const glm::vec3& desired, int axis) {
  glm::vec3 hinge(0.f);
  hinge[axis] = 1.f;
  glm::vec3 r = rest - hinge * glm::dot(rest, hinge);
  glm::vec3 d = desired - hinge * glm::dot(desired, hinge);
  if (glm::length(r) < 1e-5f || glm::length(d) < 1e-5f) return 0.f;
  r = glm::normalize(r);
  d = glm::normalize(d);
  return std::atan2(glm::dot(hinge, glm::cross(r, d)), glm::dot(r, d));
}

void SeedSwing(const glm::vec3& rest, const glm::vec3& desired, int twist,
               float& swing_a, float& swing_b) {
  glm::vec3 d = glm::normalize(desired);
  if (twist == 0) {
    // Bone lies along x. swing_a is ry, swing_b is rz.
    if (rest.x < 0.f) {
      swing_a = std::atan2(d.z, -d.x);
      swing_b = std::asin(Clamp(-d.y, -1.f, 1.f));
    } else {
      swing_a = std::atan2(-d.z, d.x);
      swing_b = std::asin(Clamp(d.y, -1.f, 1.f));
    }
  } else {
    // Bone lies along y. swing_a is rx, swing_b is rz.
    swing_a = std::atan2(-d.z, -d.y);
    swing_b = std::atan2(d.x, -d.y);
  }
}

// Aim the root bone at `direction` and keep the result inside the limit.
// Twist (roll around the bone) is preserved, then clamped.
EulerAngle FitRoot(const FabrikLimb& limb, EulerAngle root,
                   const glm::vec3& direction) {
  if (glm::length(direction) < 1e-5f) {
    ClampAngle(root, limb.root_limit);
    return root;
  }
  const int twist = TwistAxis(limb.upper);
  const int swing_a = twist == 0 ? 1 : 0;
  const int swing_b = 2;
  float& a = Component(root, swing_a);
  float& b = Component(root, swing_b);
  float seed_a = 0.f;
  float seed_b = 0.f;
  SeedSwing(limb.upper, direction, twist, seed_a, seed_b);
  a = Clamp(seed_a, MinComponent(limb.root_limit, swing_a),
            MaxComponent(limb.root_limit, swing_a));
  b = Clamp(seed_b, MinComponent(limb.root_limit, swing_b),
            MaxComponent(limb.root_limit, swing_b));
  Component(root, twist) =
      Clamp(Component(root, twist), MinComponent(limb.root_limit, twist),
            MaxComponent(limb.root_limit, twist));

  glm::vec3 desired = glm::normalize(direction);
  glm::vec3 rest = glm::normalize(limb.upper);
  for (int step = 0; step < 8; ++step) {
    auto score = [&](float aa, float bb) {
      EulerAngle trial = root;
      Component(trial, swing_a) = aa;
      Component(trial, swing_b) = bb;
      return glm::dot(glm::normalize(Quat(trial) * rest), desired);
    };
    float aa = Component(root, swing_a);
    float bb = Component(root, swing_b);
    float base = score(aa, bb);
    const float delta = 0.04f;
    float a_lo = MinComponent(limb.root_limit, swing_a);
    float a_hi = MaxComponent(limb.root_limit, swing_a);
    float b_lo = MinComponent(limb.root_limit, swing_b);
    float b_hi = MaxComponent(limb.root_limit, swing_b);
    float up = score(Clamp(aa + delta, a_lo, a_hi), bb);
    float dn = score(Clamp(aa - delta, a_lo, a_hi), bb);
    if (up > base && up >= dn) aa = Clamp(aa + delta, a_lo, a_hi);
    else if (dn > base) aa = Clamp(aa - delta, a_lo, a_hi);
    base = score(aa, bb);
    up = score(aa, Clamp(bb + delta, b_lo, b_hi));
    dn = score(aa, Clamp(bb - delta, b_lo, b_hi));
    if (up > base && up >= dn) bb = Clamp(bb + delta, b_lo, b_hi);
    else if (dn > base) bb = Clamp(bb - delta, b_lo, b_hi);
    Component(root, swing_a) = aa;
    Component(root, swing_b) = bb;
  }
  return root;
}

EulerAngle FitHinge(const FabrikLimb& limb, EulerAngle mid,
                    const EulerAngle& root, const glm::vec3& end_delta) {
  glm::vec3 desired = glm::inverse(Quat(root)) * end_delta;
  float flexion = HingeAngle(limb.lower, desired, limb.hinge_axis);
  Component(mid, limb.hinge_axis) =
      Clamp(flexion, MinComponent(limb.mid_limit, limb.hinge_axis),
            MaxComponent(limb.mid_limit, limb.hinge_axis));
  ClampAngle(mid, limb.mid_limit);
  return mid;
}

glm::vec3 WorldEnd(const FabrikLimb& limb, const EulerAngle& root,
                  const EulerAngle& mid, const ScreenTarget& target) {
  return target.root_world +
         target.parent_rotation * BoneEnd(root, mid, limb.upper, limb.lower);
}

// On-screen distance is what the click cares about. Depth is only a tie
// break, so a joint may leave its plane when that is the only way to
// put the end joint on the cursor.
float ScreenError(const FabrikLimb& limb, const EulerAngle& root,
                  const EulerAngle& mid, const ScreenTarget& target) {
  glm::vec3 world = WorldEnd(limb, root, mid, target);
  float dx = world.x - target.x;
  float dy = world.y - target.y;
  return std::sqrt(dx * dx + dy * dy);
}

float DepthShift(const FabrikLimb& limb, const EulerAngle& root,
                 const EulerAngle& mid, const ScreenTarget& target) {
  glm::vec3 world = WorldEnd(limb, root, mid, target);
  return std::fabs(world.z - target.root_world.z);
}

bool Closer(float xy_a, float depth_a, float xy_b, float depth_b) {
  if (xy_a < xy_b - 0.05f) return true;
  if (xy_b < xy_a - 0.05f) return false;
  return depth_a < depth_b;
}

void Polish(const FabrikLimb& limb, EulerAngle& root, EulerAngle& mid,
            const ScreenTarget& target) {
  float* value[6] = {&root.rx, &root.ry, &root.rz, &mid.rx, &mid.ry, &mid.rz};
  float lo[6] = {limb.root_limit.rx_min, limb.root_limit.ry_min,
                 limb.root_limit.rz_min, limb.mid_limit.rx_min,
                 limb.mid_limit.ry_min,  limb.mid_limit.rz_min};
  float hi[6] = {limb.root_limit.rx_max, limb.root_limit.ry_max,
                 limb.root_limit.rz_max, limb.mid_limit.rx_max,
                 limb.mid_limit.ry_max,  limb.mid_limit.rz_max};
  const float steps[] = {0.35f, 0.12f, 0.04f, 0.012f};
  for (int s = 0; s < 4; ++s) {
    float step = steps[s];
    for (int sweep = 0; sweep < 24; ++sweep) {
      if (ScreenError(limb, root, mid, target) < 0.4f) return;
      bool improved = false;
      for (int i = 0; i < 6; ++i) {
        float original = *value[i];
        float best = original;
        float best_xy = ScreenError(limb, root, mid, target);
        float best_depth = DepthShift(limb, root, mid, target);
        float trials[2] = {Clamp(original + step, lo[i], hi[i]),
                           Clamp(original - step, lo[i], hi[i])};
        for (int t = 0; t < 2; ++t) {
          *value[i] = trials[t];
          float xy = ScreenError(limb, root, mid, target);
          float depth = DepthShift(limb, root, mid, target);
          if (Closer(xy, depth, best_xy, best_depth)) {
            best = trials[t];
            best_xy = xy;
            best_depth = depth;
          }
        }
        *value[i] = best;
        if (best != original) improved = true;
      }
      if (!improved) break;
    }
  }
}

}  // namespace

FabrikResult SolveFabrik(const FabrikLimb& limb, const EulerAngle& root_angle,
                         const EulerAngle& mid_angle,
                         const ScreenTarget& screen) {
  const float kLengthEpsilon = 1e-4f;
  const float kReachTolerance = 1.5f;
  const int kIterations = 12;

  // Click is x,y. The limb root's own depth fills in z, one plane per limb.
  glm::vec3 world_target(screen.x, screen.y, screen.root_world.z);
  glm::vec3 target =
      glm::transpose(screen.parent_rotation) * (world_target - screen.root_world);

  EulerAngle root = root_angle;
  EulerAngle mid = mid_angle;
  ClampAngle(root, limb.root_limit);
  ClampAngle(mid, limb.mid_limit);

  const float upper_length = glm::length(limb.upper);
  const float lower_length = glm::length(limb.lower);

  FabrikResult best;
  best.root = root;
  best.mid = mid;
  best.error = ScreenError(limb, root, mid, screen);
  best.reachable = best.error <= kReachTolerance;
  best.iterations = 0;

  auto consider = [&](EulerAngle candidate_root, EulerAngle candidate_mid) {
    ClampAngle(candidate_root, limb.root_limit);
    ClampAngle(candidate_mid, limb.mid_limit);
    Polish(limb, candidate_root, candidate_mid, screen);
    float error = ScreenError(limb, candidate_root, candidate_mid, screen);
    float depth = DepthShift(limb, candidate_root, candidate_mid, screen);
    float best_depth = DepthShift(limb, best.root, best.mid, screen);
    if (Closer(error, depth, best.error, best_depth)) {
      best.root = candidate_root;
      best.mid = candidate_mid;
      best.error = error;
    }
  };

  glm::vec3 elbow = Quat(root) * limb.upper;
  glm::vec3 hand = BoneEnd(root, mid, limb.upper, limb.lower);

  int iterations_used = 0;
  for (int iteration = 0; iteration < kIterations; ++iteration) {
    iterations_used = iteration + 1;
    // Forward reaching: put the hand on the target, then pull the elbow
    // along so the forearm keeps its length.
    hand = target;
    glm::vec3 toward_elbow = elbow - hand;
    if (glm::length(toward_elbow) < kLengthEpsilon) toward_elbow = -hand;
    if (glm::length(toward_elbow) < kLengthEpsilon) toward_elbow = limb.upper;
    elbow = hand + glm::normalize(toward_elbow) * lower_length;

    // Backward reaching: pin the shoulder or hip, then restore bone lengths.
    if (glm::length(elbow) < kLengthEpsilon) elbow = limb.upper;
    elbow = glm::normalize(elbow) * upper_length;
    root = FitRoot(limb, root, elbow);
    elbow = Quat(root) * limb.upper;

    glm::vec3 toward_hand = hand - elbow;
    if (glm::length(toward_hand) < kLengthEpsilon) {
      toward_hand = Quat(root) * (Quat(mid) * limb.lower);
    }
    if (glm::length(toward_hand) < kLengthEpsilon) toward_hand = limb.lower;
    hand = elbow + glm::normalize(toward_hand) * lower_length;
    mid = FitHinge(limb, mid, root, hand - elbow);
    hand = BoneEnd(root, mid, limb.upper, limb.lower);
    elbow = Quat(root) * limb.upper;
    if (ScreenError(limb, root, mid, screen) <= kReachTolerance) break;
  }
  consider(root, mid);

  // Also start from a straight limb aimed at the click, and from the big
  // bend at each end of its range. Each xyz limit is searched from there.
  EulerAngle aimed = FitRoot(limb, root_angle, target);
  EulerAngle straight = mid_angle;
  Component(straight, limb.hinge_axis) = 0.f;
  consider(aimed, straight);

  float hinge_min = MinComponent(limb.mid_limit, limb.hinge_axis);
  float hinge_max = MaxComponent(limb.mid_limit, limb.hinge_axis);
  float hinge_samples[3] = {hinge_min, 0.5f * (hinge_min + hinge_max), hinge_max};
  for (int sample = 0; sample < 3; ++sample) {
    EulerAngle bent = mid_angle;
    Component(bent, limb.hinge_axis) = hinge_samples[sample];
    consider(root_angle, bent);
  }

  best.reachable = best.error <= kReachTolerance;
  best.iterations = iterations_used;
  return best;
}

}  // namespace GLOO
