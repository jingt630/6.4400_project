#include "StickFigureNode.hpp"

#include "OrthoCameraNode.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "gloo/Material.hpp"
#include "gloo/InputManager.hpp"
#include "gloo/components/MaterialComponent.hpp"
#include "gloo/components/RenderingComponent.hpp"
#include "gloo/components/ShadingComponent.hpp"
#include "gloo/debug/PrimitiveFactory.hpp"
#include "gloo/external.hpp"
#include "gloo/shaders/PhongShader.hpp"
#include "gloo/utils.hpp"

#include <glm/gtc/quaternion.hpp>

namespace GLOO {
namespace {
const float kJointRadius = 15.f;
const float kBoneRadius = 7.f;
const float kHeadScale = 1.9f;

float Rad(float degrees) {
  return degrees * kPi / 180.f;
}

AngleLimit Limits(float rx_min, float rx_max, float ry_min, float ry_max,
                  float rz_min, float rz_max) {
  return {Rad(rx_min), Rad(rx_max), Rad(ry_min), Rad(ry_max), Rad(rz_min),
          Rad(rz_max)};
}

// Every bone hangs in the yz plane and the character faces +Z, toward the
// camera. The only free axis is x, which swings that bone toward the
// camera (negative) or away from it (positive). y and z are pinned at 0
// so a limb cannot twist or step out sideways. That keeps both feet and
// both hands under the body, which is the pose a later gravity pass can
// balance.

// Arms hang down, same as the legs, so both shoulders share this range.
// Forward swing (toward the camera) is negative, backswing is positive.
AngleLimit ShoulderLimits() {
  return Limits(-160.f, 50.f, 0.f, 0.f, 0.f, 0.f);
}
// Elbow flexion folds the forearm toward the camera.
AngleLimit ElbowLimits() {
  return Limits(-150.f, 10.f, 0.f, 0.f, 0.f, 0.f);
}
// Flexion 120° toward the camera, extension 30° back. No twist, no splay.
AngleLimit HipLimits() {
  return Limits(-120.f, 30.f, 0.f, 0.f, 0.f, 0.f);
}
// The knee only kicks. Positive folds the shin away from the camera.
AngleLimit KneeLimits() {
  return Limits(0.f, 140.f, 0.f, 0.f, 0.f, 0.f);
}
// The foot points forward from the ankle. Positive tips the toes down.
AngleLimit AnkleLimits() {
  return Limits(-25.f, 50.f, 0.f, 0.f, 0.f, 0.f);
}
// Pelvis keeps all three axes: tilt toward the camera, turn left and
// right, and lean sideways. The facing switch is applied on top of this.
AngleLimit PelvisLimits() {
  return Limits(-20.f, 20.f, -40.f, 40.f, -15.f, 15.f);
}
// The spine bends only the chest, head, and arms. The legs stay on the pelvis.
AngleLimit SpineLimits() {
  return Limits(-40.f, 70.f, 0.f, 0.f, 0.f, 0.f);
}
AngleLimit TorsoLimits() {
  return Limits(-25.f, 60.f, 0.f, 0.f, 0.f, 0.f);
}
AngleLimit NeckLimits() {
  return Limits(-60.f, 50.f, 0.f, 0.f, 0.f, 0.f);
}
}  // namespace

StickFigureNode::StickFigureNode(float ground_y, float x, float platform_left,
                                   float platform_right)
    : SceneNode(),
      facing_camera_(false),
      solve_report_(),
      ground_y_(ground_y),
      platform_left_(platform_left),
      platform_right_(platform_right),
      view_(nullptr),
      velocity_(0.f),
      physics_pitch_(0.f),
      pitch_velocity_(0.f),
      game_over_time_(-1.f),
      com_marker_(nullptr),
      sim_scale_(0.75f),
      limb_omega_{},
      prev_hip_rx_{},
      torso_omega_(0.f),
      neck_omega_(0.f),
      arm_omega_{},
      foot_pinned_{false, false},
      foot_pin_{},
      friction_(0.85f),
      damping_(1.f) {
  const float kSpine = 48.f;
  const float kChest = 77.f;
  const float kNeck = 42.f;
  const float kHead = 34.f;
  const float kShoulder = 48.f;
  const float kUpperArm = 100.f;
  const float kForearm = 90.f;
  const float kUpperLeg = 130.f;
  const float kShin = 120.f;

  // Standing, facing the camera. Every joint sits at z = 0, and the
  // shoulders and hips sit at y = 0 so the arms and legs drop straight
  // down instead of starting out to the side.
  glm::vec3 upper_arm(0.f, -kUpperArm, 0.f);
  glm::vec3 forearm(0.f, -kForearm, 0.f);
  glm::vec3 left_shoulder(kShoulder, 0.f, 0.f);
  glm::vec3 right_shoulder(-kShoulder, 0.f, 0.f);
  glm::vec3 left_hip(32.f, 0.f, 0.f);
  glm::vec3 right_hip(-32.f, 0.f, 0.f);
  glm::vec3 thigh(0.f, -kUpperLeg, 0.f);
  glm::vec3 shin(0.f, -kShin, 0.f);
  // Facing the camera, forward is +Z. Facing right, the pelvis turn maps
  // it to screen right.
  glm::vec3 foot(0.f, 0.f, 40.f);

  // The root only translates. The visible pelvis hangs a little below
  // it, and that is the joint the sliders rotate. Feet are spawned above
  // the platform so gravity can drop them onto it.
  const float kPelvisBelow = 36.f;
  const float kSpawnHeight = 240.f;
  float leg_drop = -kPelvisBelow + thigh.y + shin.y;
  root_spawn_ =
      glm::vec3(x, ground_y + kJointRadius - leg_drop + kSpawnHeight, 0.f);

  // Character's left side is +X (screen right when facing the camera).
  // Character's right side is -X.
  // 0 root, 1 pelvis, 2 spine, 3 torso, 4 neck, 5 head, then the limbs.
  // The spine is the parent of the chest. Bending it does not move the legs.
  AddJoint("Root", -1, root_spawn_, false, Limits(0, 0, 0, 0, 0, 0));
  AddJoint("Pelvis", 0, glm::vec3(0.f, -kPelvisBelow, 0.f), true, PelvisLimits());
  // The spine sits on the pelvis. The chest bone keeps the old length,
  // so the shoulders and head stay where they were.
  AddJoint("Spine", 1, glm::vec3(0.f), true, SpineLimits());
  AddJoint("Torso", 2, glm::vec3(0.f, kSpine + kChest, 0.f), true, TorsoLimits());
  AddJoint("Neck", 3, glm::vec3(0.f, kNeck, 0.f), true, NeckLimits());
  AddJoint("Head", 4, glm::vec3(0.f, kHead, 0.f), false, Limits(0, 0, 0, 0, 0, 0));

  AddJoint("Left shoulder", 3, left_shoulder, true, ShoulderLimits());
  AddJoint("Left elbow", 6, upper_arm, true, ElbowLimits());
  AddJoint("Left hand", 7, forearm, false, Limits(0, 0, 0, 0, 0, 0));

  AddJoint("Right shoulder", 3, right_shoulder, true, ShoulderLimits());
  AddJoint("Right elbow", 9, upper_arm, true, ElbowLimits());
  AddJoint("Right hand", 10, forearm, false, Limits(0, 0, 0, 0, 0, 0));

  AddJoint("Left hip", 1, left_hip, true, HipLimits());
  AddJoint("Left knee", 12, thigh, true, KneeLimits());
  AddJoint("Left ankle", 13, shin, false, AnkleLimits());
  AddJoint("Left foot", 14, foot, false, Limits(0, 0, 0, 0, 0, 0));

  AddJoint("Right hip", 1, right_hip, true, HipLimits());
  AddJoint("Right knee", 16, thigh, true, KneeLimits());
  AddJoint("Right ankle", 17, shin, false, AnkleLimits());
  AddJoint("Right foot", 18, foot, false, Limits(0, 0, 0, 0, 0, 0));

  ShowControl("Left shoulder", "1  Left arm",
              "Torso > Left shoulder > Left elbow > Left hand");
  ShowControl("Left elbow", nullptr, nullptr);
  ShowControl("Right shoulder", "2  Right arm",
              "Torso > Right shoulder > Right elbow > Right hand");
  ShowControl("Right elbow", nullptr, nullptr);
  ShowControl("Left hip", "3  Left leg",
              "Pelvis > Left hip > Left knee > Left ankle > Left foot");
  ShowControl("Left knee", nullptr, nullptr);
  ShowControl("Right hip", "4  Right leg",
              "Pelvis > Right hip > Right knee > Right ankle > Right foot");
  ShowControl("Right knee", nullptr, nullptr);
  ShowControl("Pelvis", "Body", "Root > Pelvis");
  ShowControl("Spine", nullptr, "Pelvis > Spine > Torso");
  ShowControl("Torso", nullptr, "Spine > Torso");
  ShowControl("Neck", nullptr, "Torso > Neck > Head");

  NameAxes("Left shoulder", "x swing", "y twist", "z side");
  NameAxes("Right shoulder", "x swing", "y twist", "z side");
  NameAxes("Left elbow", "x bend", "y twist", "z side");
  NameAxes("Right elbow", "x bend", "y twist", "z side");
  NameAxes("Left hip", "x kick", "y twist", "z side");
  NameAxes("Right hip", "x kick", "y twist", "z side");
  NameAxes("Left knee", "x kick", "y twist", "z side");
  NameAxes("Right knee", "x kick", "y twist", "z side");
  NameAxes("Pelvis", "x tilt", "y turn", "z lean");
  NameAxes("Spine", "x bend", "y twist", "z side");
  NameAxes("Torso", "x bend", "y turn", "z lean");
  NameAxes("Neck", "x nod", "y turn", "z tilt");

  AssignMasses();
  AddVisuals();
  ApplyAngles();
  UpdateComMarker();
}

void StickFigureNode::AddJoint(const std::string& name, int parent,
                               const glm::vec3& offset, bool control,
                               const AngleLimit& limit) {
  auto node = make_unique<SceneNode>();
  node->GetTransform().SetPosition(offset);
  Joint joint;
  joint.name = name;
  joint.node = node.get();
  joint.angle = {0.f, 0.f, 0.f};
  joint.limit = limit;
  joint.section = nullptr;
  joint.hierarchy = nullptr;
  joint.axis_label[0] = "x";
  joint.axis_label[1] = "y";
  joint.axis_label[2] = "z";
  joint.control = control;
  joint.mass = 0.f;
  if (parent < 0) {
    AddChild(std::move(node));
  } else {
    joints_[parent].node->AddChild(std::move(node));
  }
  joints_.push_back(joint);
}

void StickFigureNode::NameAxes(const char* name, const char* x, const char* y,
                               const char* z) {
  int index = FindJoint(name);
  joints_[index].axis_label[0] = x;
  joints_[index].axis_label[1] = y;
  joints_[index].axis_label[2] = z;
}

void StickFigureNode::ShowControl(const char* name, const char* section,
                                  const char* hierarchy) {
  int index = FindJoint(name);
  joints_[index].section = section;
  joints_[index].hierarchy = hierarchy;
  controls_.push_back(static_cast<size_t>(index));
}

int StickFigureNode::FindJoint(const std::string& name) const {
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (joints_[i].name == name) return static_cast<int>(i);
  }
  return -1;
}

void StickFigureNode::AssignMasses() {
  // Shares of body mass. The number lives on the segment that ends at the
  // joint, spread along that bone, not piled on the sphere.
  auto set = [this](const char* name, float mass) {
    joints_[FindJoint(name)].mass = mass;
  };
  set("Pelvis", 0.14f);
  set("Spine", 0.16f);
  set("Torso", 0.18f);
  set("Neck", 0.02f);
  set("Head", 0.07f);
  set("Left shoulder", 0.01f);
  set("Right shoulder", 0.01f);
  set("Left elbow", 0.028f);
  set("Right elbow", 0.028f);
  set("Left hand", 0.016f);
  set("Right hand", 0.016f);
  set("Left hip", 0.02f);
  set("Right hip", 0.02f);
  set("Left knee", 0.09f);
  set("Right knee", 0.09f);
  set("Left ankle", 0.036f);
  set("Right ankle", 0.036f);
  set("Left foot", 0.01f);
  set("Right foot", 0.01f);
}

void StickFigureNode::AddVisuals() {
  auto shader = std::make_shared<PhongShader>();
  float max_mass = 0.f;
  for (const Joint& joint : joints_) {
    if (joint.mass > max_mass) max_mass = joint.mass;
  }
  auto mass_material = [max_mass](float mass) {
    float t = max_mass > 0.f ? mass / max_mass : 0.f;
    if (t < 0.f) t = 0.f;
    if (t > 1.f) t = 1.f;
    // Light gold is a light segment. Deep red is a heavy one.
    glm::vec3 color = glm::mix(glm::vec3(0.96f, 0.90f, 0.55f),
                               glm::vec3(0.42f, 0.02f, 0.05f), t);
    return std::make_shared<Material>(color, color, glm::vec3(0.18f), 16.f);
  };
  std::shared_ptr<VertexObject> sphere_mesh =
      PrimitiveFactory::CreateSphere(kJointRadius, 20, 16);
  std::shared_ptr<VertexObject> cylinder_mesh =
      PrimitiveFactory::CreateCylinder(kBoneRadius, 1.f, 16);
  const glm::vec3 y_axis(0.f, 1.f, 0.f);

  for (const Joint& joint : joints_) {
    // The root is the point gravity moves. It is not a body joint.
    if (joint.name == "Root") continue;
    auto sphere = make_unique<SceneNode>();
    sphere->CreateComponent<ShadingComponent>(shader);
    sphere->CreateComponent<RenderingComponent>(sphere_mesh);
    sphere->CreateComponent<MaterialComponent>(mass_material(joint.mass));
    if (joint.name == "Head") {
      sphere->GetTransform().SetScale(glm::vec3(kHeadScale));
    }
    joint.node->AddChild(std::move(sphere));
  }

  for (size_t i = 1; i < joints_.size(); i++) {
    if (joints_[i - 1].name == "Root" && joints_[i].name == "Pelvis") continue;
    // Parent index is not i - 1 for every joint. Skip the link whose
    // parent is the invisible root, which is only the pelvis.
    if (joints_[i].node->GetParentPtr() == joints_[0].node) continue;
    glm::vec3 offset = joints_[i].node->GetTransform().GetPosition();
    float length = glm::length(offset);
    if (length < 1e-4f) {
      continue;
    }

    auto bone = make_unique<SceneNode>();
    bone->CreateComponent<ShadingComponent>(shader);
    bone->CreateComponent<RenderingComponent>(cylinder_mesh);
    bone->CreateComponent<MaterialComponent>(mass_material(joints_[i].mass));

    glm::vec3 direction = offset / length;
    glm::vec3 axis = glm::cross(y_axis, direction);
    if (glm::length(axis) < 1e-6f) {
      if (direction.y < 0.f) {
        bone->GetTransform().SetRotation(glm::vec3(1.f, 0.f, 0.f), kPi);
      }
    } else {
      float angle =
          std::acos(glm::clamp(glm::dot(y_axis, direction), -1.f, 1.f));
      bone->GetTransform().SetRotation(glm::normalize(axis), angle);
    }
    bone->GetTransform().SetScale(glm::vec3(1.f, length, 1.f));
    joints_[i].node->GetParentPtr()->AddChild(std::move(bone));
  }

  // The center of mass is drawn apart from the weight colors so the two
  // stay readable. It is updated from the segment masses each frame.
  auto marker = make_unique<SceneNode>();
  auto marker_color = std::make_shared<Material>(glm::vec3(0.95f, 0.95f, 1.f),
                                                 glm::vec3(0.95f, 0.95f, 1.f),
                                                 glm::vec3(0.2f), 12.f);
  marker->CreateComponent<ShadingComponent>(shader);
  marker->CreateComponent<RenderingComponent>(
      PrimitiveFactory::CreateSphere(8.f, 14, 10));
  marker->CreateComponent<MaterialComponent>(marker_color);
  com_marker_ = marker.get();
  AddChild(std::move(marker));
}

void StickFigureNode::ResetToTPose() {
  for (size_t i = 0; i < joints_.size(); ++i) {
    joints_[i].angle.rx = 0.f;
    joints_[i].angle.ry = 0.f;
    joints_[i].angle.rz = 0.f;
  }
  facing_camera_ = false;
  solve_report_.valid = false;
  game_over_time_ = -1.f;
  limb_omega_[0][0] = limb_omega_[0][1] = 0.f;
  limb_omega_[1][0] = limb_omega_[1][1] = 0.f;
  prev_hip_rx_[0] = prev_hip_rx_[1] = 0.f;
  torso_omega_ = 0.f;
  neck_omega_ = 0.f;
  arm_omega_[0][0] = arm_omega_[0][1] = 0.f;
  arm_omega_[1][0] = arm_omega_[1][1] = 0.f;
  foot_pinned_[0] = foot_pinned_[1] = false;
  velocity_ = glm::vec3(0.f);
  physics_pitch_ = 0.f;
  pitch_velocity_ = 0.f;
  joints_[FindJoint("Root")].node->GetTransform().SetPosition(root_spawn_);
  ApplyAngles();
  UpdateComMarker();
}

void StickFigureNode::SetFacingCamera(bool facing_camera) {
  facing_camera_ = facing_camera;
  ApplyAngles();
}

void StickFigureNode::ApplyAngles() {
  // Facing right turns the whole T-pose 90° about Y, so the arms point
  // toward and away from the camera and the body reads as a flat profile.
  float yaw = facing_camera_ ? 0.f : kPi * 0.5f;
  glm::quat turn = glm::angleAxis(yaw, glm::vec3(0.f, 1.f, 0.f));
  for (size_t i = 0; i < joints_.size(); i++) {
    EulerAngle& angle = joints_[i].angle;
    const AngleLimit& limit = joints_[i].limit;
    angle.rx = angle.rx < limit.rx_min ? limit.rx_min
               : (angle.rx > limit.rx_max ? limit.rx_max : angle.rx);
    angle.ry = angle.ry < limit.ry_min ? limit.ry_min
               : (angle.ry > limit.ry_max ? limit.ry_max : angle.ry);
    angle.rz = angle.rz < limit.rz_min ? limit.rz_min
               : (angle.rz > limit.rz_max ? limit.rz_max : angle.rz);
    glm::quat bend(glm::vec3(angle.rx, angle.ry, angle.rz));
    // Facing yaw stays on the pelvis, so the legs turn with the hips.
    // The weight's forward pitch is applied on the spine only, so the
    // chest can lean without rotating the legs.
    if (joints_[i].name == "Pelvis") {
      joints_[i].node->GetTransform().SetRotation(turn * bend);
    } else if (joints_[i].name == "Spine") {
      const AngleLimit& spine = joints_[i].limit;
      if (physics_pitch_ < spine.rx_min) physics_pitch_ = spine.rx_min;
      if (physics_pitch_ > spine.rx_max) physics_pitch_ = spine.rx_max;
      glm::quat pitch = glm::angleAxis(physics_pitch_, glm::vec3(1.f, 0.f, 0.f));
      joints_[i].node->GetTransform().SetRotation(pitch * bend);
    } else {
      joints_[i].node->GetTransform().SetRotation(bend);
    }
  }
}

bool StickFigureNode::GameOverFlashOn() const {
  if (game_over_time_ < 0.f) return false;
  float phase = std::fmod(game_over_time_, 0.28f);
  if (phase < 0.f) phase += 0.28f;
  return phase < 0.14f;
}

bool StickFigureNode::HeadOnPlatform() const {
  int index = FindJoint("Head");
  glm::vec3 center = joints_[index].node->GetTransform().GetWorldPosition();
  float radius = kJointRadius * kHeadScale;
  if (center.x < platform_left_ || center.x > platform_right_) return false;
  return center.y - radius <= ground_y_ + 1.f;
}

int StickFigureNode::HeldLimbNumber() const {
  // 1 wins if several number keys are down together.
  if (InputManager::GetInstance().IsKeyPressed('1')) return 1;
  if (InputManager::GetInstance().IsKeyPressed('2')) return 2;
  if (InputManager::GetInstance().IsKeyPressed('3')) return 3;
  if (InputManager::GetInstance().IsKeyPressed('4')) return 4;
  return 0;
}

glm::vec3 StickFigureNode::SegmentPoint(size_t index) const {
  const Joint& joint = joints_[index];
  glm::vec3 here = joint.node->GetTransform().GetWorldPosition();
  // Pelvis mass sits in the pelvis. The link up to the invisible root is
  // not a body segment.
  if (joint.name == "Pelvis") return here;
  const SceneNode* parent = joint.node->GetParentPtr();
  if (parent == nullptr) return here;
  glm::vec3 above = parent->GetTransform().GetWorldPosition();
  return 0.5f * (here + above);
}

float StickFigureNode::TotalMass() const {
  float sum = 0.f;
  for (const Joint& joint : joints_) sum += joint.mass;
  return sum;
}

glm::vec3 StickFigureNode::ComputeCOM() const {
  glm::vec3 weighted(0.f);
  float sum = 0.f;
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (joints_[i].mass <= 0.f) continue;
    weighted += joints_[i].mass * SegmentPoint(i);
    sum += joints_[i].mass;
  }
  if (sum <= 0.f) return glm::vec3(0.f);
  return weighted / sum;
}

float StickFigureNode::InertiaAbout(const glm::vec3& pivot,
                                   const glm::vec3& axis) const {
  float inertia = 0.f;
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (joints_[i].mass <= 0.f) continue;
    glm::vec3 rel = SegmentPoint(i) - pivot;
    rel -= axis * glm::dot(rel, axis);
    inertia += joints_[i].mass * glm::dot(rel, rel);
  }
  return inertia;
}

void StickFigureNode::UpdateComMarker() {
  if (com_marker_ == nullptr) return;
  com_marker_->GetTransform().SetPosition(ComputeCOM());
}

void StickFigureNode::PlaceRigidBody(const glm::vec3& com_target) {
  ApplyAngles();
  Joint& root = joints_[FindJoint("Root")];
  glm::vec3 position = root.node->GetTransform().GetPosition();
  root.node->GetTransform().SetPosition(position + (com_target - ComputeCOM()));
}

glm::vec3 StickFigureNode::FootPosition(int leg) const {
  const char* feet[2] = {"Left foot", "Right foot"};
  return joints_[FindJoint(feet[leg])].node->GetTransform().GetWorldPosition();
}

bool StickFigureNode::FootGrounded(int leg) const {
  const char* ankles[2] = {"Left ankle", "Right ankle"};
  glm::vec3 toe = FootPosition(leg);
  glm::vec3 heel =
      joints_[FindJoint(ankles[leg])].node->GetTransform().GetWorldPosition();
  if (toe.x < platform_left_ || toe.x > platform_right_) return false;
  return std::min(toe.y, heel.y) - kJointRadius <= ground_y_ + 2.f;
}

void StickFigureNode::MoveRoot(const glm::vec3& delta) {
  Transform& root = joints_[FindJoint("Root")].node->GetTransform();
  root.SetPosition(root.GetPosition() + delta);
}

void StickFigureNode::HoldPins(bool allow_drop) {
  for (int loop = 0; loop < 2; ++loop) {
    for (int i = 0; i < 2; ++i) {
      if (!foot_pinned_[i]) continue;
      for (int pass = 0; pass < 3; ++pass) {
        SolveLimb(i + 3, foot_pin_[i], false);
        float above = FootPosition(i).y - foot_pin_[i].y;
        if (!allow_drop || above < 0.5f) break;
        // A straight stance leg cannot reach down, so the body swings
        // lower over the shoe, like a pendulum.
        MoveRoot(glm::vec3(0.f, -above, 0.f));
      }
    }
  }
  // A shoe the leg can no longer reach comes off the platform.
  for (int i = 0; i < 2; ++i) {
    if (!foot_pinned_[i]) continue;
    glm::vec3 at = FootPosition(i);
    float miss = glm::length(glm::vec2(at.x - foot_pin_[i].x, at.y - foot_pin_[i].y));
    if (miss > 10.f) foot_pinned_[i] = false;
  }
}

void StickFigureNode::ApplyPhysics(float dt, int dragged_leg) {
  // A shoe on the platform grips it, so the body pivots over the shoes
  // like an inverted pendulum instead of sliding. With no shoe down the
  // skeleton falls as one rigid body. Anything else that reaches the
  // platform is pushed back out and dragged by friction.
  const float kGravity = 2200.f;
  const float kFreeDamp = 0.6f * damping_;
  const float kStandDamp = 5.f * damping_;
  glm::vec3 forward =
      facing_camera_ ? glm::vec3(0.f, 0.f, 1.f) : glm::vec3(1.f, 0.f, 0.f);
  const char* ankles[2] = {"Left ankle", "Right ankle"};

  for (int i = 0; i < 2; ++i) {
    if (i + 3 == dragged_leg || foot_pinned_[i]) continue;
    if (!FootGrounded(i)) continue;
    glm::vec3 heel =
        joints_[FindJoint(ankles[i])].node->GetTransform().GetWorldPosition();
    glm::vec3 toe = FootPosition(i);
    float sink = ground_y_ + kJointRadius - std::min(toe.y, heel.y);
    foot_pinned_[i] = true;
    foot_pin_[i] = toe + glm::vec3(0.f, sink > 0.f ? sink : 0.f, 0.f);
  }

  // Every joint and bone on the platform is part of the support, and
  // the same friction acts at each of them.
  float support_min = 1e9f;
  float support_max = -1e9f;
  int contact_count = 0;
  auto touch = [&](const glm::vec3& center, float radius) {
    if (center.x < platform_left_ || center.x > platform_right_) return;
    if (center.y - radius > ground_y_ + 2.f) return;
    float s = glm::dot(center, forward);
    if (s < support_min) support_min = s;
    if (s > support_max) support_max = s;
    contact_count += 1;
  };
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (joints_[i].name == "Root") continue;
    float radius = joints_[i].name == "Head" ? kJointRadius * kHeadScale
                                             : kJointRadius;
    touch(joints_[i].node->GetTransform().GetWorldPosition(), radius);
    if (joints_[i].name == "Pelvis") continue;
    touch(SegmentPoint(i), kBoneRadius);
  }

  bool standing = foot_pinned_[0] || foot_pinned_[1];
  bool gripping = false;
  if (standing && contact_count > 0) {
    glm::vec3 com = ComputeCOM();
    float s = glm::dot(com, forward);
    float height = com.y - ground_y_;
    if (height < 30.f) height = 30.f;
    float edge = s < support_min ? support_min : (s > support_max ? support_max : s);
    // Weight past the edge of every contact tips the body that way:
    // a = g * offset / height. Friction holds until that exceeds μ g.
    float accel = kGravity * (s - edge) / height;
    if (std::fabs(accel) > friction_ * kGravity) {
      // Leaning too far for the grip. The shoes slip.
      foot_pinned_[0] = false;
      foot_pinned_[1] = false;
      standing = false;
    } else {
      float vf = glm::dot(velocity_, forward);
      vf += accel * dt;
      vf *= std::exp(-(edge == s ? kStandDamp : kFreeDamp) * dt);
      velocity_ = forward * vf;
      MoveRoot(forward * (vf * dt));
      HoldPins(true);
      gripping = true;
    }
  }
  if (!standing) {
    velocity_.y -= kGravity * dt;
    glm::vec3 across(velocity_.x, 0.f, velocity_.z);
    velocity_ -= across * (1.f - std::exp(-kFreeDamp * dt));
    MoveRoot(velocity_ * dt);
  }

  float deepest = 0.f;
  auto consider = [&](const glm::vec3& center, float radius) {
    if (center.x < platform_left_ || center.x > platform_right_) return;
    float penetration = ground_y_ - (center.y - radius);
    if (penetration > deepest) deepest = penetration;
  };
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (joints_[i].name == "Root") continue;
    float radius = joints_[i].name == "Head" ? kJointRadius * kHeadScale
                                             : kJointRadius;
    consider(joints_[i].node->GetTransform().GetWorldPosition(), radius);
    if (joints_[i].name == "Pelvis") continue;
    consider(SegmentPoint(i), kBoneRadius);
  }
  if (deepest > 0.f) {
    // e = 0: the inward speed is removed, not reflected.
    MoveRoot(glm::vec3(0.f, deepest, 0.f));
    if (velocity_.y < 0.f) velocity_.y = 0.f;
    HoldPins(false);
  }
  // Coulomb friction at every contact: hands, knees, head, and feet.
  // A gripping stance already spent its friction on not slipping.
  if (!gripping && contact_count > 0) {
    glm::vec3 across(velocity_.x, 0.f, velocity_.z);
    float speed = glm::length(across);
    float drag = friction_ * kGravity * dt;
    if (speed > 1e-4f) velocity_ -= across * (std::min(speed, drag) / speed);
  }
  UpdateComMarker();
}

float StickFigureNode::HingeGravity(int joint_index, int segment_index) const {
  const float kGravity = 2200.f;
  const Joint& joint = joints_[joint_index];
  const Joint& segment = joints_[segment_index];
  if (segment.mass <= 0.f) return 0.f;
  glm::mat3 rotation(joint.node->GetTransform().GetLocalToWorldMatrix());
  glm::vec3 hinge = rotation * glm::vec3(1.f, 0.f, 0.f);
  float hinge_length = glm::length(hinge);
  if (hinge_length < 1e-5f) return 0.f;
  hinge /= hinge_length;
  glm::vec3 r =
      SegmentPoint(segment_index) - joint.node->GetTransform().GetWorldPosition();
  glm::vec3 torque = glm::cross(r, glm::vec3(0.f, -segment.mass * kGravity, 0.f));
  glm::vec3 perp = r - hinge * glm::dot(r, hinge);
  float inertia = segment.mass * glm::dot(perp, perp);
  if (inertia < 1.f) inertia = 1.f;
  return glm::dot(torque, hinge) / inertia;
}

void StickFigureNode::ApplyLimbGravity(float dt, int dragged_leg) {
  const char* hips[2] = {"Left hip", "Right hip"};
  const char* knees[2] = {"Left knee", "Right knee"};
  const char* ankles[2] = {"Left ankle", "Right ankle"};
  const char* feet[2] = {"Left foot", "Right foot"};
  for (int i = 0; i < 2; ++i) {
    if (dragged_leg == i + 3 || foot_pinned_[i]) {
      limb_omega_[i][0] = 0.f;
      limb_omega_[i][1] = 0.f;
      continue;
    }
    int hip = FindJoint(hips[i]);
    int knee = FindJoint(knees[i]);
    int ankle = FindJoint(ankles[i]);
    int foot = FindJoint(feet[i]);
    limb_omega_[i][0] += (HingeGravity(hip, knee) + HingeGravity(hip, ankle) +
                          HingeGravity(hip, foot)) * dt;
    limb_omega_[i][1] += (HingeGravity(knee, ankle) + HingeGravity(knee, foot)) * dt;
    float limb_damp = std::exp(-2.f * damping_ * dt);
    limb_omega_[i][0] *= limb_damp;
    limb_omega_[i][1] *= limb_damp;
    float hip_rx = joints_[hip].angle.rx;
    float knee_rx = joints_[knee].angle.rx;
    joints_[hip].angle.rx += limb_omega_[i][0] * dt;
    joints_[knee].angle.rx += limb_omega_[i][1] * dt;
    ApplyAngles();
    float low = std::min(joints_[foot].node->GetTransform().GetWorldPosition().y,
                         joints_[ankle].node->GetTransform().GetWorldPosition().y);
    if (low - kJointRadius < ground_y_) {
      joints_[hip].angle.rx = hip_rx;
      joints_[knee].angle.rx = knee_rx;
      limb_omega_[i][0] = 0.f;
      limb_omega_[i][1] = 0.f;
      ApplyAngles();
    }
  }
}

void StickFigureNode::ApplyUpperSway(float dt, int dragged_limb) {
  // QWOP applies torque only at the thighs and calves. The torso feels the
  // opposite reaction, and the neck and arms are loose joints, so they
  // swing and then flop back under gravity. Which side moves is not
  // matched to a particular leg.
  const char* hips[2] = {"Left hip", "Right hip"};
  float hip_delta = 0.f;
  for (int i = 0; i < 2; ++i) {
    float rx = joints_[FindJoint(hips[i])].angle.rx;
    hip_delta += rx - prev_hip_rx_[i];
    prev_hip_rx_[i] = rx;
  }

  auto swing = [&](float& angle, float& omega, float min_angle, float max_angle,
                   float coupling, float gravity, float spring) {
    omega += coupling * hip_delta;
    omega += gravity * dt;
    omega += -spring * angle * dt;
    omega *= std::exp(-3.f * damping_ * dt);
    angle += omega * dt;
    if (angle < min_angle) {
      angle = min_angle;
      if (omega < 0.f) omega = 0.f;
    }
    if (angle > max_angle) {
      angle = max_angle;
      if (omega > 0.f) omega = 0.f;
    }
  };

  int spine = FindJoint("Spine");
  int torso = FindJoint("Torso");
  int neck = FindJoint("Neck");
  int head = FindJoint("Head");
  const AngleLimit& spine_limit = joints_[spine].limit;
  swing(physics_pitch_, pitch_velocity_, spine_limit.rx_min, spine_limit.rx_max,
        -1.8f, 0.05f * HingeGravity(spine, torso), 3.2f);

  const AngleLimit& torso_limit = joints_[torso].limit;
  swing(joints_[torso].angle.rx, torso_omega_, torso_limit.rx_min,
        torso_limit.rx_max, -0.9f, 0.08f * HingeGravity(torso, neck), 2.4f);

  // The head lags the chest: part of the spine's new speed is taken off
  // the neck, then gravity nods it.
  const AngleLimit& neck_limit = joints_[neck].limit;
  swing(joints_[neck].angle.rx, neck_omega_, neck_limit.rx_min, neck_limit.rx_max,
        -1.1f, 0.12f * HingeGravity(neck, head) - 0.6f * pitch_velocity_, 1.4f);

  const char* shoulders[2] = {"Left shoulder", "Right shoulder"};
  const char* elbows[2] = {"Left elbow", "Right elbow"};
  const char* hands[2] = {"Left hand", "Right hand"};
  for (int i = 0; i < 2; ++i) {
    if (dragged_limb == i + 1) {
      arm_omega_[i][0] = 0.f;
      arm_omega_[i][1] = 0.f;
      continue;
    }
    int shoulder = FindJoint(shoulders[i]);
    int elbow = FindJoint(elbows[i]);
    int hand = FindJoint(hands[i]);
    const AngleLimit& shoulder_limit = joints_[shoulder].limit;
    const AngleLimit& elbow_limit = joints_[elbow].limit;
    swing(joints_[shoulder].angle.rx, arm_omega_[i][0], shoulder_limit.rx_min,
          shoulder_limit.rx_max, -1.4f, 0.15f * HingeGravity(shoulder, elbow),
          1.1f);
    swing(joints_[elbow].angle.rx, arm_omega_[i][1], elbow_limit.rx_min,
          elbow_limit.rx_max, -0.7f, 0.18f * HingeGravity(elbow, hand), 0.6f);
  }
  ApplyAngles();
}

void StickFigureNode::Update(double delta_time) {
  float real_dt = static_cast<float>(delta_time);
  if (view_ != nullptr) view_->Follow(GetRootX(), real_dt);
  if (game_over_time_ >= 0.f) {
    game_over_time_ -= real_dt;
    if (game_over_time_ <= 0.f) ResetToTPose();
    return;
  }
  float dt = real_dt * sim_scale_;
  int dragged = 0;
  if (InputManager::GetInstance().IsLeftMousePressed() &&
      !ImGui::GetIO().WantCaptureMouse) {
    dragged = HeldLimbNumber();
  }
  ApplyLimbGravity(dt, dragged);
  ApplyPhysics(dt, dragged);
  if (HeadOnPlatform()) {
    game_over_time_ = 1.6f;
    velocity_ = glm::vec3(0.f);
    pitch_velocity_ = 0.f;
    torso_omega_ = 0.f;
    neck_omega_ = 0.f;
    return;
  }
  GLFWwindow* window = glfwGetCurrentContext();
  if (dragged != 0 && window != nullptr) {
    int width = 0;
    int height = 0;
    glfwGetWindowSize(window, &width, &height);
    glm::dvec2 cursor = InputManager::GetInstance().GetCursorPosition();
    // The click is only the FABRIK target. Nothing else reads it.
    float origin = view_ == nullptr ? 0.f : view_->GetOriginX();
    glm::vec3 target(static_cast<float>(cursor.x) + origin,
                     static_cast<float>(height) - static_cast<float>(cursor.y),
                     0.f);
    SolveHeldLimb(target);
    if (dragged >= 3) {
      int leg = dragged - 3;
      if (FootGrounded(leg)) {
        foot_pinned_[leg] = true;
        foot_pin_[leg] = FootPosition(leg);
      } else {
        foot_pinned_[leg] = false;
      }
    }
  }
  ApplyUpperSway(dt, dragged);
  UpdateComMarker();
}

void StickFigureNode::SolveHeldLimb(const glm::vec3& target_world) {
  int limb_number = HeldLimbNumber();
  SolveLimb(limb_number, target_world, true);
}

void StickFigureNode::SolveLimb(int limb_number, const glm::vec3& target_world,
                                bool report) {
  struct LimbIds {
    const char* label;
    const char* root;
    const char* mid;
    const char* end;
    int hinge_axis;
  };
  const LimbIds limbs[] = {
      {"Left arm", "Left shoulder", "Left elbow", "Left hand", 0},
      {"Right arm", "Right shoulder", "Right elbow", "Right hand", 0},
      {"Left leg", "Left hip", "Left knee", "Left foot", 0},
      {"Right leg", "Right hip", "Right knee", "Right foot", 0},
  };
  const LimbIds& limb = limbs[limb_number - 1];
  int root_index = FindJoint(limb.root);
  int mid_index = FindJoint(limb.mid);
  int end_index = FindJoint(limb.end);
  Joint& root = joints_[root_index];
  Joint& mid = joints_[mid_index];
  Joint& end = joints_[end_index];

  glm::mat3 parent_rotation(root.node->GetParentPtr()->GetTransform().GetLocalToWorldMatrix());
  glm::vec3 root_world = root.node->GetTransform().GetWorldPosition();
  // The cursor is only x,y. This limb's own depth supplies z.
  ScreenTarget screen;
  screen.parent_rotation = parent_rotation;
  screen.root_world = root_world;
  screen.x = target_world.x;
  screen.y = target_world.y;

  // A leg ends at the toe, past the ankle. The ankle angle is held while
  // the hip and knee solve, so knee-to-toe acts as one rigid lower bone.
  Joint* ankle = end.node->GetParentPtr() == mid.node
                     ? nullptr
                     : &joints_[FindJoint(limb_number == 3 ? "Left ankle"
                                                           : "Right ankle")];
  auto lower_bone = [&]() {
    if (ankle == nullptr) return end.node->GetTransform().GetPosition();
    glm::quat ankle_q(glm::vec3(ankle->angle.rx, ankle->angle.ry, ankle->angle.rz));
    return ankle->node->GetTransform().GetPosition() +
           ankle_q * end.node->GetTransform().GetPosition();
  };
  // Keep the sole level with the platform: the hip, knee, and ankle pitches
  // cancel. The ankle limits can stop it short.
  auto level_ankle = [&]() {
    if (ankle == nullptr) return;
    ankle->angle.rx =
        -(joints_[FindJoint("Pelvis")].angle.rx + root.angle.rx + mid.angle.rx);
    ApplyAngles();
  };

  FabrikLimb chain;
  chain.upper = mid.node->GetTransform().GetPosition();
  chain.root_limit = root.limit;
  chain.mid_limit = mid.limit;
  chain.hinge_axis = limb.hinge_axis;

  auto started = std::chrono::steady_clock::now();
  FabrikResult solved;
  int passes = ankle == nullptr ? 1 : 2;
  for (int pass = 0; pass < passes; ++pass) {
    chain.lower = lower_bone();
    solved = SolveFabrik(chain, root.angle, mid.angle, screen);
    root.angle = solved.root;
    mid.angle = solved.mid;
    ApplyAngles();
    level_ankle();
  }
  auto finished = std::chrono::steady_clock::now();

  if (!report) return;
  glm::vec3 end_world = end.node->GetTransform().GetWorldPosition();
  float dx = end_world.x - target_world.x;
  float dy = end_world.y - target_world.y;
  solve_report_.valid = true;
  solve_report_.limb = limb.label;
  solve_report_.click_x = target_world.x;
  solve_report_.click_y = target_world.y;
  solve_report_.error = std::sqrt(dx * dx + dy * dy);
  solve_report_.iterations = solved.iterations;
  solve_report_.milliseconds =
      std::chrono::duration<double, std::milli>(finished - started).count();
  solve_report_.reachable = solve_report_.error <= 1.5f;
}

float StickFigureNode::GetRootX() const {
  return joints_[FindJoint("Root")].node->GetTransform().GetPosition().x;
}

float StickFigureNode::GetTravelDistance() const {
  return GetRootX() - root_spawn_.x;
}

const std::string& StickFigureNode::GetControlName(size_t index) const {
  return joints_[controls_[index]].name;
}

const char* StickFigureNode::GetControlSection(size_t index) const {
  return joints_[controls_[index]].section;
}

const char* StickFigureNode::GetControlHierarchy(size_t index) const {
  return joints_[controls_[index]].hierarchy;
}

EulerAngle& StickFigureNode::GetControlAngle(size_t index) {
  return joints_[controls_[index]].angle;
}

const AngleLimit& StickFigureNode::GetControlLimit(size_t index) const {
  return joints_[controls_[index]].limit;
}

const char* StickFigureNode::GetControlAxisLabel(size_t index, int axis) const {
  return joints_[controls_[index]].axis_label[axis];
}
}  // namespace GLOO
