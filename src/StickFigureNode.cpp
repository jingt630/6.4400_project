#include "StickFigureNode.hpp"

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
// Pelvis keeps all three axes: tilt toward the camera, turn left and
// right, and lean sideways. The facing switch is applied on top of this.
AngleLimit PelvisLimits() {
  return Limits(-20.f, 20.f, -40.f, 40.f, -15.f, 15.f);
}
AngleLimit TorsoLimits() {
  return Limits(-25.f, 60.f, 0.f, 0.f, 0.f, 0.f);
}
AngleLimit NeckLimits() {
  return Limits(-60.f, 50.f, 0.f, 0.f, 0.f, 0.f);
}
}  // namespace

StickFigureNode::StickFigureNode(float ground_y, float x)
    : SceneNode(),
      facing_camera_(true),
      solve_report_(),
      ground_y_(ground_y),
      velocity_y_(0.f) {
  const float kSpine = 125.f;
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
  // 0 root, 1 pelvis, 2 torso, 3 neck, 4 head, then the limbs.
  AddJoint("Root", -1, root_spawn_, false, Limits(0, 0, 0, 0, 0, 0));
  AddJoint("Pelvis", 0, glm::vec3(0.f, -kPelvisBelow, 0.f), true, PelvisLimits());
  AddJoint("Torso", 1, glm::vec3(0.f, kSpine, 0.f), true, TorsoLimits());
  AddJoint("Neck", 2, glm::vec3(0.f, kNeck, 0.f), true, NeckLimits());
  AddJoint("Head", 3, glm::vec3(0.f, kHead, 0.f), false, Limits(0, 0, 0, 0, 0, 0));

  AddJoint("Left shoulder", 2, left_shoulder, true, ShoulderLimits());
  AddJoint("Left elbow", 5, upper_arm, true, ElbowLimits());
  AddJoint("Left hand", 6, forearm, false, Limits(0, 0, 0, 0, 0, 0));

  AddJoint("Right shoulder", 2, right_shoulder, true, ShoulderLimits());
  AddJoint("Right elbow", 8, upper_arm, true, ElbowLimits());
  AddJoint("Right hand", 9, forearm, false, Limits(0, 0, 0, 0, 0, 0));

  AddJoint("Left hip", 1, left_hip, true, HipLimits());
  AddJoint("Left knee", 11, thigh, true, KneeLimits());
  AddJoint("Left foot", 12, shin, false, Limits(0, 0, 0, 0, 0, 0));

  AddJoint("Right hip", 1, right_hip, true, HipLimits());
  AddJoint("Right knee", 14, thigh, true, KneeLimits());
  AddJoint("Right foot", 15, shin, false, Limits(0, 0, 0, 0, 0, 0));

  ShowControl("Left shoulder", "1  Left arm",
              "Torso > Left shoulder > Left elbow > Left hand");
  ShowControl("Left elbow", nullptr, nullptr);
  ShowControl("Right shoulder", "2  Right arm",
              "Torso > Right shoulder > Right elbow > Right hand");
  ShowControl("Right elbow", nullptr, nullptr);
  ShowControl("Left hip", "3  Left leg",
              "Pelvis > Left hip > Left knee > Left foot");
  ShowControl("Left knee", nullptr, nullptr);
  ShowControl("Right hip", "4  Right leg",
              "Pelvis > Right hip > Right knee > Right foot");
  ShowControl("Right knee", nullptr, nullptr);
  ShowControl("Pelvis", "Body", "Root > Pelvis");
  ShowControl("Torso", nullptr, "Pelvis > Torso");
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
  NameAxes("Torso", "x bend", "y turn", "z lean");
  NameAxes("Neck", "x nod", "y turn", "z tilt");

  AddVisuals();
  ApplyAngles();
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

void StickFigureNode::AddVisuals() {
  auto shader = std::make_shared<PhongShader>();
  auto material = std::make_shared<Material>(glm::vec3(0.62f, 0.08f, 0.16f),
                                             glm::vec3(0.62f, 0.08f, 0.16f),
                                             glm::vec3(0.25f), 20.f);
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
    sphere->CreateComponent<MaterialComponent>(material);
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
    bone->CreateComponent<MaterialComponent>(material);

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
}

void StickFigureNode::ResetToTPose() {
  for (size_t i = 0; i < joints_.size(); ++i) {
    joints_[i].angle.rx = 0.f;
    joints_[i].angle.ry = 0.f;
    joints_[i].angle.rz = 0.f;
  }
  facing_camera_ = true;
  solve_report_.valid = false;
  velocity_y_ = 0.f;
  joints_[FindJoint("Root")].node->GetTransform().SetPosition(root_spawn_);
  ApplyAngles();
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
    // The root stays fixed in rotation. Facing yaw lives on the pelvis,
    // so turning the pelvis turns the torso and the legs under it.
    bool pelvis = joints_[i].name == "Pelvis";
    joints_[i].node->GetTransform().SetRotation(pelvis ? turn * bend : bend);
  }
}

int StickFigureNode::HeldLimbNumber() const {
  // 1 wins if several number keys are down together.
  if (InputManager::GetInstance().IsKeyPressed('1')) return 1;
  if (InputManager::GetInstance().IsKeyPressed('2')) return 2;
  if (InputManager::GetInstance().IsKeyPressed('3')) return 3;
  if (InputManager::GetInstance().IsKeyPressed('4')) return 4;
  return 0;
}

float StickFigureNode::FootClearance() const {
  float lowest = 1e9f;
  const char* feet[] = {"Left foot", "Right foot"};
  for (const char* name : feet) {
    int index = FindJoint(name);
    lowest = std::min(lowest, joints_[index].node->GetTransform().GetWorldPosition().y);
  }
  return (lowest - kJointRadius) - ground_y_;
}

void StickFigureNode::ApplyGravity(float dt) {
  // Positive clearance means the feet are still above the platform.
  const float kGravity = -2200.f;
  const float kRestSlop = 0.75f;
  Joint& root = joints_[FindJoint("Root")];
  glm::vec3 position = root.node->GetTransform().GetPosition();
  float clearance = FootClearance();
  if (clearance <= kRestSlop && velocity_y_ <= 0.f) {
    if (clearance < 0.f) {
      position.y -= clearance;
      root.node->GetTransform().SetPosition(position);
    }
    velocity_y_ = 0.f;
    return;
  }
  velocity_y_ += kGravity * dt;
  position.y += velocity_y_ * dt;
  root.node->GetTransform().SetPosition(position);
  clearance = FootClearance();
  if (clearance < 0.f) {
    position.y -= clearance;
    root.node->GetTransform().SetPosition(position);
    if (velocity_y_ < 0.f) velocity_y_ = 0.f;
  }
}

void StickFigureNode::Update(double delta_time) {
  ApplyGravity(static_cast<float>(delta_time));
  int limb = HeldLimbNumber();
  if (limb == 0 || !InputManager::GetInstance().IsLeftMousePressed()) return;
  if (ImGui::GetIO().WantCaptureMouse) return;

  GLFWwindow* window = glfwGetCurrentContext();
  if (window == nullptr) return;
  int width = 0;
  int height = 0;
  glfwGetWindowSize(window, &width, &height);
  glm::dvec2 cursor = InputManager::GetInstance().GetCursorPosition();
  // Orthographic view: one window pixel is one world unit, origin at the
  // bottom-left. The click only supplies x and y.
  glm::vec3 target(static_cast<float>(cursor.x),
                   static_cast<float>(height) - static_cast<float>(cursor.y),
                   0.f);
  SolveHeldLimb(target);
}

void StickFigureNode::SolveHeldLimb(const glm::vec3& target_world) {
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
  const LimbIds& limb = limbs[HeldLimbNumber() - 1];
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

  FabrikLimb chain;
  chain.upper = mid.node->GetTransform().GetPosition();
  chain.lower = end.node->GetTransform().GetPosition();
  chain.root_limit = root.limit;
  chain.mid_limit = mid.limit;
  chain.hinge_axis = limb.hinge_axis;

  auto started = std::chrono::steady_clock::now();
  FabrikResult solved = SolveFabrik(chain, root.angle, mid.angle, screen);
  auto finished = std::chrono::steady_clock::now();
  root.angle = solved.root;
  mid.angle = solved.mid;
  ApplyAngles();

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
