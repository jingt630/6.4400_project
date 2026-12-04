#include "StickFigureNode.hpp"

#include <cmath>

#include "gloo/Material.hpp"
#include "gloo/components/MaterialComponent.hpp"
#include "gloo/components/RenderingComponent.hpp"
#include "gloo/components/ShadingComponent.hpp"
#include "gloo/debug/PrimitiveFactory.hpp"
#include "gloo/shaders/PhongShader.hpp"
#include "gloo/utils.hpp"

#include <glm/gtc/quaternion.hpp>

namespace GLOO {
namespace {
const float kJointRadius = 15.f;
const float kBoneRadius = 7.f;
const float kHeadScale = 1.9f;

glm::vec3 MirrorX(const glm::vec3& v) {
  return glm::vec3(-v.x, v.y, v.z);
}
}  // namespace

StickFigureNode::StickFigureNode(float ground_y, float x)
    : SceneNode(), facing_camera_(true) {
  const float kSpine = 125.f;
  const float kNeck = 42.f;
  const float kHead = 34.f;
  const float kShoulder = 48.f;
  const float kUpperArm = 100.f;
  const float kForearm = 90.f;
  const float kUpperLeg = 130.f;
  const float kShin = 120.f;

  // Straight T: each arm is one horizontal line, shoulder to hand.
  glm::vec3 shoulder(-kShoulder, 0.f, 0.f);
  glm::vec3 upper_arm(-kUpperArm, 0.f, 0.f);
  glm::vec3 forearm(-kForearm, 0.f, 0.f);
  glm::vec3 hip(-32.f, -8.f, 0.f);
  glm::vec3 thigh(0.f, -kUpperLeg, 0.f);
  glm::vec3 shin(0.f, -kShin, 0.f);

  // Foot sphere sits on the platform instead of sinking through it.
  float leg_drop = hip.y + thigh.y + shin.y;
  glm::vec3 pelvis(x, ground_y + kJointRadius - leg_drop, 0.f);

  AddJoint("Pelvis", -1, pelvis, true);
  AddJoint("Torso", 0, glm::vec3(0.f, kSpine, 0.f), true);
  AddJoint("Neck", 1, glm::vec3(0.f, kNeck, 0.f), true);
  AddJoint("Head", 2, glm::vec3(0.f, kHead, 0.f), false);

  AddJoint("Left arm", 1, shoulder, true);
  AddJoint("Left elbow", 4, upper_arm, true);
  AddJoint("Left hand", 5, forearm, false);

  AddJoint("Right arm", 1, MirrorX(shoulder), true);
  AddJoint("Right elbow", 7, MirrorX(upper_arm), true);
  AddJoint("Right hand", 8, MirrorX(forearm), false);

  AddJoint("Left leg", 0, hip, true);
  AddJoint("Left knee", 10, thigh, true);
  AddJoint("Left foot", 11, shin, false);

  AddJoint("Right leg", 0, MirrorX(hip), true);
  AddJoint("Right knee", 13, MirrorX(thigh), true);
  AddJoint("Right foot", 14, MirrorX(shin), false);

  AddVisuals();
  ApplyAngles();
}

void StickFigureNode::AddJoint(const std::string& name, int parent,
                               const glm::vec3& offset, bool control) {
  auto node = make_unique<SceneNode>();
  node->GetTransform().SetPosition(offset);
  Joint joint;
  joint.name = name;
  joint.node = node.get();
  joint.angle = {0.f, 0.f, 0.f};
  joint.control = control;
  if (parent < 0) {
    AddChild(std::move(node));
  } else {
    joints_[parent].node->AddChild(std::move(node));
  }
  if (control) {
    controls_.push_back(joints_.size());
  }
  joints_.push_back(joint);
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
    const EulerAngle& angle = joints_[i].angle;
    glm::quat bend(glm::vec3(angle.rx, angle.ry, angle.rz));
    joints_[i].node->GetTransform().SetRotation(i == 0 ? turn * bend : bend);
  }
}

const std::string& StickFigureNode::GetControlName(size_t index) const {
  return joints_[controls_[index]].name;
}

StickFigureNode::EulerAngle& StickFigureNode::GetControlAngle(size_t index) {
  return joints_[controls_[index]].angle;
}
}  // namespace GLOO
