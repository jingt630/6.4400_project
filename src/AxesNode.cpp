#include "AxesNode.hpp"

#include <cmath>

#include "gloo/InputManager.hpp"
#include "gloo/Material.hpp"
#include "gloo/components/MaterialComponent.hpp"
#include "gloo/components/RenderingComponent.hpp"
#include "gloo/components/ShadingComponent.hpp"
#include "gloo/debug/PrimitiveFactory.hpp"
#include "gloo/external.hpp"
#include "gloo/shaders/PhongShader.hpp"
#include "gloo/utils.hpp"

namespace GLOO {
namespace {
const float kLength = 160.f;
const float kRadius = 6.f;
const float kTipRadius = 16.f;
}

AxesNode::AxesNode(int key)
    : SceneNode(), key_(key), shown_(false), key_was_down_(false) {
  AddArrow(glm::vec3(1.f, 0.f, 0.f), glm::vec3(0.85f, 0.12f, 0.12f));
  AddArrow(glm::vec3(0.f, 1.f, 0.f), glm::vec3(0.15f, 0.75f, 0.2f));
  AddArrow(glm::vec3(0.f, 0.f, 1.f), glm::vec3(0.2f, 0.35f, 0.95f));
  SetActive(false);
}

void AxesNode::Update(double delta_time) {
  UNUSED(delta_time);
  if (ImGui::GetIO().WantCaptureKeyboard) {
    key_was_down_ = false;
    return;
  }
  bool down = InputManager::GetInstance().IsKeyPressed(key_);
  if (down && !key_was_down_) {
    shown_ = !shown_;
    SetActive(shown_);
  }
  key_was_down_ = down;
}

void AxesNode::AddArrow(const glm::vec3& direction, const glm::vec3& color) {
  auto shader = std::make_shared<PhongShader>();
  auto material = std::make_shared<Material>(color, color, glm::vec3(0.2f), 16.f);
  std::shared_ptr<VertexObject> shaft_mesh =
      PrimitiveFactory::CreateCylinder(kRadius, 1.f, 16);
  std::shared_ptr<VertexObject> tip_mesh =
      PrimitiveFactory::CreateSphere(kTipRadius, 16, 12);

  auto shaft = make_unique<SceneNode>();
  shaft->CreateComponent<ShadingComponent>(shader);
  shaft->CreateComponent<RenderingComponent>(shaft_mesh);
  shaft->CreateComponent<MaterialComponent>(material);
  const glm::vec3 y_axis(0.f, 1.f, 0.f);
  glm::vec3 axis = glm::cross(y_axis, direction);
  if (glm::length(axis) < 1e-6f) {
    if (direction.y < 0.f) {
      shaft->GetTransform().SetRotation(glm::vec3(1.f, 0.f, 0.f), kPi);
    }
  } else {
    float angle = std::acos(glm::clamp(glm::dot(y_axis, direction), -1.f, 1.f));
    shaft->GetTransform().SetRotation(glm::normalize(axis), angle);
  }
  shaft->GetTransform().SetScale(glm::vec3(1.f, kLength, 1.f));
  AddChild(std::move(shaft));

  auto tip = make_unique<SceneNode>();
  tip->CreateComponent<ShadingComponent>(shader);
  tip->CreateComponent<RenderingComponent>(tip_mesh);
  tip->CreateComponent<MaterialComponent>(material);
  tip->GetTransform().SetPosition(direction * kLength);
  AddChild(std::move(tip));
}
}  // namespace GLOO
