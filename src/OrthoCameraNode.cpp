#include "OrthoCameraNode.hpp"

#include <cmath>

#include "gloo/components/CameraComponent.hpp"
#include "gloo/external.hpp"
#include "gloo/utils.hpp"

namespace GLOO {
OrthoCameraNode::OrthoCameraNode() : SceneNode(), origin_x_(0.f), placed_(false) {
  // Far enough back that joint spheres, which have thickness in z, sit
  // between the near and far planes.
  auto camera = make_unique<CameraComponent>(45.f, 1.f, 1.f, 2000.f);
  camera->SetOrthographic(0.f, 1440.f, 0.f, 900.f);
  AddComponent(std::move(camera));
  GetTransform().SetPosition(glm::vec3(0.f, 0.f, 800.f));
  UpdateProjection();
}

void OrthoCameraNode::Update(double delta_time) {
  UpdateProjection();
}

void OrthoCameraNode::Follow(float world_x, float dt) {
  GLFWwindow* window = glfwGetCurrentContext();
  float width = 1440.f;
  if (window != nullptr) {
    int w = 0;
    int h = 0;
    glfwGetWindowSize(window, &w, &h);
    if (w > 0) width = static_cast<float>(w);
  }
  float target = world_x - 0.5f * width;
  if (!placed_) {
    origin_x_ = target;
    placed_ = true;
  } else {
    float blend = 1.f - std::exp(-dt / 0.35f);
    origin_x_ += (target - origin_x_) * blend;
  }
  GetTransform().SetPosition(glm::vec3(origin_x_, 0.f, 800.f));
}

void OrthoCameraNode::UpdateProjection() {
  GLFWwindow* window = glfwGetCurrentContext();
  if (window == nullptr) {
    return;
  }
  int width = 0;
  int height = 0;
  glfwGetWindowSize(window, &width, &height);
  if (width <= 0 || height <= 0) {
    return;
  }
  GetComponentPtr<CameraComponent>()->SetOrthographic(
      0.f, static_cast<float>(width), 0.f, static_cast<float>(height));
}
}  // namespace GLOO
