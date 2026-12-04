#include "OrthoCameraNode.hpp"

#include "gloo/components/CameraComponent.hpp"
#include "gloo/external.hpp"
#include "gloo/utils.hpp"

namespace GLOO {
OrthoCameraNode::OrthoCameraNode() : SceneNode() {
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
