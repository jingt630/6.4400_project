#include "CameraComponent.hpp"

#include "gloo/utils.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/quaternion.hpp>

#include "gloo/SceneNode.hpp"

namespace GLOO {
CameraComponent::CameraComponent(float fov,
                                 float aspect_ratio,
                                 float z_near,
                                 float z_far)
    : fov_(fov),
      aspect_ratio_(aspect_ratio),
      z_near_(z_near),
      z_far_(z_far),
      orthographic_(false),
      ortho_left_(-1.f),
      ortho_right_(1.f),
      ortho_bottom_(-1.f),
      ortho_top_(1.f),
      V_(nullptr) {
}

glm::mat4 CameraComponent::GetProjectionMatrix() const {
  if (orthographic_) {
    return glm::ortho(ortho_left_, ortho_right_, ortho_bottom_, ortho_top_,
                      z_near_, z_far_);
  }
  return glm::perspective(fov_ * kPi / 180.f, aspect_ratio_, z_near_, z_far_);
}

glm::mat4 CameraComponent::GetViewMatrix() const {
  if (V_ == nullptr) {
    return glm::inverse(GetNodePtr()->GetTransform().GetLocalToWorldMatrix());
  } else {
    return *V_;
  }
}
}  // namespace GLOO
