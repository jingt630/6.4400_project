#ifndef GLOO_CAMERA_COMPONENT_H_
#define GLOO_CAMERA_COMPONENT_H_

#include "ComponentBase.hpp"

#include <glm/glm.hpp>

namespace GLOO {
class CameraComponent : public ComponentBase {
 public:
  CameraComponent(float fov, float aspect_ratio, float z_near, float z_far);
  glm::mat4 GetProjectionMatrix() const;
  glm::mat4 GetViewMatrix() const;
  void SetAspectRatio(float aspect_ratio) {
    aspect_ratio_ = aspect_ratio;
  }
  // Window pixels map onto this rectangle. y = 0 is the bottom of the window.
  void SetOrthographic(float left, float right, float bottom, float top) {
    orthographic_ = true;
    ortho_left_ = left;
    ortho_right_ = right;
    ortho_bottom_ = bottom;
    ortho_top_ = top;
  }
  void SetViewMatrix(std::unique_ptr<glm::mat4> V) {
    V_ = std::move(V);
  }

 private:
  float fov_;
  float aspect_ratio_;
  float z_near_;
  float z_far_;

  bool orthographic_;
  float ortho_left_;
  float ortho_right_;
  float ortho_bottom_;
  float ortho_top_;

  std::unique_ptr<glm::mat4> V_;
};

CREATE_COMPONENT_TRAIT(CameraComponent, ComponentType::Camera);
}  // namespace GLOO

#endif
