#ifndef ORTHO_CAMERA_NODE_H_
#define ORTHO_CAMERA_NODE_H_

#include "gloo/SceneNode.hpp"

namespace GLOO {
// Looks straight at the z = 0 plane. One window pixel is one world unit,
// with the origin at the bottom-left of the window.
class OrthoCameraNode : public SceneNode {
 public:
  OrthoCameraNode();
  void Update(double delta_time) override;
  // Eases so world_x sits at the middle of the window. Screen x is
  // world x minus the value GetOriginX returns.
  void Follow(float world_x, float dt);
  float GetOriginX() const {
    return origin_x_;
  }

 private:
  void UpdateProjection();
  float origin_x_;
  bool placed_;
};
}  // namespace GLOO

#endif
