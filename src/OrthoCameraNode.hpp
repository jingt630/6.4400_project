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

 private:
  void UpdateProjection();
};
}  // namespace GLOO

#endif
