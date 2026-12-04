#ifndef AXES_NODE_H_
#define AXES_NODE_H_

#include "gloo/SceneNode.hpp"

namespace GLOO {
// World axes, hidden until the toggle key is pressed. Red is +X, green is
// +Y, blue is +Z. The camera looks down -Z, so +Z points at the viewer and
// its shaft sits on the origin.
class AxesNode : public SceneNode {
 public:
  AxesNode(int key);
  void Update(double delta_time) override;

 private:
  void AddArrow(const glm::vec3& direction, const glm::vec3& color);

  int key_;
  bool shown_;
  bool key_was_down_;
};
}  // namespace GLOO

#endif
