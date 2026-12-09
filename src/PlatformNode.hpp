#ifndef PLATFORM_NODE_H_
#define PLATFORM_NODE_H_

#include "gloo/SceneNode.hpp"

namespace GLOO {
class PlatformNode : public SceneNode {
 public:
  // ground_y is the top of the platform, in the same pixel units as the
  // orthographic camera.
  explicit PlatformNode(float ground_y);

  float GetLeft() const {
    return left_;
  }
  float GetRight() const {
    return right_;
  }

  // Tick marks along the top of the platform. Distances are measured from
  // start_x, which is where the figure is spawned. current_x is the root.
  // view_origin is the world x at the left edge of the window.
  void DrawRuler(float start_x, float current_x, float view_origin) const;

 private:
  float ground_y_;
  float left_;
  float right_;
};
}  // namespace GLOO

#endif
