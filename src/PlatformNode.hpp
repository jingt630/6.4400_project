#ifndef PLATFORM_NODE_H_
#define PLATFORM_NODE_H_

#include "gloo/SceneNode.hpp"

namespace GLOO {
class PlatformNode : public SceneNode {
 public:
  // ground_y is the top of the platform, in the same pixel units as the
  // orthographic camera.
  explicit PlatformNode(float ground_y);

  // Tick marks along the top of the platform. Distances are measured from
  // start_x, which is where the figure is spawned. current_x is the root.
  void DrawRuler(float start_x, float current_x) const;
};
}  // namespace GLOO

#endif
