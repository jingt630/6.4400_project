#ifndef PLATFORM_NODE_H_
#define PLATFORM_NODE_H_

#include "gloo/SceneNode.hpp"

namespace GLOO {
class PlatformNode : public SceneNode {
 public:
  // ground_y is the top of the platform, in the same pixel units as the
  // orthographic camera.
  explicit PlatformNode(float ground_y);
};
}  // namespace GLOO

#endif
