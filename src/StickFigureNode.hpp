#ifndef STICK_FIGURE_NODE_H_
#define STICK_FIGURE_NODE_H_

#include <string>
#include <vector>

#include "gloo/SceneNode.hpp"

namespace GLOO {
class StickFigureNode : public SceneNode {
 public:
  // Feet rest on ground_y. x is the pelvis position in window pixels.
  StickFigureNode(float ground_y, float x);

  void ApplyAngles();
  void SetFacingCamera(bool facing_camera);
  bool IsFacingCamera() const {
    return facing_camera_;
  }
  size_t GetControlCount() const {
    return controls_.size();
  }
  struct EulerAngle {
    float rx, ry, rz;
  };

  const std::string& GetControlName(size_t index) const;
  EulerAngle& GetControlAngle(size_t index);

 private:
  struct Joint {
    std::string name;
    SceneNode* node;
    EulerAngle angle;
    bool control;
  };

  void AddJoint(const std::string& name, int parent, const glm::vec3& offset,
                bool control);
  void AddVisuals();

  std::vector<Joint> joints_;
  std::vector<size_t> controls_;
  bool facing_camera_;
};
}  // namespace GLOO

#endif
