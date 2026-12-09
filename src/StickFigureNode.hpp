#ifndef STICK_FIGURE_NODE_H_
#define STICK_FIGURE_NODE_H_

#include <string>
#include <vector>

#include "gloo/SceneNode.hpp"

#include "FabrikSolver.hpp"

namespace GLOO {
class StickFigureNode : public SceneNode {
 public:
  // Feet rest on ground_y. x is the pelvis position in window pixels.
  // The character faces +Z, toward the camera.
  StickFigureNode(float ground_y, float x);

  void Update(double delta_time) override;
  void ApplyAngles();
  // Every local angle returns to 0, and the figure faces the camera.
  void ResetToTPose();
  void SetFacingCamera(bool facing_camera);
  bool IsFacingCamera() const {
    return facing_camera_;
  }
  size_t GetControlCount() const {
    return controls_.size();
  }
  const std::string& GetControlName(size_t index) const;
  // Empty when this slider is not the first joint of a group.
  const char* GetControlSection(size_t index) const;
  const char* GetControlHierarchy(size_t index) const;
  EulerAngle& GetControlAngle(size_t index);
  const AngleLimit& GetControlLimit(size_t index) const;
  const char* GetControlAxisLabel(size_t index, int axis) const;
  // 0 when no number key is held, otherwise 1, 2, 3, or 4.
  int HeldLimbNumber() const;
  // Filled after a click solve. valid is false until the first one.
  struct SolveReport {
    bool valid;
    std::string limb;
    float click_x;
    float click_y;
    float error;
    int iterations;
    double milliseconds;
    bool reachable;
  };
  const SolveReport& GetSolveReport() const {
    return solve_report_;
  }
  // Horizontal travel of the root from where it was spawned, in pixels.
  // Positive is to the right.
  float GetTravelDistance() const;
  float GetRootX() const;

 private:
  struct Joint {
    std::string name;
    SceneNode* node;
    EulerAngle angle;
    AngleLimit limit;
    const char* section;
    const char* hierarchy;
    const char* axis_label[3];
    bool control;
    // Share of body mass on the segment that ends at this joint.
    float mass;
  };

  void AddJoint(const std::string& name, int parent, const glm::vec3& offset,
                bool control, const AngleLimit& limit);
  void AddVisuals();
  void ShowControl(const char* name, const char* section,
                   const char* hierarchy);
  void NameAxes(const char* name, const char* x, const char* y,
                const char* z);
  int FindJoint(const std::string& name) const;
  void SolveHeldLimb(const glm::vec3& target_world);
  void AssignMasses();
  void ApplyPhysics(float dt);
  glm::vec3 ComputeCOM() const;
  float TotalMass() const;
  float InertiaAbout(const glm::vec3& pivot, const glm::vec3& axis) const;
  glm::vec3 SegmentPoint(size_t index) const;
  void UpdateComMarker();
  // Moves the rigid skeleton so its center of mass sits at com_target.
  // Joint angles stay fixed. Only the root translation and the rigid pitch change.
  void PlaceRigidBody(const glm::vec3& com_target);

  std::vector<Joint> joints_;
  std::vector<size_t> controls_;
  bool facing_camera_;
  SolveReport solve_report_;
  float ground_y_;
  // Linear velocity of the center of mass. The posed skeleton moves as one body.
  glm::vec3 velocity_;
  glm::vec3 root_spawn_;
  // Rigid pitch about the character's local X, separate from the pelvis slider.
  float physics_pitch_;
  float pitch_velocity_;
  SceneNode* com_marker_;
};
}  // namespace GLOO

#endif
