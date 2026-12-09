#ifndef STICK_FIGURE_NODE_H_
#define STICK_FIGURE_NODE_H_

#include <string>
#include <vector>

#include "gloo/SceneNode.hpp"

#include "FabrikSolver.hpp"

namespace GLOO {
class OrthoCameraNode;

class StickFigureNode : public SceneNode {
 public:
  // Feet rest on ground_y. x is the pelvis position in window pixels.
  // The character faces +Z, toward the camera.
  StickFigureNode(float ground_y, float x, float platform_left,
                  float platform_right);

  void Update(double delta_time) override;
  void ApplyAngles();
  // Every local angle returns to 0, and the figure faces right.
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
  // 1 is realtime. Lower values slow the physics so a fall can be watched.
  float GetSimScale() const {
    return sim_scale_;
  }
  void SetSimScale(float scale) {
    if (scale < 0.05f) scale = 0.05f;
    if (scale > 2.f) scale = 2.f;
    sim_scale_ = scale;
  }
  float GetFriction() const {
    return friction_;
  }
  void SetFriction(float friction) {
    friction_ = friction < 0.f ? 0.f : friction;
  }
  void SetView(OrthoCameraNode* view) {
    view_ = view;
  }
  float GetDamping() const {
    return damping_;
  }
  void SetDamping(float damping) {
    damping_ = damping < 0.f ? 0.f : damping;
  }
  // True while "GAME OVER" is showing, before the automatic reset.
  bool IsGameOver() const {
    return game_over_time_ >= 0.f;
  }
  // Blinks on and off during the game-over pause.
  bool GameOverFlashOn() const;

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
  void ApplyPhysics(float dt, int dragged_leg);
  glm::vec3 FootPosition(int leg) const;
  bool FootGrounded(int leg) const;
  void MoveRoot(const glm::vec3& delta);
  // Re-solves each gripping leg so its shoe stays on its spot. allow_drop
  // lets the body sink when a straight stance leg cannot reach the floor.
  void HoldPins(bool allow_drop);
  glm::vec3 ComputeCOM() const;
  float TotalMass() const;
  float InertiaAbout(const glm::vec3& pivot, const glm::vec3& axis) const;
  glm::vec3 SegmentPoint(size_t index) const;
  void UpdateComMarker();
  // Moves the rigid skeleton so its center of mass sits at com_target.
  // Joint angles stay fixed. Only the root translation and the rigid pitch change.
  void PlaceRigidBody(const glm::vec3& com_target);
  bool HeadOnPlatform() const;
  void ApplyLimbGravity(float dt, int dragged_leg);
  // QWOP-style passive upper body: a leg swing tips the torso and flops
  // the neck and arms. The player never drives those joints.
  void ApplyUpperSway(float dt, int dragged_limb);
  void SolveLimb(int limb_number, const glm::vec3& target_world, bool report);
  // Gravity torque on one hinge, radians per second squared.
  float HingeGravity(int joint_index, int segment_index) const;

  std::vector<Joint> joints_;
  std::vector<size_t> controls_;
  bool facing_camera_;
  SolveReport solve_report_;
  float ground_y_;
  float platform_left_;
  float platform_right_;
  OrthoCameraNode* view_;
  // Linear velocity of the center of mass. The posed skeleton moves as one body.
  glm::vec3 velocity_;
  glm::vec3 root_spawn_;
  // Rigid pitch about the character's local X, separate from the pelvis slider.
  float physics_pitch_;
  float pitch_velocity_;
  // Counts down while GAME OVER is showing. Negative means play is live.
  float game_over_time_;
  SceneNode* com_marker_;
  float sim_scale_;
  // Hip and knee angular velocity for each leg, used when that leg is released.
  float limb_omega_[2][2];
  float prev_hip_rx_[2];
  float torso_omega_;
  float neck_omega_;
  // Shoulder and elbow angular velocity for each arm.
  float arm_omega_[2][2];
  // A shoe on the platform grips its spot until it is lifted or slips.
  bool foot_pinned_[2];
  glm::vec3 foot_pin_[2];
  float friction_;
  // Scales every damping rate. 1 is the default feel.
  float damping_;
};
}  // namespace GLOO

#endif
