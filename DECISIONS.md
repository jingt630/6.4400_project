# Design decisions for the stick-figure FABRIK project

These notes match the code in `src/` as it is now. They are written so you can read them aloud while you study, then use the last section as a 3-minute talk outline. The talk outline describes what to show after the project is finished. Balance, a center-of-mass marker, and walking are not in this build.

The proposal (*Interactive 2D Humanoid QWOP-like Game Using Constrained FABRIK*) asked for FABRIK with joint limits, a mouse click as the limb target, and an evaluation of end-effector error, convergence iterations, and computation time. The program is the GLOO scene graph, not Unity. The window is 1440 by 900 (`src/main.cpp`).

## 1. An orthographic camera on the z = 0 plane

A mouse click is a pixel. It has a horizontal position and a vertical position, and it has no depth. A perspective camera would turn that pixel into a ray, and the limb would need a separate rule for where along the ray the target sits. An orthographic camera removes that choice: one window pixel is one world unit, and the picture of the z = 0 plane is the screen.

The camera node sets the projection to the window rectangle, with the left and bottom edges at 0. It does this again whenever the window size changes, so the match survives a resize. The camera itself sits at z = 800 and looks toward −Z, with a near plane of 1 and a far plane of 2000, so the joints on z = 0 (and the thickness of the spheres) stay inside the frustum. World +Z points back at the camera. Press A to draw the axes: red is +X, green is +Y, blue is +Z.

```8:16:src/OrthoCameraNode.cpp
OrthoCameraNode::OrthoCameraNode() : SceneNode() {
  // Far enough back that joint spheres, which have thickness in z, sit
  // between the near and far planes.
  auto camera = make_unique<CameraComponent>(45.f, 1.f, 1.f, 2000.f);
  camera->SetOrthographic(0.f, 1440.f, 0.f, 900.f);
  AddComponent(std::move(camera));
  GetTransform().SetPosition(glm::vec3(0.f, 0.f, 800.f));
  UpdateProjection();
}
```

```33:35:src/OrthoCameraNode.cpp
  GetComponentPtr<CameraComponent>()->SetOrthographic(
      0.f, static_cast<float>(width), 0.f, static_cast<float>(height));
```

GLFW reports the cursor with y growing downward. The click code flips that, so world y grows upward and the origin is the bottom-left corner of the window. The z stored in that vector is never passed to the solver.

```364:369:src/StickFigureNode.cpp
  glm::dvec2 cursor = InputManager::GetInstance().GetCursorPosition();
  // Orthographic view: one window pixel is one world unit, origin at the
  // bottom-left. The click only supplies x and y.
  glm::vec3 target(static_cast<float>(cursor.x),
                   static_cast<float>(height) - static_cast<float>(cursor.y),
                   0.f);
```

The solver builds one 3D target by keeping the click’s x and y and filling z from the limb root (the shoulder or the hip), in world space. Each limb therefore aims at a point on its own depth plane. That is the answer to “the mouse has no z.”

```232:235:src/FabrikSolver.cpp
  // Click is x,y. The limb root's own depth fills in z, one plane per limb.
  glm::vec3 world_target(screen.x, screen.y, screen.root_world.z);
  glm::vec3 target =
      glm::transpose(screen.parent_rotation) * (world_target - screen.root_world);
```

`parent_rotation` is the upper 3×3 of the parent’s local-to-world matrix. No joint on the way to a limb is scaled, so that 3×3 is a rotation and its transpose is its inverse. The subtraction and the transpose move the target into the frame where the two bone offsets live.

## 2. The figure is a scene-graph hierarchy

Each joint is a `SceneNode`. Its position is the offset from its parent, and that offset is the bone. Its rotation is a local Euler angle, in radians, relative to that same parent. The angle is stored on the joint and applied as `glm::quat(glm::vec3(rx, ry, rz))`, which is GLM’s pitch-yaw-roll quaternion.

The local matrix is translate, then rotate, then scale. A point at the joint’s own origin is only translated. The joint’s own rotation does not move the joint. It rotates the children, which is what makes the next bone swing. The parent’s rotation is what swings this bone.

```94:102:gloo/Transform.cpp
void Transform::UpdateLocalTransformMatrix() {
  glm::mat4 new_matrix(1.f);

  // Order: scale, rotate, translate
  new_matrix = glm::scale(glm::mat4(1.f), scale_) * new_matrix;
  new_matrix = glm::mat4_cast(rotation_) * new_matrix;
  new_matrix = glm::translate(glm::mat4(1.f), position_) * new_matrix;

  local_transform_mat_ = std::move(new_matrix);
}
```

World position is that local matrix multiplied by every ancestor, walking parents until the parent pointer is null. `GetLocalToWorldMatrix` is that walk with a null ancestor. The solver uses it twice: once for the parent’s rotation, and once for the shoulder or hip world position.

```79:92:gloo/Transform.cpp
glm::mat4 Transform::GetLocalToAncestorMatrix(SceneNode* ancestor) const {
  glm::mat4 local_to_ancestor = local_transform_mat_;
  const SceneNode* parent = node_.GetParentPtr();
  while (parent != ancestor) {
    local_to_ancestor =
        parent->GetTransform().GetLocalToParentMatrix() * local_to_ancestor;
    parent = parent->GetParentPtr();
  }
  return local_to_ancestor;
}

glm::mat4 Transform::GetLocalToWorldMatrix() const {
  return GetLocalToAncestorMatrix(nullptr);
}
```

The chain, from the root downward:

| Joint | Parent | Local offset |
| --- | --- | --- |
| Root | the figure | spawn position; no mesh |
| Pelvis | Root | (0, −36, 0) |
| Torso | Pelvis | (0, 125, 0) |
| Neck, Head | Torso, then Neck | (0, 42, 0), then (0, 34, 0) |
| Shoulders | Torso | (±48, 0, 0) |
| Elbows, hands | shoulder, then elbow | (0, −100, 0), then (0, −90, 0) |
| Hips | Pelvis | (±32, 0, 0) |
| Knees, feet | hip, then knee | (0, −130, 0), then (0, −120, 0) |

The root only translates. It is the point the drop moves, and it draws neither a sphere nor a bone. The visible pelvis hangs 36 units below it, and the facing yaw is applied on the pelvis (section 7). Character left is +X, which is screen-right when the figure faces the camera. Character right is −X.

Arms and legs are authored along −Y, so at zero rotation they hang straight down. The button is still labeled “Reset to T-pose.” Zeroing the angles returns this standing hang, and it also puts the root back at the spawn point above the platform.

The solver’s two-bone formula is the same parent walk, written out for one limb. The end effector in the parent frame is `R_root * (upper + R_mid * lower)`. The upper offset is not rotated by the elbow or the knee.

```50:54:src/FabrikSolver.cpp
glm::vec3 BoneEnd(const EulerAngle& root, const EulerAngle& mid,
                  const glm::vec3& upper, const glm::vec3& lower) {
  glm::quat root_q = Quat(root);
  return root_q * (upper + Quat(mid) * lower);
}
```

## 3. Spheres and cylinders, with fixed bone lengths

Joints are spheres of radius 15 (the head is scaled by 1.9). Bones are cylinders of radius 7. The cylinder mesh runs from y = 0 to y = 1. The code scales that axis by the bone length and rotates +Y onto the child offset, with a 180° turn about X when the bone points straight down. The cylinder is parented to the joint at the start of the bone, so it spans the fixed offset.

```217:220:src/StickFigureNode.cpp
  std::shared_ptr<VertexObject> sphere_mesh =
      PrimitiveFactory::CreateSphere(kJointRadius, 20, 16);
  std::shared_ptr<VertexObject> cylinder_mesh =
      PrimitiveFactory::CreateCylinder(kBoneRadius, 1.f, 16);
```

These are shaded meshes on purpose. OpenGL line width is not reliable across drivers, and a one-pixel line disappears against the platform. A sphere and a cylinder stay readable when the window changes size, and they show which way a bone is turning in depth.

Bone lengths never change. They are the local positions above: upper arm 100, forearm 90 (reach 190), thigh 130, shin 120 (reach 250), spine 125. FABRIK moves joints and then the angle fit rebuilds both bones from these offsets, so a failed reach still has the same lengths.

The platform is a quad whose top sits at y = 160, pushed to z = −20 so the feet draw in front of it. The figure is created at x = 880.

## 4. Joint limits, and why the limbs stay in the sagittal plane

Every controlled joint has an inclusive range on rx, ry, and rz, stored in radians. The ranges below are the degrees passed to `Limits`.

| Joint | rx | ry | rz | What the free axis does |
| --- | --- | --- | --- | --- |
| Shoulder | −160° to 50° | 0 | 0 | Swing. Negative reaches toward the camera, positive reaches back. |
| Elbow | −150° to 10° | 0 | 0 | Bend. Negative folds the forearm toward the camera. |
| Hip | −120° to 30° | 0 | 0 | Flexion toward the camera, 30° of extension back. |
| Knee | 0° to 140° | 0 | 0 | Positive folds the shin away from the camera. |
| Pelvis | −20° to 20° | −40° to 40° | −15° to 15° | Tilt, turn, and lean. All three axes stay open. |
| Torso | −25° to 60° | 0 | 0 | Bend. |
| Neck | −60° to 50° | 0 | 0 | Nod. |
| Root, head, hands, feet | 0 | 0 | 0 | No slider. Hands and feet are the end effectors. |

`PelvisLimits` really does keep x, y, and z. The later decision to pin twist and side-bend applies to the limbs, the torso, and the neck. It does not apply to the pelvis.

```42:63:src/StickFigureNode.cpp
// Arms hang down, same as the legs, so both shoulders share this range.
// Forward swing (toward the camera) is negative, backswing is positive.
AngleLimit ShoulderLimits() {
  return Limits(-160.f, 50.f, 0.f, 0.f, 0.f, 0.f);
}
// Elbow flexion folds the forearm toward the camera.
AngleLimit ElbowLimits() {
  return Limits(-150.f, 10.f, 0.f, 0.f, 0.f, 0.f);
}
// Flexion 120° toward the camera, extension 30° back. No twist, no splay.
AngleLimit HipLimits() {
  return Limits(-120.f, 30.f, 0.f, 0.f, 0.f, 0.f);
}
// The knee only kicks. Positive folds the shin away from the camera.
AngleLimit KneeLimits() {
  return Limits(0.f, 140.f, 0.f, 0.f, 0.f, 0.f);
}
// Pelvis keeps all three axes: tilt toward the camera, turn left and
// right, and lean sideways. The facing switch is applied on top of this.
AngleLimit PelvisLimits() {
  return Limits(-20.f, 20.f, -40.f, 40.f, -15.f, 15.f);
}
```

The comment above those functions is the reason. With the figure facing +Z, a bone that lies along −Y swings in the yz plane when you rotate about X. That plane is the sagittal plane: toward the camera or away from it. Pinning ry and rz at 0 means a limb cannot twist about its length and cannot step out sideways. Both feet and both hands stay under the body. The control panel hides a slider whose min and max are equal, so a limb shows only “x swing” or “x bend,” while the pelvis shows tilt, turn, and lean.

Arms used to be the awkward case, because an arm stuck out along X has a different free axis than a leg hung along Y. They are now authored along −Y, the same as the thighs and shins. `TwistAxis` picks the bone’s long axis. For every limb that axis is Y, so the aim angles are rx and rz, and the limits then throw rz away. The hinge id passed for all four limbs is 0, local X. Elbows and knees bend about the same axis the shoulders and hips swing about.

```42:48:src/FabrikSolver.cpp
// Twist is the local axis the bone lies along. It does not aim the bone.
int TwistAxis(const glm::vec3& offset) {
  glm::vec3 a = glm::abs(offset);
  if (a.x >= a.y && a.x >= a.z) return 0;
  if (a.y >= a.z) return 1;
  return 2;
}
```

This is a box on the three Euler components, which is the project’s version of the “model constraints” extension to unconstrained FABRIK. It is the idea in Aristidou, Chrysanthou, and Lasenby (2016), implemented as the clamp the solver already has numbers for. It is not that paper’s full cone projection.

## 5. FABRIK, then a screen-space polish

A limb in the solver is two bones. `upper` is the elbow or knee offset from the shoulder or hip. `lower` is the hand or foot offset from the elbow or knee. Both stay fixed. The root of the chain is pinned at the origin of the parent frame. The end wants to land on the target from section 1.

### Forward reach, backward reach

One iteration does the classic two-bone FABRIK step, then immediately turns the positions back into clamped angles.

Forward reaching pins the end. The hand or foot is set on the target. The elbow or knee is pulled onto the sphere of radius `lower` centered at that end, so the forearm or shin keeps its length.

Backward reaching pins the root. The elbow or knee is pulled onto the sphere of radius `upper` centered at the shoulder or hip. `FitRoot` aims the upper bone at that point and clamps the aim to the shoulder or hip limits. The elbow is then rebuilt from the clamped angle, so the chain leaves the unconstrained FABRIK point. The end is placed one lower-bone length out from that elbow, `FitHinge` sets the bend and clamps it, and the end is rebuilt from the two quaternions.

The loop runs at most 12 times. It stops early when the on-screen distance is at most 1.5 pixels. If the target is farther than the two lengths, or closer than the gap between them, or outside the angle box, those rebuilds cannot put the end on the target. The bones still have their authored lengths. The loop then uses the full 12 passes and the later polish keeps the closest pose it can find inside the limits.

```268:296:src/FabrikSolver.cpp
  int iterations_used = 0;
  for (int iteration = 0; iteration < kIterations; ++iteration) {
    iterations_used = iteration + 1;
    // Forward reaching: put the hand on the target, then pull the elbow
    // along so the forearm keeps its length.
    hand = target;
    glm::vec3 toward_elbow = elbow - hand;
    if (glm::length(toward_elbow) < kLengthEpsilon) toward_elbow = -hand;
    if (glm::length(toward_elbow) < kLengthEpsilon) toward_elbow = limb.upper;
    elbow = hand + glm::normalize(toward_elbow) * lower_length;

    // Backward reaching: pin the shoulder or hip, then restore bone lengths.
    if (glm::length(elbow) < kLengthEpsilon) elbow = limb.upper;
    elbow = glm::normalize(elbow) * upper_length;
    root = FitRoot(limb, root, elbow);
    elbow = Quat(root) * limb.upper;

    glm::vec3 toward_hand = hand - elbow;
    if (glm::length(toward_hand) < kLengthEpsilon) {
      toward_hand = Quat(root) * (Quat(mid) * limb.lower);
    }
    if (glm::length(toward_hand) < kLengthEpsilon) toward_hand = limb.lower;
    hand = elbow + glm::normalize(toward_hand) * lower_length;
    mid = FitHinge(limb, mid, root, hand - elbow);
    hand = BoneEnd(root, mid, limb.upper, limb.lower);
    elbow = Quat(root) * limb.upper;
    if (ScreenError(limb, root, mid, screen) <= kReachTolerance) break;
  }
```

That is projection onto the constraint inside the loop, in the sense of Aristidou: the next forward reach starts from a feasible pose, not from the unconstrained points. The projection is the Euler clamp, followed by rebuilding the bones. The points FABRIK wrote down are not what gets stored.

`ClampAngle` is the whole constraint. Each component is independently forced into its range. A pinned axis is a range whose min and max are both 0, so the component becomes 0.

```18:22:src/FabrikSolver.cpp
void ClampAngle(EulerAngle& angle, const AngleLimit& limit) {
  angle.rx = Clamp(angle.rx, limit.rx_min, limit.rx_max);
  angle.ry = Clamp(angle.ry, limit.ry_min, limit.ry_max);
  angle.rz = Clamp(angle.rz, limit.rz_min, limit.rz_max);
}
```

`FitRoot` seeds the two swing angles from the direction to the elbow, clamps every component (the twist component is kept and clamped, not used to aim), and then takes eight small steps that try to increase how well the upper bone lines up with that direction. A step that would leave the limit is rejected. On the current limbs the twist axis is Y and the second swing is Z, and both of those limits are 0, so the only angle that survives is rx.

```87:110:src/FabrikSolver.cpp
// Aim the root bone at `direction` and keep the result inside the limit.
// Twist (roll around the bone) is preserved, then clamped.
EulerAngle FitRoot(const FabrikLimb& limb, EulerAngle root,
                   const glm::vec3& direction) {
  if (glm::length(direction) < 1e-5f) {
    ClampAngle(root, limb.root_limit);
    return root;
  }
  const int twist = TwistAxis(limb.upper);
  const int swing_a = twist == 0 ? 1 : 0;
  const int swing_b = 2;
  float& a = Component(root, swing_a);
  float& b = Component(root, swing_b);
  float seed_a = 0.f;
  float seed_b = 0.f;
  SeedSwing(limb.upper, direction, twist, seed_a, seed_b);
  a = Clamp(seed_a, MinComponent(limb.root_limit, swing_a),
            MaxComponent(limb.root_limit, swing_a));
  b = Clamp(seed_b, MinComponent(limb.root_limit, swing_b),
            MaxComponent(limb.root_limit, swing_b));
  Component(root, twist) =
      Clamp(Component(root, twist), MinComponent(limb.root_limit, twist),
            MaxComponent(limb.root_limit, twist));
```

`FitHinge` measures the signed bend of the lower bone away from its rest offset, about the one hinge axis, in the upper bone’s local frame. It writes that angle, clamps it to the hinge range, and then clamps the whole mid angle. For a knee the hinge range is 0° to 140°, so the shin cannot kick through the wrong way. For an elbow it is −150° to 10°.

```143:152:src/FabrikSolver.cpp
EulerAngle FitHinge(const FabrikLimb& limb, EulerAngle mid,
                    const EulerAngle& root, const glm::vec3& end_delta) {
  glm::vec3 desired = glm::inverse(Quat(root)) * end_delta;
  float flexion = HingeAngle(limb.lower, desired, limb.hinge_axis);
  Component(mid, limb.hinge_axis) =
      Clamp(flexion, MinComponent(limb.mid_limit, limb.hinge_axis),
            MaxComponent(limb.mid_limit, limb.hinge_axis));
  ClampAngle(mid, limb.mid_limit);
  return mid;
}
```

### What happens after the loop

The FABRIK loop is a seed. It is not the last step. `consider` clamps a candidate and then calls `Polish`. The same thing is done for four more seeds: the upper bone aimed straight at the target with the hinge at 0, and the current upper-bone angles with the hinge at its minimum, its midpoint, and its maximum. The candidate with the smaller on-screen error is kept. If two errors are within 0.05 pixels, the one whose end is closer in z to the limb root wins.

So the pose you see has been clamped inside the loop, and it has been clamped again and polished afterward. There is no mode that runs unconstrained FABRIK and returns that pose. The proposal’s “with and without constraints” comparison still needs a way to turn these clamps off.

### Screen error, with depth as a tie-break

The number the click cares about is the distance in x and y between the end joint and the cursor. Depth is the absolute difference between the end’s world z and the limb root’s world z. `Closer` prefers any improvement of more than 0.05 pixels on the screen. Only inside that band does a smaller depth shift win. A pose may use depth when that is what puts the end on the cursor. With ry and rz pinned, a limb’s own angles cannot leave the sagittal plane; the parent (pelvis turn, pelvis lean, or the facing yaw) is what aims that plane.

```160:181:src/FabrikSolver.cpp
// On-screen distance is what the click cares about. Depth is only a tie
// break, so a joint may leave its plane when that is the only way to
// put the end joint on the cursor.
float ScreenError(const FabrikLimb& limb, const EulerAngle& root,
                  const EulerAngle& mid, const ScreenTarget& target) {
  glm::vec3 world = WorldEnd(limb, root, mid, target);
  float dx = world.x - target.x;
  float dy = world.y - target.y;
  return std::sqrt(dx * dx + dy * dy);
}

float DepthShift(const FabrikLimb& limb, const EulerAngle& root,
                 const EulerAngle& mid, const ScreenTarget& target) {
  glm::vec3 world = WorldEnd(limb, root, mid, target);
  return std::fabs(world.z - target.root_world.z);
}

bool Closer(float xy_a, float depth_a, float xy_b, float depth_b) {
  if (xy_a < xy_b - 0.05f) return true;
  if (xy_b < xy_a - 0.05f) return false;
  return depth_a < depth_b;
}
```

`Polish` is coordinate descent on the six Euler components. The step sizes are 0.35, 0.12, 0.04, and 0.012 radians. At each size it sweeps the six angles up to 24 times, tries one step up and one step down, and keeps a step only when `Closer` says so. Every trial is clamped to the joint limits before it is scored. It returns early once the screen error is under 0.4 pixels. Pinned components have equal limits, so those steps do nothing.

```183:204:src/FabrikSolver.cpp
void Polish(const FabrikLimb& limb, EulerAngle& root, EulerAngle& mid,
            const ScreenTarget& target) {
  float* value[6] = {&root.rx, &root.ry, &root.rz, &mid.rx, &mid.ry, &mid.rz};
  float lo[6] = {limb.root_limit.rx_min, limb.root_limit.ry_min,
                 limb.root_limit.rz_min, limb.mid_limit.rx_min,
                 limb.mid_limit.ry_min,  limb.mid_limit.rz_min};
  float hi[6] = {limb.root_limit.rx_max, limb.root_limit.ry_max,
                 limb.root_limit.rz_max, limb.mid_limit.rx_max,
                 limb.mid_limit.ry_max,  limb.mid_limit.rz_max};
  const float steps[] = {0.35f, 0.12f, 0.04f, 0.012f};
  for (int s = 0; s < 4; ++s) {
    float step = steps[s];
    for (int sweep = 0; sweep < 24; ++sweep) {
      if (ScreenError(limb, root, mid, target) < 0.4f) return;
      bool improved = false;
      for (int i = 0; i < 6; ++i) {
        float original = *value[i];
        float best = original;
        float best_xy = ScreenError(limb, root, mid, target);
        float best_depth = DepthShift(limb, root, mid, target);
        float trials[2] = {Clamp(original + step, lo[i], hi[i]),
                           Clamp(original - step, lo[i], hi[i])};
```

The iteration count stored on the result is `iterations_used` from the forward/backward loop only: at least 1, at most 12. It does not count polish sweeps or the extra seeds. The wall-clock time wrapped around `SolveFabrik` does include them.

A click is treated as reached when the error is at most 1.5 pixels. That is `kReachTolerance` inside the solver, and the same threshold is applied again to the world position of the end joint after the angles are written.

## 6. Keys 1–4 and the click

Hold a number key and the left mouse button. The key is level-triggered: it has to be down, and releasing it stops the solves. If several number keys are down, 1 wins. Clicks are ignored while ImGui wants the mouse, so clicking a slider does not fire the solver.

```308:315:src/StickFigureNode.cpp
int StickFigureNode::HeldLimbNumber() const {
  // 1 wins if several number keys are down together.
  if (InputManager::GetInstance().IsKeyPressed('1')) return 1;
  if (InputManager::GetInstance().IsKeyPressed('2')) return 2;
  if (InputManager::GetInstance().IsKeyPressed('3')) return 3;
  if (InputManager::GetInstance().IsKeyPressed('4')) return 4;
  return 0;
}
```

The four chains are the left arm, the right arm, the left leg, and the right leg. Each is shoulder–elbow–hand or hip–knee–foot, with hinge axis 0. The click’s x and y are copied onto `ScreenTarget`. Its z is not. Section 1 is where z becomes the limb root’s world z.

```397:402:src/StickFigureNode.cpp
  // The cursor is only x,y. This limb's own depth supplies z.
  ScreenTarget screen;
  screen.parent_rotation = parent_rotation;
  screen.root_world = root_world;
  screen.x = target_world.x;
  screen.y = target_world.y;
```

After the solve, the panel shows the limb name, the click, the end error in pixels, the iteration count, and the time in milliseconds. The error on screen is measured again from the end joint’s world position, so it is the distance you can see. The `reachable` flag is set from that distance and is not printed. Read an error above 1.5 pixels as “cannot reach.”

```411:429:src/StickFigureNode.cpp
  auto started = std::chrono::steady_clock::now();
  FabrikResult solved = SolveFabrik(chain, root.angle, mid.angle, screen);
  auto finished = std::chrono::steady_clock::now();
  root.angle = solved.root;
  mid.angle = solved.mid;
  ApplyAngles();

  glm::vec3 end_world = end.node->GetTransform().GetWorldPosition();
  float dx = end_world.x - target_world.x;
  float dy = end_world.y - target_world.y;
  solve_report_.valid = true;
  solve_report_.limb = limb.label;
  solve_report_.click_x = target_world.x;
  solve_report_.click_y = target_world.y;
  solve_report_.error = std::sqrt(dx * dx + dy * dy);
  solve_report_.iterations = solved.iterations;
  solve_report_.milliseconds =
      std::chrono::duration<double, std::milli>(finished - started).count();
  solve_report_.reachable = solve_report_.error <= 1.5f;
```

```68:76:src/ProjectApp.cpp
  const StickFigureNode::SolveReport& solved = figure_->GetSolveReport();
  if (solved.valid) {
    ImGui::Separator();
    ImGui::Text("Limb  %s", solved.limb.c_str());
    ImGui::Text("Click  (%.0f, %.0f)", solved.click_x, solved.click_y);
    ImGui::Text("End error  %.2f px", solved.error);
    ImGui::Text("Iterations  %d", solved.iterations);
    ImGui::Text("Time  %.3f ms", solved.milliseconds);
  }
```

## 7. Facing the camera, and facing right

The radio buttons flip `facing_camera_`. That flag is not one of the pelvic Euler angles. `ApplyAngles` builds an extra yaw and multiplies it on the left of the pelvis quaternion only: `turn * bend`. The root’s rotation stays the identity. Children inherit the yaw because of the parent walk in section 2.

Facing the camera uses yaw 0. The sagittal swing is toward and away from the camera, so on screen a limb mostly shortens and lengthens. Facing right uses +90° about Y. Local X, which was world X, then points along world −Z, and the same rx swing moves the hand or foot across the screen. That is the side view a walker wants. The shoulder and hip offsets, which sit on local X, slide into depth, so the two arms stack.

The comment in `ApplyAngles` still says this yaw makes the arms point toward and away from the camera, as they would in an arms-out T pose. The offsets are along −Y now, so the arms stay vertical. What turns is the plane they swing in.

```286:305:src/StickFigureNode.cpp
void StickFigureNode::ApplyAngles() {
  // Facing right turns the whole T-pose 90° about Y, so the arms point
  // toward and away from the camera and the body reads as a flat profile.
  float yaw = facing_camera_ ? 0.f : kPi * 0.5f;
  glm::quat turn = glm::angleAxis(yaw, glm::vec3(0.f, 1.f, 0.f));
  for (size_t i = 0; i < joints_.size(); i++) {
    EulerAngle& angle = joints_[i].angle;
    const AngleLimit& limit = joints_[i].limit;
    angle.rx = angle.rx < limit.rx_min ? limit.rx_min
               : (angle.rx > limit.rx_max ? limit.rx_max : angle.rx);
    angle.ry = angle.ry < limit.ry_min ? limit.ry_min
               : (angle.ry > limit.ry_max ? limit.ry_max : angle.ry);
    angle.rz = angle.rz < limit.rz_min ? limit.rz_min
               : (angle.rz > limit.rz_max ? limit.rz_max : angle.rz);
    glm::quat bend(glm::vec3(angle.rx, angle.ry, angle.rz));
    // The root stays fixed in rotation. Facing yaw lives on the pelvis,
    // so turning the pelvis turns the torso and the legs under it.
    bool pelvis = joints_[i].name == "Pelvis";
    joints_[i].node->GetTransform().SetRotation(pelvis ? turn * bend : bend);
  }
}
```

`ApplyAngles` also clamps every joint, including after you drag a slider. Resetting clears every angle, turns the facing flag back to the camera, zeroes the vertical velocity, and puts the root back at its spawn point.

## 8. What is already running, and what is not

**A vertical drop is in the code.** Every frame, before the mouse is read, the root’s y velocity changes by −2200 times the frame time, and the root moves by that velocity. The test is the bottom of the lower foot sphere against the platform (y = 160). If that clearance is within 0.75 pixels and the body is not rising, the velocity is cleared and any overlap is lifted back out. Resetting spawns the figure 240 pixels above the standing height, so you see the drop. This is a landing. It does not look at the center of mass, and it does not care which foot is carrying weight beyond “the lower one.”

```327:350:src/StickFigureNode.cpp
void StickFigureNode::ApplyGravity(float dt) {
  // Positive clearance means the feet are still above the platform.
  const float kGravity = -2200.f;
  const float kRestSlop = 0.75f;
  Joint& root = joints_[FindJoint("Root")];
  glm::vec3 position = root.node->GetTransform().GetPosition();
  float clearance = FootClearance();
  if (clearance <= kRestSlop && velocity_y_ <= 0.f) {
    if (clearance < 0.f) {
      position.y -= clearance;
      root.node->GetTransform().SetPosition(position);
    }
    velocity_y_ = 0.f;
    return;
  }
  velocity_y_ += kGravity * dt;
  position.y += velocity_y_ * dt;
  root.node->GetTransform().SetPosition(position);
  clearance = FootClearance();
  if (clearance < 0.f) {
    position.y -= clearance;
    root.node->GetTransform().SetPosition(position);
    if (velocity_y_ < 0.f) velocity_y_ = 0.f;
  }
}
```

**Not implemented, and not something to describe as done:**

- Balance. There is no support region and no check that the body is over the planted feet.
- Center of mass. Nothing is weighted, and nothing is drawn at a COM.
- Walking, a finish line, or any horizontal motion of the root. Limb clicks and the pelvic sliders do not move the body forward. The proposal’s weight shift, where the player moves the torso, is not hooked up.
- A switch that disables joint limits. Every solve clamps.

The comment on the limb limits says the pinned axes keep the feet and hands under the body “so a later gravity pass can balance.” That later pass is the balance system. The drop above is only the landing.

---

## Suggestions for a 3-minute presentation

Practice once with a timer. The beats below add up to about 2 minutes 50 seconds. Do the live clicks in the side view, because that is where the limb actually travels across the screen. Let the figure finish falling before you start, or the first click happens in mid-air. If you hit Reset, it jumps back up and falls again.

Say these as plans. Do not say the walker, the COM marker, or the unconstrained mode are in the build.

### 0:00–0:20 — the problem

One slide is enough for this beat, then leave it up. You are making a 2D walker in the spirit of QWOP. The player does not play an animation. They choose a limb and click where the hand or foot should go. FABRIK is the inverse-kinematics step: it keeps each bone the same length, puts the end on the target, then puts the root back where it is attached. The awkward part is the mouse. A click gives x and y. It does not give z. The camera is orthographic so one pixel is one world unit, and the missing z is taken from that limb’s shoulder or hip.

### 0:20–1:00 — one limb, three clicks

Switch to **Facing right** first, so the swing lies on the screen. Hold 1 and use the left arm (reach 190). Hold 3 if you would rather show a leg (reach 250).

1. **Reachable.** Click near the hand, inside the arc, on the side the elbow can fold. The hand sits on the cursor. Point at the panel: the error is about 0, well under 1.5 pixels.
2. **Constrained.** Click so the limb would have to bend the wrong way: past the elbow’s +10° end, or, on a leg, so the knee would have to bend backward. The joint stops on the limit. Say that the limits are a box on the Euler angles, clamped on every FABRIK pass and again in the polish.
3. **Unreachable.** Click far across the window, beyond the two bone lengths. The arm stretches toward the click and stops. Read the error, which stays large. Say that the bones did not change length; 1.5 pixels is the reach test, and above that the pose is the closest one inside the limits.

If you are asked about “without constraints”: that comparison is the first part of the proposal’s demo, and this build always clamps. You can describe what the unconstrained pose would do (the elbow would fold through), and say the toggle is part of finishing the demo.

### 1:00–1:40 — the whole figure, and why the axes are locked

Zoom the audience’s attention to the panel, not to a new slide. The limb sliders only show one axis. The pelvis shows three: tilt ±20°, turn ±40°, lean ±15°. Press A and show +Z coming out of the screen, toward the camera.

Say why the other axes are pinned. If a hip could twist or step sideways, the feet would leave the body and there would be no single plane to balance later. Hanging the arms down along −Y means the arms use the same free axis as the legs. Facing the camera, that swing is in depth and you mostly see foreshortening. Facing right turns the pelvis by an extra 90° about Y, on top of the pelvic Euler angles, and the same swing crosses the screen. That side view is the one the walker will use.

### 1:40–2:20 — what the finished demo adds

Label this beat as the plan, in the words the proposal uses. Two beats of the demo:

- Reaching, on one limb, with joint limits, without joint limits, and on a click the limb cannot reach. You will have just done the first and the third. The unconstrained case is the piece still to add.
- Then the humanoid, walking to a finish line. The player places the limbs, and a marker shows the center of mass. Balance is that point’s horizontal position against the feet that are on the ground. The player has to shift weight as well as place feet.

You can mention the drop that is already there in one sentence: the figure falls onto the platform and stops. That is not the balance test, and there is no COM marker, no finish line, and no step forward.

### 2:20–2:50 — the three numbers

Do one more click while this beat runs, and read the panel. The proposal says to **evaluate** three things. It does not say to beat a baseline, and it does not say the solver got faster.

- **End error**, in pixels. Under 1.5 means the click was reached. The number is the on-screen distance, not a 3D distance.
- **Iterations.** This is how many forward/backward passes ran. The cap is 12, and the loop can stop early. The count does not include the angle polish that runs afterward.
- **Time**, in milliseconds, around the whole solve, polish included. Report it as a measurement of this solver.

A good closing sentence: on a reachable click the error is a fraction of a pixel, the pass count stays in the teens or below, and the solve is a small fraction of a frame.

### One slide, and the live window

Put this on the single slide, in large type:

- The one-sentence problem: click a limb onto a point that has no z.
- One line on FABRIK: forward pins the end, backward pins the root, bone lengths stay fixed, angles are clamped every pass.
- The limits table from section 4, or a shortened one with shoulder, elbow, hip, knee, and pelvis.
- The three evaluation names: error, iterations, time.
- A last line marked **planned**: unconstrained reach, COM marker, walk to a finish line.

Leave the slide up and do everything else in the window: the three clicks, the axis key, the facing toggle, and reading the panel. A slide full of code will not survive three minutes.

Have one backup screenshot of a reachable pose with the panel visible, in case the window misbehaves. You do not need a speedup graph.

### Optional pages, if you have an extra half hour

These are worth having in the same folder. They are not required, and they are not part of the running program.

- A one-page sketch of one FABRIK iteration: forward (end on the target, elbow on the forearm sphere), backward (elbow on the upper-arm sphere, then `FitRoot` and `FitHinge`). Five boxes and two arrows are enough.
- The limits table is already in section 4. Printing that page is enough; you do not need a second file unless you want it on paper.
- A before/after pair: a pose with twist and side-bend left free, looking crumpled, next to the current sagittal pose with ry and rz pinned. The free pose is not a mode in the program, so it would be a posed screenshot or a diagram. It makes the locking decision obvious from the back of the room.
