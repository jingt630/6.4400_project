# How the extended FABRIK solver works

This is the solver in `src/FabrikSolver.cpp`. It is a two-bone chain (shoulder and elbow, or hip and knee) with a fixed root. Plain FABRIK only keeps the bone lengths. The extension projects every joint back into its allowed angles before the next bone is placed, which is the idea in Aristidou, Lasenby, Chrysanthou, and Shamir, “Extending FABRIK with Model Constraints” (2016), applied here as a box limit on each Euler angle.

## 1. What a limb is

The shoulder or hip is the origin of the parent frame. `upper` is the rest offset of the elbow or knee. `lower` is the rest offset of the hand or foot. Both lengths are constant:

\[
d_1 = \lVert u \rVert, \qquad d_2 = \lVert \ell \rVert.
\]

A pose is two local rotations, \(q = (q_x, q_y, q_z)\) and \(m = (m_x, m_y, m_z)\), in radians. GLM builds the rotation as `glm::quat(glm::vec3(rx, ry, rz))`. The end effector in the parent frame is

\[
e(q, m) = R(q)\,\big(u + R(m)\,\ell\big).
\]

```50:54:src/FabrikSolver.cpp
glm::vec3 BoneEnd(const EulerAngle& root, const EulerAngle& mid,
                  const glm::vec3& upper, const glm::vec3& lower) {
  glm::quat root_q = Quat(root);
  return root_q * (upper + Quat(mid) * lower);
}
```

In the world, with the limb root at \(p_0\) and the parent rotation \(R_p\),

\[
p_{\text{end}} = p_0 + R_p\, e(q, m).
\]

## 2. The click becomes one 3D target

The mouse gives \((c_x, c_y)\) only. The solver fills depth with the limb root’s own \(z\), so each limb aims at a point on its own plane:

\[
t_{\text{world}} = (c_x,\; c_y,\; p_{0z}), \qquad
t = R_p^{\mathsf T}(t_{\text{world}} - p_0).
\]

\(R_p\) is a rotation, so the transpose is the inverse. \(t\) lives in the same frame as \(u\) and \(\ell\).

```232:235:src/FabrikSolver.cpp
  glm::vec3 world_target(screen.x, screen.y, screen.root_world.z);
  glm::vec3 target =
      glm::transpose(screen.parent_rotation) * (world_target - screen.root_world);
```

The number the panel calls “end error” ignores depth. It is the screen distance from the click to the last joint of the limb:

\[
E_{xy}(q, m) = \sqrt{(p_{\text{end},x} - c_x)^2 + (p_{\text{end},y} - c_y)^2}.
\]

Depth is only a tie-break when two poses land on almost the same pixel:

\[
E_z(q, m) = \lvert p_{\text{end},z} - p_{0z} \rvert.
\]

A pose \(A\) beats a pose \(B\) when \(E_{xy}(A) < E_{xy}(B) - 0.05\). If the two screen errors are within 0.05 px, the smaller \(E_z\) wins. The click counts as reached when \(E_{xy} \le 1.5\) px.

```163:180:src/FabrikSolver.cpp
float ScreenError(const FabrikLimb& limb, const EulerAngle& root,
                  const EulerAngle& mid, const ScreenTarget& target) {
  glm::vec3 world = WorldEnd(limb, root, mid, target);
  float dx = world.x - target.x;
  float dy = world.y - target.y;
  return std::sqrt(dx * dx + dy * dy);
}
// ...
bool Closer(float xy_a, float depth_a, float xy_b, float depth_b) {
  if (xy_a < xy_b - 0.05f) return true;
  if (xy_b < xy_a - 0.05f) return false;
  return depth_a < depth_b;
}
```

## 3. Plain FABRIK, then the constraint step

For a chain of points \(p_1, \ldots, p_n\) with bone lengths \(d_i = \lVert p_{i+1} - p_i \rVert\), one unconstrained iteration is:

Forward, pinning the end on the target,

\[
p_n \leftarrow t, \qquad
p_i \leftarrow p_{i+1} + d_i\, \frac{p_i - p_{i+1}}{\lVert p_i - p_{i+1} \rVert},
\quad i = n-1, \ldots, 1.
\]

Backward, pinning the root where it already was,

\[
p_1 \leftarrow p_1^{\text{root}}, \qquad
p_{i+1} \leftarrow p_i + d_i\, \frac{p_{i+1} - p_i}{\lVert p_{i+1} - p_i \rVert},
\quad i = 1, \ldots, n-1.
\]

On this two-bone chain the root is the origin, \(p_1 = 0\), \(p_2\) is the elbow, and \(p_3\) is the hand. The same two lines are

\[
h \leftarrow t, \qquad
e \leftarrow h + d_2\, \frac{e - h}{\lVert e - h \rVert},
\]

\[
e \leftarrow d_1\, \frac{e}{\lVert e \rVert}.
\]

That second assignment is the whole unconstrained backward step for the upper bone: the elbow is pulled onto the sphere of radius \(d_1\) around the shoulder. If \(\lVert t \rVert > d_1 + d_2\), repeating this lays the chain out straight toward \(t\), and that straight pose is the closest an unconstrained chain can get. Bending would only shorten the reach.

The model-constraint extension refuses to leave the elbow at that unconstrained point. The allowed set for a joint is a box on its three Euler angles,

\[
Q = \{\, q \mid q_x^{\min} \le q_x \le q_x^{\max},\;
\text{and the same for } y \text{ and } z \,\}.
\]

After the backward step places \(e\), the solver finds a legal rotation whose bone points at \(e\), then rebuilds \(e\) from that rotation. The next bone is placed from the feasible joint, not from the unconstrained one. On the current limbs \(q_y\) and \(q_z\) are pinned at 0, so \(Q\) is a hinge about local \(x\).

```269:295:src/FabrikSolver.cpp
  int iterations_used = 0;
  for (int iteration = 0; iteration < kIterations; ++iteration) {
    iterations_used = iteration + 1;
    hand = target;
    glm::vec3 toward_elbow = elbow - hand;
    if (glm::length(toward_elbow) < kLengthEpsilon) toward_elbow = -hand;
    if (glm::length(toward_elbow) < kLengthEpsilon) toward_elbow = limb.upper;
    elbow = hand + glm::normalize(toward_elbow) * lower_length;

    if (glm::length(elbow) < kLengthEpsilon) elbow = limb.upper;
    elbow = glm::normalize(elbow) * upper_length;
    root = FitRoot(limb, root, elbow);
    elbow = Quat(root) * limb.upper;

    glm::vec3 toward_hand = hand - elbow;
    // ...
    hand = elbow + glm::normalize(toward_hand) * lower_length;
    mid = FitHinge(limb, mid, root, hand - elbow);
    hand = BoneEnd(root, mid, limb.upper, limb.lower);
    elbow = Quat(root) * limb.upper;
    if (ScreenError(limb, root, mid, screen) <= kReachTolerance) break;
  }
```

The loop stops early when the end joint is within 1.5 px of the click. Otherwise it runs 12 passes. That count is what the panel calls iterations.

## 4. Projecting the shoulder or hip

`FitRoot` is the map \(e \mapsto q \in Q\). The twist axis is whichever axis the rest bone lies along. For these limbs that is \(y\), because \(u = (0, -d_1, 0)\). Twist does not aim the bone, so it is kept and then clamped. The two swing angles are seeded from the desired direction \(\hat d = e / \lVert e \rVert\):

\[
q_x = \operatorname{atan2}(-\hat d_z,\; -\hat d_y), \qquad
q_z = \operatorname{atan2}(\hat d_x,\; -\hat d_y),
\]

then each component is clamped into its own range. Eight steps of \(\pm 0.04\) rad try to increase the alignment

\[
s(q) = \hat d \cdot \frac{R(q)\, u}{\lVert u \rVert},
\]

and a step that would leave \(Q\) is rejected. The elbow used by the rest of the iteration is \(R(q)\, u\), which is on the sphere of radius \(d_1\) and inside the joint limits. It is not, in general, the unconstrained FABRIK point.

```87:109:src/FabrikSolver.cpp
EulerAngle FitRoot(const FabrikLimb& limb, EulerAngle root,
                   const glm::vec3& direction) {
  // ...
  SeedSwing(limb.upper, direction, twist, seed_a, seed_b);
  a = Clamp(seed_a, MinComponent(limb.root_limit, swing_a),
            MaxComponent(limb.root_limit, swing_a));
  b = Clamp(seed_b, MinComponent(limb.root_limit, swing_b),
            MaxComponent(limb.root_limit, swing_b));
  Component(root, twist) =
      Clamp(Component(root, twist), MinComponent(limb.root_limit, twist),
            MaxComponent(limb.root_limit, twist));
```

## 5. Projecting the elbow or knee

The mid joint is a hinge. The desired lower-bone direction is moved into the upper bone’s frame, \(\delta' = R(q)^{-1}(h - e)\). Both the rest offset \(\ell\) and \(\delta'\) are projected onto the plane perpendicular to the hinge axis \(\hat a\) (local \(x\), so \(\hat a = (1, 0, 0)\)):

\[
r = \ell - (\hat a \cdot \ell)\,\hat a, \qquad
d = \delta' - (\hat a \cdot \delta')\,\hat a.
\]

The signed bend is the angle from \(r\) to \(d\) about \(\hat a\),

\[
\theta = \operatorname{atan2}\big(\hat a \cdot (r \times d),\; r \cdot d\big),
\]

and the hinge component is \(\mathrm{clamp}(\theta, m_x^{\min}, m_x^{\max})\). The other two components are clamped too, which on a knee or elbow pins them at 0. The hand is then rebuilt from `BoneEnd`, so both lengths are exact and both joints are inside \(Q\).

```56:66:src/FabrikSolver.cpp
float HingeAngle(const glm::vec3& rest, const glm::vec3& desired, int axis) {
  glm::vec3 hinge(0.f);
  hinge[axis] = 1.f;
  glm::vec3 r = rest - hinge * glm::dot(rest, hinge);
  glm::vec3 d = desired - hinge * glm::dot(desired, hinge);
  if (glm::length(r) < 1e-5f || glm::length(d) < 1e-5f) return 0.f;
  r = glm::normalize(r);
  d = glm::normalize(d);
  return std::atan2(glm::dot(hinge, glm::cross(r, d)), glm::dot(r, d));
}
```

```143:151:src/FabrikSolver.cpp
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

This is the difference from plain FABRIK. Plain FABRIK would set \(h = e + d_2 (h - e) / \lVert h - e \rVert\) and stop. The extended step replaces that \(h\) with \(R(q)(u + R(m)\ell)\) for a legal \(m\). If the limit blocks the bend the target asked for, the chain stays at the nearest legal bend instead of breaking the joint.

## 6. Why there is a second search

Clamping inside the loop can stop the iteration short of the click even when some other legal pose would reach it. A hinge seed is also a poor start when the click is not in that hinge’s plane. So after the 12 passes, the solver keeps the best of several legal starts, each one polished:

- the angles the loop just produced
- a straight limb (\(m\) on the hinge axis set to 0) aimed by `FitRoot`
- the current pose with the hinge at its minimum, its midpoint, and its maximum

```297:313:src/FabrikSolver.cpp
  consider(root, mid);

  EulerAngle aimed = FitRoot(limb, root_angle, target);
  EulerAngle straight = mid_angle;
  Component(straight, limb.hinge_axis) = 0.f;
  consider(aimed, straight);

  float hinge_min = MinComponent(limb.mid_limit, limb.hinge_axis);
  float hinge_max = MaxComponent(limb.mid_limit, limb.hinge_axis);
  float hinge_samples[3] = {hinge_min, 0.5f * (hinge_min + hinge_max), hinge_max};
  for (int sample = 0; sample < 3; ++sample) {
    EulerAngle bent = mid_angle;
    Component(bent, limb.hinge_axis) = hinge_samples[sample];
    consider(root_angle, bent);
  }
```

`consider` clamps the start into \(Q\), polishes it, and keeps it only if `Closer` says it beats the current best. Polish is coordinate descent on all six angles. At step sizes 0.35, 0.12, 0.04, and 0.012 rad, each angle is tried one step up and one step down, the trial is clamped into its own range, and the move is kept when it wins on \((E_{xy}, E_z)\). A sweep ends when no angle moves or when \(E_{xy} < 0.4\) px. Up to 24 sweeps run at each step size.

```193:216:src/FabrikSolver.cpp
  const float steps[] = {0.35f, 0.12f, 0.04f, 0.012f};
  for (int s = 0; s < 4; ++s) {
    float step = steps[s];
    for (int sweep = 0; sweep < 24; ++sweep) {
      if (ScreenError(limb, root, mid, target) < 0.4f) return;
      bool improved = false;
      for (int i = 0; i < 6; ++i) {
        float original = *value[i];
        // trials are original ± step, each clamped to [lo, hi]
        // the trial that wins Closer is kept
```

Polish is not part of the iteration count. It is there because the cost the user sees is \(E_{xy}\), while the FABRIK target was a single 3D point at the limb’s current depth. A legal pose with a little depth change can sit on the cursor when the depth-locked pose cannot.

## 7. What “unreachable” means here

If some \((q, m) \in Q \times Q\) has \(E_{xy} \le 1.5\), the result is marked reachable. Otherwise the returned pose is the legal one with the smallest screen error, and the panel’s end error is that leftover distance.

Bone lengths are exact on every returned pose, because the positions are rebuilt from `BoneEnd` rather than left at the unconstrained FABRIK points. Joint angles are inside their boxes, because every write goes through `Clamp` or `ClampAngle`.

\[
q \in Q_{\text{root}}, \qquad m \in Q_{\text{mid}}, \qquad
\lVert R(q)\, u \rVert = d_1, \qquad
\lVert R(q) R(m)\, \ell \rVert = d_2.
\]
