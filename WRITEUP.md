# A Click-Controlled Stick Figure Using Constrained FABRIK

Jing Tan and [Partner Name]

## 1. Problem and motivation

I’ve always liked to play games when not doing work, and one day I came across a video about using machine learning to speedrun a game labeled “the world’s hardest game,” QWOP (Foddy, 2008). I came across it during the week in which inverse kinematics was being talked about in class, and the idea of recreating the game using inverse kinematics came across my mind.

In QWOP there is no run button. The player torques the thighs and the calves, while the torso, head, and arms are loose enough that the runner can fall. I wanted that same kind of game, except the player clicks where a limb should go and FABRIK tries to reach it. The theme is inverse kinematics, not skinning or anything intensive to render, so a stick figure was enough.

## 2. Background

The solver I used is FABRIK, from Aristidou and Lasenby (2011). FABRIK stands for Forward And Backward Reaching Inverse Kinematics. A limb is a chain of joints \(n_1, n_2, \ldots, n_k\), where \(n_1\) is the endpoint and \(n_k\) is the root of that limb. The bone between \(n_i\) and \(n_{i+1}\) has a fixed length \(\ell_i = \|n_i - n_{i+1}\|\). The pass does not build a Jacobian. It only moves points, and it keeps each new point one bone length from the point it was just attached to.

In the forward pass I pin the endpoint on the target, \(t_1 = t\). The next joint has to be exactly \(\ell_1\) away from \(t_1\), and as close as possible to where \(n_2\) already was. The closest point on that sphere is along the line from \(t_1\) to \(n_2\), so I travel one bone length along that line:

\[
t_2 = t_1 + \ell_1 \frac{n_2 - t_1}{\|n_2 - t_1\|}.
\]

The same step repeats up the chain. Once \(t_i\) is known, \(t_{i+1}\) lies on the line from \(t_i\) toward the original \(n_{i+1}\), one bone length out:

\[
t_{i+1} = t_i + \ell_i \frac{n_{i+1} - t_i}{\|n_{i+1} - t_i\|}.
\]

The root is not pinned in this pass, so the last joint usually leaves its real position.

The backward pass pins that root back, \(t_k = n_k\). It then walks toward the endpoint and uses the positions the forward pass just made. For each joint closer to the end,

\[
t_i = t_{i+1} + \ell_i \frac{t_i^{\text{fwd}} - t_{i+1}}{\|t_i^{\text{fwd}} - t_{i+1}\|},
\]

where \(t_i^{\text{fwd}}\) is the position from the forward pass. So \(t_i\) is one bone length from \(t_{i+1}\), on the line toward where the forward pass had left it. Repeating the two passes pulls \(t_1\) toward the click while \(t_k\) stays on the real root and every bone keeps its length. In this project the solver chain has three joints: foot or hand, knee or elbow, and hip or shoulder. The ankle is not one of those three. It is adjusted after the hip and knee, which I describe in Section 3.2.

Plain FABRIK only keeps the lengths, so a knee can still bend the wrong way. Aristidou, Lasenby, Chrysanthou, and Shamir (2016) extend it by projecting each joint back into its allowed angles inside the loop, before the next bone is placed. I used that as a box on each Euler angle. After the positions are set, the hip or shoulder is aimed at the knee or elbow and then clamped. The hinge bend, from the rest bone \(\ell\) toward the direction \(d\) about axis \(h\), is

\[
\theta = \operatorname{atan2}\big(h \cdot (\ell \times d),\; \ell \cdot d\big),
\]

and that angle is clamped too. The pose those two angles actually draw is \(p_{\text{end}} = R_{\text{root}}(u + R_{\text{mid}}\ell)\). If the limits or the lengths cannot reach \(t\), the endpoint stops short, and that leftover distance is the error I report.

## 3. Approach

### 3.1 The skeleton and the click

In Assignment 2, we already created a humanoid skeleton along with a user interface that lets us control the xyz rotation of each of the joints. Assignment 2 is the start of my approach. I added spheres on the joints, including the endpoints of all four limbs, so I could see where a reach actually landed, and I drew the bones as cylinders.

The skeleton is in 3D, but QWOP is a 2D game, so I fixed the y and z rotation of every joint except the pelvis. When I yaw the pelvis so the figure faces right, the body reads as a flat profile. The root does not rotate at all. It only moves the whole figure. I later put a spine joint at the same point as the pelvis, because a bend at the pelvis would rotate the legs with the chest. The spine bends the chest, neck, head, and arms, while the legs stay on the pelvis. Each leg is hip, knee, ankle, and foot. The foot is a short bone pointing forward, so the toe is the endpoint rather than the bottom of the shin.

The user holds 1, 2, 3, or 4 and clicks, and that limb tries to reach the click. The camera is orthographic on \(z = 0\), so one pixel is one world unit and the click is already a position. The camera follows the figure as it moves along the platform. The click has no depth, so I fill \(z\) from the hip or the shoulder of the limb being solved. That mouse position is only the FABRIK target. It is not an input to gravity, friction, or the upper-body swing.

### 3.2 FABRIK on one limb

My second step was implementing FABRIK for one limb, with a cap on the forward and backward passes. Without a cap, a click the limb cannot reach makes the loop keep recomputing the same joint angles. I stop at 12 iterations, or sooner if the endpoint is within 1.5 pixels of the click on screen. I measure that distance in \(x\) and \(y\). Depth is only a tie-break, because forcing the limb to stay in one plane made a lot of ordinary clicks miss.

FABRIK only solves two angles, the hip and the knee, or the shoulder and the elbow. The ankle is an extra joint, so I leave its angle fixed while those two are solved, and the shin plus the foot act as one lower bone from the knee to the toe. After the hip and knee are set, I tilt the ankle so the sole sits level, inside a small limit, and I run the two-bone solve once more because that tilt changes the lower bone. I also try a few other legal poses: a straight limb aimed at the click, and the hinge at its minimum, middle, and maximum. I keep whichever pose lands closer on screen. The panel then shows the limb, the click, the error in pixels, the iteration count, and the time.

```
given the root angle q, the hinge angle m, the target t, and the limits
repeat at most 12 times:
    forward:  pin the endpoint on t
              put the mid joint one lower-bone length back toward where it was
    backward: pin the root
              put the mid joint on the upper-bone sphere
              q ← aim the upper bone there, then clamp it
              put the endpoint one lower-bone length toward the target
              m ← the hinge angle of that direction, then clamp it
              rebuild the endpoint from q and m
    stop if the endpoint is under 1.5 px from the click on screen
keep the best of this pose and a few other poses that are still inside the limits
```

### 3.3 Gravity, friction, and damping

After the keyboard and mouse input was working with extended FABRIK, I added a platform. I thought Unity would make gravity, friction, and damping easier, because those come from the physics engine once a Rigidbody and colliders are attached. They do not appear on their own, and I would still have had to set that up in the editor or in C#. I had already written FABRIK in GLOO, so I stayed there and wrote gravity, friction, and damping myself.

Gravity is a fixed acceleration straight down, in \(-y\). Friction and damping are sliders. I also added a time slider, starting at 0.75, so the physics step is a bit slower than real time and a fall is easier to watch.

The posed skeleton moves as one rigid body, and the platform is a fixed surface rather than a body that can be pushed. If any joint or bone sinks into the platform, I lift the whole skeleton out by the deepest hit, and the landing does not bounce. Each segment has a fraction of the body weight. Those weights color the bones from pale gold to deep red, move the white center-of-mass ball, and scale the torques on the loose joints.

[Figure 3. The starting screen: the figure on the platform, with the control panel.](../images/Starting_Screen.png)

Friction uses one coefficient at every joint or bone that touches the platform, not only the feet. A foot that settles on the platform grips that spot. While the grip holds, the body pivots over every current contact, including a knee, a hand, or the head if those are also down. The lean accelerates in proportion to how far the center of mass sits past the edge of that support. If that acceleration is steeper than friction can hold, the feet slip and the body falls. While it is sliding, friction removes horizontal speed at up to \(\mu g\).

Damping multiplies a speed by \(e^{-ct}\) each step, so the motion dies out over time instead of being cut by a fixed fraction every frame. A leg that I am not posing, and whose foot is not gripping, swings at the hip and knee under gravity until the ankle or the toe meets the floor. The loose upper-body joints get the same kind of decay, plus a weak pull back toward upright.

### 3.4 The difficulties

The hard part was letting the skeleton stand without taking away the chance to fall and get a game over. The first physics step kept the center of mass fixed in place. Raising one leg moves mass, so the whole skeleton, including the foot still on the floor, slid sideways to keep that ball still. That is not how a person stands. I removed that step. If a shoe is on the platform, I solve the leg again so the shoe stays where it was.

I then tried moving the pelvis. Every frame I slid it toward the foot that was on the ground. If both feet were down, I slid it toward the halfway point between them. Then I bent the planted leg so the shoe stayed in the same place on the platform. The shoe did not look like it moved. The chest, the arms, and the lifted leg all hang off that pelvis, so they moved with it. With one foot down, the whole skeleton slid toward that foot. The pelvis also kept chasing the feet, so the figure was very hard to knock over. I took this rule out. The program does not try to put the weight back over the shoes, so a bad step can still fall.

I ended up with the leg I am clicking is placed by FABRIK, and a foot on the platform is held on its spot. A leg I have released, and that is not gripping, swings under gravity at the hip and knee until the ankle or the toe hits the floor. The spine, torso, neck, and arms are never given a target and are never steered toward the feet. When a hip angle changes, a share of that change is added to their angular velocity. They keep the velocity, so they swing past upright and then come back under damping and a weak spring. The spring only pulls toward zero angle. It does not look at the shoes, and it does not cancel a fall. The upper body therefore moves more than the planted leg when I drag a foot, but that motion is inertia from the hip, not a correction that tries to stay balanced.

The control design was another difficulty. The user has to hold a number key and click, so both legs cannot be driven at the same time the way QWOP’s keys can. Walking/running requires both leg being controlled at once or else user would have to click and switch control between both limbs as fast as they can. Together with the sliding problem, that is why I decided to make the foot sticks to the floor once it is touching the platform: the shoe stays put while the other leg is placed. The time slider lets the user slow the simulation and place the two feet one after the other.

Pinning the feet, together with the angle limits, kept the head and hands off the platform, so the game-over screen almost never appeared if the user only manipulate the 2 legs and not the spine or torso using the UI overlay. Letting the chest and arms swing from the hip, instead of holding them upright, is what makes a fall able to reach the ground. Both arms get the same kick, so which leg I move does not pick a side. The head touching the platform is what flashes “GAME OVER” and then resets the figure.

[Figure 4. A long attempt that ends in game over.](../images/Crazy_Effort_To_GameOver.mov)

[Figure 4. Kneeling without falling.](../images/Skeleton_Kneel_But_Don't_Fall.png)

[Figure 4. Sitting, with the pelvis still up.](../images/Skeleton_sit_up.png)
## 4. Results

The goal of the project was to recreate the feel of QWOP with inverse kinematics, not to run a controlled experiment or to optimize the solver. Andreas Aristidou's website showing off FABRIK and other IK methods like CCD or Jacobian (DLS) already shows how much more efficient FABRIK is on simple chain I did not set a target error or a target frame time in advance. What I can show is the program itself: a click places a limb through constrained FABRIK, the panel reports what that solve did, and the body around the limb can still fall. If I include a video, it is a live capture of this window, not a precomputed animation.

The panel is the solver’s own record of a click. It shows which limb was posed, where the click was, how many pixels the endpoint missed by, how many forward and backward passes ran, and how long the solve took. I use three kinds of click to show what those numbers mean, rather than as a benchmark. A click inside the reach and the limits should come back with an error near 0 px, often under the 1.5 px early stop, and with at most 12 iterations. A click that is reachable only by sitting on a joint limit should still land close, with one angle resting on its bound. A click beyond the two bone lengths should stop at the closest pose the limits allow, and the error should be the gap that remains. Because each limb is only two bones and the loop is capped, the reported time stays a fraction of a frame for all three. The quantity that changes is the error. Screenshots of the pose and the panel are the evidence for this behavior.

[Figure 6. The endpoint error while a limb is dragged.](../images/Fabrik_distance_error.mov)

[Figure 6. The FABRIK metrics panel: limb, click, error, iterations, and time.](../images/UI_FABRIK_METRICS.png)

The physical behavior is also shown by demonstration rather than by a score. The useful checks are the ones that match the difficulties above. With one foot planted and the other raised, the center-of-mass ball can move while the planted shoe stays put, which is the check that the body is no longer sliding to conserve the mass. Just after the hip moves, the chest and arms should still be swinging, which is the reaction described above and not a balance correction. The head on the platform should bring up the game-over text. The ruler in these shots reads the distance from the spawn point, in pixels. The rendered assets are the stick figure, the platform, that ruler, the axes toggle, the mass colors, the center-of-mass ball, and the panel. Joints are spheres and bones are cylinders. I did not change the renderer.

[Figure 9. Dragging a limb when the mouse is only the FABRIK target and does not push the body.](../images/FABRIK_Drag_No_Force.mov)

## 5. Conclusion

The way I handle balance is not as close to QWOP as I wanted. QWOP has enough physical simulation that the character can still fall, and my version can fall too, but only after I stopped trying to hold it up. What I implemented is constrained FABRIK for the click, plus gravity, contact, friction, and damping that I wrote in GLOO. The feet grip the platform, and the upper body swings from the hip motion and then settles. Holding the center of mass still made the whole skeleton slide. Sliding the pelvis toward the planted foot did it again, and it also made the figure very hard to knock over. Taking those rules out is what leaves a bad step able to fail.

The extension would turn the figure into a tumbler that stays upright, instead of a figure that falls when the click is wrong. One foot stays fixed on the ground. The player still places the other foot with a click. Before that click is accepted, the pose is checked with three points, all of them on the platform.

The convex hull is the smallest shape with no dents that contains every contact on the ground. With one foot fixed, that shape is the patch under that foot. The projection of the center of mass is the white ball dropped straight down. The zero moment point is the spot where the tipping moment is zero. Vukobratović and Borovac (2004) define it as the point on the ground through which the ground reaction must act if it is to produce no horizontal moment. With the mass at height \(h\) and horizontal acceleration \(a\),

\[
x_{\text{zmp}} = x_{\text{com}} - \frac{h}{g} a.
\]

The capture point, from Pratt et al. (2006), is where the mass would have to be caught to stop a fall: the center of mass plus its horizontal velocity divided by \(\sqrt{g/h}\). If the new foot placement would push the mass projection, the zero moment point, or the capture point outside the convex hull of the fixed foot, the click is producing a tipping force. The leg the player is not controlling is then the one that answers it. Its knee angle is changed so those three points move back inside the hull and the skeleton stays upright. A lecture that puts inverse kinematics, the center of mass, the capture point, the support polygon, and the zero moment point together on the uncontrolled limb is at https://www.youtube.com/watch?v=UyFxdSBV71k&t=117s. The player’s click still chooses the foot. The other knee is what keeps the tumbler from falling.

## References

Aristidou, A., and Lasenby, J. (2011). FABRIK: A fast iterative solver for the inverse kinematics problem. *Graphical Models*, 73(5), 243–260.

Aristidou, A., Lasenby, J., Chrysanthou, Y., and Shamir, A. (2016). Extending FABRIK with model constraints. *Computer Animation and Virtual Worlds*, 27(1), 35–57.

Foddy, B. (2008). *QWOP*. Browser game. https://www.foddy.net

Pratt, J., Carff, J., Drakunov, S., and Goswami, A. (2006). Capture point: A step toward humanoid push recovery. In *IEEE-RAS International Conference on Humanoid Robots*, 200–207.

Vukobratović, M., and Borovac, B. (2004). Zero-moment point — thirty five years of its life. *International Journal of Humanoid Robotics*, 1(1), 157–173.
