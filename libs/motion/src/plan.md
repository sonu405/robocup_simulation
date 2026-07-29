# TIGERs Mannheim Path Planning — Systematic Reference

Source: TIGERs Mannheim ETDP 2024, Section 3. Organized as bullet points for
implementation planning.

---

## 0. Prerequisites you need before starting

- A **bang-bang trajectory generator**: given a start position, start velocity,
  target position, and motion constraints (max velocity, max acceleration),
  produces a trajectory you can query at any time `t` for position and
  velocity. Zero end-velocity. Everything below depends on this existing and
  working correctly first.
- A way to represent an **obstacle** generically, where every obstacle type
  can answer: "what is your signed distance from this point at this time?"
  and "are you a moving obstacle or a static one?"
- The full pipeline **reruns from scratch every frame** (~every 10ms). Nothing
  persists between frames except one cached value: last frame's chosen
  intermediate target.

---

## 1. Generate the obstacle list (per robot, per frame)

- Always include: field boundary, penalty area (both static/motionless).
- For every other robot on the field (own team and opponents), add exactly
  one obstacle representing it:
  - Own robot with an active trajectory → model it as a tube following that
    trajectory (you know exactly where it's going).
  - Own robot with no trajectory (idle, broken, doing a special skill) →
    model it as a simple tube built from its current position and velocity.
  - Opponent robot → model it as a reachability-based obstacle (see Section
    6). Choose "aggressive" or "conservative" sizing depending on the
    requesting robot's role.
- Add a ball obstacle, modeled from the ball's predicted trajectory (not a
  static circle) — this avoids creating an impassable wall across the field.
  - For ball placement specifically, use a *virtual* ball trajectory: model it
    as if it were being kicked to the placement target right now.
- Obstacle requirements differ by the **requesting robot's role**:
  - Supporter → wants a larger margin from the ball.
  - Attacker/receiver → needs to be able to touch the ball, so the ball
    obstacle should be relaxed or excluded for this robot.
  - Defender → wants a more cautious (larger) margin around opponents than
    other roles.

---

## 2. Build the path finder input

- Bundle together: current position, current velocity, motion constraints,
  the obstacle list from Step 1, and the target position.
- Before finalizing, run the two special-case adaptations (Section 7):
  - Check if the target sits inside an obstacle — if so, move it to the
    nearest point outside that obstacle.
  - Check if the robot itself currently sits inside an obstacle — if so,
    remove that obstacle from the list (or, for obstacles like the penalty
    area where you don't want the robot just driving straight through,
    instead redirect the target to a point that moves the robot clear first).

---

## 3. Find a path — the core loop

### 3.1 Try the direct route first

- Generate one trajectory straight from current state to the target.
- Run it through collision checking (Section 5) and the acceptor (Section 6).
- If it's accepted, stop here — this is the result. Most frames in open space
  will exit right here.

### 3.2 If the direct route is rejected, build a candidate list of detours

- Generate a fixed number of **intermediate target** candidates:
  - Always include last frame's chosen intermediate target first (for
    stability/caching — prevents the path from flickering between equally
    valid detours frame to frame).
  - Add 5 more, chosen at random. (An alternative systematic/grid-based
    candidate generator exists in their codebase but is not the one currently
    used.)
- Sort this candidate list by the **angle** between (current→target) and
  (current→candidate), smallest angle first. This biases the search toward
  detours that stay close to the direct line rather than large unnecessary
  loops.

### 3.3 Evaluate candidates one at a time, stop at the first success ("lazy" evaluation)

- For each candidate, in sorted order:
  - Build a two-part trajectory (see Section 4 for exact mechanics).
  - Run it through collision checking and the acceptor.
  - If accepted, stop immediately and return this as the result — do **not**
    keep checking remaining candidates for a possibly-better one. (Trade-off:
    faster, but not guaranteed to find the shortest/fastest path.)

### 3.4 If nothing in the candidate list is acceptable

- Fall back to a trajectory that just stays at (or returns to) the robot's
  current position. This effectively slows the robot down and gives the next
  frame's re-plan (with a fresh random candidate set) another chance.
- Known downside: the robot can appear to fully stop in genuinely tricky
  situations. Paper notes possible future improvements: pick the
  "least-bad" rejected candidate instead, or explicitly brake instead of
  targeting the current position.

---

## 4. Building the two-part trajectory for a given intermediate target

This is the part that answers "how does the detour actually get built" —
important to get exactly right.

- Generate a full trajectory from the robot's current state toward the
  **intermediate target** (not the final target).
- Do **not** let this trajectory run to completion. Instead, cut it off at a
  fixed time constant: **200ms** (or the trajectory's own duration, if that's
  shorter than 200ms).
- Record the robot's position and velocity at that 200ms cutoff point. This
  is a point that is generally **off the original direct line** and **short
  of the intermediate target itself** — not the intermediate target, and not
  a point on the A→B line.
- Generate a second trajectory starting from that cutoff position/velocity,
  going to the **final target** (not the intermediate one).
- The combined trajectory = (first trajectory, truncated at 200ms) followed
  by (second trajectory, full). Because segment 2 starts exactly from segment
  1's end-state, position and velocity are automatically continuous at the
  splice — no extra smoothing needed.
- The paper reports they've never needed more than one intermediate target in
  practice. If you want to generalize to multiple, repeat the same
  cut-at-200ms-and-continue pattern for each additional intermediate target
  in sequence.

---

## 5. Collision checking along a trajectory

- Obstacles are split into two groups and checked **separately, in this
  order**: static/motionless obstacles first, then moving obstacles.
  - If there's a collision with any static obstacle, reject immediately —
    don't bother checking moving obstacles at all.
- Step along the trajectory in time, and at each time step, check the
  distance from the trajectory's position at that time to every obstacle in
  the current group.
- Time steps are **dynamic, not fixed**:
  - When the closest obstacle is far away, take larger time steps (fewer
    checks needed).
  - When close to an obstacle, take smaller time steps (finer resolution
    where it matters). This significantly reduces total collision checks
    compared to a fixed-step approach.
- Apply a **dynamic safety margin** around each obstacle, based on the
  robot's speed *at that point in the trajectory*:
  - Margin scales as (min(speed, 3 m/s) / 3 m/s)² × 0.2m.
  - At low speed, margin shrinks toward 0 — robot can pass very close to
    obstacles.
  - At high speed (≥3 m/s), margin reaches its max of 0.2m.
- The first collision detected against a given obstacle group is recorded
  with its obstacle and time; checking against that trajectory/group can stop
  there (per the paper's figure, checking stops once a collision point is
  found).

---

## 6. Opponent robot obstacle model (reachability-based)

- For an opponent robot, compute a growing "reachability" region rather than
  a fixed-size circle, based on how far it could plausibly move within a
  lookahead window.
- Lookahead horizon: **0.5 seconds** (`t_max`). Longer horizon = larger,
  more conservative obstacles = longer detour paths. Shorter = more
  aggressive, tighter avoidance.
- Assumed opponent motion limits (tunable per opponent, roughly ~3 m/s max
  velocity and ~3 m/s² max acceleration by default).
- The obstacle radius grows over the lookahead window using a 1D bang-bang
  reachability calculation in both the positive and negative direction from
  the opponent's current velocity, added to a fixed robot radius (0.09m).
- Two aggressiveness modes:
  - **Conservative**: assume the opponent can accelerate up to its max
    velocity in any direction — larger, growing obstacle.
  - **Aggressive**: assume constant velocity only, over a short window —
    smaller, simpler obstacle. Useful when you specifically need to be
    fast/decisive, e.g. racing to intercept a ball.
- Practical tweak: instead of a full growing circle, shrink the shape to a
  **tube** (robot-width by reachability-radius-length) — a full circle is
  overly pessimistic and causes robots to swing unnecessarily wide.
- Practical tweak: if the opponent isn't currently moving, force the dynamic
  radius to zero — otherwise stationary opponents get treated as if they
  might suddenly launch off in any direction, which is overly cautious.

---

## 7. Special cases (apply before path finding runs)

- **Target inside an obstacle** → no collision-free path could ever exist, so
  before planning, move the target to the closest point outside that
  obstacle.
- **Robot itself inside an obstacle** → remove that obstacle from
  consideration for this planning cycle (otherwise every path is instantly
  rejected). For obstacles you don't want the robot casually driving all the
  way through (e.g. penalty area), instead of just removing it, redirect the
  target toward a point that moves the robot outward and clear quickly.
  - When multiple obstacles overlap this way, they're currently handled
    **sequentially**, one at a time through the list — not solved jointly.
    This is a known limitation the team is still improving.

---

## 8. Accepting or rejecting a candidate path

- Two separate "acceptors," because static and moving obstacles need
  different handling:
  - **Static-obstacle acceptor**: binary — any collision with a static
    obstacle means automatic rejection, no exceptions.
  - **Moving-obstacle acceptor**: more lenient/tunable — a collision far
    enough in the future, or with a robot expected to move out of the way,
    can still be accepted. This was specifically retuned after 2023 because
    robots were previously too cautious about the opponent's ball
    interceptor and lost ball-race situations as a result.
- If neither acceptor rejects the path, it's accepted and used.

---

## 9. Executing the chosen trajectory

- Every frame, send the robot its next target position/velocity sampled from
  the currently accepted trajectory.
- Before applying it, check whether a collision reported in the path finder
  result is close enough to be dangerous:
  - If the robot can still decelerate to a safe speed in time (using its
    **maximum braking deceleration**, which is intentionally set higher than
    the acceleration assumed during path *generation*), go ahead and follow
    the trajectory.
  - If not, trigger an emergency brake instead of following the path.
- This separation (plan optimistically with normal acceleration limits, but
  reserve extra braking capability as a safety margin) is what lets the
  system commit to fast, sometimes-risky paths without needing to be overly
  conservative during planning itself.

---

## 10. Recommended build/test order

1. Bang-bang trajectory generator — validate independently before anything else.
2. Straight-line collision checking against static obstacles only (Section 5,
   without dynamic step size yet — fixed steps to start).
3. Add dynamic step sizing and dynamic margin on top of step 2.
4. Two-part trajectory generation (Section 4) — verify the splice is smooth
   and that position/velocity match exactly at the 200ms cut.
5. Random intermediate target sampling + candidate sorting (Section 3.2).
6. Acceptors (Section 8) — start with a strict "reject any collision" rule,
   then loosen the moving-obstacle case once it works end-to-end.
7. Opponent reachability obstacle model (Section 6) — start with the simpler
   constant-velocity "aggressive" version, add the bang-bang reachability
   version after.
8. Special-case handling (Section 7).
9. Execution + emergency brake logic (Section 9) — last, since it depends on
   everything upstream being stable.

---

## 11. Parameters to put in a config file

| Parameter | Value | Meaning |
|---|---|---|
| Intermediate-target cutoff time | 0.200 s | when the trajectory redirects from intermediate target toward final target |
| Random candidates per attempt | 5 | plus 1 cached from previous frame |
| Speed at which margin saturates | 3.0 m/s | used in dynamic safety margin |
| Max safety margin | 0.2 m | margin at/above saturation speed |
| Opponent lookahead horizon | 0.5 s | reachability circle growth window |
| Assumed opponent max velocity/accel | ~3 m/s, ~3 m/s² | tune per opponent |
| Robot radius | 0.09 m | used in opponent obstacle sizing |
| Replan frequency | ~every 10 ms | full pipeline reruns every frame |

Not specified exactly in the paper (treat as tuning knobs to determine
empirically): the sampling region/distribution for random intermediate
targets, the exact dynamic step-size formula, and the precise moving-obstacle
acceptance threshold.