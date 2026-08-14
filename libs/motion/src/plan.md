## Phase 0 — Bug fixes
*No TDP — your own code.*
- [ ] Fix `ReceivingBall` nullopt fallback (currently defaults to `Idle` with your own flagged "random response" risk).
- [ ] Check `last_ball_grabber` edge case with very few robots.
- [ ] Bound/verify `SpliceTrajectoryGen`'s candidate loop can't run away.
- [ ] Replace hardcoded `target_rotation = 45`.

## Phase 1 — Play architecture
**TDP: 2014**, Play-structure section.
- [ ] Define `Play` base (min/desired/max roles, priority) and the four always-running plays: Offense, Support, Defense, Keeper.
- [ ] Migrate your global `RobotState` enum into per-play role state machines.

## Phase 2 — Role assigner
**TDP: 2015**, role-assigner section only (skip the offense/pass sections — superseded).
- [ ] Implement the priority + greedy + sticky assignment algorithm (min → desired → max, prefer previous frame's assignment).
- [ ] Unit-test in isolation with fake plays, no simulation needed.

## Phase 3 — Passing / offense decision pipeline
**TDP: 2025 ETDP** (primary spec) + **2018 TDP, Action Selection section only** (referenced by the 2025 paper for the shoot-vs-pass layer above pass selection).
- [ ] `Pass Generation`: sample candidate targets inside a stopping-moving-robot reachability circle (§1.2/§2.1 of 2025 ETDP — constant-acceleration bang-bang model, not a plain radius); generate both straight and chip variants per candidate.
- [ ] `Pass Filtering`: implement the cheap boolean filters first — `InFieldWithMargin`, `KeepMinDistToBall`, `NotInPenArea`, `IsReachable`. Defer `IsTargetApproachAngleAccesible` (needs opponents).
- [ ] `Pass Rating` — build only the opponent-independent scores now: `Passability` (kick-speed/receiving-speed sanity check) and `Pressure` (distance-to-opponent-goal, purely geometric). Stub `Interception` and `Goal kick`/`Redirect goal kick` to a constant 1.0 for now — the pipeline is designed to slot these in later without restructuring.
- [ ] `Pass Selection`: the 4-phase cascade (Redirect → Goal kick → Pressure → Last Resort), each phase only evaluated if the previous one eliminated all candidates.
- [ ] `Action Selection` (2018 TDP): the ball-holder's decision of whether to execute the selected pass or do something else.
- [ ] This entire phase replaces your current "kick to farthest teammate" rule in `GrabbingBall`.

## Phase 4 — Support role
**TDP: 2015**, support-role definition (concept only — still valid) + **2025 ETDP §1.2** (reuse the same moving-robot reachability circle for candidate generation, consistent with the passing pipeline).
- [ ] Candidate point generator for non-ball-holding robots, scored by openness + line-of-sight from current ball holder.
- [ ] Add stickiness so support targets don't flicker frame to frame (same principle as the role assigner).

## Phase 5 — Keeper role
**TDP: 2014/2015** (keeper role is only briefly defined there — "defends the goal" — no dedicated paper exists; you'll design most of this yourself).
- [ ] Ball-to-goal-center line tracking, clamped within goal mouth.
- [ ] Defense-area override: direct clear/intercept when ball enters it.

## Phase 6 — Set pieces
**TDP: 2014** (play structure for kickoff formation) + **2024 ETDP** (already read — virtual-ball model for ball placement, avoids the path planner treating the real ball as a wall).
- [ ] Kickoff formation Play (fixed legal positions, transitions to normal Offense once live).
- [ ] Ball-placement skill using the virtual-ball obstacle substitution from the 2024 paper.

## Phase 7 — Coordination / stability
**TDP: 2019/2023/2024** (already read — path planning papers, no new reading needed).
- [ ] Command-latency compensation: plan trajectories from predicted state at "now + latency," not last-known vision position.
- [ ] Replace continuous repulsion `Idle` positioning with the same candidate-scoring generator built for Support (Phase 4) — reuse, don't duplicate.

---

**Skip entirely, now confirmed superseded:** 2016/2017 offense sections, pre-2019 composite pass score, 2019 TDP pass-rating system.

**Deferred until you add opponents:** `Interception`/`Goal kick`/`Redirect goal kick` ratings (2025 ETDP §2.3, §3), `IsTargetApproachAngleAccesible` filter, `Dynamic Pass Interception Scoring` (2025 ETDP §3.3 — this one's explicitly opponent-tendency-adaptive, lowest priority of all).

Start with Phase 0 → 1 → 2, since everything after depends on the Play/role-assigner skeleton existing. Want to begin scaffolding the `Play` classes from Phase 1, or jump straight to the Pass Generation candidate sampler since it's the most self-contained and testable piece?