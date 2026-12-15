# ADR-002: ESDF Potential-Field Safety Bubble + Weighted A* Trajectory Control

- **Status:** Accepted
- **Date:** 2026-12-14

## Context
Naive reactive behaviors (`go_left` / `go_right` offsets on collision warning) oscillate near corners, clip walls between discrete planner ticks, or reverse backward when waypoints change mid-maneuver.

## Decision
1. Maintain a continuous 2D cost grid (`/occupancy_grid`) with soft inflation gradients computed via `cv::distanceTransform`.
2. Route paths via `EsdfAStarPlanner` (8-connected weighted A* + Line-of-Sight raycast + cubic B-spline smoother) so paths hug safe corridors rather than obstacle corners.
3. Track paths with a forward-looking **Pure-Pursuit** controller (`PursuitController`) + **SafetyBubble** radial repulsion & forward clearance braking (`0.55 m` hard stop, `1.2 m` repulsive bubble) inside `MissionController`.
4. Gate every maneuver behind deterministic `switch(state_)` + `FailsafeMonitor` watchdog hierarchy.

## Consequences
- Smooth cornering without ping-pong oscillation (`MAX_POS_COST < 95`, zero wall hits in CAD maze verification).
- Pure-C++ decoupling (`SafetyBubble`, `PursuitController`, `FailsafeMonitor`) allows deterministic GTest verification in milliseconds without launching Gazebo.
