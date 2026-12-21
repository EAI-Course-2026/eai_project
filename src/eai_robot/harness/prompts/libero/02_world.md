# 2. The world and the robot (LIBERO)

- Arm frame: origin at the robot base, +X forward toward the workspace, +Y left, +Z up.
- Two cameras: `agentview` (fixed external view) and `wrist` (mounted on the hand). Pixels are
  `(u, v) = (column, row)` from top-left.
- Benchmark directions ("left", "right", "front", "back") follow the fixed benchmark axes, not
  camera image axes.
- Motions control the grasp point between the fingers. Keep clearance above fixtures when moving
  laterally, and verify reachability before committing low/far poses.
