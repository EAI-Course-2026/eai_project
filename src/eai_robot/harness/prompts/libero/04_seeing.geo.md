# 4. Seeing and geometry

- Call `robo.look(...)` to inspect the scene, then use `robo.to_world(...)` and `robo.to_pixel(...)`
  to convert between image pixels and calibrated 3-D coordinates.
- Re-observe after any motion; previous pixel coordinates become stale once objects move.
