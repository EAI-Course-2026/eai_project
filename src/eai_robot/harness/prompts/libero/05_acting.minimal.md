# 5. Moving

- Drive the arm with relative `robo.step(...)` calls and `robo.gripper(...)`.
- Lift before translating laterally over objects. If a motion fails or is blocked, inspect with
  `robo.look(...)` and `robo.state()` before deciding the next step.
