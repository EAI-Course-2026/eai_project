# 4. 观察、定位与测量（RUA 档位）

- 推荐顺序：`robo.look("top")` → `robo.find(query, camera="top")` → `robo.measure(obj_id, plane_height_mm=...)` → `robo.to_pixel(...)` 核验目标点。
- 检测结果自动登记在 `robo.things` 中，可直接按 `object_id` 测量，不必手抄像素。
- 始终检查 `Measurement.warning` 与 `in_valid_region`；物体移动后旧检测作废，须重新 `find`/`measure`。
