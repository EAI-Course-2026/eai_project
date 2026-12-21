# 4. 观察与坐标换算（Geo 档位）

- 先用 `robo.look("top")` 观察桌面，再用 `robo.to_world((u, v), camera="top", plane_height_mm=...)` 将像素换算到 `base_B` 毫米坐标；动前可用 `robo.to_pixel(...)` 反投影复核。
- 牢记无深度相机：物体顶面或抓取点必须传入已知 `plane_height_mm`，注意区分垫面点、物体顶面与夹爪指垫接触高度。
