# FK 精度网格校验

用 9 个左右的测点核对当前运动学模型：把模型 FK 坐标与切割板上的实测网格读数按对应点比较，检查点间距离、共面性和刚体对齐后的逐点残差。工具只做离线数值分析，不打开串口，也不下发动作。

## 代码位置

| 文件 | 职责 |
|---|---|
| [`geometry/fk_validation.py`](../src/eai_robot/geometry/fk_validation.py) | 纯 NumPy 分析：平面拟合、点对距离、Kabsch 对齐、残差和诊断 |
| [`scripts/fk_check.py`](../scripts/fk_check.py) | 薄 CLI：读取 JSON，打印摘要，可选保存完整报告 |
| [`tests/test_fk_validation.py`](../tests/test_fk_validation.py) | 离线回归 |

## 输入 JSON

至少提供 `fk_points`、`mat_points`、`fk_unit` 和 `mat_unit_mm`。`fk_points` 与 `mat_points` 行数一致且至少 3 点。

```json
{
  "arm": "arm_02",
  "fk_unit": "m",
  "mat_unit_mm": 5.0,
  "fk_points": [
    [0.180, -0.060, 0.015],
    [0.181, 0.000, 0.014],
    [0.179, 0.061, 0.016]
  ],
  "mat_points": [
    [10.0, 10.0],
    [22.0, 10.0],
    [34.0, 10.0]
  ],
  "joints_deg": [
    [12.0, 40.0, 70.0, 30.0, 0.0, 10.0],
    [12.0, 40.0, 70.0, 30.0, 0.0, 10.0],
    [12.0, 40.0, 70.0, 30.0, 0.0, 10.0]
  ]
}
```

- `fk_unit`：`m` 或 `mm`。模块内部统一换算成毫米。
- `mat_unit_mm`：一个切割板读数的毫米数。数 5 mm 格填 `5.0`；读厘米填 `10.0`；直接读毫米填 `1.0`。
- `mat_points`：`[u, v]` 二维坐标；板面原点任选一个网格交点，u 向右、v 向上，保持右手系。
- `joints_deg`：可选的 N×6 原始关节角，原样写入报告，便于后续零点偏置或逆推分析。
- 其余顶层字段（如 `arm`、`calibration_sha256`、`notes`）会保存在报告的 `metadata` 中。

`fk_points` 必须是**实际接触点**的 FK 坐标：如果测点用夹爪上的笔/竹签，探针偏置必须已经计入 TCP。测试时尽量保持相近的末端朝下姿态；姿态变化时，未计入模型的探针偏置会直接进入残差。

## 运行

```sh
uv run --locked python scripts/fk_check.py local_artifacts/experiments/fk-check/input.json \
  --output local_artifacts/experiments/fk-check/report.json
```

也可从标准输入读取：

```sh
uv run --locked python scripts/fk_check.py - < input.json
```

命令行可覆盖单位和诊断阈值：`--fk-unit m|mm`、`--mat-unit-mm 5.0`、`--good-rms-mm 5.0`、`--good-max-mm 8.0`、`--usable-rms-mm 12.0`。

## 输出含义

- **模型点共面性**：对 FK 点做最小二乘平面拟合，检查模型本身在这组姿态下是否被桌面共面约束。
- **点间距离比对**：比较所有模型点对的三维距离与切割板平面二点距离，不依赖外参；给出 RMSE、平均偏差、尺度比例和最差点对。
- **Kabsch 刚体对齐**：求模型坐标到板面坐标的最优旋转 `R` 和平移 `t`，输出 `board_from_base` 4×4 矩阵及 3D、XY、Z 残差。板面坐标系由操作者选定的网格原点和方向定义；该矩阵表达模型到板面坐标的对齐，不等同于机械臂基座到桌面的绝对外参。
- **逐点残差**：每点的三维总误差、平面 XY 误差、Z 残差和模型平面偏离。
- **诊断**：默认良好阈值为 3D RMSE < 5 mm 且最大单点 < 8 mm；RMS < 12 mm 标为可用；超过则列为待检查，并提示尺度、共面性或最差点核对方向。

## 与 `tip_grid.py` 的关系

`scripts/experiments/tip_grid.py` 是 B 臂固定尖角的交互采集流程：需要 `phone_tcp` 的转折拟合、固定的 21 点采集计划和机械臂只读连接。`scripts/fk_check.py` 是通用离线校验：接受任意 N 个已算好的 FK 点与板面读数，保留原始关节角并可输出完整 JSON 报告。两者可以互相复核；当前各自保留原有入口，共享数学逻辑尚未从旧脚本迁移出来。
