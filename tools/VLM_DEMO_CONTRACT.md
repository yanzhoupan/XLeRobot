# VLM Demo · 模块契约（M1 + M2 地基）

> 两个模块并行开发：`arm_io.py` 与 `table_map.py`。只按本文实现；发现矛盾先按本文做，再在报告里指出。
> 计划见 [VLM_DEMO_PLAN.md](VLM_DEMO_PLAN.md)。

## 0. 共同约定

- **长度单位：米**。角度：弧度（对外接口尽量不用角度）。
- **坐标系：底盘系**（与 `arm_lang.py` 一致）：
  - `+Z` 向上；
  - "机器人前方"是 **−X**；
  - "左侧"是 **+Y**。
- 关节名一律用 LeRobot 名：`left_arm_shoulder_pan / shoulder_lift / elbow_flex / wrist_flex / wrist_roll / gripper`。
- 只控制 **A 板 6 个左臂舵机（ID 1–6）**。头 7/8、右臂、底盘一律不碰。
- 中文注释，日志简短具体。**不要在 import 时打开串口或相机**（全部延迟到显式调用）。
- 不引入新依赖：可用 `numpy` / `cv2` / 标准库；`xlbus` 从 `tools/` 导入。
- 每个模块都要能**在没有硬件的情况下被测试**（注入假总线 / 合成数据）。

## 1. `tools/arm_io.py`（A 负责）

硬件 I/O 层：把 `arm_lang.Kinematics` 的 FK/IK 和真实舵机连起来。

```python
class ArmIO:
    def __init__(self, port: str | None = None, *, bus=None, dry_run: bool = False,
                 speed: int = 250, max_step: float = 0.08): ...

    # 连接 / 生命周期
    def connect(self) -> None            # 打开串口并读取初始姿态；dry_run 时用 FakeBus
    def close(self) -> None              # 松力矩后关串口（安全默认）

    # 只读
    def read_raw(self) -> dict[str, int]         # 6 个关节的 present position
    def read_state(self) -> list[dict]           # [{id, name, pos, load, temp, torque}, ...]
    def tcp(self) -> tuple[float, float, float]  # FK，底盘系，米

    # 运动
    def move_joints(self, raw: dict[str, int], *, speed: int | None = None,
                    hold: bool = True) -> dict
    def move_to_xyz(self, xyz: tuple[float, float, float], *,
                    speed: int | None = None) -> dict
    def home(self) -> None               # 回 initial_pose.json 里的 arm1_boardA 姿态
    def hold(self) -> None               # 上力矩，保持当前姿态
    def release(self) -> None            # 松力矩
    def estop(self) -> None              # 立即松力矩并把内部状态标记为已停
```

`move_*` 返回 `{"ok": bool, "target": ..., "final": ..., "error": float, "reason": str}`。

`hold()` 若发现某关节的当前位置在它自己的 `Min/Max_Position_Limit` 之外，**必须拒绝并报错**
（提示"先把关节挪回限位内或重标定"），不允许写 EEPROM 去改限位，也不允许让固件把 goal 夹到边界后
再上力矩——那会让关节瞬间跳到限位。

### IK（2026-12-05 实测结论，覆盖原契约的 3 关节实现）

- **必须解 4 个关节**：`pan / lift / elbow / wrist_pitch`。锁死手腕会把可达空间缩小很多：
  同一个桌面上方点，3 关节差 57.6 mm，4 关节 0.1 mm。
- **种子必须离开奇异位形**：home 是"手臂竖直 + 肘部贴限位"，肩肘转一点末端高度几乎不变，
  DLS 会朝"不动末端"的方向跑飞（1 cm 目标偏到 46 cm）。实现里按肘部行程扫 6 档、手腕取 3 档。
- **先做廉价可达性预检**：肩（`Rotation_Pitch`）到目标距离 > 0.45 m 直接拒绝（0.3 ms），
  否则冷启动要跑 12 组种子、1–8 秒。
- **热启动**：上一次的成功解当首种子，连续移动约 50–80 ms/次、误差 1–4 mm。
- 实测覆盖：3 高度 × 3 x × 4 y = 36 点中 30 点成功；失败全部在 y ≈ −0.05 一侧（够不到/被自身挡住）。
  实际桌面摆位建议放在 y ∈ [−0.40, −0.15]。

`read_state()` 可以用一次 15 字节块读（56..70）拿 pos/load/temp，再单独读一次 torque；
`_check_state()`（安全轮询）只读块，不读 torque，保持每 tick 6 次事务。

### 安全规则（必须实现，不可调）

| 规则 | 行为 |
|---|---|
| `z < 0.015 m` | 拒绝，抛 `SafetyError` |
| 水平半径 `hypot(x,y) > 0.60 m` | 拒绝（URDF 实测可达约 0.54 m） |
| 单次 `move_to_xyz` 位移 > `max_step` | 自动拆成多段，逐段走 |
| 速度 | 每次 tick 的 goal 增量 ≤ `speed` counts/s，`dwell=0.03 s` |
| `load > 500` 或 `temp > 50` | 立即停止、松力矩、抛 `SafetyError` |
| **运动类方法**（`move_joints` / `move_to_xyz` / `home` / `hold`）任何异常 | 先 `release()` 再抛出；不允许留下"夹着劲"的状态 |
| **只读方法**（`read_raw` / `read_state` / `tcp`）读失败 | 直接抛出，**不要**释放力矩——丢帧率 20–30%，一次误读不该让手臂掉下来 |
| 构造参数 | 上述常量做成模块级常量，便于测试调小 |

### FakeBus（测试用）

`tools/arm_io.py` 内提供 `FakeBus`：内存中维护 6 个关节的 `pos/goal/torque/load/temp`，写入 goal 后按 `max_step_per_tick` 跟随，可注入 `load` 触发安全中止。接口与 `xlbus.Bus` 的最小交集一致：`read/write/read_byte/scan/close`。

### 测试 `tools/tests/test_arm_io.py`（unittest，`python -m unittest`）

1. `dry_run` 下 `tcp()` 返回有限值，且与 `arm_lang.Kinematics.tcp(read_raw())` 一致；
2. `move_to_xyz` 超工作空间 → `SafetyError`，且关节未动；
3. `z=0` → `SafetyError`；
4. 大步长被拆成多段，每段 ≤ `max_step`；
5. 注入 `load=900` → 运动中途停止且 `torque=0`；
6. `home()` 后 `read_raw()` 等于 `initial_pose.json` 的 `arm1_boardA`；
7. 连续两次 `close()` 不抛异常。

## 2. `tools/table_map.py`（B 负责）

相机 ↔ 桌面 的单应映射。

```python
class TableMap:
    H: np.ndarray            # 3x3，像素 → 桌面 (x, y)
    z_table: float           # 桌面在底盘系的高度（米）
    points: list[dict]       # 标定点：{"u","v","x","y","z","err_px"}
    @classmethod
    def from_points(cls, pairs) -> "TableMap"     # [(u, v, x, y, z), ...] >= 4 组
    @classmethod
    def load(cls, path) -> "TableMap"
    def save(self, path) -> None
    def project(self, u: float, v: float) -> tuple[float, float]      # 像素 → (x, y)
    def unproject(self, x: float, y: float) -> tuple[float, float]    # (x, y) → 像素
    def reprojection_error(self) -> list[float]   # 每个点的像素残差
    def pixel_scale(self) -> tuple[float, float]  # 每像素多少米（用于换算半径）
```

### CLI

```bash
python tools/table_map.py calibrate --camera 2 [--port /dev/cu.usbmodemXXX] [--points 4]
python tools/table_map.py check     --camera 2
python tools/table_map.py project --u 320 --v 240        # 无相机，打印 (x, y)
```

- `calibrate`：打开相机窗口 → 提示"把夹爪尖挪到桌面第 N 个点（松力矩可用 --release）" → 用户点一下该点 → 读取当前 TCP（`arm_io.ArmIO.tcp()`，`--port` 缺省时用 dry-run 并要求 `--manual`）→ 记录 `(u, v, x, y, z)`。
- 4 点解出 H，打印每个点的残差；残差 > 3 px 时警告并建议重标。
- 保存到 `calibration/table_map.json`（含 H、z_table、points、相机索引、时间）。
- `--manual path.csv`：用 `u,v,x,y,z` 的 CSV 离线标定（没有硬件时自测用）。

### 验收

- 合成数据：给定一个已知 H，生成 4 个点，`from_points` 还原的 H 与之等价（重投影 < 0.5 px）；`project/unproject` 往返 < 1e-6。
- 3 个点共线 → 抛 `ValueError`（退化）。
- `< 4` 个点 → 抛 `ValueError`。

### 测试 `tools/tests/test_table_map.py`

覆盖上面三条验收 + JSON 存取往返 + `pixel_scale` 与已知 H 的一致性。

## 3. 交付格式

每个模块的报告只写：
1. 文件清单与行数；
2. 对外 API 与契约的**差异**（如果有）；
3. 测试命令与结果（贴关键输出）；
4. 已知限制 / 下一步需要 Lead 决定的事。

不要贴大段代码。
