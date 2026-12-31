# AERO-HAND V2 — CHECKPOINT

> 收到 `Continue` 时：先读本文件，按 "进度" 表从第一个未完成项继续，不要重复已完成的工作。

## 链接
- Onshape Document `AERO-HAND_V2_DS3215`: https://cad.onshape.com/documents/daab2a740d943c2373b2fb10 (workspace `d053d4089bfd0234314f3555`… 见 API)
- GitHub branch: `claude/festive-turing-3mqo72`
- 上游源文件（只读，不覆盖）: `hardware/CAD/Aero_Hand_Open_Right.stp`
- 上游 public Onshape（只读，用来取 mate 轴/分组）: `afc7e0ca7eb6d412ec8771f8`

## 进度
| 阶段 | 状态 |
|---|---|
| Preflight (GitHub + Onshape API) | ✅ Onshape auth HTTP 200、建文档 OK。⚠️ `git push` 返回 403 (Claude GitHub App 未安装/未授权) |
| Loop 1 — Baseline Import & DS3215 CAD (`V2_Loop1`) | ✅ Onshape version `V2_Loop1` |
| Loop 2 — 7-Servo Layout & Scaling (`V2_Loop2`) | ⏳ 进行中（布局已求解，建模中） |
| Loop 3 — Geometry Audit & Pose (`V2_Loop3`) | ⬜ |
| Loop 4 — Release Package (`V2_Loop4_FINAL`) | ⬜ |

## DS3215 尺寸包络 (`hardware/V2/cad_source/ds3215.py`, `hardware/V2/step/DS3215_servo.step`)
| 项目 | 值 (mm) |
|---|---|
| Case (L × W × H) | 40.0 × 20.0 × 40.5 |
| 安装耳总长 × 厚 | 54.5 × 2.8 |
| 耳下表面距底面 | 27.5 |
| 安装孔 | 4 × Ø4.5，孔距 49.5 × 10 |
| 输出轴距一端 | 10.0 |
| Boss / 25T spline | Ø14×1.5 / Ø5.95×4.5 |
| 模型实测 bbox | 20.0 × 54.5 × 46.5（含 spline） |

这是标准尺寸舵机的 nominal 值；下单后请用卡尺核对实物再打印。
**必须买 270° 版本**（180° 版本行程不够驱动 finger）。

## 上游几何分析结论
- 上游 release STEP 是单个扁平体（307 solids，无零件名）；分组/关节轴来自上游 `Motion_Study_Assem` 的 mate，分类表在 `cad_source/upstream_map.json`。
- 16 关节 / 18 rigid groups；thumb abduction 为 parallelogram linkage（曲柄 12.2 mm，轴倾斜 20°）；A2 轴上有 2 个 idler bearing 使 thumb tendon 与 abduction 解耦。
- 原 motor pulley R = 9 mm；finger tendon 行程 45.3 mm、thumb pull 38.8 mm、thumb CMC flex 16.4 mm。

## 设计决策（工程理由）
1. **SCALE = 1.5**：上游 1 mm / 2 mm pin → 1.5 / 3 mm 标准 dowel；M2→M3、M3→M4；MR52ZZ 位置 → 683ZZ (3×7×3)。更小的比例时 3 个 thumb servo 在高度方向放不下。
2. **布局（simulated annealing 自动搜索，`optimize.py`）**：4 个 finger servo 输出轴朝掌心、上下错落，tendon 近似直线落到 spool（偏角 < 15°，不需要转 90° 的 palm pulley）；3 个 thumb servo 竖直放在下层，abduction 保留原 parallelogram linkage。坐标见 `cad_source/layout.json`。
3. **Spool 有效半径**：finger 15.0、CMC flex 12.0、thumb pull 12.5 mm。

## License
上游 CAD 为 CC BY-NC-SA 4.0 (© Chestnut Robotics, formerly TetherIA)。V2 衍生件同样按 CC BY-NC-SA 4.0、非商业用途发布。见 `hardware/V2/ATTRIBUTION.md`。
