# AERO-HAND V2 — CHECKPOINT

> 最后更新：2027-01-01 (UTC)。**Loop 1–8 已全部执行完毕**，之后追加了 ROM 与手势构型研究（见下文）。 成果是 CAD 级验证，**没有实物打印/装配，没有做 FEA**。
> 收到 `Continue` 时：先读本文件；如要改进，从 "已知限制" 表挑项目做，不要重做已完成部分。

## 链接
- Onshape Document `AERO-HAND_V2_DS3215`: https://cad.onshape.com/documents/daab2a740d943c2373b2fb10
- 最终版本 `V2_Loop8_FINAL`: https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/090310fecd88af7b1b31b62d
- GitHub: https://github.com/OscarYu-09/aero-hand-v2/tree/claude/festive-turing-3mqo72/hardware/V2
- 上游源文件（只读，未改动）: `hardware/CAD/Aero_Hand_Open_Right.stp`

## 进度
| 阶段 | 状态 | Onshape version |
|---|---|---|
| Preflight (GitHub + Onshape API) | ✅ | — |
| Loop 1 — Baseline Import & DS3215 CAD | ✅ | [V2_Loop1](https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/684ebb0d20874b0af7a3ef53) |
| Loop 2 — 7-Servo Layout & Scaling | ✅（该 version 是**修正前**的模型，abduction linkage 有错，不要用来打印） | [V2_Loop2](https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/d9e695828c2649ec069ce0b6) |
| Loop 3 — Overlap Audit & Pose | ✅（该 version 早于最后一轮走线修正） | [V2_Loop3](https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/313744d292638e5ba69f0757) |
| Loop 4 — Release Package | ✅ | [V2_Loop4_FINAL](https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/6f2cd650e5df952964a508d4) |
| Loop 5 — Clearance & FDM Compensation | ✅ | [V2_Loop5](https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/a4684cf94f360710775ed0e8) |
| Loop 6 — Weight Reduction & Tool Access | ⚠️ rear shell 已减重；front shell 未掏空 | [V2_Loop6](https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/24ecb64fd12a0f6022e894d4) |
| Loop 7 — Bambu Lab Print Plates | ✅（估算来自 PrusaSlicer） | [V2_Loop7](https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/f5a092097f443981bce1f55e) |
| Loop 8 — Renders, Animation, Manual | ✅ | [V2_Loop8_FINAL](https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/090310fecd88af7b1b31b62d) |

Onshape 里请看元素 `AERO_HAND_V2`（release 版导入的 assembly，297 instances，Loop4–8 几何相同）。
它是**静态装配体，没有 mates**；pose、overlap、clearance 检查都是用 OpenCascade 脚本做的，不是 Onshape 的 interference 工具。
文档里早期的 tab（loop2 Part Studio、旧 tendon assembly、两个未转换的 blob）仍然保留。

## 交付物（`hardware/V2/`）
| 文件 | 内容 |
|---|---|
| `step/AERO_HAND_V2.step` | 完整右手装配体 |
| `stl/` | 46 个打印件 |
| `print/`, `PRINT_PLATE_GUIDE.md` | P1S 与 A1 mini 排版（STL + STEP），耗材/时间估算 |
| `BOM_V2.csv` | 舵机、bearing、dowel、insert、螺丝 |
| `ASSEMBLY_MANUAL_V2.md` | 装配、穿线顺序、cord 长度、预紧 |
| `TOOL_ACCESS.md` | 每颗螺丝的工具通道 |
| `renders/` | exploded、X-ray、tendon routing、open/fist、`V2_kinematics.gif` |
| `stl_coupon/` | 试配件（先打印它） |
| `cad_source/` | 参数化脚本，运行顺序见其中 `README.md` |
| `GESTURES_V2.md`, `rom.json`, `gestures.json` | 单指 ROM 和 12 个手势构型（纯运动学，未上传 Onshape） |

## 验证结果
| 检查 | 结果 |
|---|---|
| Solid overlap（rest / open / half / fist / abd 45°） | 297 parts，全部 0 |
| 动画中间帧（9 个） | 全部 0 |
| Clearance ≥ 1.5 mm（spool 扫掠、abd linkage、palm cord、servo 之间） | 通过；唯一例外 thumb pull cord ↔ `DS3215_flex` = 1.49 mm。cord 导向孔（finger base、`thumb_cmc_base`）是功能接触，不计 |
| Palm cord 中心线穿过打印件 | 无 |
| 螺丝工具通道（40 mm 直线） | 69 / 69；不需要拆任何 finger |
| 打印件 OCC validity | 全部通过 |
| 打印盘尺寸 / P1S 左前禁区 | 全部通过 |

clearance 检查**没有**覆盖 finger / thumb 指节在全行程中的 1.5 mm 间隙（指节只做了上述离散 pose 的 overlap 检查）。

## 整机尺寸
- Wrist 到 middle fingertip 约 **297 mm**（约为成人手的 1.5 倍）。
- Palm shell 约 142 × 80 × 153 mm (X × Y × Z)。
- 打印：P1S 约 848 g / 65.5 h；A1 mini 约 850 g / 66 h（PrusaSlicer 通用 profile，含支撑）。

## 已知限制（打印前必读）
| # | 限制 |
|---|---|
| 1 | 没有实物验证、没有 FEA；强度、摩擦、舵机扭矩余量都未验证 |
| 2 | 必须用 **270°** DS3215；尺寸是 nominal 值，先用卡尺量实物 |
| 3 | Thumb abduction 可用范围 URDF **10°–100°**（上游是 0°–100°）；再往外 metacarpal 会碰 flex servo |
| 4 | Fist 不是满 90°：index / pinky 88°，middle / ring MCP 85°、PIP 88°、DIP 75° |
| 5 | Abduction linkage 的 transmission angle 在张开端偏小（URDF 0° 时 23.6°），该端扭矩效率低 |
| 6 | 只有 rear shell 掏空加筋（366767 → 约 148500 mm³）；front shell 保持实心轮廓 |
| 7 | 4 个 finger palm idler 只在 dorsal–palmar 平面导向，横向偏角（最大约 16°）靠 bearing 槽壁承担，有摩擦/磨损 |
| 8 | Idler 插销槽在掌面可见（palm pad 上沿外），销靠 CA 胶固定 |
| 9 | 掌面靠 thumb 处有开口，abduction linkage 外露 |
| 10 | Thumb 两个 spool 装好后难以再调：`spool_flex` 要拆 finger plate，`spool_pull` 要开 dorsal shell |
| 11 | 指节内的 cord 孔按上游做法需要手钻 1.5 mm |
| 12 | `683ZZ` 在本结构里是自由滑轮，没有 press-fit 座，所以 +0.20 mm 参数当前没有作用对象 |
| 13 | M3 countersunk 建模长度 15 mm，实际买 M3×14 或 ×16 先试装；1 颗 M3 self-tap 没有 insert |
| 14 | `thumb_pull` 舵机行程不足：完整 thumb 范围需要约 275°，DS3215 只有 270°。需软件限位或加大 `spool_pull` 半径（CAD 未改） |

## 关键设计决策
1. **SCALE = 1.5**：上游 1 / 2 mm pin → 1.5 / 3 mm dowel；M2→M3、M3→M4；MR52ZZ → 683ZZ。更小时 3 个 thumb servo 高度放不下。
2. **布局**：4 个 finger servo 输出轴朝掌心、上下错落装在 `chassis_finger_plate`；3 个 thumb servo 在下层 `chassis_thumb_sled`。坐标见 `cad_source/layout.json`。
3. **Abduction**：保留上游 parallelogram linkage，曲柄 18.0 mm、连杆 55.25 mm（由上游 STEP 的销轴反算）。
4. **Spool**：finger 有效半径 15.0 mm（flange 15.85）、CMC flex 12.0、thumb pull 12.5。
5. **FDM 补偿**：dowel 孔 +0.15 mm radial；M3 / M4 heat-set insert 孔。参数在 `cad_source/params.py`。

## License
上游 CAD 为 CC BY-NC-SA 4.0 (© Chestnut Robotics, formerly TetherIA)。V2 衍生件同样按 CC BY-NC-SA 4.0、**非商业**用途发布，见 `hardware/V2/ATTRIBUTION.md`。
本仓库是 public fork。
