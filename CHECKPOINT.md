# AERO-HAND V2 — CHECKPOINT

> 最后更新：2027-01-01 (UTC)。**Loop 1–8 已全部执行完毕**，之后追加了 ROM 与手势构型研究，并做了修订 **R1**（加大 `spool_pull`，见下文），12 个手势已做成 Onshape configurations 和 GIF。 成果是 CAD 级验证，**没有实物打印/装配，没有做 FEA**。
> 收到 `Continue` 时：先读本文件；如要改进，从 "已知限制" 表挑项目做，不要重做已完成部分。

## 链接
- Onshape Document `AERO-HAND_V2_DS3215`: https://cad.onshape.com/documents/daab2a740d943c2373b2fb10
- **当前版本** `V2_R1_spool_pull13p5`: https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/9fdbd483a2b15f41620cc682
- 手势 configurations `V2_R1_gestures`: Part Studio `AERO_HAND_V2_gestures`（configuration input `Gesture`） https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/2dc6e22d1a7539344cec25e3/e/67b91ba47d45b8f074d7ee6f\n- 旧版本 `V2_Loop8_FINAL`（12.5 mm `spool_pull`，不要用来打印 thumb sled / spool）: https://cad.onshape.com/documents/daab2a740d943c2373b2fb10/v/090310fecd88af7b1b31b62d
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

Onshape 里请看 assembly `AERO_HAND_V2 (3)`（R1，由 blob `AERO_HAND_V2_R1_pull13p5.step` 导入，297 components）；`AERO_HAND_V2 (2)` 是 Loop4–8 的旧几何。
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
| `GESTURES_V2.md`, `rom.json`, `gestures.json` | 单指 ROM 和 12 个手势构型（纯运动学） |\n| `renders/gestures/*.gif`, `gesture_motion.json` | 每个手势一个动画；运动中间帧 0 solid overlap |\n| `cad_source/onshape_gestures.py`, `pose_hand.fs` | 生成 / 上传 / 检查 Onshape 手势 configurations |

## Onshape 手势 configurations\n- 静态姿态：自定义 feature `Pose hand`（Feature Studio `pose_hand`）按 `Gesture` 旋转各 link 并生成虚拟物体；没有 mates；不含 spring / cord。\n- 12 个 configuration 已用 `onshape_gestures.py check` 对照本地模型：每个 body 的 bounding box 误差 ≤ 0.11 mm。\n- `palm_rear_shell` 在 Onshape 里能显示，但 Parasolid 算不出它的 tight bounding box / centroid（该件不动，匹配时跳过）。\n\n## 修订 R1：`spool_pull` 12.5 → 13.5 mm
- 原因：完整 thumb 范围原来需要约 275° 舵机行程，DS3215 只有 270°；现在约 255°。
- 连带改动：thumb pull palm idler 沿 −X 移 1 mm（保持 cord 离 `DS3215_flex` / `insert_M4_middle` ≥ 1.5 mm）。
- 需要重新打印的零件：`spool_pull`、`chassis_thumb_sled`、`chassis_finger_plate`、`thumb_cmc_base`、`palm_pad`（只有很小变化）。其余打印件几何不变。
- `struts.json`、打印盘、renders、STEP、`GESTURES_V2.md` 已同步更新；cord 长度与 mark 不变；ID 2 装 spool 前停在离 end stop 11°。

## 验证结果
| 检查 | 结果 |
|---|---|
| Solid overlap（rest / open / half / fist / abd 45°，R1） | 297 parts，全部 0 |
| 动画帧（11 个，含两端） | 全部 0 |
| Clearance ≥ 1.5 mm（spool 扫掠、abd linkage、palm cord、servo 之间） | 全部通过（R1 消除了原来 1.49 mm 的例外）。cord 导向孔（finger base、`thumb_cmc_base`）是功能接触，不计 |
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
| 14 | `thumb_pull` 行程约 255°，加上归零时最多一个齿（14.4°）的余量，离 270° 只剩约 1°；若舵机实际行程不足 270°，需对 thumb MCP / IP 做软件限位。R1 加大半径使 thumb pull 的 tendon 力减小约 7% |

## 关键设计决策
1. **SCALE = 1.5**：上游 1 / 2 mm pin → 1.5 / 3 mm dowel；M2→M3、M3→M4；MR52ZZ → 683ZZ。更小时 3 个 thumb servo 高度放不下。
2. **布局**：4 个 finger servo 输出轴朝掌心、上下错落装在 `chassis_finger_plate`；3 个 thumb servo 在下层 `chassis_thumb_sled`。坐标见 `cad_source/layout.json`。
3. **Abduction**：保留上游 parallelogram linkage，曲柄 18.0 mm、连杆 55.25 mm（由上游 STEP 的销轴反算）。
4. **Spool**：finger 有效半径 15.0 mm（flange 15.85）、CMC flex 12.0、thumb pull 13.5（flange 15.0）。
5. **FDM 补偿**：dowel 孔 +0.15 mm radial；M3 / M4 heat-set insert 孔。参数在 `cad_source/params.py`。

## License
上游 CAD 为 CC BY-NC-SA 4.0 (© Chestnut Robotics, formerly TetherIA)。V2 衍生件同样按 CC BY-NC-SA 4.0、**非商业**用途发布，见 `hardware/V2/ATTRIBUTION.md`。
本仓库是 public fork。
