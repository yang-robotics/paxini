# Quest2eye：Quest 3 → PXCap III 腕部相机手眼标定

本目录是一个独立工具，用**眼在手上（eye-in-hand）手眼标定**求 Quest 3 与
PXCap III 腕部相机之间的固定坐标变换，产出 4×4 矩阵 `T_quest_to_cam`（以及逆变换、
原始 SDK 坐标系下的等价矩阵、完整质量报告）。它不修改采集端，不碰 `data.h5`，
也不写手套串口。

```text
Paxini-Cap/Cap_Quest/Quest2eye/
├── quest2eye.py        # 命令入口：list-cameras / pose-check / intrinsics / capture / solve / verify / selftest
├── selftest.py         # 离线合成数据自检（9 项，不接硬件）
├── q2e/
│   ├── geometry.py     # SE(3)、四元数、SDK 位姿约定、AX=XB 求解/LM 精化
│   ├── board.py        # 棋盘格检测、平面 PnP（含双解候选）、内参标定
│   ├── camera.py       # PXCap3 腕部相机发现（USB VID/PID）与 OpenCV V4L2 采集
│   ├── quest_source.py # xrobotoolkit_sdk 位姿源（head / controller / hand）与 120 Hz 轮询
│   ├── capture.py      # 内参/手眼实时采集循环（预览、自动/手动触发、稳定判定）
│   ├── solve.py        # 离线求解、PnP 歧义消解、离群剔除、质量指标与结果 JSON
│   ├── verify.py       # 三维可视化验证：Quest 位姿坐标系/相机坐标系/棋盘格同图对照
│   └── io_utils.py     # JSON 原子写、内参读写等
├── output/             # 本工具产生的数据（不入库；见 .gitignore）
└── README.md
```

---

## 0. 它求的是什么

**目标量**：固定刚体变换 `T_quest_to_cam`

```text
p_cam = T_quest_to_cam · p_quest_pose_frame
```

其中：

- **Quest 侧坐标系** = 所选 Quest **位姿源自己的局部坐标系**，由 `--pose-source` 决定：
  - `controller`（默认）：XRoboToolKit 上报的**手柄位姿坐标系**；
  - `hand`：Quest 手部追踪的**腕关节位姿坐标系**（`get_*_hand_tracking_state()` 的 joint[0]）；
  - `head`：头显位姿坐标系。
- **相机侧坐标系** = 被标定的那只 PXCap 腕部相机的 OpenCV 相机坐标系
  （`+X` 右、`+Y` 下、`+Z` 前，右手系，单位米）。

它**不是** `tracking-origin → 相机` 的静态变换：眼在手上时相机随被追踪物一起动，
tracking-origin 到相机的变换每帧都在变。`T_quest_to_cam` 是**被追踪物坐标系与相机
坐标系之间的固定安装关系**（手眼外参）。若要得到某帧相机在 Quest tracking-origin
里的位姿，用 `T_origin_cam = Q_rh · T_cam_to_quest`（见 §4 的代码示例）。

**方法**：相机固定在 Quest 3 追踪的物体上，棋盘格固定不动；移动整个装置，在多个
姿态下同时记录：

- `Q_i` = 第 i 个姿态的 Quest 位姿（tracking-origin 下被追踪物的位姿，右手系转换后）；
- `C_i` = 第 i 帧相机看到的棋盘格位姿（`cv2.solvePnP`，板坐标系 → 相机坐标系）。

固定棋盘格在 tracking-origin 下的位姿对每个样本应相同：

```text
Q_i · X · C_i = T_origin_board = 常数        （X = T_pose_frame_cam，相机→Quest 位姿坐标系）
```

这就是标准机械臂眼在手上的 `AX = XB` 方程。工具先用 OpenCV 的 5 种算法
（PARK / TSAI / HORAUD / ANDREFF / DANIILIDIS）各解一次并比较一致性代价，再用
Levenberg–Marquardt 最小化各样本 `Q_i X C_i` 的离散程度做精化。最终输出
`T_quest_to_cam = X⁻¹`（`p_cam = T_quest_to_cam · p_quest_pose_frame`）。

**前置条件（缺一不可）**

1. 相机与所选 Quest 位姿源对应的物体**刚性固定**：采集过程中二者不能有相对移动。
   - 用 `controller`：手柄与 PXCap 手套/相机要绑紧或刚性连接；
   - 用 `hand`：Quest 手部追踪与手套佩戴位置需保持刚性（腕关节与腕部相机相对固定）；
   - 用 `head`：相机需刚性固定在头显上（不是手持/佩戴在手上）。
   - 如果二者会相对移动，求出的矩阵没有物理意义，残差也会很大。
2. 棋盘格**固定在环境中**（墙/支架），整个采集过程中不能动；移动的是“相机 + Quest
   被追踪物”这一整体。
3. 相机内参（`K`、畸变）已知，且与采集手眼样本时的分辨率一致（先跑 `intrinsics`）。
4. 运动要包含**绕至少两个不平行轴的旋转**（约 20°~40°）和一定平移；只平移不旋转
   时手眼旋转不可观。建议 10~15 个以上不同姿态，棋盘格始终完整清晰入画。

---

## 1. 环境与依赖

- **必须用 `python3.10`**（与仓库其余工具一致；`xrobotoolkit_sdk`、`pxhandsdk` 的
  安装约定见 [`../QUICKSTART.md`](../QUICKSTART.md)）。
- Python 包：`numpy`、`opencv-python`（需 V4L2 与可选 GUI，仓库
  `requirements.txt` 已包含）、`xrobotoolkit-sdk`。
- Quest 侧：XRoboToolKit PC Service 正在运行；头显打开 XRoboToolKit APK 且开启
  **Tracking** 和 **Send**（与 `capture/collect_cap.py` 的要求相同）。
- 相机：PXCap3 两路腕部相机是普通 UVC 设备，走本机 Linux V4L2。**相机必须直连
  本机**，不要经 USB/IP 或虚拟机/容器转发（UVC 等时包会丢，720p 掉到几帧）。
- 不需要 `pxhandsdk` 串口：本工具只读相机图像与 Quest 位姿，不连手套串口。
- 所有命令都在 `Paxini-Cap/Cap_Quest/` 下执行（与仓库其他命令一致）：

```bash
cd Paxini-Cap/Cap_Quest
source ../.venv/bin/activate        # 如果按仓库说明建了 .venv
python3.10 Quest2eye/quest2eye.py --help
python3.10 Quest2eye/selftest.py    # 离线自检，9 项全过才说明环境与算法正常
```

> 实时采集棋盘格的两个命令（`intrinsics`、`capture`）默认打开摄像头预览窗口，并用键盘
> 手动触发拍摄：窗口里 `空格 / Enter` 拍摄、`q / Esc` 退出（也接受 `s` / `c`）；交互终端
> 里按 Enter 也可以触发。窗口需要先用鼠标点一下获得键盘焦点。没有显示器时会自动退回
> 无预览模式，仍可在终端按 Enter 拍摄，或加 `--auto` 自动采集。

---

## 2. 相机选择（“左摄像头”怎么对应）

`list-cameras` 会列出所有 V4L2 节点，并按 USB VID/PID 识别 PXCap3 腕部相机：

| 手套 | USB VID | 大拇指侧 PID | 非大拇指侧 PID |
|---|---|---|---|
| 左手套 | `0c45` | `c000` | `cc00` |
| 右手套 | `0c45` | `000c` | `00cc` |

PXCap3 两只腕部相机在双路预览窗口里的位置是：**左 = 大拇指侧，右 = 非大拇指侧**
（与 `Paxini-Dex/py_demo/Cap_demo/camera_preview.py` 一致）。因此 `--camera` 的选择器：

| 选择器 | 含义 |
|---|---|
| `auto`（默认） | 只有一路 PXCap3 相机时直接选它；多路时要求明确指定 |
| `thumb` 或 `left` | **大拇指侧**腕部相机（双腕预览的左侧那路；“左摄像头”通常指这个） |
| `other` 或 `right` 或 `non_thumb` | **非大拇指侧**腕部相机（双腕预览的右侧那路） |
| `left_thumb` / `left_other` / `right_thumb` / `right_other` | 左右手套同时插着时无歧义地指定 |
| `/dev/videoN` | 直接指定任意 V4L2 采集节点（测试时也可用笔记本摄像头） |

> 注意：`left`/`right` 指双腕预览窗口的左/右（即大拇指侧/非大拇指侧），**不是**左手套/
> 右手套。如果左右两只手套的两组相机都插在电脑上，请用 `left_thumb` 等四选一或直接给
> `/dev/videoN`。每次产出的 `intrinsics.json` 与 `result.json` 都会记录所选相机的
> 路径、VID:PID、手套手别与腕部侧，便于追溯是哪一只相机。

先确认设备：

```bash
python3.10 Quest2eye/quest2eye.py list-cameras
```

---

## 3. 完整流程（五条命令）

以下以“标定右/左某一只 PXCap 的大拇指侧腕部相机、Quest 位姿源为 controller”为例；
按实际设备替换 `--camera` 与 `--pose-source/--pose-side`。

### 3.1 确认 Quest 位姿源通畅

```bash
python3.10 Quest2eye/quest2eye.py pose-check --duration 3
```

终端会按 2 Hz 打印 `head`、`controller.left/right`、`hand.left/right` 是否有效及位置。
这一步不依赖相机，用来确认 PC Service / APK / 手柄或手部追踪在工作。`controller.left`
等有效后，再决定 `capture` 用哪个 `--pose-source`（它必须与相机刚性固定，见 §0）。

### 3.2 标定相机内参（G1）

内参不随分辨率线性缩放，**必须和手眼采集同分辨率、同一只相机**重新标。

```bash
# 实时采集（默认 1280x720@30 MJPG、默认打开预览窗口、手动按键拍摄）：
#   预览窗口里按 空格 / Enter（或 s / c）拍一张；q / Esc 结束
#   终端里按 Enter 同样可以触发拍摄（窗口需先点击一下获得键盘焦点）
python3.10 Quest2eye/quest2eye.py intrinsics --camera thumb --max-views 20

# 可选 --auto 自动拍：棋盘格稳定且与上一张视图差异足够大时自动采集（适合无显示器）
python3.10 Quest2eye/quest2eye.py intrinsics --camera thumb --auto --max-views 20

# 无显示器时手动模式：加 --preview off，在终端按 Enter 拍摄
python3.10 Quest2eye/quest2eye.py intrinsics --camera thumb --preview off --max-views 20
```

> 预览窗口实时显示摄像头画面并叠加状态：`board: OK ...`（检测到棋盘格并画出角点）、
> `stable: YES/no`（角点稳定可拍，后面会显示当前帧间角点中位位移 `move=0.xx px`、阈值和
> 保持时长，方便判断为什么还是 no）。**手动内参采集会先冻结候选帧让你确认**：按
> `空格 / Enter` 选出候选帧后，画面提示 `SAVE this view?  Enter / y: SAVE  n: discard &
> retake  q / ESC: quit`，按 `Enter / y` 才写入 `images/000n.png`（窗口闪 `SAVED view #n`，
> 终端打印 `[CAPTURE] 内参视图 #n`），按 `n` 则放弃这张重新取景（确认阶段终端 Enter
> 也可保存；保存/放弃后有 0.35 s 冷却并清空多余触发，连续按 Enter 不会连带冻结下一帧）。
> 不想确认可加
> `--no-confirm` 直接保存；`--auto` 自动模式和无预览终端模式也直接保存。
> `capture`（手眼样本）默认打开预览窗口、按 `空格 / Enter` 拍照、`q / Esc` 退出，拍成功
> 闪 `SAVED sample #n`。只有显式 `--auto` 才是自动采集。

采集要求：棋盘格覆盖画面中心与四角、至少 3 个明显倾斜的视角、清晰不反光。
默认棋盘格为 **9×6 内角点、方格 0.02 m**（最省事的是标准 9×6 内角点板，10×7 格，
黑白分布 180° 不对称，角点顺序稳定）。如果是别的板，在**所有命令**里传同样的
`--cols --rows --square-m`；方格边长要量实物，单位米，它只影响手眼结果的平移量纲，
但直接影响结果正确性。检测器默认 `classic`，若经常检测不到可改用 `--detector sb`；
**同一数据集内不要混用检测器**（两者的角点编号方向相反）。

也可以不用实时采集，改为对已有图像做离线内参标定（目录里放 png/jpg 棋盘格图，或直接
指向一个 `capture` 会话目录，会自动采用其 `session.json` 里的棋盘格参数和 `images/`）：

```bash
python3.10 Quest2eye/quest2eye.py intrinsics --images /path/to/images --out output/intrinsics.json
```

产出（实时模式默认目录 `output/intrinsics_<时间>/`）：

```text
output/intrinsics_<时间>/
├── images/0000.png ...      # 采集的原始棋盘格图
├── views.json               # 每个视图的角点像素坐标与状态（中途退出也保存）
└── intrinsics.json          # K、dist、rms_px、每视图误差、相机身份、标定板参数
```

目标：`rms_px < 0.3~0.5 px`；若出现警告（>0.5 px 或视图太少），重新采更多更清晰的视图。
`--reject-outliers` 会在标定后自动剔除明显偏大的视图并重标。

### 3.3 采集手眼样本

```bash
# 手动采集（默认打开预览窗口）：摆好姿态保持稳定后，
# 在预览窗口按 空格 / Enter（窗口先点击一下获得焦点），或在本终端按 Enter；
# q / Esc / Ctrl+C 结束。预览叠加 board/quest/stable/move 状态，拍成功闪 SAVED sample #n
python3.10 Quest2eye/quest2eye.py capture \
  --intrinsics output/intrinsics_<时间>/intrinsics.json \
  --camera thumb --pose-source controller --pose-side auto --max-samples 15

# 可选自动采集（适合无显示器）：保持棋盘格在画面中，拿着“相机+Quest 被追踪物”整体移动
python3.10 Quest2eye/quest2eye.py capture \
  --intrinsics output/intrinsics_<时间>/intrinsics.json \
  --camera thumb --pose-source controller --pose-side auto \
  --auto --max-samples 15

# 无显示器时手动模式：加 --preview off，在终端按 Enter 拍摄
python3.10 Quest2eye/quest2eye.py capture \
  --intrinsics output/intrinsics_<时间>/intrinsics.json \
  --camera thumb --pose-source controller --pose-side auto \
  --preview off --max-samples 15
```

说明：

- `--camera auto`（默认）优先沿用内参标定时记录的相机路径；`--pose-side auto` 对
  `controller`/`hand` 跟随相机所属手套手别（左手套→left，右手套→right；无法识别时
  默认 right，并给出警告）。也可显式 `--pose-source hand --pose-side right` 等。
- **推荐姿态**：至少 10~15 个样本；绕相机画面里的水平轴、垂直轴、光轴分别倾斜
  20°~40°（绕至少两个不平行轴），同时改变前后/左右/上下位置（±5~15 cm）；棋盘格保持
  完整清晰入画，避免运动模糊和反光。
- **自动模式判据**：棋盘格检测成功、PnP 重投影 RMS ≤ `--max-reproj-px`（默认 2.0 px）、
  Quest 位姿在相机帧时刻 ±`--max-pose-age-ms`（默认 100 ms）内有效、角点连续
  `--settle-s`（默认 0.3 s、中位位移 ≤ `--stable-px` 默认 1.5 px）稳定；并且相机相对棋盘格的旋转 ≥ `--min-rotation-deg`
  （默认 5°）或平移 ≥ `--min-translation-mm`（默认 20 mm）。不满足移动量时不会重复拍
  近似相同的姿态，保证 AX=XB 的可观性。
- 采集时每个样本会同时保存：原始 PNG、棋盘格角点像素坐标、PnP 位姿与重投影 RMS、
  Quest 原始位姿（xyzw，直接按 SDK 数值使用）及其位姿矩阵、时间戳与 `skew_ms`。
  `samples.json` 每采集一个样本就原子重写，中途 Ctrl+C 也不丢已采样本。
- 输出目录默认 `output/capture_<时间>/`，结构：

```text
output/capture_<时间>/
├── session.json    # 相机身份、内参快照、棋盘格参数、位姿源、会话状态
├── samples.json    # 全部样本（角点 + Quest 原始位姿 + 时间信息）
└── images/0000.png ...
```

> 采集期间若换了分辨率、换了相机、换了棋盘格/检测器，要整套重来；`capture` 固定以
> 内参文件的 `width×height` 打开相机，实际分辨率不一致会直接报错。

### 3.4 离线求解（可反复跑，不用重拍）

```bash
python3.10 Quest2eye/quest2eye.py solve --session output/capture_<时间>
# 可选：剔除明显离群样本后重新求解
python3.10 Quest2eye/quest2eye.py solve --session output/capture_<时间> --reject-outliers
```

终端打印 `T_quest_to_cam`、RMS 残差、留一法稳定性、G4 判据与警告；结果写入
`<session>/result.json`（也可 `--out FILE` 指定）。求解步骤包括：用会话内参重做 PnP，
保留 IPPE 的平面双解候选并在求解中挑选与固定棋盘格最一致的候选；5 种 OpenCV 手眼方法
各自给初值，选一致性代价最小者做 LM 精化；可选按 `--max-residual-deg 2.0` /
`--max-residual-mm 10.0` 迭代剔除离群样本；最后给出每个样本残差、运动覆盖度
（旋转量、旋转轴多样性）和留一法稳定性（`--no-jackknife` 可跳过）。

**结果怎么看**（`result.json` 的 `quality`）：

| 字段 | 含义 | 建议 |
|---|---|---|
| `rms_rotation_deg` / `rms_translation_mm` | 各样本隐含的固定棋盘格位姿 `Q_i X C_i` 相对均值的 RMS 旋转/平移残差 | `< 1°` / `< 5 mm`（`rms_within_5mm_1deg` 即此判据，对应 DOC/待验证清单 G4 的 5 mm / 1° 量级） |
| `max_rotation_deg` / `max_translation_mm` | 最大单样本残差 | 若某一两个样本明显大，可 `--reject-outliers` 或重拍 |
| `per_sample` | 每个样本的旋转/平移残差、PnP 重投影 RMS、Quest 时间差 `quest_skew_ms`、是否用了备选 PnP 解 | 看离群点与 `skew_ms` |
| `motion_coverage.max_pair_rotation_deg` | 样本间最大相对旋转角 | 建议 ≥ 15~30° |
| `motion_coverage.axis_sv_ratio_2` / `single_rotation_axis` | 旋转轴多样性（SVD 比值）；接近 0 / true 表示几乎只绕一个轴转 | 需要绕至少两个不平行轴 |
| `leave_one_out` | 去掉每个样本重解后与全量解的差（最大旋转/平移） | 建议 < 1° / 5 mm；偏大说明数据不稳定或运动多样性不足 |
| `warnings` | 自动汇总的警示（样本少、旋转不足、残差大、内参 RMS 大等） | 出现就按提示补采/重标 |

样本一致性残差大时，优先检查：相机与 Quest 被追踪物是否真的刚性固定（最常见）、
棋盘格是否被碰动、样本是否有运动模糊、是否用了错误的棋盘格边长/检测器/相机、
内参与采集分辨率是否一致。

### 3.5 三维图验证（肉眼检查结果矩阵）

求解后可以把 Quest 被追踪物坐标系、相机坐标系和棋盘格一起画到同一张三维图（坐标就是
Quest SDK 位姿数值直接构成的 tracking 坐标系，未翻转轴；单位米）：

```bash
# 有显示器：弹出可旋转的三维窗口
python3.10 Quest2eye/quest2eye.py verify --session output/capture_<时间>

# 无显示器 / 想保存图片：默认存到 <session>/verify.png
python3.10 Quest2eye/quest2eye.py verify --session output/capture_<时间> --no-show --save output/verify.png

# 生成可交互的独立 HTML 三维页面（纯本地，无外网依赖，浏览器直接打开；不写 PATH 默认 <session>/verify.html）
python3.10 Quest2eye/quest2eye.py verify --session output/capture_<时间> --no-show --html
python3.10 Quest2eye/quest2eye.py verify --session output/capture_<时间> --html output/verify.html
```

HTML 页面支持鼠标拖动旋转、滚轮缩放、Shift/右键拖动平移、双击重置视角；右侧面板显示
RMS 统计、`T_quest_to_cam` / 逆矩阵、样本残差表，可切换查看某个样本（或全部样本）的
Quest 位姿/相机坐标轴、相机视线、各样本棋盘格轮廓；还可导出截图 PNG。

图中画了什么：

- 原点 `(0,0,0)` 的粗坐标轴：Quest tracking-origin；
- 虚线坐标轴（X 红 / Y 绿 / Z 蓝）：某个样本的 Quest 被追踪物位姿坐标系 `Q_i`；
- 实线坐标轴：由结果矩阵算出的相机坐标系 `Q_i · T_cam_to_quest`；
- 棋盘格轮廓：每个样本用相机 PnP 位姿把棋盘格变换到 tracking-origin，
  `Q_i · T_cam_to_quest · C_i`。**矩阵正确时，所有样本的棋盘格轮廓应完全重合**
  （黑色粗线是各样本的均值，灰色细线是逐样本轮廓）；
- 橙色虚线：选中样本从相机原点到棋盘格四角的视线。矩阵正确时相机 `+Z`（蓝色轴）
  和视线应指向棋盘格，且相机坐标系应位于 Quest 被追踪物坐标系附近（相对位置固定）。

终端同时打印棋盘格位姿散布 RMS/最大旋转与平移、棋盘格角点位置散布、T 的平移量；
散布超过 1° / 5 mm 或角点不重合时会给出警告（说明矩阵大致不对，或相机/Quest 被追踪物/
棋盘格没固定住）。`--frame-sample N` 指定画哪个样本编号的坐标轴；`--all-frames` 把所有
样本的坐标轴都画出来（样本多时会比较密）。

**独立验证**（推荐）：用同一套标定固定好棋盘格，再采一个新的会话（新姿态），然后让
`verify` 用旧结果矩阵检查新会话：

```bash
python3.10 Quest2eye/quest2eye.py capture --intrinsics output/intrinsics_<时间>/intrinsics.json \
  --camera thumb --pose-source controller --auto --max-samples 8
python3.10 Quest2eye/quest2eye.py verify \
  --session output/capture_<新会话> --result output/capture_<旧会话>/result.json
```

新会话的棋盘格轮廓仍重合、相机视线仍指向棋盘格，就说明矩阵能推广到没参与标定的姿态。

---

## 4. 坐标约定与怎么在代码里用结果

### 4.1 约定（`result.json` 里 `conventions` 也完整记录）

1. **Quest 位姿约定（以真机实测校核为准）**：SDK 给出的 `x, y, z, qx, qy, qz, qw`
   （米，四元数 `xyzw`）**直接**作为一个右手刚体变换使用，不做任何轴翻转：

   ```text
   p = (x, y, z)
   R = R(qx, qy, qz, qw)        # 标准四元数→旋转矩阵公式
   T_quest = [[R, p], [0, 0, 0, 1]]
   ```

   说明：仓库文档以往把该位姿描述为 Unity 左手系，早期版本据此做了“翻转 Y”的
   变换（`p_rh=(x,-y,z)`、`q_rh=(-qx,qy,-qz,qw)`）。但用真实 PXCap 相机 + Quest
   手柄数据做手眼标定时发现：翻转 Y 会让旋转一致（旋转残差 0.5°）而**平移严重
   不一致**（残差约 136 mm、解出的安装平移 0.7 m 不合理）；而直接使用原始
   `(p, q)` 数值时手眼一致性残差降到 **0.5° / 3.4 mm**，解出的相机-手柄安装
   平移约 11.8 cm（合理值）。因此本工具以实测为准：**直接使用 SDK 原始位姿，不翻
   转 Y**。
2. **相机坐标系**：OpenCV 约定，`+X` 右、`+Y` 下、`+Z` 前，右手系，单位米。
3. **矩阵方向**：`T_A_B` 把 B 系坐标变到 A 系：`p_A = R · p_B + t`。

### 4.2 `result.json` 矩阵字段

| 字段 | 方向 / 用法 |
|---|---|
| `T_quest_to_cam`（**主产出**） | 4×4，`p_cam = T · p_quest_pose_frame`。Quest 被追踪物（controller/hand/headset）的 SDK 位姿坐标系 → 相机坐标系；是固定安装矩阵 |
| `T_cam_to_quest` | `T_quest_to_cam` 的逆：`p_quest_pose_frame = T · p_cam`（即 OpenCV `calibrateHandEye` 的 cam2gripper 结果） |
| `R` / `t_m` / `quaternion_xyzw` | `T_quest_to_cam` 的旋转（3×3）、平移（米）、四元数（xyzw） |
| `T_quest_sdk_to_cam` | 兼容别名，等于 `T_quest_to_cam`（SDK 位姿数值已经直接使用，无额外变换） |
| `T_cam_to_quest_sdk` | 兼容别名，等于 `T_cam_to_quest` |
| `quality` / `solver` / `inputs` | 质量指标、各方法与精化信息、输入文件 sha256 |

### 4.3 代码示例（配合 `data.h5` 使用）

以下函数与 `q2e.geometry.quest_pose7_to_matrix`、`pose7_to_matrix` 等价，可直接
复制到下游脚本（不依赖本目录包）：

```python
import json
import numpy as np

def quat_xyzw_to_rot(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
        [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)],
    ])

def pose7_to_matrix(pose7):
    m = np.eye(4)
    m[:3, :3] = quat_xyzw_to_rot(pose7[3:7])
    m[:3, 3] = pose7[:3]
    return m

res = json.load(open("output/capture_xxx/result.json"))
T = np.array(res["T_quest_to_cam"])       # Quest 被追踪物(sdk pose frame) -> 相机
T_c2q = np.array(res["T_cam_to_quest"])   # 相机 -> Quest 被追踪物(sdk pose frame)

# 例 1：某帧的 Quest 原始位姿 pose7（data.h5 的 quest/pose_6d 或
#       quest/controller_<side>/pose_xyzw，顺序 x,y,z,qx,qy,qz,qw）
#       直接构成位姿矩阵（不翻转轴）
Q = pose7_to_matrix(pose7)                # T_tracking_origin_pose_frame

# 例 2：该帧相机在 Quest tracking-origin 里的位姿（相机 -> tracking-origin 的变换）
T_origin_cam = Q @ T_c2q

# 例 3：把相机坐标下的点变到 Quest tracking-origin
p_origin = T_origin_cam @ np.append(p_cam, 1.0)

# 例 4：把被追踪物局部坐标系下的点（SDK pose 数值的坐标系）变到相机坐标
p_cam = T @ np.append(p_body, 1.0)

# 例 5：把相机坐标点变回被追踪物局部坐标系
p_body = T_c2q @ np.append(p_cam, 1.0)
```

> 注意例 2 里的 `Q` 用的是**被追踪物**的 Pose，而 `T_cam_to_quest` 是该被追踪物与
> 相机之间的固定变换；因此每帧 `Q @ T_cam_to_quest` 给出该帧相机在 tracking-origin
> 里的位姿。`T_quest_to_cam` 本身不随样本/时间变化，它就是安装外参。

---

## 5. 结果 JSON 结构（摘要）

```jsonc
{
  "tool": "quest2eye", "version": "1.0.0", "kind": "quest_to_camera_hand_eye",
  "session_dir": "...", "samples_total": 15, "samples_used": 15,
  "used_sample_indices": [0, 1, ...], "skipped_samples": [], "dropped_outliers": [],
  "pose_source": {"requested": "controller", "side_requested": "auto",
                  "resolved": "controller.right", "canonical": "controller.right", "rate_hz": 120.0},
  "camera": {"profile": {"path": "/dev/video2", "vendor_id": "0c45", "product_id": "000c",
                         "glove_side": "right", "wrist_side": "thumb", ...},
             "capture": {"width": 1280, "height": 720, "fps": 30.0, "fourcc": "MJPG", ...}},
  "board": {"cols": 9, "rows": 6, "square_m": 0.02, "detector": "classic"},
  "intrinsics": {"K": [[...]], "dist": [...], "width": 1280, "height": 720,
                 "rms_px": 0.21, "source": "...", "sha256": "..."},
  "conventions": { ...中英文约定说明... },
  "T_quest_to_cam": [[...4x4...]],      "T_cam_to_quest": [[...4x4...]],
  "T_quest_sdk_to_cam": [[...4x4...]],  "T_cam_to_quest_sdk": [[...4x4...]],
  "R": [[...]], "t_m": [...], "quaternion_xyzw": [...],
  "quality": {
    "rms_rotation_deg": 0.14, "rms_translation_mm": 0.62,
    "max_rotation_deg": 0.31, "max_translation_mm": 1.2,
    "rms_within_5mm_1deg": true,
    "per_sample": [{"sample_index": 0, "image": "images/0000.png",
                    "rotation_deg": 0.12, "translation_mm": 0.6,
                    "reproj_rms_px": 0.25, "pnp_candidates": 2, "pnp_choice": 0,
                    "quest_skew_ms": -1.2}, ...],
    "reference_board_pose_in_quest_rh": [[...]],
    "motion_coverage": {"max_pair_rotation_deg": 48.2, "median_pair_rotation_deg": 21.0,
                        "axis_sv_ratio_2": 0.71, "axis_sv_ratio_3": 0.43,
                        "single_rotation_axis": false},
    "leave_one_out": {"per_sample": [...], "max_rotation_deg": 0.03, "max_translation_mm": 0.4},
    "warnings": []
  },
  "solver": {"initial_method": "PARK", "refinement": {...}, "translation_scale_m": 0.1,
             "methods": {"PARK": {"ok": true, "T_quest_to_cam": [[...]], "rms_rotation_deg": ...}, ...}},
  "inputs": {"session_sha256": "...", "samples_sha256": "..."}
}
```

---

## 6. 参数速查

### 公共棋盘格参数（`intrinsics`、`capture`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `--cols` | 9（或沿用记录） | 每行内角点数（`patternSize.width`） |
| `--rows` | 6（或沿用记录） | 每列内角点数（`patternSize.height`） |
| `--square-m` | 0.020（或沿用记录） | 方格边长（米），要量实物 |
| `--detector` | `classic`（或沿用记录） | `classic`：`findChessboardCorners` + 亚像素；`sb`：`findChessboardCornersSB`；同一数据集不能混用 |

> 内角点行列奇偶不同的板（如 9×6、行+列为奇数）黑白分布 180° 不对称，角点顺序稳定；
> 两维同奇偶（如 8×6、7×5）时角点顺序可能随视角翻转，工具会给出警告，建议换板或保持
> 棋盘格朝向一致。

### `intrinsics`

`--camera`（默认 `auto`）、`--images DIR`（离线）、`--out-dir DIR`、`--out FILE`（离线）、
`--width 1280 --height 720 --fps 30 --pixel-format MJPG`、`--auto`、`--max-views 20`、
`--settle-s 0.3`、`--stable-px 1.5`、`--min-move-px 25`、`--min-interval-s 0.4`、
`--duration 0`、`--reject-outliers`、`--overwrite`、`--no-confirm`（手动预览模式按拍摄键
直接保存，跳过 Enter/y 确认）、`--preview on|auto|off`（默认 `on`：打开预览，无显示环境
自动降级；无预览时终端 Enter 或 `--auto`）。

### `capture`

`--intrinsics FILE`（必填）、`--camera auto`、`--out-dir DIR`、
`--pose-source controller|hand|head`（默认 controller）、`--pose-side auto|left|right`、
`--quest-rate 120`、`--quest-timeout 30`（0=不限时；等待期间预览窗口会先打开）、`--max-pose-age-ms 100`、
`--fps 30 --pixel-format MJPG`、`--auto`、`--max-samples 20`、`--settle-s 0.3`、
`--stable-px 1.5`、`--min-rotation-deg 5`、`--min-translation-mm 20`、
`--min-interval-s 0.2`、`--max-reproj-px 2.0`、`--duration 0`、`--overwrite`、
`--preview on|auto|off`（默认 `on`：打开预览，无显示环境自动降级；窗口 `空格/Enter` 拍摄、
`q/Esc` 退出；无预览时终端 Enter 或 `--auto`）。

### `solve`

`--session DIR`（必填）、`--out FILE`（默认 `<session>/result.json`）、
`--intrinsics FILE`（覆盖会话内参快照；分辨率必须一致）、`--max-reproj-px 2.0`、
`--reject-outliers`、`--max-residual-deg 2.0`、`--max-residual-mm 10.0`、
`--translation-scale-m 0.1`、`--no-jackknife`。

### `verify`

`--session DIR`（必填）、`--result FILE`（默认 `<session>/result.json`；可指向旧会话的
结果做独立验证）、`--save PATH`（无界面时默认 `<session>/verify.png`）、
`--html [PATH]`（生成独立交互式 HTML，不写 PATH 默认 `<session>/verify.html`）、
`--no-show`、`--frame-sample N`（默认第一个参与样本）、`--all-frames`、`--max-reproj-px 2.0`。

### 其它

- `list-cameras`：仅枚举，不打开相机。
- `pose-check --duration 3 --rate 2`：打印各 Quest 位姿源实时状态。
- `selftest`：离线自检（等价于 `python3.10 Quest2eye/selftest.py`）。

---

## 7. 常见问题

| 现象 | 处理 |
|---|---|
| `未发现 PXCap3 腕部相机` | 检查 USB 连接；`list-cameras` 应看到 VID `0c45` 且 PID 为 `c000/cc00/000c/00cc`；确认相机没有被 PXCap Studio 或其他预览占用。确实要用其他 UVC 相机测试时显式 `--camera /dev/videoN` |
| `发现多路 PXCap3 腕部相机，无法自动选择` | 用 `--camera thumb` / `other`（单只手套），或 `left_thumb` / `left_other` / `right_thumb` / `right_other`，或直接 `/dev/videoN` |
| 相机打不开 / 首帧超时 | 关掉占用程序；确认 `v4l2` 节点存在、当前用户在 `video` 组；降低 `--width/--height/--fps` 或确认支持 MJPG |
| 棋盘格检测不到 | 完整入画、避免反光和运动模糊、清灰；换 `--detector sb`；确认 `--cols/--rows` 是**内角点**数量而不是方格数 |
| 内参 RMS > 0.5 px | 采更多视图（10~20）、覆盖四角和中心、增加倾斜视角；可加 `--reject-outliers` |
| `xrobotoolkit_sdk.init() 失败` 或 `没有有效位姿` | 启动 PC Service（`--start-pc-service` 同款或手动 `bash /opt/apps/roboticsservice/runService.sh`）；头显 APK 开 Tracking/Send；先把头显唤醒/手柄唤醒；用 `pose-check` 逐个来源确认，必要时显式 `--pose-source head` 或 `--pose-source hand --pose-side left/right` |
| `相机实际分辨率 ... 与内参标定分辨率不一致` | 采集分辨率由内参文件决定；按该分辨率重标内参，或重新用相同 `--width/--height` 标定 |
| `capture` 等 Quest 位姿超时 / 之前 pose-check 正常过 | Quest 在**头显未佩戴时会自动休眠**并停止追踪（即使插着 USB）。运行 `capture` 后先打开预览窗口，在 `--quest-timeout`（默认 30 s，可加大或设 0）内戴上头显、保持唤醒，确认 APK 在前台且 Tracking/Send 已开启；`--auto` 模式下戴着头显移动即可自动采集，不需要看电脑屏幕按键 |
| 求解残差大 / 样本被跳过很多 | 最常见是相机与 Quest 被追踪物没有刚性固定，或棋盘格动了；其次运动模糊、倾斜/视角过少；看 `quality.per_sample` 与 `skipped_samples`，用 `--reject-outliers` 剔除坏样本后重解 |
| 手眼旋转不可观 / 旋转轴平行警告 | 补充绕至少两个不平行轴的旋转样本（俯仰、翻滚、偏航），不要只平移或只绕一个轴转 |
| 无显示器/远程终端 | 默认会降级为无预览；手动模式在 TTY 按 Enter 触发，或 `--preview off --auto` 自动采集 |
| 预览窗口打开了但按空格没反应 | 先用鼠标点一下预览窗口让它获得键盘焦点；或直接在终端按 Enter |
| `stable` 一直显示 `no` | 看后面显示的 `move=...px`：把棋盘格和相机都放稳（相机别拿在手里晃动，棋盘格固定好），画面里 `move` 应降到阈值以下并保持 `--settle-s` 秒；也可临时放宽 `--stable-px 3 --settle-s 0.2`。现在稳定判据用角点帧间**中位**位移，个别角点抖动不会卡住 |
| 结果能不能直接套到 `data.h5` 的 `quest/pose_6d` | 能，但采集时的 `--pose-source/--pose-side`（对应 `collect_cap.py` 的 `pose_source/pose_side` 与 `pose_6d` 列）必须与标定时用的是同一个位姿源；坐标换算见 §4.3 |

---

## 8. 实现与自检

- 关键约定和公式在 `q2e/geometry.py` 顶部 docstring 与 `q2e/solve.py` 的 `CONVENTIONS`。
- **SDK 位姿约定（真机实测校正）**：`quest_pose7_to_matrix` 把 SDK 的
  `(x,y,z,qx,qy,qz,qw)` 直接组成 `T = [[R(q), [x,y,z]],[0,1]]`，**不翻转任何轴**。
  早期版本假设 Unity 左手系、翻转 Y（`S4 · T_sdk · S4`），真机数据上会出现“旋转
  对、平移错”（残差 136 mm）；改为直接使用原始位姿后残差 0.5° / 3.4 mm。`result.json`
  中的 `T_quest_sdk_to_cam` / `T_cam_to_quest_sdk` 只是主矩阵的兼容别名。
- **PnP 歧义**：平面标定板用 IPPE 会给出 2 个位姿候选；`solve.py` 在求解迭代中按
  “隐含固定棋盘格 `Q_i X C_i` 是否一致”选择每个样本的候选，避免个别近正面视图跳到
  镜像解。`per_sample.pnp_choice` 记录所选候选序号。
- **求解器**：OpenCV 5 种 `calibrateHandEye`（PARK/TSAI/HORAUD/ANDREFF/DANIILIDIS）
  → 选一致性代价最低者 → 自实现 Levenberg–Marquardt 最小化 `Q_i X C_i` 离散度
  （旋转用弧度，平移按 `--translation-scale-m` 缩放）→ 可选离群剔除 → 质量指标。
- **自检 9 项**（不接硬件）：四元数/变换互转；SDK 位姿直接约定（不翻轴、四元数符号
  无关）；合成 AX=XB + 精化；棋盘格检测与 9×6 角点顺序稳定性；合成 PnP 与
  内参标定；**全链路合成会话**（按 SDK 原始位姿约定生成 Quest 位姿 + 真实透视投影棋盘
  格 + 加噪 + PnP + `solve_session`，验证恢复出的 `T_quest_to_cam` 与物理真值一致，
  并验证离群样本剔除）；三维验证场景重建（棋盘格重叠、PNG/HTML 输出、旧结果检查新会话）；
  相机选择器；位姿源解析。

```bash
cd Paxini-Cap/Cap_Quest
python3.10 -m py_compile Quest2eye/quest2eye.py Quest2eye/selftest.py Quest2eye/q2e/*.py
python3.10 Quest2eye/selftest.py
```
