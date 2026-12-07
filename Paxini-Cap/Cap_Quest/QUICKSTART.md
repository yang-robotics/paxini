# PXCap III + Quest 3 + 双路相机快速数采

最短路径。安装细节、HDF5 字段、回放与故障排查见 [`README.md`](README.md)。

## 0. 一次性安装

```bash
cd Paxini-Cap/sdk
sudo dpkg -i pxhandsdk_*.deb
sudo /usr/share/pxhandsdk/scripts/setup-serial-access.sh   # 装完重新登录才进 dialout
sudo dpkg -i XRoboToolkit_PC_Service_*.deb
ls xrobotoolkit/XRoboToolkit-Quest-*.apk                   # 没有就从 Release 下载
```

```bash
cd /path/to/paxini
/usr/bin/python3.10 -m venv --system-site-packages Paxini-Cap/.venv
source Paxini-Cap/.venv/bin/activate
pip install --ignore-installed -r Paxini-Cap/requirements.txt
python3.10 -c "import pxhandsdk; print(hasattr(pxhandsdk, 'PxCap3'))"   # 必须是 True
```

ffmpeg 必须 5.0+（要 `-fps_mode`）：

```bash
ffmpeg -hide_banner -version | head -1
ffmpeg -hide_banner -h full | grep -c fps_mode          # 非 0
```

缺依赖、`PxCap3` 不是 True、或要装静态 ffmpeg，按 [`../sdk/README.md`](../sdk/README.md)
和 [`../README.md`](../README.md) §1.0/§1.1 处理。

## 1. 每个终端

```bash
cd Paxini-Cap/Cap_Quest
source ../.venv/bin/activate
python3.10 capture/collect_cap.py --list-devices
```

要看到：串口末尾是 `PXCap`、两路 V4L2 节点、ffmpeg 5.0+。缺哪样先看
[`README.md`](README.md) §1。

## 2. 首次连接 Quest 3S（只做一次）

1. 手机 Meta Horizon → 设备 → 头显设置 → 开发者模式；头显里再开 **Wireless debugging**。
2. USB-C 数据线连 PC，在头显里允许 USB 调试（可勾“始终允许”）。
3. `adb devices -l` 状态必须是 `device`。
4. `adb install -r ../sdk/xrobotoolkit/XRoboToolkit-Quest-*.apk`
5. 启动：`adb shell monkey -p com.xrobotoolkit.client.quest -c android.intent.category.LAUNCHER 1`
6. APK 里开 **Tracking** 和 **Send**；头显与 PC 同一 Wi-Fi。

不插 USB 线：头显先开 Wireless debugging，然后加 `--quest-wireless --start-pc-service`；
单独配对用 `python3.10 capture/quest3.py --pair`。更细的步骤见 [`README.md`](README.md) §1.1。

多台 Quest（3 / 3S）轮流用即可：IP 按设备序列号分存，换机自动用对的；同时插多台用
`--serial <序列号>` 指定。

## 3. 采集

```bash
sudo timedatectl set-ntp false          # 采集期间不要被校时 step 打断时间轴

python3.10 capture/collect_cap.py --start-pc-service
```

终端打印「准备完毕」后按**空格或手柄开始键**开始第 1 段：程序先起相机、等每路首帧
（1–2.5 s），然后才创建 `data.h5` 开始写行；按键到首帧之间不写数据，段首没有丢帧。

- 手柄控制默认用**未作位姿源**的那只手柄：`X`（左）/`A`（右）开始结束，`Y`/`B`
  作废，`left_menu`/`right_menu` 中止；`--control-side` 可改。键盘仍作后备。
- 再按**开始键**结束本段，回到待机；换物体/摆姿势后可再开始下一段。
  `--duration 60` 是**每段**最长 60 秒，到点自动结束本段，不是整场。
- 段内连按**两次作废键**（`d` 或手柄 `Y`/`B`）作废本段并删除该段目录。
- 结束整场按一次 **menu 或 `Ctrl+C`**：录制中会先正常收尾当前段，待机中直接退出；
  30 秒不退再按一次强制结束。
- 非 TTY（nohup/管道）：有 Quest 就用手柄控制；`--no-quest` 时用 `--no-wait` 自动开始且**只采一段**。
- 不戴头显加 `--no-quest`；只录一路加 `--camera-mode cam0`；边采边看加 `--view`。
- 三路都配置后，任何一路断流都会中止整场，原因见 `manifest.runtime.abort_reason`。

每段是一个独立的 `data_*` 目录；同一场会话的多段用 `manifest.session.run_id` 和
`segment_index` 关联，下游 Align 仍逐目录处理。

采完开回 NTP：`sudo timedatectl set-ntp true`。

## 4. 检查

```bash
python3.10 - <<'PY'
import json
from pathlib import Path
m = sorted(Path("../Recordings").glob("data_*/manifest.json"),
           key=lambda p: p.stat().st_mtime)[-1]
d = json.loads(m.read_text(encoding="utf-8"))
print(m.parent, "手套", d["rows"], "Quest", d["quest_rows"],
      "有效", d["quest"].get("valid_rows"))
print("错误", d["error"], "行数不一致", d["verify"]["row_mismatch"])
for name, cam in d["cameras"]["per_camera"].items():
    print(name, cam.get("frames"), cam.get("actual_fps"), cam.get("error"))
PY
```

手套行数非零；采了 Quest 时 `quest_rows`/`valid_rows` 非零；两路相机有帧；
`row_mismatch` 为空。启动失败时诊断在输出目录父级的
`_startup_failures/<时间戳>_<原因>/startup_failure.json`（默认 `Recordings/`），
先看 `error`、`command_text`、`log_tail`。

format 5 host 列、相机 `duplicate_timestamps`、Align 去重和退出码等细节见
[`README.md`](README.md) §4.2。

## 5. 回放（可选）

```bash
python3.10 viewer/visualize.py ../Recordings --html --open
```

- 给**单个采集目录**（含 `data.h5`）只渲染那一份；给 **`../Recordings`** 则给所有
  `data_*` 各生成一份 `viewer.html`，`--open` 只打开最近一次采集的那份。
- 去掉 `--open` 只生成不打开；不带 `--html` 仍是窗口模式（批量时只开最近一次）。

面板说明见 [`README.md`](README.md) §4.3；`xdg-open` 打不开就直接用浏览器打开该文件。

## 6. 常见问题

| 现象 | 处理 |
|---|---|
| 找不到串口 | 检查 USB 线、供电、`dialout` 组（改完重新登录） |
| `PxCap3` 不是 True | 不是 `python3.10`，或 venv 漏了 `--system-site-packages` |
| 相机 `fps_mode` 不认识 | ffmpeg < 5.0，装 5.0+ 或加 `--ffmpeg` |
| Quest 起不来 | 查 PC Service、USB 调试授权、局域网、Tracking/Send；不戴就 `--no-quest` |
| Quest `no permissions` | 缺 `2833` 的 udev 规则：建 `51-android-quest.rules`（`MODE="0666"`）→ `udevadm control --reload-rules && udevadm trigger` → 重插 → `adb kill-server && adb start-server`，见 README §1.1 |
| Quest `unauthorized` | 戴上头显点“允许 USB 调试”（勾始终允许）；没弹框就先“撤销 USB 调试授权”再重插。别用 `sudo adb`（root 钥匙不同） |

更多见 [`README.md`](README.md) §7。
