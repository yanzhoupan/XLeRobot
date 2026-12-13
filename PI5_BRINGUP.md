# 树莓派 5 接入 XLeRobot —— 完整搭建手册

> 目标：把一块**全新未开封**的树莓派 5（4GB）变成 XLeRobot 的主机，
> 让你拔掉 Mac 的 USB 线之后，机器人仍然能通过浏览器远程操作。
>
> 适用硬件：树莓派 5 / 4GB、官方散热器、Anker C300、Waveshare Bus Servo Adapter ×2、
> Feetech STS3215 ×21（板 A：左臂 1–6 + 头 7–8；板 B：右臂 1–6 + 底盘 7–9）、
> 三路 USB 相机（头部 C920 + 左右腕部）。
>
> 预计总耗时：**2–3 小时**，其中约 40 分钟是在等 `pip` 安装 PyTorch。

---

## 📍 进度记录

> **每完成一步就打勾。下次继续时，从第一个 ⬜ 开始。**
> 这张表是本手册唯一需要反复更新的地方。

| # | 步骤 | 状态 | 日期 | 备注 |
|---|---|---|---|---|
| 0 | 硬件到位（Pi 5 4GB + 主动散热器） | ✅ | 2026-12-11 | |
| 1 | 烧录 SD 卡（Pi OS Lite 64-bit） | ✅ | 2026-12-11 | Imager v2.0.12，Debian 13 (trixie) |
| 2 | Imager 自定义（hostname/用户/WiFi/SSH） | ✅ | 2026-12-11 | 实际值见下方 |
| 3 | SD 卡插入树莓派 | ✅ | 2026-12-11 | |
| 4 | **首次开机** | ✅ | 2026-12-11 | ⚠️ 外壳挡住卡槽，拆壳后才插进去 |
| 5 | SSH 登录成功 | ✅ | 2026-12-11 | `andrew@10.0.0.218` |
| 6 | **电源体检** | ✅ | 2026-12-11 | 空载 `0x0` / 5.07V / 32°C —— **接相机后需复测** |
| 7 | 系统更新 + 基础包 | ✅ | 2026-12-11 | |
| 8 | 加入 dialout/video 组并重新登录 | ✅ | 2026-12-11 | `groups` 已含 dialout video plugdev render |
| 9 | udev 固定串口名 | ✅ | 2026-12-11 | 序列号方案，交换插口后名字不变（已验证）|
| 10 | Miniforge + Python 3.12 | ✅ | 2026-12-11 | Python 3.12.16，与 Mac 完全一致 |
| 11 | 搬 3 个目录的代码 | ✅ | 2026-12-11 | 四个验证文件都在 |
| 12 | 装 lerobot + 插件 + `.pydeps` | ✅ | 2026-12-12 | torch **2.15.0+cpu**（无 CUDA）、lerobot 0.7.1、plugin 0.1.0 |
| 13 | 标定数据就位 **+ 12V 总线验证** | ✅ | 2026-12-12 | 21 台在线；**ID 9 在 B 板（A/B 没接反）**；零偏与 JSON 一致（仅左臂 5/6 号差 8–9 计数）|
| 14 | 相机索引确认（MJPEG） | ✅ | 2026-12-12 | 三路 live；腕部相机按 **by-path** 绑定，左右实测对调过一次 |
| 15 | 首次真机运行（Mac 浏览器） | ✅ | 2026-12-12 | 14 关节读数正常；底盘五向已验证；左右臂映射正确 |
| 15b | **初始姿态（home）固化到机器人端** | ✅ | 2026-12-12 | 新增 `home` 指令 + 页面按钮，14 关节到位 |
| 16 | **拔掉 Mac 验收**（watchdog 生效） | ✅ | 2026-12-12 | 命令中断 **0.20 s** 后底盘自动停止（阈值 0.45 s）|
| 17 | systemd 上电自启 | ✅ | 2026-12-12 | `enabled + active`；ExecStartPre 等到两个串口符号链接 |
| 18 | 断电重启终极验收 | ✅ | 2026-12-12 | 冷启动后无人干预：自动连串口、自动连相机、14 关节在线 |

### 实际填写的配置

> 和下面不同就改掉这一行。以后排查问题（比如"到底连的哪个网"）会用到。

| 项目 | 值 |
|---|---|
| hostname | `xlerobot` |
| 主机的局域网地址 | `10.0.0.218`（DHCP，可能会变；网段 `10.0.0.0/24`，网关 `10.0.0.1`） |
| 用户名 | `andrew` |
| WiFi SSID | （待填实际值） |
| WiFi Country | （CN / US，待填） |
| SSH | 已开启，密码认证 |
| Raspberry Pi Connect | 未启用 |
| 系统 | Debian 13 (trixie)，64-bit Lite，kernel 6.18 |
| 机型 | Raspberry Pi 5 Model B Rev 1.1，4GB |
| 系统 Python | 3.13.5（不用它，只作对照） |
| 存储 | 64GB microSD，根分区 57G |
| 空载电源 | `throttled=0x0`，`EXT5V_V` 5.07V（2026-12-11 实测） |

### 下一步

👉 **第 2 章**：上电（只接电源 + 网线，**不接相机、不接舵机板、不接 12V**），
等 60–90 秒，然后 `ssh andrew@xlerobot.local`，接着跑第 2.3 节的电源体检。

---

## 目录

- [0. 动手之前：准备清单和三个前提](#0-动手之前准备清单和三个前提)
- [1. 烧录系统（在 Mac 上）](#1-烧录系统在-mac-上)
- [2. 首次开机 + 电源体检](#2-首次开机--电源体检)
- [3. 系统基础配置](#3-系统基础配置)
- [4. 固定串口名（udev）](#4-固定串口名udev)
- [5. Python 3.12（关键，不能跳）](#5-python-312关键不能跳)
- [6. 把代码搬到树莓派](#6-把代码搬到树莓派)
- [7. 安装依赖](#7-安装依赖)
- [8. 迁移标定数据](#8-迁移标定数据)
- [9. 相机配置](#9-相机配置)
- [10. 首次真机运行](#10-首次真机运行)
- [11. 上电自启（systemd）](#11-上电自启systemd)
- [12. Mac 这边的日常使用](#12-mac-这边的日常使用)
- [附录 A：故障排查表](#附录-a故障排查表)
- [附录 B：Mac 与树莓派差异对照](#附录-bmac-与树莓派差异对照)
- [附录 C：命令速查](#附录-c命令速查)

---

## 0. 动手之前：准备清单和三个前提

### 0.1 需要准备

| 东西 | 说明 |
|---|---|
| MicroSD 卡 + 读卡器 | ≥32GB，A1/A2 标称 |
| 树莓派 5 官方散热器 | ✅ 你已装好 |
| 树莓派电源或 DC-DC | 见下方前提 3 |
| 网线（可选但推荐） | 第一次配置用有线最省事 |
| 标签纸 + 笔 | 给两根 USB 串口线贴标签，**很重要** |
| 万用表（可选） | 走降压供电时必用 |

### 0.2 三个必须知道的前提

**前提 1：Python 必须 ≥3.12，而且要用独立环境，不能装进系统 Python**

`vendor/lerobot/pyproject.toml` 里写的是 `requires-python = ">=3.12"`。

当前最新的 Raspberry Pi OS Lite 是 **Debian 13 (trixie)**，自带 **Python 3.13**，
版本上刚好满足。**但仍然不要直接用系统自带的 Python**：

```
❌ sudo pip install -e lerobot
   → Debian 13 有 PEP 668「externally managed」保护，直接报错
     error: externally-managed-environment

✅ 用 Miniforge 装一个独立的 Python 3.12 环境   → 第 5 步会做
```

> **用 3.12 而不是 3.13 的理由**：你 Mac 上的环境是 **Python 3.12.16**。
> 两边版本一致，"Mac 上能跑、树莓派上也能跑"这件事会少很多意外。
> **跟着 Mac 走，不要跟新。**

这也是为什么**一定要装 Lite 版系统**：系统自带的 Python 我们从始至终不用，
桌面环境也用不上（控制界面本身就是网页，Mac 的浏览器就是它的"桌面"）。

**前提 2：插件必须从 `vendor/XLeRobot` 装，不能从 `XLeRobot-bringup` 装**

你在 Mac 上实际运行的插件，是**指向 vendor 目录**的 editable 安装：

```
lerobot                 → vendor/lerobot
lerobot_robot_xlerobot  → vendor/XLeRobot/software/plugins/lerobot_robot_xlerobot
```

而 `XLeRobot-bringup/software/plugins/lerobot_robot_xlerobot` 那一份是**旧版**：

| | `vendor/XLeRobot`（对） | `XLeRobot-bringup`（旧的） |
|---|---|---|
| 舵机总线 | `SerialMotorsBus`（LeRobot 0.7） | `FeetechMotorsBus`（0.6 时代） |
| requires-python | `>=3.12` | `>=3.10` |
| lerobot 版本约束 | `>=0.6,<0.8` | 无 |

装错的那份，在 0.7.1 上会直接 `ImportError`。

> **本文档里所有"装插件"的地方，都指 `vendor/XLeRobot` 那一份。**
> （`XLeRobot-bringup` 只负责 `dashboard/`、`tools/`、`calibration/` 这三样你自己的东西。）

**前提 3：先确认供电，再插任何 USB 设备**

```bash
vcgencmd get_throttled      # 期望 throttled=0x0
```

出现 `0x50000` / `0x50005` 说明欠压，先解决供电（见第 2.3 节），
不要急着往下走——后面三路相机会让它更严重。

### 0.3 本手册使用的路径约定

本手册使用树莓派用户名 **`andrew`**、主机名 **`xlerobot`**（与实际配置一致）：

```
/home/andrew/robotics/lerobot/          ← vendor/lerobot
/home/andrew/robotics/XLeRobot/         ← vendor/XLeRobot（插件在这）
/home/andrew/robotics/XLeRobot-bringup/ ← dashboard + tools + calibration
/home/andrew/miniforge3/                ← Python 3.12 环境
```

---

## 1. 烧录系统（在 Mac 上）

### 1.1 安装 Raspberry Pi Imager（一个 Mac 程序）

**先分清两个东西**，`raspberrypi.com` 上都有，但完全不同：

| | 系统镜像下载页 | **Raspberry Pi Imager** |
|---|---|---|
| 地址 | `/software/operating-systems/` | `/software/` |
| 是什么 | 一堆 `.img.xz` **文件** | 一个**要安装的 Mac 程序** |
| 干什么 | 只提供文件 | 下载系统 + 写卡 + **预设 WiFi/SSH** |
| 本手册用哪个 | ❌ 不用 | ✅ **用这个** |

打开 <https://www.raspberrypi.com/software/> ，点页面上的
**"Download for macOS"**，得到一个 `.dmg`，双击安装。

或者用命令行：

```bash
brew install --cask raspberry-pi-imager
```

安装后从"应用程序"里打开它，会看到一个窗口，里面有三个框：
**Choose Device / Choose OS / Choose Storage**，右下角有"Write"。

> **本文档说的"齿轮图标"，就是这个程序窗口里的设置按钮**，
> 不在任何网页上。它的作用是给系统预置 WiFi 密码和 SSH 开关，
> 让你不需要给树莓派接显示器和键盘。

### 1.2 选择镜像

```
Choose OS → Raspberry Pi OS (other) → Raspberry Pi OS Lite (64-bit)
```

**为什么是 Lite 而不是 Desktop**：4GB 内存上，桌面 + 浏览器会吃掉 1GB 以上，
而你需要的全部功能（SSH、Python、网页服务）都不需要图形界面。
你的控制界面本身就是网页，Mac 的浏览器就是它的"桌面"。

### 1.3 点齿轮图标，做系统预设（**这一步不能省**）

因为最后 4 个 USB 口会被全部占满，**插不下键盘和显示器**，
所以必须在烧录时就把网络和 SSH 配好，做成"无头启动"。

| 项目 | 填什么 |
|---|---|
| Set hostname | `xlerobot`（之后可以用 `xlerobot.local` 访问） |
| Enable SSH | ✅ 勾选，用密码登录 |
| Username / Password | `andrew` / 你自己的密码（**记住**） |
| Configure wireless LAN | 你家的 WiFi SSID + 密码 |
| WLAN country | `CN`（或你所在地区） |
| Set locale / timezone | 时区选对你所在的 |
| Persistent settings | 如果提示"No wireless interfaces"，先把卡插好再点齿轮 |

### 1.4 写入

选好 SD 卡 → Write → 等待完成。

---

## 2. 首次开机 + 电源体检

### 2.1 第一次开机：只插电源和网线

**不要插相机，不要插舵机板，不要接 12V。**

```
SD 卡插回树莓派 → 接网线（推荐）或靠 WiFi → 上电
等待 60–90 秒（首次启动会扩容文件系统，比较慢）
```

### 2.2 SSH 登录

```bash
ssh andrew@xlerobot.local
```

**如果 `.local` 解析失败**（常见）：

```bash
# 1) 先试 ping
ping -c 2 xlerobot.local

# 2) 不行就去路由器后台的 DHCP 客户端列表里找（名字叫 xlerobot）
# 3) 或者扫一下局域网
arp -a | grep -i "b8:27\|dc:a6\|e4:5f\|d8:3a"   # 树莓派常见 MAC 前缀
```

登录后先确认基本环境：

```bash
hostname
cat /etc/os-release | head -3      # 应该是 Debian GNU/Linux 13 (trixie)
python3 -V                          # 会是 3.13.x —— 这是预期的，我们后面不用它
df -h /                             # 确认 SD 卡已扩容
free -h                             # 确认是 4GB
```

> 如果是 **Debian 12 (bookworm)**、Python 3.11，说明拿到的是旧镜像。
> 也能用，但下面所有涉及包名的地方，把 `libglib2.0-0t64` 换回 `libglib2.0-0`。

### 2.3 电源体检（**强烈建议现在做**）

```bash
vcgencmd get_throttled
```

| 返回值 | 含义 | 处理 |
|---|---|---|
| `throttled=0x0` | 正常 | ✅ 继续 |
| `throttled=0x50000` | 曾经欠压 | ⚠️ 空载都欠压，供电有问题 |
| `throttled=0x50005` | 正在欠压 + 降频 | ❌ 必须换供电 |

同时看一眼实时输入电压：

```bash
vcgencmd pmic_read_adc | grep -i ext5v
```

`EXT5V_V` 低于 **4.8V** 就要处理。

**空载过了不代表带载也过。** 三路相机接上之后要再测一次（第 10 步）。

### 2.4 检查 swap（通常已经是 2GB，不用改）

4GB 内存在 `pip install torch` 时容易 OOM，所以 swap 最好有 2GB。

**先看现在的值：**

```bash
free -h | grep -i swap
```

| 输出 | 处理 |
|---|---|
| `Swap: 2.0Gi` 或更大 | ✅ **跳过这一节**，什么都不用做 |
| `Swap: 100Mi` / `200Mi` 之类 | 按下面调大 |

```bash
sudo dphys-swapfile swapoff
sudo sed -i 's/^#\?CONF_SWAPSIZE=.*/CONF_SWAPSIZE=2048/' /etc/dphys-swapfile
grep CONF_SWAPSIZE /etc/dphys-swapfile      # 确认输出是 CONF_SWAPSIZE=2048
sudo dphys-swapfile setup
sudo dphys-swapfile swapon
free -h
```

> **实测记录（2026-12-11，Debian 13 trixie Lite）**：默认就是 `Swap: 2.0Gi`，
> 所以这一节在当前镜像上不需要执行。

---

## 3. 系统基础配置

### 3.1 更新系统

```bash
sudo apt update && sudo apt full-upgrade -y
```

### 3.2 安装基础软件包

```bash
sudo apt install -y \
  git curl wget rsync unzip \
  build-essential python3-dev pkg-config cmake \
  libgl1 libglib2.0-0t64 libusb-1.0-0 libjpeg-dev libopenblas-dev \
  ffmpeg v4l-utils usbutils \
  htop iotop
```

> **`libglib2.0-0t64` 这个包名**：Debian 13 (trixie) 完成了 64 位 time_t 迁移，
> glib 的包名从 `libglib2.0-0` 改成了 `libglib2.0-0t64`。
> 装之前可以确认一下：
> ```bash
> apt-cache policy libglib2.0-0t64 libglib2.0-0
> ```
> 哪个显示"候选"版本就用哪个。

逐个说明为什么：

| 包 | 用途 |
|---|---|
| `build-essential` `python3-dev` | 有些 aarch64 包没有预编译 wheel，要现场编译 |
| `libgl1` `libglib2.0-0t64` | OpenCV 的运行依赖，**缺了会 `ImportError: libGL.so.1`** |
| `v4l-utils` | `v4l2-ctl`，用来查相机格式（第 9 步关键） |
| `libusb-1.0-0` | 舵机串口底层 |
| `libopenblas-dev` | numpy/torch 的多线程加速 |

### 3.3 把自己加进设备权限组

```bash
sudo usermod -aG dialout,video,plugdev,render andrew
```

- `dialout` → 能读写 `/dev/ttyACM*`（**不加这个串口打不开**）
- `video` → 能访问 `/dev/video*`
- `render` → GPU 相关

**必须重新登录才生效**：

```bash
exit
# 重新 ssh 进来
groups     # 应该能看到 dialout video plugdev render
```

---

## 4. 固定串口名（udev）

### 4.1 为什么必须做这件事

你在 Mac 上是 `/dev/cu.usbmodem5B910437361` 这种名字，**物理上绑定设备，不会变**。

Linux 上却是 `/dev/ttyACM0` 和 `/dev/ttyACM1`——**谁先枚举谁是 0**。
重插一次、重启一次，就可能把"左臂板"认成"底盘板"，于是底盘指令打到手臂总线上。

这是整个迁移里**最容易踩、最难排查**的坑，优先解决。

### 4.2 读出每块板的身份

**先判断能不能用序列号**（这是首选方案）。

只插一块板，看内核日志：

```bash
dmesg | tail -8
```

期望看到类似：

```
usb 3-2: New USB device found, idVendor=1a86, idProduct=55d3
usb 3-2: Product: USB Single Serial
usb 3-2: SerialNumber: 5B91043736      ← ★ 有序列号
cdc_acm 3-2:1.0: ttyACM0: USB ACM device
```

| 情况 | 方案 |
|---|---|
| **两块板有不同序列号** | ✅ **用序列号**（推荐）——见 4.3 |
| 序列号相同 / 没有 | ⚠️ 退回用物理端口路径——见 4.3 备选 |

**怎么拿到另一块的：** 拔掉这块，插上另一块，再跑一次 `dmesg | tail -8`，记下它的 `SerialNumber`。

> 本机实测（2026-12-11）：两块 Waveshare 适配器都是 `1a86:55d3`（WCH CH343），
> 序列号分别是 `5B91043736` 和 `5B90147190`，**互不相同**。
> 所以本机用序列号方案。

### 4.3 写 udev 规则

```bash
sudo tee /etc/udev/rules.d/99-xlerobot.rules > /dev/null <<'EOF'
# 板 A：左臂 (1-6) + 头部 (7-8)
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="5B91043736", SYMLINK+="xlerobot_a", GROUP="dialout", MODE="0660"

# 板 B：右臂 (1-6) + 底盘 (7-9)
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="5B90147190", SYMLINK+="xlerobot_b", GROUP="dialout", MODE="0660"
EOF
```

**为什么用序列号而不是物理口**：

| 写法 | 换个 USB 口插 |
|---|---|
| `KERNELS=="3-2"` | ❌ 名字丢了，得重写规则 |
| `ATTRS{serial}=="..."` | ✅ **名字跟着板子走，插哪都对** |

> 注意用 `ATTRS{}`（复数）——序列号在**父设备**（USB 设备）上，不在 tty 子设备上。

**⚠️ 注意：此时 A/B 的归属还没验证过。** 上面是按"先插的那块叫 A"暂定的，
真正的判据是 **ID 9**（只有 B 板有底盘后轮）。等接上 12V 后必须验证：

```bash
python tools/xl.py scan --port /dev/xlerobot_a     # 不应该出现 9
python tools/xl.py scan --port /dev/xlerobot_b     # 应该出现 9
```

如果 9 出现在 `xlerobot_a` 上，把规则里两个序列号的位置**对调**，重新加载即可。

#### 备选：没有序列号时用物理端口路径

```bash
ls /dev/ttyACM*
udevadm info -a -n /dev/ttyACM0 | grep 'KERNELS==' | head -5
```

输出里形如 `3-2`、`1-1.2` 的那一行就是物理端口路径：

```udev
SUBSYSTEM=="tty", KERNELS=="3-2", SYMLINK+="xlerobot_a", GROUP="dialout", MODE="0660"
SUBSYSTEM=="tty", KERNELS=="1-2", SYMLINK+="xlerobot_b", GROUP="dialout", MODE="0660"
```

### 4.4 生效并验证

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger

# 两块板都插上，然后：
ls -l /dev/xlerobot_*
```

期望看到：

```
lrwxrwxrwx 1 root root 7 Dec 11 10:00 /dev/xlerobot_a -> ttyACM0
lrwxrwxrwx 1 root root 7 Dec 11 10:00 /dev/xlerobot_b -> ttyACM1
```

**验证稳定性**（很重要）：

```bash
# 拔掉两块板，再插回去（顺序故意打乱）
ls -l /dev/xlerobot_*

# 重启一次再确认
sudo reboot
# 回来后
ls -l /dev/xlerobot_*
```

两次都能拿到同样的映射，才算成功。

### 4.5 物理标签

拿标签纸，**在线材两端各贴一张**：`A` / `B`。

> 这不仅是为了这次配置。以后你每次搬动机器人、拆装，都可能插错，
> 而插错的症状是"手臂动了底盘"——非常吓人，也非常难判断。

---

## 5. Python 3.12（关键，不能跳）

### 5.1 安装 Miniforge

```bash
cd ~
wget https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-aarch64.sh
bash Miniforge3-Linux-aarch64.sh -b -p ~/miniforge3
```

> 如果 GitHub 下载很慢，用镜像：
> ```bash
> wget https://mirrors.tuna.tsinghua.edu.cn/github-release/conda-forge/miniforge/LatestRelease/Miniforge3-Linux-aarch64.sh
> ```

初始化 shell：

```bash
~/miniforge3/bin/conda init bash
source ~/.bashrc
```

### 5.2 创建 3.12 环境

```bash
conda create -n xlerobot python=3.12 -y
conda activate xlerobot

python -V        # 必须是 3.12.x
which python     # 必须是 /home/andrew/miniforge3/envs/xlerobot/bin/python
```

**验收点**：`python -V` 输出 **3.12.x** 才算过。
如果输出 3.13，说明 conda 环境没激活、你还在用系统 Python，不要往下走。

### 5.3 让它默认激活

机器人上不希望每次手动 `conda activate`。在 `~/.bashrc` 末尾加：

```bash
echo 'conda activate xlerobot' >> ~/.bashrc
```

（后面用 systemd 时不用靠 shell 环境，会直接写绝对路径的 python。）

---

## 6. 把代码搬到树莓派

### 6.1 三个目录，各司其职

```
~/robotics/
├── lerobot/            ← LeRobot 库本体（vendor/lerobot）
├── XLeRobot/           ← 插件（vendor/XLeRobot），run 起来靠它
└── XLeRobot-bringup/   ← 你的 dashboard / tools / calibration
```

⚠️ **`XLeRobot-bringup/software/plugins/` 那一份插件不要装**（见前提 2）。

### 6.2 在 Mac 上用 rsync 推过去

**⚠️ 这一节在 Mac 的终端执行，不是 ssh 里面。**

```bash
cd /Users/andrewp/Documents/Projects/robotics_learning

# 先建好三个目标目录
ssh andrew@xlerobot.local 'mkdir -p ~/robotics/lerobot ~/robotics/XLeRobot/software/plugins ~/robotics/XLeRobot-bringup'
```

**三个原则**（很重要，决定了传输是 60MB 还是 2.3GB）：

| 原则 | 说明 |
|---|---|
| **源路径末尾加 `/`** | `vendor/lerobot/` 表示"把**内容**放进目标目录"；不加斜杠会变成 `lerobot/lerobot/` |
| **排除大文件** | `.git`、CAD(`hardware/`)、`docs/`、`simulation/` 树莓派都用不上 |
| **别用 `--info=progress2`** | macOS 自带的是 openrsync（2.6.9 兼容），**不认这个参数**，会直接报错。用 `--progress` |

#### ① LeRobot 本体（约 33MB，.git 占了 266MB 要排除）

```bash
rsync -avz --progress \
  --exclude '.git' --exclude '__pycache__' --exclude '.venv' --exclude 'tests' \
  vendor/lerobot/ andrew@xlerobot.local:~/robotics/lerobot/
```

#### ② 插件（只有几十 KB）

**⚠️ 必须连 `software/src` 一起同步**：插件包在仓库里是个符号链接

```
software/plugins/lerobot_robot_xlerobot/lerobot_robot_xlerobot -> ../../src/robots/xlerobot
```

只同步 `plugins/` 会得到一个**断掉的链接**，`pip install -e` 会"成功"但 `import` 报
`ModuleNotFoundError: No module named 'lerobot_robot_xlerobot'`。

```bash
rsync -avz --progress --exclude '__pycache__' \
  vendor/XLeRobot/software/plugins/ \
  andrew@xlerobot.local:~/robotics/XLeRobot/software/plugins/

rsync -avz --progress --exclude '__pycache__' \
  vendor/XLeRobot/software/src/ \
  andrew@xlerobot.local:~/robotics/XLeRobot/software/src/
```

验证链接已解析（应该列出 `.py` 文件）：

```bash
ls ~/robotics/XLeRobot/software/plugins/lerobot_robot_xlerobot/lerobot_robot_xlerobot/
```

#### ③ dashboard / tools / calibration（约 25MB）

```bash
rsync -avz --progress \
  --exclude '.git' --exclude '__pycache__' --exclude '.venv' \
  --exclude '.pydeps' --exclude '.pytest_cache' \
  --exclude '/hardware' --exclude '/docs' --exclude '/docs_assets' \
  --exclude '/simulation' --exclude 'dashboard/qa' --exclude 'dashboard/mockups' \
  XLeRobot-bringup/ andrew@xlerobot.local:~/robotics/XLeRobot-bringup/
```

#### 各目录实际体积（实测，2026-12-11）

| 目录 | 原始 | 精简后 | 去掉了什么 |
|---|---|---|---|
| `vendor/lerobot` | 299M | ~33M | `.git` 266M、`tests` |
| `vendor/XLeRobot` | 908M | **24K** | 只留 `software/plugins`（CAD/文档/仿真都不要） |
| `XLeRobot-bringup` | 1.1G | ~25M | `.git` 701M、`hardware` 248M、`docs` 17M、`simulation` 41M、`dashboard/qa` 45M |

> **`--exclude '.pydeps'` 千万别漏**：里面是 macOS arm64 的二进制 wheel（38MB），
> 拷到 aarch64 上会 ImportError。要在树莓派上重装（第 7.4 节）。

> **为什么用 rsync 而不是 git clone**：你现在的运行版本就是 `vendor/` 里这两份，
> git clone 拉到的上游代码未必是同一个版本。rsync 保证**和 Mac 上跑的是同一份代码**。

### 6.3 验证搬过来了

```bash
ssh andrew@xlerobot.local
ls ~/robotics/lerobot/pyproject.toml
ls ~/robotics/XLeRobot/software/plugins/lerobot_robot_xlerobot/pyproject.toml
ls ~/robotics/XLeRobot-bringup/dashboard/server.py
ls ~/robotics/XLeRobot-bringup/calibration/arm1.json
```

四个都在，才继续。

---

## 7. 安装依赖

### 7.1 装 LeRobot 本体（最慢，慢慢等）

```bash
conda activate xlerobot
cd ~/robotics/lerobot
pip install -e .
```

这一步会拉 PyTorch（aarch64 CPU 版，约 100–200MB）。**可能要 20–40 分钟**，
期间 `pip` 卡住不动是正常的（在编译或解压），不要 Ctrl-C。

> 如果卡在下载，加国内镜像：
> ```bash
> pip install -e . -i https://pypi.tuna.tsinghua.edu.cn/simple
> ```

### 7.2 装 XLeRobot 插件

```bash
cd ~/robotics/XLeRobot/software/plugins/lerobot_robot_xlerobot
pip install -e .
```

它会自动带上 `lerobot[feetech]` 和 `pyzmq`。

### 7.3 验收：三行都通过才算成功

```bash
python -c "import lerobot; print('lerobot', lerobot.__version__)"
# 期望：lerobot 0.7.1

python -c "from lerobot.motors import SerialMotorsBus; print('bus OK')"
# 期望：bus OK     ← 如果这里失败，说明 lerobot 版本不对

python -c "from lerobot_robot_xlerobot import XLerobot, XLerobotConfig; print('plugin OK')"
# 期望：plugin OK
```

### 7.4 装 dashboard 的依赖

```bash
cd ~/robotics/XLeRobot-bringup
pip install --no-cache-dir --target dashboard/.pydeps fastapi uvicorn websockets
```

这是**在树莓派上重新装**，不是从 Mac 拷——和你 Mac 上 README 里的做法一致
（装到 `.pydeps/` 是为了不污染 conda 环境）。

### 7.5 冒烟测试（不接硬件）

```bash
cd ~/robotics/XLeRobot-bringup
python dashboard/server.py --demo --host 0.0.0.0 --port 8090
```

然后在 **Mac 的浏览器**打开 `http://xlerobot.local:8090`。

能看到界面、能拖动滑块、3D 视图能动 → **环境搭好了**。按 `Ctrl-C` 停掉。

> 如果这里打不开，**不要往下走**。先看附录 A 的"浏览器打不开"。

---

## 8. 迁移标定数据

你的标定数据在 `calibration/` 下，已经在 git 里了（这点你做得很好）。

```bash
cd ~/robotics/XLeRobot-bringup
ls calibration/
# 应该有 arm1.json arm2.json base.json initial_pose.json 以及 lerobot/ 和 raw/
```

dashboard 会按这个顺序找标定文件（见 `dashboard/backend.py` 的 `REPO` / `LEROBOT_CALIB_DIR`）：

1. `~/robotics/XLeRobot-bringup/calibration/lerobot/<robot_id>.json`
2. `~/.cache/huggingface/lerobot/calibration/robots/xlerobot/<robot_id>.json`

第 1 个已经有了。为了以后用 `lerobot-*` 命令行工具也不出问题，把第 2 个也补上：

```bash
mkdir -p ~/.cache/huggingface/lerobot/calibration/robots/xlerobot
cp -v ~/robotics/XLeRobot-bringup/calibration/lerobot/*.json \
      ~/.cache/huggingface/lerobot/calibration/robots/xlerobot/ 2>/dev/null || true
ls ~/.cache/huggingface/lerobot/calibration/robots/xlerobot/
```

**验收**：dashboard 的"连接"面板里不再提示"标定文件缺失"。

---

## 9. 相机配置

### 9.1 先看系统认到了几个相机

```bash
v4l2-ctl --list-devices
```

输出类似：

```
HD Pro Webcam C920 (usb-0000:01:00.0-1.2):
        /dev/video0
        /dev/video1

Sunplus IT Inc HD camera (usb-0000:01:00.0-1.3):
        /dev/video2
        /dev/video3
```

> 注意：**一个 UVC 相机通常占用两个 `/dev/videoX`**（一个采集、一个元数据）。
> 只用偶数或只用一个就够，实际哪个能出图要试。

### 9.2 拿到稳定的 by-id 路径（建议记录在案）

```bash
ls -l /dev/v4l/by-id/
```

得到类似：

```
usb-HD_Pro_Webcam_C920_XXXXXX-video-index0 -> ../../video0
usb-Sunplus_IT_Inc._HD_camera_YYYY-video-index0 -> ../../video2
```

**记下哪个是 head、哪个是 left、哪个是 right。** 判断方法：一次只插一个相机，看 `lsusb` / `v4l2-ctl` 的增删。

### 9.3 确认支持 MJPEG（两路腕部相机必须）

```bash
v4l2-ctl -d /dev/video2 --list-formats-ext
```

要能看到：

```
[1]: 'MJPG' (Motion-JPEG, compressed)
        Size: Discrete 640x480
                Interval: Discrete 0.033s (30.000 fps)
```

如果**只有 `YUYV`**，两路相机放同一个 USB 通道会打爆带宽（详见附录 B）。
处理办法：降帧率到 15fps，或换相机。

### 9.4 确定要传给 `--cameras` 的索引

dashboard 的 `--cameras` 参数**只接受整数索引**（`parse_cameras()` 里做的 `int(value)`），
不接受路径。所以在树莓派上要重新确认一次索引：

```bash
# 逐个拔插确认：拔掉一个 → 看哪个 /dev/video* 消失
watch -n1 'ls /dev/video*'
```

假设确认结果是：

```
head  = /dev/video0
left  = /dev/video2
right = /dev/video4
```

那么参数就是 `--cameras head=0,left=2,right=4`。

> ⚠️ 相机索引**重启后可能变**（和串口是同一类问题）。
> 如果不想每次都手动确认，可以让相机走固定插口，并考虑改
> `parse_cameras()` 让它接受 `/dev/v4l/by-id/...` 路径
> （把 `int(value)` 去掉即可，`cv2.VideoCapture(path)` 本身支持传路径）。

---

## 10. 首次真机运行

### 10.1 接线顺序（**按这个顺序，出问题好定位**）

```
① 只接电源 + 网线         → 已通过（第 2 步）
② 加 3 路相机             → 先测一次带宽和供电
③ 最后接两块舵机板 + 12V  → 测总线
```

每加一层都验证一次，出问题立刻知道是谁。

#### ② 加相机后先单独测一次

```bash
# 看相机是否都在
v4l2-ctl --list-devices

# 再测供电（相机是耗电大户）
vcgencmd get_throttled          # 仍然是 0x0 才算好
```

#### ③ 接舵机板 + 12V

⚠️ **在接 12V 之前，先确认那根线不是"12V 触发线插到树莓派"的悲剧。**
你手上有好几根长得一样的 USB-C 线，其中有的带 12V。
**给 12V 的线整根包红胶布或贴红标签。**

接好后验证总线：

```bash
ls -l /dev/xlerobot_*
```

### 10.2 启动

```bash
conda activate xlerobot
cd ~/robotics/XLeRobot-bringup

python dashboard/server.py \
  --host 0.0.0.0 \
  --port 8090 \
  --port1 /dev/xlerobot_a \
  --port2 /dev/xlerobot_b \
  --cameras head=0,left=2,right=4 \
  --auto-connect
```

**`--host 0.0.0.0` 不能省**——默认是 `127.0.0.1`，那样只有树莓派自己能访问，Mac 打不开。

### 10.3 在 Mac 上验收

浏览器打开：

```
http://xlerobot.local:8090
```

逐项检查（**按顺序，一项不过就停下**）：

| # | 检查项 | 期望 |
|---|---|---|
| 1 | 页面能打开 | 是三路相机 + 关节面板的界面 |
| 2 | 三路画面 | 都能出图，且**知道哪个是 head/left/right**（拿手挡一下就知道了）|
| 3 | 连接状态 | 显示已连接，无报错 |
| 4 | 关节读数 | 用手轻轻掰手臂（扭矩应已关闭），位置数字会变 |
| 5 | 左右没搞反 | 掰**左**臂，面板上变的是 **left_arm_\*** 那组 |
| 6 | 标定范围 | 显示的是你标定过的 0–236° 之类，不是默认值 |
| 7 | 底盘点动 | 点"前进"，三个轮子朝正确方向转 |
| 8 | 急停 | 点 E-STOP，底盘停、手臂保持 |

第 5 项特别重要：如果左右反了，说明 A/B 板的映射错了，**现在改比以后撞了再改便宜得多**。

### 10.4 带载供电复测（**必做**）

三路相机全开、底盘同时转的情况下：

```bash
vcgencmd get_throttled
```

- `0x0` → 供电合格 ✅
- `0x50000` / `0x50005` → 欠压 ⚠️，按附录 A 处理

### 10.5 关键验收：拔掉 Mac

**把 Mac 的 WiFi 关掉，或者直接把浏览器页面关掉。**

- 机器人应该**停住不动**（watchdog 生效，见 `BASE_WATCHDOG_S = 0.45`）
- 不应该继续跑、不应该失控

这一条通过，说明树莓派真的"接管"了机器人，而不只是当了个中转。

---

## 11. 上电自启（systemd）

### 11.1 为什么需要

树莓派装好之后，4 个 USB 口全占满，**插不下键盘显示器**。
你不可能每次开机都 ssh 进去敲命令。所以要做成开机自动启动。

### 11.2 建服务文件

```bash
sudo nano /etc/systemd/system/xlerobot-dashboard.service
```

粘贴（注意 `head=` 等相机索引改成你第 9 步实测的值）：

```ini
[Unit]
Description=XLeRobot dashboard (robot host)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=andrew
WorkingDirectory=/home/andrew/robotics/XLeRobot-bringup
Environment=PYTHONUNBUFFERED=1

# USB 枚举比服务启动慢，等两块板的符号链接都出现（最多 60 秒）
ExecStartPre=/bin/sh -c 'i=0; while [ $i -lt 60 ]; do [ -e /dev/xlerobot_a ] && [ -e /dev/xlerobot_b ] && exit 0; i=$((i+1)); sleep 1; done; echo "servo buses never appeared"; exit 1'

ExecStart=/home/andrew/miniforge3/envs/xlerobot/bin/python dashboard/server.py \
    --host 0.0.0.0 --port 8090 \
    --port1 /dev/xlerobot_a --port2 /dev/xlerobot_b \
    --cameras head=0,left=2,right=4 \
    --auto-connect

Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```

几个关键点解释：

| 配置 | 为什么 |
|---|---|
| `ExecStartPre` 那个循环 | **最容易踩的坑**：systemd 启动比 USB 枚举快，直接启动会"找不到串口"然后失败退出、反复重启 |
| `ExecStart` 用绝对路径 python | 不依赖 conda 的 shell 初始化，systemd 不读 `.bashrc` |
| `Restart=on-failure` | 崩溃自动拉起，机器人在现场没人管 |
| `User=andrew` | 用普通用户，因为 `dialout` 权限在这个用户上 |

### 11.3 启用

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now xlerobot-dashboard
```

### 11.4 验证

```bash
systemctl status xlerobot-dashboard --no-pager
```

期望看到 `active (running)`。

看实时日志：

```bash
journalctl -u xlerobot-dashboard -f
```

### 11.5 终极验收：完整断电重启

```bash
sudo reboot
```

等 60 秒，**不要 ssh、不要做任何事**，直接在 Mac 浏览器打开 `http://xlerobot.local:8090`。

能打开 → **整个系统搭建完成** ✅
机器人从此就是一个上电即用的独立个体。

---

## 12. Mac 这边的日常使用

### 12.1 每天的操作

```
① 打开 C300
② 等 40 秒（树莓派开机 + 服务启动 + USB 枚举）
③ Mac 浏览器打开 http://xlerobot.local:8090
④ 页面里点"连接"（如果用了 --auto-connect 会自动连）
⑤ 操作
⑥ 收工：浏览器关掉就行，不用管树莓派
```

### 12.2 重要：关掉浏览器 ≠ 停机

- 关浏览器只影响你看不到画面
- 树莓派仍在跑控制循环
- **没有新指令时，watchdog 会在 0.45 秒后让机器人停住**

所以"合上笔记本走人"是安全的。

### 12.3 传数据回 Mac

```bash
# 从树莓派拉数据（比如新标定、日志）
rsync -az --info=progress2 \
  andrew@xlerobot.local:~/robotics/XLeRobot-bringup/calibration/ \
  ./XLeRobot-bringup/calibration/
```

### 12.4 更新代码到树莓派

改完代码后，重跑第 6.2 节的 rsync 即可，然后重启服务：

```bash
ssh andrew@xlerobot.local 'sudo systemctl restart xlerobot-dashboard'
```

### 12.5 常用运维命令

```bash
# 看服务状态
sudo systemctl status xlerobot-dashboard

# 看日志
journalctl -u xlerobot-dashboard -n 100 --no-pager

# 重启服务
sudo systemctl restart xlerobot-dashboard

# 临时停掉服务（手动调试时）
sudo systemctl stop xlerobot-dashboard

# 关机（别直接拔电，SD 卡会坏）
sudo shutdown -h now
```

> **别直接断电。** 树莓派在写 SD 卡时断电会损坏文件系统。
> 机器人收工时，最好 `ssh andrew@xlerobot.local 'sudo shutdown -h now'` 再关 C300。

---

### 12.6 回到初始姿态

页面上 **"回到初始姿态"** 按钮 → 发 `{"type": "home"}` → 14 个关节回到 `HOME_POSE_PCT`
（夹爪闭合、双臂前伸、头部略偏），由 slew 限制逐 tick 推进，不会一步跳过去。

命令行等价做法：

```bash
python ~/go_home.py        # 打印前后对比和到位判定
```

> "全部中位" 是机械参考点（每个关节 50%），
> "初始姿态" 是功能位——**日常该用的是后者**。

---

## 附录 A：故障排查表

### A.0 红灯亮但绿灯不亮（不启动）

| 症状 | 原因 | 处理 |
|---|---|---|
| 红灯常亮、绿灯完全不动 | **SD 卡没插到底** | 断电 → 取卡 → 重新推到底；卡应与板边基本齐平 |
| 插卡时是"摩擦感、推不到底、露在外面" | **外壳挡住了卡槽** | **拆壳，裸板插卡**；很多贴合壳要求"先插卡再装壳" |
| 风扇不转 | **正常现象**，不是故障 | Pi 5 风扇由内核按温度控制，低于 ~50°C 本来就不转 |
| 绿灯常亮不闪 | 无法判断成败 | 不要靠灯判断；等 90 秒后 ping `xlerobot.local` 或用路由器后台确认 |

> **教训**：装壳状态下插卡失败，会被误判成卡坏了 / 镜像写错了。
> 排查启动问题时，**永远先拆壳、裸板验证**。

**2026-12-12 复发**：一天内插拔 SD 卡六七次之后，又出现「绿灯常亮但不在线」。
重新把卡推到底就恢复正常。**这个壳的卡槽开口偏紧，反复插拔后很容易只进去一半。**
建议把卡槽开口打磨宽 0.5 mm，或者换一个开口到位的壳。

### A.1 网络连不上

| 症状 | 原因 | 处理 |
|---|---|---|
| `ssh: Could not resolve hostname xlerobot.local` | mDNS 没生效 | 去路由器后台找 IP，`ssh andrew@<IP>` |
| **页面能打开，但点"连接"没反应** | **`/ws` 拒绝了非 loopback 的 Origin** | 代码已修（白名单加入本机名/私有地址/`*.local`）；若仍出现，看 `~/dash.log` 里的 `rejected non-local Origin` |
| **端口栏显示 `/dev/ttyACM1`、`/dev/ttyACM0`（且是反的）** | 旧版 `list_serial_ports()` 不认 udev 符号链接 | 代码已修：`/dev/xlerobot*` 现在优先出现在列表和默认值里 |
| SSH 能连但浏览器打不开 | 服务没起 / 绑到了 127.0.0.1 | `journalctl -u xlerobot-dashboard -n 50`；确认有 `--host 0.0.0.0` |
| 浏览器能连但画面一直转圈 | WiFi 带宽不够 / 相机没开 | 先看树莓派上 `v4l2-ctl --list-devices` |

### A.2 串口问题

| 症状 | 原因 | 处理 |
|---|---|---|
| `/dev/xlerobot_a` 不存在 | udev 规则没生效 / KERNELS 值错 | `udevadm info -a -n /dev/ttyACM0 \| grep KERNELS` 重新确认 |
| `Permission denied: /dev/ttyACM0` | 不在 dialout 组 | `sudo usermod -aG dialout pi`，然后**重新登录** |
| 两块板对调了 | 插错物理口 | 看第 4.5 节贴的标签；查 `ls -l /dev/xlerobot_*` 指向哪个 tty |
| `no reply from id` 大量出现 | 12V 没供上 | 量舵机板 DC 输入；你的 `build_log.md` 记过"C300 过流保护不自动恢复，要拔插 USB-C" |
| 开机找不到串口 | 服务比 USB 快 | 检查 `ExecStartPre` 那个等待循环在不在 |

### A.3 供电问题

| 症状 | 原因 | 处理 |
|---|---|---|
| `get_throttled` 非 0 | 供电不足 | 见下 |
| 相机随机掉线、又自动重连 | USB 电流预算不够 | 带载测 `get_throttled` |
| 机器人一动树莓派就重启 | 舵机堵转拉低母线 | 树莓派和 12V 用 C300 的**不同输出口** |
| `dmesg` 刷 `error -71` | USB 供电/信号问题 | 换短粗线；加带电源 hub |

**供电不足的两条路**：

1. 确认 C300 那个口能不能出 **5V/5A**（不是"总功率 140W"就行，5V 档通常只有 3A）
2. 绕开 PD：C300 的 12V 输出 → **5V/5A 降压模块** → 树莓派 GPIO 5V

走 GPIO 供电时**必须**在 `/boot/firmware/config.txt` 加：

```
usb_max_current_enable=1
```

否则树莓派仍按 600mA 限额（这是 GPIO 供电的默认行为，不是 bug）。
**绝对不能同时插 USB-C 和 GPIO 供电。**

### A.4 相机问题

| 症状 | 原因 | 处理 |
|---|---|---|
| 某一路打不开 | 索引错了 | 拔一个看哪个 `/dev/video*` 消失，重新编号 |
| 画面卡顿、掉帧 | 两路共用通道 + YUYV | `v4l2-ctl --list-formats-ext` 确认有 MJPG |
| 颜色不对/花屏 | 相机给的是 YUYV 但按 MJPG 解 | 确认实际格式 `v4l2-ctl --get-fmt-video` |
| 找不到相机 | 供电不足（相机是耗电大户） | 加带电源的 hub |

### A.5 Python / 依赖问题

| 症状 | 原因 | 处理 |
|---|---|---|
| `requires-python >=3.12` 报错 | 用了系统 Python（bookworm 是 3.11） | 回到第 5 步，用 conda 的 3.12 |
| `error: externally-managed-environment` | Debian 的 PEP 668 保护 | 不要 `--break-system-packages`。用 conda 环境（第 5 步） |
| `ModuleNotFoundError: lerobot_robot_xlerobot` | 插件没装 | `cd ~/robotics/XLeRobot/software/plugins/lerobot_robot_xlerobot && pip install -e .` |
| `ImportError: FeetechMotorsBus` | **装了旧版插件** | 装 `~/robotics/XLeRobot` 那份，不要装 bringup 那份 |
| `ImportError: libGL.so.1` | 缺 OpenCV 依赖 | `sudo apt install libgl1` |
| `ModuleNotFoundError: fastapi` | `.pydeps` 是从 Mac 拷的 | 在树莓派上重装（第 7.4 节） |
| pip 装 torch 时卡死/OOM | 4GB 内存 | 加大 swap（第 2.4 节） |

### A.6 Debian 13 (trixie) 的包名变化

| 症状 | 原因 | 处理 |
|---|---|---|
| `apt install libglib2.0-0` → `E: 无法定位软件包` | trixie 的 64 位 time_t 迁移改了包名 | 换成 `libglib2.0-0t64`（第 3.2 节） |
| 不确定某个包名对不对 | 版本升级常改包名 | `apt-cache policy <包名>` 看有没有"候选"版本 |

---

### A.7 底盘方向反了（前后/左右对调）

**症状**：点"前进"机器人后退，点"左移"机器人右移。

**根因**：URDF 的底盘朝 `-x`（见 `dashboard/arm_kinematics.py` 开头），
而 `_body_to_wheel_raw()` 的轮角矩阵是按 URDF 坐标写的；
操作者/REP-103 的 body frame 是 `+x` 朝前。两者差 180°。

**处理**（已在插件里修掉）：`vendor/XLeRobot/software/src/robots/xlerobot/xlerobot.py`

```python
BODY_FRAME_SIGN = -1.0
```

命令方向（`_body_to_wheel_raw`）和反馈方向（`_wheel_raw_to_body`）**都乘这个符号**，
否则面板显示的 `base_feedback` 会和实际运动相反。

**注意**：180° 只翻转平移，不影响旋转——如果**转向也反了**，那不是这个原因，
要单独查（可能是轮子接线或 `theta` 符号）。

### A.8 左臂完全不动，右臂和头部正常

**症状**：下发关节目标后 `left_arm_*` 六个关节一个都不动（连 0.7% 的小位移都不动），
而 `right_arm_*` 和 `head_*` 正常，位置读数仍在实时更新。

**根因**：`dashboard/backend.py` 的 `_apply_slew()` 用了 `changed[bus_key] = goals`
**直接赋值**。分组顺序是 left → right → head，而 **left 和 head 都映射到 bus1**：

```
处理 left → changed["bus1"] = 左臂目标
处理 head → changed["bus1"] = 头部目标    ← 覆盖掉了左臂
```

结果 bus1 每个 tick 只写头部 2 个舵机，左臂 6 个从未收到 `Goal_Position`。

**处理**（已修）：改成合并

```python
changed.setdefault(bus_key, {}).update(goals)
```

**为什么难查**：`sync_write` 不报错，`error` 一直是 `None`，日志里什么都没有。
只能靠"某一组关节完全没反应"这个现象反推。

### A.9 "全部中位"和"回到初始姿态"的区别

| | 全部中位（`all_mid`） | 回到初始姿态（`home`） |
|---|---|---|
| 定义 | 每个关节 50% 行程 | 你亲手摆好的收纳位 |
| 用途 | 机械参考点、对称性检查 | 做坏了回到这里重新开始 |
| 夹爪 | 半开 | **闭合** |
| 头部 | 正中 | 你摆的角度 |
| 来源 | 从标定范围算出来 | `calibration/home_pose.json` |

**页面上已经没有"全部中位"按钮了**——它和"回到初始姿态"并列容易误点，
而且一次会让 14 个关节同时大幅移动。

但 `all_mid` 指令**保留在后端**，原因是它还在两处被用到：

1. `arm.reset` 在 home 不可达时**自动降级**到 `all_mid`（`backend.py` 的 fallback 路径）
2. 调试时可以直接发 `{"type":"all_mid"}` 校验每个关节能不能到中点

**注意**：旧版的"保存姿态/回到姿态"把姿态存在**浏览器 localStorage** 里，
换设备或清缓存就没了，不在机器人上。`home` 指令是固化在机器人端的，
任何浏览器、任何设备都能用。

#### 本机实测的初始姿态（2026-12-12）

**塌到机械限位的折叠位**——这是重力下的自然静止姿态，不是中段悬空。

| 关节 | 百分比 |
|---|---|
| 双肩 pan | 50.0 / 50.2 |
| 双肩 lift | **1.0 / 0.3**（贴近下端）|
| 双肘 flex | **99.9 / 99.9**（完全折叠）|
| 双腕 flex | **2.1 / 0.0**（贴近下端）|
| 双腕 roll | 51.5 / 48.4 |
| 双夹爪 | 0.6 / 0.7（闭合）|
| 头部 pan / tilt | 48.2 / 73.2（朝正前方、略朝下）|

**为什么选"塌到底"而不是"中段折叠"**：

| 姿态 | 谁在承重 | 舵机负担 |
|---|---|---|
| 塌到限位 | **机械结构（挡块）** | 位置误差≈0，几乎不出力 |
| 行程中段 | **舵机自己** | 持续对抗重力，一直通电发热 |

另外极限位由机械挡块定义，**重复性比舵机定位更好**，作为"重新开始的基准点"更可靠。

**两条使用规则**：

1. **回初始姿态要在有力矩时做**——由 slew 限速慢慢降下来。
   先松力矩让手臂自由落体砸到限位，对齿轮和结构都是冲击。
2. 如果保持时听到持续电流声、或日志出现 `负载超限`，
   说明标定端点略越过了真实软限位，把那几个关节回收 2–3% 即可。

#### 负载实测（2026-12-12）

用 `Present_Load`/`Present_Temperature` 逐关节体检（阈值 `ARM_LOAD_STOP = 400`，
STS3215 的负载量程是 0–1000，即 40%）：

| 场景 | 最大负载 | 温度 |
|---|---|---|
| 保持初始姿态 | **0**（全部 14 个关节）| 29–31 °C |
| 打开夹爪 + 抬起手腕/肩，再回位 | **44**（约满量程 4.4%）| 30–33 °C |

**结论**：塌到机械限位的折叠位，重量由**结构**承担，舵机几乎不出力——
这就是选它而不是"中段折叠"的价值。往返一次后负载仍然很低，
说明回位精度足够（最大偏差 **0.5%**），**不需要重新标定，也不需要微调姿态**。

---

### A.10 开机后 WiFi 连不上，但文件系统是好的

**症状**：绿灯常亮、板子有电，但局域网里找不到（ARP 表里连 MAC 都没有）。
重启、拔插电源都无效。

**根因**：NetworkManager 里那条 WiFi 配置（`netplan-wlan0-Web404`）失效或被丢掉了。
新的 cloud-init 配置不会自动重跑，所以它一直用不存在的配置去连。

**修复**：让 cloud-init 重新应用一次网络配置。关键是**改对地方**——
instance-id 来自内核命令行，不是 `meta-data`：

```
cmdline.txt:  ds=nocloud;i=<实例ID>        ← 改这里才有效
meta-data:    instance-id: <实例ID>        ← 单独改这里无效
```

改完这两个地方（保持一致）开机，cloud-init 会重新生成
`netplan-wlan0-<SSID>` 连接，一次就连上。

> **教训**：只看「`diag.log` 没生成」不能推断「系统没启动」。
> 如果触发机制本身没生效，脚本当然不会被调用。

**同时要查供电**：

```bash
vcgencmd get_throttled
```

`0x50000` = bit16「曾欠压」+ bit18「曾降频」。
开机瞬间的欠压足以让 brcmfmac 初始化失败，表现为「有电但没 WiFi」。
这类间歇性故障会伪装成「WiFi 坏了」或「卡坏了」，实际是电源不够。

### A.11 手臂坐标系的符号约定（实机标定，2026-12-12）

`arm_kinematics.py` 里的 `JOINT_LIMITS_DEG` 是**名义**值，真机的舵机方向可能相反。
这一节记录实测结论，改代码前先看这里。

**坐标系**（`frame: "base"`）：

```
+x = 机器人正前方（摄像头那一面）
+y = 机器人左侧
+z = 上
```

「向前 5 厘米」指的是沿 **+x** 平移，**与爪子朝向无关**（不是工具坐标系）。

**实测符号**：

| 项 | 结论 |
|---|---|
| `PAN_SIGN` | **−1**。pan 百分比增大时，两条臂俯视都是**顺时针**（手朝 −y）|
| `ARM_MIRROR_PAN` | **False**。两条臂转向一致，不需要按侧别镜像 |
| 肩部基准点 | 左臂 y=+0.1952，右臂 y=−0.1952（`SHOULDER_BASE_Y_RIGHT`）|

**踩过的坑**：`PAN_SIGN` 最初只加在正解上、逆解没加；逆解又写死用左臂的肩部基准点。
两者叠加导致横向指令"解不出来/方向相反"。**正解和逆解必须用同一套符号**。

**六向实测**（右臂，工作姿态下各 5cm）：

```
右 Δy=-0.043   左 Δy=+0.046   前 Δx=+0.045
后 Δx=-0.050   上 Δz=+0.058   下 Δz=-0.043
```

**为什么需要"工作姿态"**：收纳位（折叠）几乎贴在工作空间边界上，
横移/前伸大多不可达。扫描得到的工作姿态：

```
pan 50 · lift 35 · elbow 50 · wrist 60 · roll 50
→ 末端在肩高、肩前约 26cm，六向 ±5cm 全部可达
```

**反向投影保护**：目标不可达时逆解会投影到边界，投影结果可能把末端推向
**相反方向**（实测：请求向左 5cm、实际向右 5cm）。`move_delta` 现在会检查
`applied · requested < 0` 并直接拒绝，避免"说往左它往右"的静默反向。

**左右臂**：每条指令自带 `side`（`left`/`right`），服务端收到后先切臂再执行。
不要依赖"先切一个全局开关再发指令"——顺序错就会动错手。

## 附录 B：Mac 与树莓派差异对照

### B.1 代码层面的差异

| 项目 | Mac（之前） | 树莓派（之后） | 你的代码需要改吗 |
|---|---|---|---|
| 串口名 | `/dev/cu.usbmodem5B910437361` | `/dev/xlerobot_a`、`/dev/xlerobot_b` | 只改**启动参数**，不改代码 |
| 串口顺序 | 物理绑定，稳定 | **会换序** | 用 udev 符号链接解决 ✅ |
| 相机后端 | `CAP_AVFOUNDATION` | 自动走 V4L2 | **不用改**（代码有 `sys.platform` 判断）|
| 相机索引 | `head=2,left=0,right=1` | 会变，重新确认 | 只改**启动参数** |
| 相机路径 | 无 by-id 概念 | 有 `/dev/v4l/by-id/` | 可选优化 |
| 端口绑定 | `127.0.0.1` 够用 | **必须 `0.0.0.0`** | 只改**启动参数** |
| 依赖目录 | `.pydeps`（arm64 macOS） | 必须重装 | 重新装一次 |
| 启动方式 | 双击 `.command` | systemd | 写一个 service |
| 用户组权限 | 无此概念 | `dialout`/`video` | 系统配置，非代码 |

### B.2 已经跨平台写好的部分（**不用动**）

| 位置 | 说明 |
|---|---|
| `tools/xlbus.py:134` | 同时 glob 了 `cu.usbmodem*` / `ttyACM*` / `ttyUSB*` |
| `dashboard/backend.py:1553` | 串口扫描同样包含 `ttyACM*` |
| `dashboard/backend.py:1564` | `sys.platform == "darwin"` 分支，Linux 自动走默认后端 |
| `dashboard/avf_capture.py:37` | 同样有平台判断 |
| `dashboard/calibration.py` | 纯逻辑（读位置、算零偏、写 EEPROM），与操作系统无关 |

**结论：你的标定界面、滑块、范围计算、写零偏的流程，一行都不用改。**

### B.3 带宽账（为什么两路相机必须 MJPEG）

Pi 5 的 USB 2.0 通道实际约 280 Mbps。

| 格式 | 单路 640×480@30 | 两路合计 | 结果 |
|---|---|---|---|
| MJPEG | 16–32 Mbps | 32–64 Mbps | ✅ 占 20% |
| YUYV | 147 Mbps | 294 Mbps | ❌ 超限，掉帧/打不开 |

三路相机分配到不同控制器上（头部走 USB3 口，两路腕部走另一个口的 hub），互不抢占。

### B.4 推荐的接线拓扑

```
USB3 蓝口 ①  →  头部 C920（独占一条通道）
USB3 蓝口 ②  →  [hub] → 左腕 + 右腕（共用一条通道，必须 MJPEG）
USB2 黑口 ①  →  板 A（左臂 + 头）
USB2 黑口 ②  →  板 B（右臂 + 底盘）
Type-C        →  供电（**只能供电，不能接设备**）
```

**注意：Pi 5 的 USB-C 口没有数据功能。** 4 个设备必须全插在 4 个 USB-A 口上，
所以会**插满、没有余量**——这也是为什么系统必须在烧录时就配好 SSH。

---

## 附录 C：命令速查

### 日常

```bash
# 看服务
sudo systemctl status xlerobot-dashboard
journalctl -u xlerobot-dashboard -f

# 重启
sudo systemctl restart xlerobot-dashboard

# 手工前台跑（调试用，先停服务）
sudo systemctl stop xlerobot-dashboard
conda activate xlerobot
cd ~/robotics/XLeRobot-bringup
python dashboard/server.py --host 0.0.0.0 --port1 /dev/xlerobot_a \
  --port2 /dev/xlerobot_b --cameras head=0,left=2,right=4 --auto-connect
```

### 体检

```bash
# 供电
vcgencmd get_throttled
vcgencmd pmic_read_adc | grep -i ext5v

# 温度（装了散热器应该 <60°C）
vcgencmd measure_temp

# 内存
free -h

# 串口符号链接
ls -l /dev/xlerobot_*

# 相机
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext

# USB 拓扑和速度
lsusb -t

# 内核有没有报 USB 错误
dmesg | grep -iE "usb|voltage|over-current" | tail -30
```

### 关机

```bash
sudo shutdown -h now
```

---

## 完成标准（自查清单）

全部打勾才算真的搭好了：

- [ ] `python -V` 是 **3.12.x**（不是系统自带的 3.13）
- [ ] `python -c "from lerobot_robot_xlerobot import XLerobot"` 通过
- [ ] `ls -l /dev/xlerobot_*` 两个符号链接都在，**重启后仍然对**
- [ ] 三路相机都能出图，且**知道谁是谁**
- [ ] `vcgencmd get_throttled` 返回 **0x0**（而且是在三路相机 + 底盘转动时测的）
- [ ] Mac 浏览器 `http://xlerobot.local:8090` 能打开并操作
- [ ] 掰左臂时，面板上变的是 `left_arm_*`
- [ ] E-STOP 有效
- [ ] **拔掉 Mac 的 WiFi，机器人停住不动**
- [ ] `sudo reboot` 之后不做任何操作，浏览器直接能打开

---

## 下一步（这份文档之外的事）

系统跑起来之后，按这个顺序往下走：

1. **碰撞过滤**（第二层安全）：在你的 `backend.py` 命令链里，加"危险姿势表 + 往回收"
2. **底盘里程计**：舵机位置积分 + IMU，实现 `goto(x, y, θ)`
3. **测距传感器**：加 ToF 或 RealSense，做真正的自动避障
4. **采集数据 / 训练**：那时才需要切到 ZMQ host 模式或远程推理

需要哪一步的代码，随时说。
