# AGENTS.md — AKA-00 TennisRobot (`akars`) 协作与开发指南

本文件面向所有协作者与 AI 编码助手，进仓前请先读完本页，严格遵守全部硬件安全红线与实车调参规范。

---

## 1. 分支与历史索引

| 分支名 | 内容说明 |
|---|---|
| `main` / `race` / `backup-original` | 原厂 + 比赛期 TPU/YOLOv8 基线（`2082228`），完整历史永久保留 |
| `archive/opt-speed-acc-wip` | 早期多线程摄像头实验代码（`old-opt-speed-acc-camera-thread-wip`）归档 |
| `feat/pure-vision-v28` | **当前主线（v28）**：纯色高速视觉（无 TPU）+ 6cm 针孔测距抓球 + 统一高抬持球放桶 + 死代码清理 + 离线评测工具 |

> 大体积镜像（`deploy/*.img`）与板端 sysroot（`toolchains/board-sysroot/`）不入 Git，通过团队共享盘传递；源码、配置、脚本、标定 PNG 与运行日志全部通过 Git 同步。

---

## 2. 硬件与安全红线（严禁违反）

1. **硬件平台**：
   - 主控：LicheeRV Nano（SG2002 RISC-V64 musl，ChenlongOS BusyBox Linux）
   - 摄像头：`/dev/cvi-usb-camera0`（Planar I422 `640×360`）
   - 底盘电机：`/dev/ttyS1`（ESP32-C3，115200 8N1 `AA 55` 协议，`speed_scale=50, min_speed=22`）
   - 3-DOF 机械臂：`/dev/ttyS2`（ZP10D/ZP10S，115200 8N1 半双工 ASCII）
2. **机械臂不可触碰红线（`src/hw/arm.rs` & `[arm]`）**：
   - `grab_to_carry()` 舵机运动与稳定延时严格保持原厂 **`1000 / 1500 / 1000 / 1200 ms`**，一字不得缩水。
   - 舵机运动中途**严禁发送 `PRAD` 打断动作**，只在抬臂完成后读一次 `#002PRAD!` 判定持球/空爪。
   - 统一采用原厂高抬位 **`(servo0_ready=150.0, servo1_ready=95.0)`** 兼作待抓与持球位：找桶/追桶全程不动大臂小臂；无盲转，不在抓球点倒退（仅空爪与放桶离开桶沿时倒退）。
3. **无串口实车工作流**：
   - 量产底板未引出 LicheeRV Nano `UART0 (A16/A17)`，**不要尝试接串口调试**。
   - 拔插 SD 卡前务必先断电或安全弹出；如使用 USB-TTL 测其他排针，**严禁接 VCC**，仅共地 GND + 3.3V TX/RX。

---

## 3. 目录与模块职责（`akars/src/`）

- `src/hw/{linux,pinmux,serial,motor,arm,camera}.rs`：底层驱动
- `src/vision.rs`：256×256 `(U,V)` BT.601 预计算 LUT + 2×2 精确 HSV 校验 + 零堆分配 4-连通域并查集 + 面积/长宽比/实心度/ROI/顶边杂物过滤
- `src/control/tracker.rs`：6cm 网球针孔测距 `z = (camera_focal_px * ball_diameter_cm) / sqrt(w*h)`、远/中距常数 + 近距 `inverse`/`linear` 双曲线减速、宽直线走廊 `±130px` + 两段柔和原地对准（`34 → 26`，退出于 `±55px`）
- `src/control/grab.rs`：距离门控 `z_grab_cm = 16.0cm` + 一步抓球 + 空爪后退 `250ms` 触发 2 秒降速找球
- `src/control/bucket.rs`：抓球后直接原地慢转找红桶 → 高速比例追桶 → 居中对准且 `area >= 0.80` 只松爪放球 → 倒退 `600ms`
- `src/robot.rs` / `src/main.rs` / `src/config.rs`：6 步主循环（`15ms` 帧间隔防 USB `EIO`、`120ms` 闪丢不急刹）、CLI（`hunt/calib/sample/armtest/motortest`）、`/root/CALIBRATE` 免串口静音标定
- `tools/eval_vision.py`：**离线视觉回测脚本**（改任何颜色/形状阈值前必须先跑！）
- `tools/sd/{write_part2_fast.ps1,read_calib_sd.ps1}`：3 秒直刷 SD 卡分区 2（含 100MB SHA-256 校验）与拉取 `/root/run.log`
- `tools/calib_samples/`：8 张真机镜头标定原图（`calib_01~09.png`）
- `docs/run_logs/` & `docs/config_history/`：历史实车日志与 `v21 ~ v28` 配置快照

---

## 4. 常用开发、验证与刷机命令

### 4.1 主机单元测试（19 项）
```bash
cargo +stable-x86_64-pc-windows-gnu test -- --test-threads=1
```

### 4.2 离线视觉阈值回测（上车前必跑）
```bash
python tools/eval_vision.py
```
> 对比实拍 8 张标定原图基准：**4 张含球图（`calib_01/02/03/09`）全命中 + 4 张含桶图（`calib_04/05/07/08`）全命中，共 8/8 零误检**（可运行 `python tools/eval_vision.py --config docs/config_history/akars_v27.toml` 直观对比 v27 为什么漏检）。严禁一次同时收紧多个视觉参数导致真目标漏检。

### 4.3 交叉编译 RISC-V release（LicheeRV Nano）
```bash
CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER="$LOCALAPPDATA/Temp/riscv-linker-shim.cmd" \
  cargo +stable-x86_64-pc-windows-gnu build --release --target riscv64gc-unknown-linux-musl
```

### 4.4 3 秒刷写 SD 卡分区 2 & 拉取实车日志
1. 用 `debugfs` 将新编译的 `akars` 与 `akars.toml` 更新进 100MB ext4 镜像（注意先 `cd /root` 防路径错位），执行 `e2fsck -fy` + `e2fsck -fn`（必须返回 `0`）并导出校验 SHA-256。
2. 写入 SD 卡分区 2（自动整分区 100MB SHA-256 回读校验）：
   ```powershell
   powershell -ExecutionPolicy Bypass -File tools\sd\write_part2_fast.ps1
   ```
3. 实车跑完后拉取 `/root/run.log`：
   ```powershell
   powershell -ExecutionPolicy Bypass -File tools\sd\read_calib_sd.ps1
   ```
   将日志按版本号命名存入 `docs/run_logs/run_log_vXX.txt` 并同步团队。

---

## 5. 双人协作纪律

1. **自然分工**：
   - **视觉与标定**：`src/vision.rs` + `akars.toml` `[ball]/[bucket]` + `tools/eval_vision.py`（离线先验证再上车）。
   - **运动与控制**：`src/control/{tracker,grab,bucket}.rs` + `src/robot.rs` + `akars.toml` `[chassis]/[grab]`。
   - **只读保护区**：`src/hw/arm.rs` 和 `[arm]` 任何修改必须双方确认。
2. **单变量调参**：每次上车只改一类变量（视觉阈值与运动控制分开改），改完同步更新 `robot.rs` 启动日志版本号（如 `v28 -> v29`），拉回日志配对存档。
3. **调参优先改 `akars.toml`**：仅改参数时无需重新编译 Rust，直接替换镜像里的 `/root/akars.toml` 即可 3 秒上车对比。
