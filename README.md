# ESP32-S3 radar and raw IQ SDR experiments

# ESP32-S3 雷达与原始 IQ 软件无线电实验

ESP32 radar and ESP32 SDR experiments on LCKFB-ESP32S3R8N8 boards: bistatic LFM radar with pulse compression, over-the-air time/frequency transfer, stepped-frequency ranging, and three-board VLBI-style closure.

This repository records 2.4 GHz ESP32-S3 radar and ESP32 SDR experiments on three LCKFB-ESP32S3R8N8 boards. Firmware from the open-source [NoModem](https://github.com/jonathanmuller/NoModem) project uses the ESP32-S3 Wi-Fi radio as a software-defined radio and captures raw IQ (raw I/Q) samples instead of ordinary Wi-Fi packets. The boards have independent crystals and onboard PCB antennas. Experiments ran from 2026-12-21 to 2026-12-23 (Asia/Shanghai). Firmware, host scripts, raw captures, and measured plots are included.

The radar work is a two-board bistatic radar: one board transmits a 20 MHz LFM radar waveform and the other receives it. Pulse compression runs on the board. Later captures include Doppler and range-Doppler plots. Human micro-Doppler was not separated from the empty room.

**What was measured**

- Two-board raw IQ link at 2480 MHz and 40 MS/s: a +1 MHz tone (CFO −2.7 kHz, NB-SNR 66.7 dB) and 1 Msps BPSK packets decoded as `NO-MODEM-S3-OK!` with CRC-8 pass and 0 bit errors (A→B SNR 29.5 dB, EVM 3.4%; B→A SNR 30.4 dB, EVM 3.0%).
- Two-board bistatic radar with a 20 MHz periodic LFM waveform at 2480 MHz, 40 MS/s, PRF 40 Hz. The two boards do not share a clock. Coherence is recovered in software by per-period complex normalization to the strongest compressed peak (the direct-path reference) plus sub-bin alignment. Live results at tx_gain 6, rx_gain 25: raw baseband SNR 25.47 dB; pulse-compressed direct-path SNR 47.61 dB; pulse compression PSLR 41.69 dB; 40.01 Hz (400/400 frames); phase jitter 2.566 rad before and 0.1142 rad after direct-path referencing; MTI static-clutter suppression 16.71 dB. Bistatic range resolution at 20 MHz is about 15 m.
- Over-the-air two-way time/frequency transfer over 274 bidirectional rounds. After compensating a 12.500 ns receive-timestamp quantization step, one-way ranging 1σ = 84.5 ps (2.54 cm), IQR 77.4 ps. Envelope TOA drift slope +0.8278 ppm and carrier CFO +0.8298 ppm agreed to −1.97 ± 5.93 ppb.
- Stepped-frequency ranging over 2402–2482 MHz (41 tones, 82 MHz): bistatic resolution 3.18 m (PSLR −11.67 dB), versus 14.05 m for a single 20 MHz LFM.
- Three-board VLBI-style closure at 2480 MHz with 20 MHz LFM.

**What was not achieved**

- Human micro-Doppler (hand wave, walking, breathing) could not be separated from the empty room.
- Three-board closure delay and closure phase did not go to zero.

For a side-by-side comparison with open-source ESP32 radar, ESP32 SDR, raw IQ, and Wi-Fi CSI/RSSI projects (NoModem, ESPARGOS/esp-sdr, EON23/espsdrtx, paoloinverse, esp-csi, espectre, RuView, pyespargos), see [docs/RELATED_WORK.md](docs/RELATED_WORK.md). For the 2026-12-25 three-board stationary 6-link ISM matrix and simultaneous 1-TX / 2-RX empty-room spur/drift study, see [02_bistatic_radar/three_board_20261225/README.md](02_bistatic_radar/three_board_20261225/README.md).

Cite this repository with [CITATION.cff](CITATION.cff). Licensed under AGPL-3.0 because the firmware depends on NoModem (AGPL-3.0).

![Share image: ESP32-S3 radar and raw IQ SDR experiments](docs/social-preview.png)

![Live ESP32-S3 pulse compression at 2480 MHz](02_bistatic_radar/results/live_raw_pulse_compression.png)

![Live ESP32-S3 bistatic range-Doppler capture](02_bistatic_radar/results/live_range_doppler.png)

![Over-the-air two-way time and frequency transfer](03_ota_sync/results/live_twtft_sync.png)

![82 MHz stepped-frequency range profile](04_stepped_freq/results/ism_range_profile.png)

![Three-board VLBI-style closure delay and phase](05_vlbi_closure/results/plots/fig3_closure_summary.png)

用三块 LCKFB-ESP32S3R8N8 开发板，基于开源项目 [NoModem](https://github.com/jonathanmuller/NoModem) 的原始 IQ 收发组件，做的一组 2.4 GHz ESP32 雷达和软件无线电实验：两板原始 IQ 链路、双基地雷达（双站雷达）、空口双向时间/频率传递、步进频测距、三板 VLBI 式闭合，以及人体多普勒的尝试。板上脉冲压缩和多普勒图都有记录。人体微多普勒没有从空房间里分开。

实验时间：2026-12-21 至 2026-12-23（上海时间）。

## 硬件

- 开发板：LCKFB-ESP32S3R8N8（ESP32-S3，8 MB Flash，8 MB PSRAM，USB-Serial/JTAG），板载 PCB 天线，各板晶振独立，没有共用时钟。
  - 板 A：MAC `d8:85:ac:df:6b:d8`
  - 板 B：MAC `d8:85:ac:df:68:50`
  - 板 C：MAC `d8:85:ac:df:73:44`（第三块板，VLBI 实验开始使用）
- 主机：Mac mini，通过 USB 串口控制板子。host 脚本里的串口默认值是当时 Mac 上的 `/dev/cu.usbmodem*`，换电脑要改。
- 射频：把 ESP32-S3 的 Wi-Fi 射频当作软件无线电（ESP32 SDR），通过 esp_sdr 以 40 MS/s、10 bit 收发原始 IQ（raw IQ / raw I/Q）。实验大多在 2480 MHz 进行。

## 目录结构

```
.
├── 01_sdr_demo/          两板原始 IQ 链路（单音、1 Msps BPSK）
│   ├── firmware/         sdr_demo 固件
│   ├── host/             run_rf_tests.py、serial_run.py
│   ├── results/          原始 IQ 采集（.bin）、图表、meta.json
│   └── README.md         English summary
├── 02_bistatic_radar/    双基地雷达 / 双站雷达 + 后续的直达波对消、人体多普勒尝试、夜间排查
│   ├── firmware/  host/  sim/  results/
│   ├── REPORT.md
│   ├── README.md                      English summary
│   ├── direct_cancel/                 直达波自适应对消（离线）
│   ├── quiet_baseline_20261222/       30 s 空房间基线
│   ├── exp2_human_doppler_20261222/   人体多普勒实验 2（空房间/挥手/走动/呼吸）
│   ├── overnight_opt_20261223/        夜间链路变弱排查
│   └── three_board_20261225/          三板静止 6 链路矩阵与 1 发 2 收同步诊断
├── 03_ota_sync/          空口双向时间/频率传递 + 载波相位相参
│   ├── firmware/  host/  sim/  results/  REPORT.md  README.md
├── 04_stepped_freq/      PLL 锁定范围 + 2.4 GHz ISM 步进频
│   ├── firmware/  host/  results/  README.md
├── 05_vlbi_closure/      三板 VLBI 式闭合
│   ├── firmware/  host/  results/  README.md
├── RELEASES.md           编译好的固件 bin 的说明和 SHA256（bin 本身不在仓库里）
├── LICENSE               AGPL-3.0
├── CITATION.cff          citation metadata
├── docs/RELATED_WORK.md     开源 ESP32 雷达 / SDR / 原始 IQ / CSI 项目对比
├── docs/social-preview.png  GitHub social preview image (1280×640)
└── README.md
```

原始数据总量约 15 MB，全部保留，没有排除的大文件。

## 各实验做了什么和结果

### 1. 两板原始 IQ 链路（`01_sdr_demo`，12-21，2 块板）

自己写了 sdr_demo 固件，在 2480 MHz、tx_gain 7、rx_gain 27 下，两块板之间做过空收发：
- A→B 单音：峰值在 +0.9973 MHz，CFO −2.7 kHz，NB-SNR 66.7 dB，BB-SNR 27.2 dB（`results/tone_rf_signal.png` 上的标注）。
- 1 Msps BPSK 数据包：A→B 和 B→A 都解出 `NO-MODEM-S3-OK!`，CRC-8 通过，0 误码。A→B SNR 29.5 dB、EVM 3.4%；B→A SNR 30.4 dB、EVM 3.0%（`results/bpsk_packet_rx.png`）。

说明这块板可以不走 Wi-Fi 协议，直接收发自定义 IQ 波形。后面的实验都建立在这一步上。

另外编译过 NoModem 自带的 `cell_scan`，但没有它在板上运行或扫到 LTE 小区的记录。

### 2. 双基地雷达 / 双站雷达（`02_bistatic_radar`，12-22 凌晨，2 块板）

2480 MHz，40 MS/s，20 MHz 周期 LFM（N=1024），PRF 40 Hz。脉冲压缩在板上做，每帧输出 64 个距离格。两板晶振独立，靠逐周期的直达波复数归一化和亚格对齐，在软件上实现相参。实测（tx_gain 6，rx_gain 25）：

| 指标 | 结果 |
|---|---|
| 原始基带 SNR | 25.47 dB |
| 脉冲压缩后直达波 SNR | 47.61 dB |
| 脉冲压缩 PSLR | 41.69 dB（仿真 38.45 dB） |
| 帧率 | 40.01 Hz（400/400 帧） |
| 相位抖动，直达波参考前 → 后 | 2.566 → 0.1142 rad |
| MTI 静态杂波抑制 | 16.71 dB |

空房间里有一个 ±13.3 Hz 的杂散，约 −48 dB，来源不明。20 MHz 带宽下双站距离分辨率约 15 m。详见 [REPORT.md](02_bistatic_radar/REPORT.md)。

### 3. 空口双向时间/频率传递和载波相位相参（`03_ota_sync`，12-22 下午，2 块板）

双向乒乓 LFM 握手（N=1024，20 MHz，回转 1.5 ms），2480 MHz，274 轮。
- 接收时间戳里有一个固定的 12.500 ns 量化台阶（80 MHz 基带时钟）。补偿后，单向测距 1σ = **84.5 ps（2.54 cm）**，IQR 77.4 ps。
- 频率传递：包络 TOA 漂移斜率 +0.8278 ppm，载波 CFO +0.8298 ppm，相差 −1.97 ± 5.93 ppb。
- 默认的收发切换会重调 PLL，打乱载波相位。设 `esp_sdr_turn_retune = false` 后：单板收发切换相位重复性 1.47°（重调时 65.29°）；双向互易相位闭合 2.69°（默认重调时 101.9°）。
- 开环相位预测：20–40 ms 时 2 阵元波束合成效率 99.5%；60 ms 时 8 阵元 91.5%；200 ms 时降到 17.1%。这些是按预测误差算出来的效率，没有实际搭过多板阵列。

详见 [REPORT.md](03_ota_sync/REPORT.md)。

### 4. PLL 锁定范围和步进频（`04_stepped_freq`，12-22 傍晚，2 块板）

这个实验没有单独的报告，数字来自 `results/summary_metrics.json` 和图表。
- PLL 锁定范围（只收扫描）：板 A 1840–2786 MHz 连续；板 B 1847–2209 和 2216–2791 MHz，2210–2215 MHz 有缺口。两板都能直接用的范围是 2216–2786 MHz。
- 射频链路验证：2275、2355、2380、2750 MHz 收到了；2550 MHz 只有板 B 收到 2 次；2210 MHz 以下没有验证到射频链路。
- ISM 步进频：2402–2482 MHz，步进 2 MHz，41/41 个频点，总带宽 82 MHz。
  - 单频点内相位 std 中位 1.0°。跨频点单向原始相位 std 中位 61.88°，正反两向相加（互易）后降到 6.51°。
  - 线性拟合对应单向群时延 3.68 ns；偏离直线的残差 std 14.91°。
  - 双站距离分辨率：单 20 MHz LFM 14.05 m；82 MHz 互易步进频 3.18 m（PSLR −11.67 dB）；Hann 窗 5.27 m；拼接 82 MHz 直达路径 3.04 m。
  - `ism_range_profile.png` 下半部分的“双目标分辨”是注入的合成回波，不是实测目标。

### 5. 三板 VLBI 式闭合（`05_vlbi_closure`，12-22 晚上，3 块板）

这个实验没有单独的报告。三块板轮流发射，另外两块同时接收（2480 MHz，20 MHz LFM，tx_gain 8，tr_retune 0）。下面是 `host/make_plots.py` 画 `results/plots/fig3_closure_summary.png` 时算出的值（去掉了偏离中位数 4 ns 以上的点）：

| 试验 | 闭合时延（理想值 0） | 闭合相位（理想值 0） |
|---|---|---|
| Trial 1 | +19.70 ± 0.60 ns | — |
| Trial 2 | +2.79 ± 0.56 ns | −26.3 ± 3.5° |
| Trial 3 | −1.38 ± 0.45 ns | −22.4 ± 4.1° |
| Trial 2 直接原始 IQ 互相关 | +2.75 ns | −29.3° |

Trial 2 三条基线的原始 IQ 互相关：BC 0.9498，CA 0.9775，AB 0.9264。

**闭合时延和闭合相位都没有归零**，Trial 2 和 Trial 3 的闭合时延符号相反，原因还没有查清。`host/analyze_vlbi_closure.py` 不做上面的离群点剔除，直接运行得到的闭合量差别很大，看结果时以图和 `make_plots.py` 的口径为准。

### 6. 雷达后续：直达波对消、人体多普勒、夜间排查（`02_bistatic_radar`，12-22 深夜至 12-23 凌晨）

- **直达波自适应对消**（`direct_cancel/`，离线，用已存的静态房间数据）：距离格 +1 的残差（相对直达波）原始 −1.6 dB，MTI −33.6 dB，MTI + 多普勒选择性 ECA −39.2 dB，逐帧 ECA −54.7 dB。逐帧 ECA 会把邻近的运动回波一起消掉（合成回波检查）。NOTE 原文：以上不构成目标检测。
- **空房间基线**（`quiet_baseline_20261222/`）：30 s，1199 帧，最后一帧被 task watchdog 截断。
- **人体多普勒实验 2**（`exp2_human_doppler_20261222/`）：空房间、连续挥手、走动、坐着呼吸四段。
- **夜间排查**（`overnight_opt_20261223/`）：夜里 2480 MHz、tx_gain 6 时直达波很弱。扫频发现低频更强（A→B 峰值中位：2402 约 16.2，2480 约 7.3）。2402 MHz、rx22、tx10 时 30 s 峰值中位 34.99，无削顶；2480 MHz、rx25、tx10 时 22.2。

**人体多普勒没有测出来。** 对四段数据做了陷波、相邻单元相减、恢复幅度等再处理，都没能把挥手、走动、呼吸和空房间分开。0.93 Hz 的慢变化在空房间里也有，不能算人体检测。还没有在更强的设置下重做人体动作。直达波为什么从约 45 掉到约 6，原因仍未确定。详见 [overnight_opt_20261223/NOTE.md](02_bistatic_radar/overnight_opt_20261223/NOTE.md)。

## 还没做成或没查清的

1. 人体微多普勒还没测出来，需要在 2402 + tx10 或 2480 + tx10 下重做。
2. 直达波变弱的原因未查明。
3. 三板闭合时延和闭合相位有系统偏差，没有归零。
4. 30 s 采集末尾会触发 task watchdog 复位。
5. 2210 MHz 以下（含 LTE 频段）没有验证到射频链路。

## 构建固件

依赖：
- ESP-IDF **v6.1.1**（实验时用的版本）
- [NoModem](https://github.com/jonathanmuller/NoModem)，固定在 commit `445aef72bcbe0102623b29ad655ddbb141cb01c4`

```bash
git clone https://github.com/jonathanmuller/NoModem third_party/NoModem
git -C third_party/NoModem checkout 445aef72bcbe0102623b29ad655ddbb141cb01c4

. $IDF_PATH/export.sh          # ESP-IDF v6.1.1
cd 02_bistatic_radar/firmware  # 其他实验同理
idf.py set-target esp32s3
idf.py build
idf.py -p <串口> flash
```

固件的 `CMakeLists.txt` 默认到 `../../third_party/NoModem/components` 找 NoModem 组件。NoModem 放在别处时，设置环境变量 `NOMODEM_DIR` 指向 NoModem 仓库根目录。仓库里附带了当时生成的 `sdkconfig`。

在 ESP-IDF v6.1.1 + 上述 NoModem commit 下，五个固件都用默认相对路径编译通过。

host 和仿真脚本需要 Python 3、numpy、scipy、matplotlib，连板子的脚本还需要 pyserial。脚本里的路径已改成相对路径；输出目录默认在各实验的 `results/` 下，部分脚本可以用环境变量覆盖（`RF_OUTDIR`、`RADAR_OUTDIR`、`OTA_SYNC_OUT`、`STEPPED_FREQ_OUT`）。`direct_cancel/explore*.py` 要从 `02_bistatic_radar/` 目录运行。

射频提醒：实验在 2.4 GHz ISM 频段进行。换频段或加大功率前，请确认当地无线电法规。

## 依赖和许可证

- 本仓库使用 **GNU AGPL-3.0**，全文见 [LICENSE](LICENSE)。
- 所有固件都链接 NoModem 的 `esp_sdr` / `sdr_os` 组件。NoModem 使用 AGPL-3.0，所以本仓库也用 AGPL-3.0。
- NoModem 组件没有复制进本仓库，构建时按上面的步骤单独克隆。NoModem 的 `private/` 目录没有包含在内。

## 致谢

- [NoModem](https://github.com/jonathanmuller/NoModem)：把 ESP32-S3 的 Wi-Fi 射频当成 SDR，提供原始 IQ 收发组件。
- [ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr)：NoModem 的原始 IQ 引擎来自这个项目。
- 双基地雷达参考了 [KrakenSDR / Heimdall](https://github.com/krakenrf/heimdall_daq_fw)、[gr-radar](https://github.com/kit-cel/gr-radar) 和 [esp-csi](https://github.com/espressif/esp-csi)，见雷达报告第 1 节。
