# ESP-NOW LiDAR

用两块 ESP32-S3 把 STL-50B2 的扫描帧传回电脑。电脑可同时以约 10 Hz 发回速度和转向请求。雷达端预留 UART2，供 STM32 接收指令和返回状态。

**v0.1.0-rc1 · 台架验证版**　两端应用已通过 ESP-IDF 6.1 编译和镜像校验。电脑端已用真实雷达记录及模拟串口验证。新版加密双向链路、实际无线控制频率及 STM32 动作尚未上板验收。

```text
STL-50B2 ── 230400 ──► A · ESP32-S3 ── 9 × 47 B + 4 B ──► B · ESP32-S3 ── 460800 ──► PC
STM32    ◄─ 115200 ──► A             ◄── 控制 / 回执 ────► B            ◄── 10 Hz ─── PC
```

## 入门

1. 准备两块 ESP32-S3（样机为 16 MB Flash，DIO），使用 ESP-IDF 6.1 终端。两板必须在同一个工程目录中使用同一份本地配对文件构建。把下方两个参数替换为 A、B 实际的 STA MAC。
2. 在项目根目录执行以下命令，只编译应用。A 负责雷达和 STM32，B 连接电脑。程序启动时核对本机 MAC。生成的头文件和固件都含有私有密钥，请勿上传。

```sh
python pair.py <A_STA_MAC> <B_STA_MAC>
idf.py -B build-A -D SDKCONFIG=sdkconfig.A -D BOARD_ROLE=A app
idf.py -B build-B -D SDKCONFIG=sdkconfig.B -D BOARD_ROLE=B app
```

3. 使用完整 ESP-IDF 工程时，可将两条命令末尾的 `app` 改为 `build` 生成引导程序、分区表和应用。只在确认板型、串口和分区配置后部署。不要与历史六帧固件混用。
4. 接线与控制协议见 [硬件和协议](docs/protocol.md)。先断开电机驱动，保持两个方向量为零。把 `COMx` 换成 B 板的端口，选择不存在的输出文件名。

```sh
python -m pip install -r pc/requirements.txt
python pc/bridge.py COMx --seconds 10 --out scan.bin
```

程序一边写入零速心跳，一边保存通过 CRC 的 47 字节雷达帧。控制测试需专用解析器，普通模式不发指令时 B 板只输出点云，前提是 STM32 不主动发状态。默认 10 秒窗口外追加 3 次停止请求。用 `python tests/test_bridge.py -v` 跑离线测试。

## 为什么默认九帧

下图来自**历史广播诊断版**。固定信道 6，从每包 4 帧到 12 帧依次各测 60 秒。9 帧档提交 2,396 包，B 端全部匹配，另有 7 包在 A 端忙时跳过。按全部 2,403 包计，缺包率为 0.2913%，首帧至电脑收到诊断记录的 P95 为 36.025 ms。6 帧延迟更低，12 帧缺包更少。九帧是本次折中选择。

![历史实测包长、首帧延迟和丢包率](docs/curves.svg)

新版改为加密单播，增加控制回执和可替换的单包缓冲。历史曲线只用来选择初始参数。实机验收时应同步记录点云缺口、指令序号、两级回执、时延分布和断联停车时间。

- [九档实测](data/aggregation-4-12.csv) · [较早的五档测试](data/aggregation-3-7.csv) · [天线调整后七档测试](data/aggregation-4-10.csv)
- [三米有隔断环境的天线对照](data/antenna.csv) · [分档统计方法、已知限制与验收](docs/validation.md)

公开资料仅保留汇总和代码。仓库不包含设备配对材料、私有镜像、原始空间点云和电脑日志。

## 许可证

本项目采用 [MIT License](LICENSE)。Copyright (c) 2026 protein-zzy.
