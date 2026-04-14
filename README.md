# PID反馈完整系统

本目录实现了基于视觉识别的微流控 PID 反馈闭环控制，并按需求拆分为独立层级：

- 视觉层：`integrated_system/vision_engine.py`
- 控制层：`integrated_system/pid_logic.py`
- 泵适配层：`integrated_system/pump_adapters.py`
- 通信层：`integrated_system/communication.py`
- 协议层（TS）：`integrated_system/ts_protocol.py`
- GUI编排层：`integrated_system/main_app.py`

## 在本文件夹运行

在 `pid反馈完整系统` 当前目录直接运行：

```powershell
.\run.ps1
```

或：

```powershell
python .\run.py
```

双击启动（推荐）：

```bat
run.bat
```

以上入口会自动调用 `环境` 子目录的虚拟环境与启动流程（若未创建虚拟环境会先初始化）。

## 核心重构点

1. 通信层与业务层解耦：
   - `Transport` 抽象统一通信行为。
   - 当前默认实现为 `SerialTransport`（8E1/1200 支持）。
   - 未来可新增 TCP/USB/自定义总线实现并通过 `register_transport()` 注入。

2. 泵适配层可替换：
   - `PumpAdapter` 为统一泵接口。
   - 内置 `TSPumpAdapter`（真泵）与 `MockPumpAdapter`（仿真）。
   - 可通过 `register_pump_adapter()` 接入其他品牌泵。

3. 视觉识别复用参考算法：
   - 自动发现 `droplet_tracking_*` 参考脚本并复用其中检测函数。
   - 增加轨迹确认门槛，降低无液滴/噪声时的虚假累积计数。

## 真泵连接参数（TS）

- 波特率：1200
- 数据位：8
- 校验位：E（偶校验）
- 停止位：1
- 地址：1~31（默认 1）

> 仅在“实时视频”模式下启用初始化与 PID 下发；“本地视频”模式只做识别与显示。
