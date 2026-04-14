# PID反馈完整系统 - 环境目录

此目录用于管理项目运行环境与启动入口。

## 文件说明

- `requirements.txt`: 运行依赖
- `setup_env.ps1`: 创建虚拟环境并安装依赖（虚拟环境位置：`环境/.venv`）
- `start.ps1`: 使用 `环境/.venv` 启动 GUI 系统
- `run_pid_feedback_system.py`: 启动入口（会自动将项目根目录加入 `sys.path`）

## 首次使用

```powershell
cd .\环境
.\setup_env.ps1
.\start.ps1
```

## 手动方式

```powershell
cd .\环境
.\.venv\Scripts\python.exe run_pid_feedback_system.py
```
