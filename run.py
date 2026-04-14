from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import traceback

APP_TITLE = "PID反馈完整系统"


def _show_error_messagebox(title: str, message: str) -> None:
    # First choice: Tk message box.
    try:
        import tkinter as tk
        from tkinter import messagebox

        root = tk.Tk()
        root.withdraw()
        root.attributes("-topmost", True)
        messagebox.showerror(title, message)
        root.destroy()
        return
    except Exception:
        pass

    # Fallback: native Windows message box.
    try:
        import ctypes

        MB_ICONERROR = 0x10
        MB_TOPMOST = 0x00040000
        ctypes.windll.user32.MessageBoxW(0, str(message), str(title), MB_ICONERROR | MB_TOPMOST)
        return
    except Exception:
        pass

    # Last fallback: stderr.
    print(f"{title}\n{message}", file=sys.stderr)


def _build_missing_dep_message(exc: ModuleNotFoundError) -> str:
    mod = exc.name or str(exc)
    return (
        f"缺少依赖模块：{mod}\n\n"
        "请在当前 Python 环境安装依赖后重试：\n"
        "pip install numpy opencv-python pyserial pandas openpyxl matplotlib"
    )


def _maybe_relaunch_with_project_venv(root_dir: Path) -> bool:
    venv_python = root_dir / ".venv" / "Scripts" / "python.exe"
    if not venv_python.exists():
        return False

    try:
        current = Path(sys.executable).resolve()
        target = venv_python.resolve()
    except Exception:
        current = Path(sys.executable)
        target = venv_python

    if str(current).lower() == str(target).lower():
        return False

    if os.environ.get("PID_APP_RELAUNCHED") == "1":
        return False

    env = os.environ.copy()
    env["PID_APP_RELAUNCHED"] = "1"
    subprocess.Popen(
        [str(target), str(Path(__file__).resolve())],
        cwd=str(root_dir),
        env=env,
    )
    return True


def main() -> int:
    root_dir = Path(__file__).resolve().parent
    os.chdir(root_dir)
    if str(root_dir) not in sys.path:
        sys.path.insert(0, str(root_dir))
    if _maybe_relaunch_with_project_venv(root_dir):
        return 0

    try:
        from integrated_system.main_app import IntegratedPIDApp
    except ModuleNotFoundError as exc:
        _show_error_messagebox("启动失败", _build_missing_dep_message(exc))
        return 1
    except Exception:
        _show_error_messagebox("启动失败", f"程序导入失败：\n\n{traceback.format_exc()}")
        return 1

    try:
        app = IntegratedPIDApp(project_dir=root_dir)
        app.mainloop()
        return 0
    except Exception:
        _show_error_messagebox("启动失败", f"程序运行失败：\n\n{traceback.format_exc()}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
