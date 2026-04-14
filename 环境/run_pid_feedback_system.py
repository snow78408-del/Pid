from __future__ import annotations

from pathlib import Path
import sys


def main() -> None:
    env_dir = Path(__file__).resolve().parent
    project_dir = env_dir.parent

    # Make project package importable when launching from 环境 folder.
    sys.path.insert(0, str(project_dir))

    from integrated_system.main_app import IntegratedPIDApp

    app = IntegratedPIDApp(project_dir=project_dir)
    app.mainloop()


if __name__ == "__main__":
    main()
