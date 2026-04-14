from __future__ import annotations

from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List
import csv


@dataclass
class LogRow:
    ts: str
    elapsed_s: float
    source_type: str
    initialized: int
    pid_enabled: int
    target_diameter_um: float
    target_single_rate: float
    total_droplets: int
    active_droplets: int
    single_count: int
    single_rate: float
    avg_diameter_um: float
    q1_ul_min: float
    q2_ul_min: float
    q3_ul_min: float
    q4_ul_min: float


class ControlDataLogger:
    def __init__(self, output_root: Path) -> None:
        self.output_root = output_root
        self.rows: List[LogRow] = []
        self.start_ts = datetime.now()

    def append(self, row: LogRow) -> None:
        self.rows.append(row)

    def _to_dict_list(self) -> List[Dict]:
        return [asdict(r) for r in self.rows]

    def save(self) -> Dict[str, str]:
        self.output_root.mkdir(parents=True, exist_ok=True)
        tag = self.start_ts.strftime("%Y%m%d_%H%M%S")
        csv_path = self.output_root / f"pid_feedback_log_{tag}.csv"
        xlsx_path = self.output_root / f"pid_feedback_log_{tag}.xlsx"
        png_path = self.output_root / f"pid_feedback_plot_{tag}.png"

        rows = self._to_dict_list()
        if not rows:
            return {"csv": "", "xlsx": "", "plot": ""}

        with csv_path.open("w", encoding="utf-8-sig", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

        xlsx_saved = ""
        try:
            import pandas as pd

            df = pd.DataFrame(rows)
            df.to_excel(xlsx_path, index=False)
            xlsx_saved = str(xlsx_path)
        except Exception:
            xlsx_saved = ""

        plot_saved = ""
        try:
            import matplotlib.pyplot as plt

            xs = [r.elapsed_s for r in self.rows]
            fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

            axes[0].plot(xs, [r.avg_diameter_um for r in self.rows], label="Avg Diameter (um)")
            axes[0].plot(xs, [r.target_diameter_um for r in self.rows], "--", label="Target Diameter")
            axes[0].set_ylabel("Diameter (um)")
            axes[0].legend(loc="best")
            axes[0].grid(True, alpha=0.3)

            axes[1].plot(xs, [r.single_rate for r in self.rows], label="Single Rate (%)")
            axes[1].plot(xs, [r.target_single_rate for r in self.rows], "--", label="Target Single Rate")
            axes[1].plot(xs, [r.q1_ul_min for r in self.rows], label="Q1")
            axes[1].plot(xs, [r.q2_ul_min for r in self.rows], label="Q2")
            axes[1].plot(xs, [r.q3_ul_min for r in self.rows], label="Q3")
            axes[1].set_xlabel("Time (s)")
            axes[1].set_ylabel("Rate / Percent")
            axes[1].legend(loc="best", ncol=3)
            axes[1].grid(True, alpha=0.3)

            fig.tight_layout()
            fig.savefig(png_path, dpi=140)
            plt.close(fig)
            plot_saved = str(png_path)
        except Exception:
            plot_saved = ""

        return {"csv": str(csv_path), "xlsx": xlsx_saved, "plot": plot_saved}

