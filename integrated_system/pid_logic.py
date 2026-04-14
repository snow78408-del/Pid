from __future__ import annotations

from dataclasses import dataclass

from .pump_adapters import PumpFlowState, PumpInitConfig


@dataclass
class TargetConfig:
    target_diameter_um: float
    target_single_rate: float


@dataclass
class PIDConfig:
    kp: float = 0.03
    ki: float = 0.002
    kd: float = 0.001
    output_min: float = -5.0
    output_max: float = 5.0


@dataclass
class FlowLimitConfig:
    q3_min: float = 1.0
    q3_max: float = 200.0
    ratio_min: float = 0.01
    ratio_max: float = 10.0
    ratio_step: float = 0.1


@dataclass
class MetricSnapshot:
    total_droplets: int
    single_count: int
    single_rate: float
    avg_diameter_um: float


class PID:
    def __init__(self, cfg: PIDConfig) -> None:
        self.cfg = cfg
        self.integral = 0.0
        self.prev_error = 0.0
        self.initialized = False

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = 0.0
        self.initialized = False

    def update_by_error(self, error: float, dt: float) -> float:
        dt = max(1e-3, float(dt))
        self.integral += error * dt
        derivative = 0.0
        if self.initialized:
            derivative = (error - self.prev_error) / dt
        self.prev_error = error
        self.initialized = True

        out = (
            self.cfg.kp * error
            + self.cfg.ki * self.integral
            + self.cfg.kd * derivative
        )
        if out > self.cfg.output_max:
            out = self.cfg.output_max
        if out < self.cfg.output_min:
            out = self.cfg.output_min
        return out


class DualLoopFlowController:
    """
    Two-loop controller from requirement:
    1) Diameter loop: adjust Q3 with PID.
    2) Single-rate loop: keep Q1+Q2 const, increase Q2/Q1 ratio when target > current.
    """

    def __init__(
        self,
        target: TargetConfig,
        init_cfg: PumpInitConfig,
        pid_cfg: PIDConfig | None = None,
        limit_cfg: FlowLimitConfig | None = None,
    ) -> None:
        self.target = target
        self.q12_total = float(init_cfg.q12_total_ul_min)
        self.ratio = float(init_cfg.q2_q1_ratio)
        self.q3 = float(init_cfg.q3_ul_min)
        self.q4 = float(init_cfg.q4_ul_min)
        self.pid = PID(pid_cfg or PIDConfig())
        self.limits = limit_cfg or FlowLimitConfig()

    def _compose_q1_q2(self) -> tuple[float, float]:
        q1 = self.q12_total / (1.0 + self.ratio)
        q2 = self.q12_total - q1
        return q1, q2

    def step(self, metrics: MetricSnapshot, dt: float) -> PumpFlowState:
        if metrics.total_droplets <= 0:
            q1, q2 = self._compose_q1_q2()
            return PumpFlowState(q1, q2, self.q3, self.q4)

        # Requirement mapping:
        # target < measured -> increase Q3
        # target > measured -> decrease Q3
        diameter_error = metrics.avg_diameter_um - self.target.target_diameter_um
        delta_q3 = self.pid.update_by_error(diameter_error, dt)
        self.q3 = self.q3 + delta_q3
        self.q3 = min(self.limits.q3_max, max(self.limits.q3_min, self.q3))

        if self.target.target_single_rate > metrics.single_rate:
            self.ratio = self.ratio + self.limits.ratio_step
            self.ratio = min(self.limits.ratio_max, max(self.limits.ratio_min, self.ratio))

        q1, q2 = self._compose_q1_q2()
        return PumpFlowState(q1, q2, self.q3, self.q4)

