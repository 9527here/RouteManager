"""升降位置参考轨迹。受限的是每个物理步的指令，实际响应由 PhysX 决定。"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class LiftLimits:
    # 隔离验收用的暂定值。复用既有 0.48 m / 4 s 平滑回零的峰值，待真机参数核对。
    speed: float = 0.18
    acceleration: float = 0.18
    deceleration: float = 0.18


class LiftMotion:
    def __init__(self, position, goal, dt, limits):
        self.position = position
        self.goal = goal
        self.velocity = 0.0
        self.dt = dt
        self.limits = limits

    def step(self):
        error = self.goal - self.position
        speed_up = self.limits.acceleration * self.dt
        slow_down = self.limits.deceleration * self.dt
        if abs(error) <= 1e-9 and abs(self.velocity) <= slow_down:
            self.position = self.goal
            self.velocity = 0.0
            return self.position

        # 走完这一物理步后，仍需留出 v² / (2a) 的减速距离。
        brake_speed = math.sqrt(
            slow_down**2 + 2 * self.limits.deceleration * abs(error)
        ) - slow_down
        preferred = math.copysign(min(self.limits.speed, brake_speed), error)
        if self.velocity > 0:
            low = max(0.0, self.velocity - slow_down)
            high = self.velocity + speed_up
        elif self.velocity < 0:
            low = self.velocity - speed_up
            high = min(0.0, self.velocity + slow_down)
        else:
            low, high = -speed_up, speed_up
        self.velocity = max(low, min(preferred, high))
        self.position += self.velocity * self.dt
        return self.position
