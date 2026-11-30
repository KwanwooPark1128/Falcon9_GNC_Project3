"""Closed-form horizontal reference with zero terminal acceleration."""

from math import cos, radians, sin


class HorizontalReference:
    def __init__(
        self,
        estimate,
        terminal_time_s,
        initial_force_up_n,
        initial_drag,
        attitude_deg,
        target_position,
        target_velocity,
    ):
        self.epoch = estimate.time_s
        self.duration = terminal_time_s - self.epoch
        _, pitch, yaw = map(radians, attitude_deg)
        axis = (cos(pitch) * sin(yaw), cos(pitch) * cos(yaw), sin(pitch))
        if self.duration <= 0 or axis[2] <= 0:
            raise ValueError(
                "Horizontal shaping requires a future epoch and an upward initial axis"
            )
        coefficients = []
        for j in range(2):
            r = estimate.position_enu_m[j]
            v = estimate.velocity_enu_mps[j] * self.duration
            acceleration = initial_force_up_n * axis[j] / (estimate.mass_kg * axis[2])
            a = (acceleration + initial_drag[j]) * self.duration**2
            dr = target_position[j] - r - v - a / 2
            dv = target_velocity[j] * self.duration - v - a
            da = -a
            coefficients.append(
                (
                    r,
                    v,
                    a / 2,
                    10 * dr - 4 * dv + da / 2,
                    -15 * dr + 7 * dv - da,
                    6 * dr - 3 * dv + da / 2,
                )
            )
        self.coefficients = tuple(coefficients)

    def sample(self, time_s):
        s = min(1.0, max(0.0, (time_s - self.epoch) / self.duration))
        positions, velocities, accelerations = [], [], []
        for c0, c1, c2, c3, c4, c5 in self.coefficients:
            positions.append(c0 + s * (c1 + s * (c2 + s * (c3 + s * (c4 + s * c5)))))
            velocities.append(
                (c1 + s * (2 * c2 + s * (3 * c3 + s * (4 * c4 + s * 5 * c5)))) / self.duration
            )
            accelerations.append(
                (2 * c2 + s * (6 * c3 + s * (12 * c4 + s * 20 * c5))) / self.duration**2
            )
        return positions, velocities, accelerations
