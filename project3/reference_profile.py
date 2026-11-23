"""Smooth *control* representation used by the offline feasibility checker.

This does not interpolate endpoint positions. A bounded nonlinear numerical
fit selects thrust-angle coefficients and a throttle dip; dynamics determine
the trajectory. Neither of the closed-loop Project 3 guidance laws uses this.
"""

from math import comb, cos, pi, sin


def thrust_at(time_s, profile):
    duration = profile["duration_s"]
    if not 0 <= time_s <= duration + 1e-8:
        raise ValueError("Reference queried outside its fixed horizon")
    s = min(1.0, max(0.0, time_s / duration))
    coefficients = profile["angle_coefficients_rad"]
    degree = len(coefficients) - 1
    angle = sum(value * comb(degree,k) * s**k * (1-s)**(degree-k) for k,value in enumerate(coefficients))
    magnitude = profile["force_max_n"] * (1-profile["throttle_dip"] * sin(pi*s)**2)
    return magnitude*cos(angle), 0.0, magnitude*sin(angle)


def rk4_time_varying(state, time_s, dt, profile, config):
    from .reference_dynamics import derivative

    def shift(rate, fraction):
        return tuple(x+dt*fraction*dx for x,dx in zip(state,rate))

    a=derivative(state,thrust_at(time_s,profile),config)
    b=derivative(shift(a,.5),thrust_at(time_s+dt/2,profile),config)
    c=derivative(shift(b,.5),thrust_at(time_s+dt/2,profile),config)
    d=derivative(shift(c,1),thrust_at(time_s+dt,profile),config)
    return tuple(x+dt*(da+2*db+2*dc+dd)/6 for x,da,db,dc,dd in zip(state,a,b,c,d))
