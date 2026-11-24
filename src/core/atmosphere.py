"""US Standard Atmosphere 1976 pressure, shared by the host-side allocator.

Constants and geometric/geopotential conversion match native/plant.cpp.
Source: https://ntrs.nasa.gov/citations/19770009539
"""

from math import exp


def standard_pressure(altitude_m: float) -> float:
    height = max(float(altitude_m), 0.0)
    geopotential = 6356766.0 * height / (6356766.0 + height)
    bases = (0, 11000, 20000, 32000, 47000, 51000, 71000)
    lapse = (-0.0065, 0, 0.001, 0.0028, 0, -0.0028, -0.002)
    temperature = (288.15, 216.65, 216.65, 228.65, 270.65, 270.65, 214.65)
    pressure = (101325, 22632.06, 5474.889, 868.0187, 110.9063, 66.93887, 3.956420)
    index = min(sum(geopotential >= value for value in bases) - 1, len(bases) - 1)
    delta = geopotential - bases[index]
    if lapse[index] == 0:
        return pressure[index] * exp(-9.80665 * delta / (287.05287 * temperature[index]))
    ratio = (temperature[index] + lapse[index] * delta) / temperature[index]
    return pressure[index] * max(ratio, 1e-6) ** (-9.80665 / (lapse[index] * 287.05287))
