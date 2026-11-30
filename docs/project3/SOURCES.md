# Sources and adopted assumptions

Executable values and source IDs are centralized in [benchmark.json](../../project3/config/benchmark.json).
The [problem definition](PROBLEM.md) separates source data, derived quantities and project choices.

## References

| ID | Source and location | Use |
|---|---|---|
| [1] CRS11_DATA | [shahar603, Telemetry-Data, CRS-11 JSON](https://github.com/shahar603/Telemetry-Data/tree/b245d3b81aa36b7941ec10f3f4b508999d106a6d/SpaceX%20CRS-11/JSON), commit b245d3b…; events.json, stage1_raw.json, analysed.json | Event interval and processed starting geometry; webcast-derived rather than onboard telemetry |
| [2] SPACEX2025 | [SpaceX, Falcon User’s Guide, May 2025](https://www.spacex.com/assets/media/falcon-users-guide-2025-05-09.pdf), Table 2-1, printed p.9 (PDF p.20) | Current M1D sea-level capability, 108,300–190,000 lbf |
| [3] JUNG2024 | [Jung et al., Model Predictive Guidance for Fuel-Optimal Landing of Reusable Launch Vehicles, arXiv v1 (2024)](https://arxiv.org/pdf/2405.01264v1), Table 1; Eqs.2,13,22 | Research mass 36,079 kg, areas 10.52 / 0.6648 m² and pressure-correction convention |
| [4] CRANFIELD2025 | [Zaragoza Prous et al., Aerospace 12(2), 111 (2025)](https://doi.org/10.3390/aerospace12020111), Table 1; §4.2.1 | Research dry mass 25,600 kg, engine Iₛₚ 311 s and 2 m / 2 m/s thresholds |
| [5] MA2019_MODEL | [Ma et al., Six-Degree-of-Freedom Trajectory Optimization for Powered Landing of Reusable Rockets, 2019 preprint](https://doi.org/10.13140/RG.2.2.19385.72803), Table 1; Eq.18 | Cᴅ = 0.5 and 60° minimum pitch; 30° force cone here is a project adaptation |
| [6] USSA1976 | [U.S. Standard Atmosphere, 1976, NASA-TM-X-74335](https://ntrs.nasa.gov/citations/19770009539) | Tropospheric pressure/density and atmosphere constants |
| [7] KARI2021 | [Kim and Ryu, SpaceX Falcon 9 Flight-Data Analysis, JKSAS 49(12), 997–1010 (2021)](https://journal2.ksas.or.kr/UPFILE/PUBLICATION_FILE/J2021049/491205.pdf), §2.3.5, pp.1007–1008, Fig.22; DOI 10.5139/JKSAS.2021.49.12.997 | Cross-mission ignition range as a plausibility check |
| [8] IERS_CONSTANTS | [IERS EOP Centre, Useful Constants](https://hpiers.obspm.fr/eop-pc/models/constants.html), Gravitational constants, geocentric constant GM | μ = 3.986004418 × 10¹⁴ m³/s² |
| TEAM4 | [RLV-Sim-2026](https://github.com/tiel2/RLV-Sim-2026/tree/30fa6c4696d9e8093e4029ada0976e01e1ce546e), retained simulator foundation | Native plant, attitude controller, sensor/ESKF architecture, 6,371,000 m spherical gravity radius, 200 kg initial RCS reserve and reference-follower tracking gains |
| [9] BLACKMORE2017 | [Blackmore, Autonomous Precision Landing of Space Rockets, Frontiers of Engineering (2017), pp.33–42](https://www.nationalacademies.org/read/23659/chapter/10), “Small Margin for Error” and “Recent Advances” | Vertical landing sensitivity and uncertainty context; no numerical contact-time tolerance is taken from it |
| [10] NIST_UNCERTAINTY | [NIST, Expanded uncertainty and coverage factors](https://physics.nist.gov/cuu/Uncertainty/coverage.html) | U = ku and coverage-factor interpretation; k = 3 and the nonlinear engineering timing budget are project choices |
| [11] NASA_LPL2019 | [Anzalone et al., Guidance and Navigation Design Trades for the Lunar Pallet Lander, AAS 19-091](https://ntrs.nasa.gov/citations/20190002112), pp.2–4, 10–11 | Phase separation and the effect of navigation error on engine shutdown; no lunar numerical limits or touchdown times are adopted |

The ±0.25 s contact window is a project criterion derived in [CONTACT_TIMING.md](CONTACT_TIMING.md), not a numerical requirement from either source. [contact_timing.py](../../project3/contact_timing.py) reproduces it from existing sensor settings, mass/thrust bounds and clocks without reading landing outcomes.

## What is measured, calculated or chosen

- Webcast-derived channels provide the nearest raw initial altitude/speed. Source event annotations define the 429–462 s interval.
- Provider reconstruction supplies horizontal/vertical velocity and downrange. Model E₀ is the difference between processed downrange at 429 and 462 s.
- Adopted research values supply masses, Iₛₚ, areas and Cᴅ. The 311 s tabulated engine Iₛₚ is interpreted as vacuum Iₛₚ by project convention; [4] does not establish that interpretation.
- Project choices include fixing 33 s, the zero position/velocity target, planar ENU embedding, flat stationary pad, initial attitude/rates, no wind, a constant conservative force envelope, force cone and scoring norms.
- Integration design includes command holds/clocks, ideal actuators, matched point-mass native aero, disabled fins/RCS, the protected RCS reserve, continuous pointing with 2 deg/s slew, numerical tolerances and the derived 47 N control-hold margin.
- Reference-fixture choices include 5% force-span reserve and a 25° planning cone. They provide tracking authority and do not restrict either submitted guidance law or establish full-problem fuel optimality.

The [problem](PROBLEM.md#shared-physics-and-force-convention) gives the hydrostatic derivation and applicability of the hold margin. The constant force envelope is calculated from sourced sea-level anchors and the declared atmosphere/nozzle model.

Current 2025 capability does not establish the 2017 CRS-11 throttle envelope. The raw sample at 428.995 s and processed state/event epoch at 429 s are distinct channels. Exact six-degree-of-freedom ignition telemetry and a certified optimal burn duration are not supplied by these sources.

## Reproducibility

The three source JSON files are vendored in [data/reference/crs11](../../data/reference/crs11), with their original license. Configuration pins their commit and SHA-256 values; `python -m project3 audit` verifies them and reproduces the boundary extraction.

Saved held-force controls and native fixture scores include the common configuration hash. [CODE.md](CODE.md) gives regeneration and execution commands. Every future stress-test range must have a source or be labelled a designed experiment.
