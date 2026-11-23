# Sources and adopted assumptions / 출처와 채택 가정

All executable values and source IDs are in [benchmark.json](../../project3/config/benchmark.json).
The [problem definition](PROBLEM.md) identifies which quantities are source data, derived inputs or project choices.

## References

| ID | Source and exact location | Use in this project |
|---|---|---|
| [1] CRS11_DATA | [shahar603, Telemetry-Data, CRS-11 JSON](https://github.com/shahar603/Telemetry-Data/tree/b245d3b81aa36b7941ec10f3f4b508999d106a6d/SpaceX%20CRS-11/JSON), commit b245d3b…; events.json, stage1_raw.json, analysed.json | Event interval and processed starting geometry; webcast-derived rather than onboard telemetry |
| [2] SPACEX2025 | [SpaceX, Falcon User’s Guide, May 2025](https://www.spacex.com/assets/media/falcon-users-guide-2025-05-09.pdf), Table 2-1, printed p.9 (PDF p.20) | Current M1D sea-level throttle capability, 108,300–190,000 lbf |
| [3] JUNG2024 | [Jung et al., Model Predictive Guidance for Fuel-Optimal Landing of Reusable Launch Vehicles, arXiv v1 (2024)](https://arxiv.org/pdf/2405.01264v1), Table 1; Eqs.2,13,22 | Research mass 36,079 kg, areas 10.52 / 0.6648 m² and pressure-correction convention |
| [4] CRANFIELD2025 | [Zaragoza Prous et al., Aerospace 12(2), 111 (2025)](https://doi.org/10.3390/aerospace12020111), Table 1; §4.2.1 | Research dry mass 25,600 kg, engine Iₛₚ 311 s (adopted as vacuum Iₛₚ by project convention), and 2 m / 2 m/s scoring thresholds |
| [5] MA2019_MODEL | [Ma et al., Six-Degree-of-Freedom Trajectory Optimization for Powered Landing of Reusable Rockets, 2019 preprint](https://doi.org/10.13140/RG.2.2.19385.72803), Table 1; Eq.18 | Cᴅ = 0.5 and 60° minimum pitch; using a 30° force cone is our adaptation |
| [6] USSA1976 | [U.S. Standard Atmosphere, 1976, NASA-TM-X-74335](https://ntrs.nasa.gov/citations/19770009539) | Troposphere pressure/density and standard constants |
| [7] KARI2021 | [김현준·류철성, 스페이스X사의 팔컨9 비행데이터 분석, JKSAS 49(12), 997–1010 (2021)](https://journal2.ksas.or.kr/UPFILE/PUBLICATION_FILE/J2021049/491205.pdf), §2.3.5, pp.1007–1008, Fig.22; DOI 10.5139/JKSAS.2021.49.12.997 | Cross-mission landing ignition range; a plausibility check, not an exact CRS-11 state |
| Method reading | [Blackmore, Autonomous Precision Landing of Space Rockets, Frontiers of Engineering (2017), pp.33–42](https://www.nationalacademies.org/read/23659/chapter/10) | Guidance/optimization background; no vehicle number or fixed time is taken from it |

## Data provenance / 자료 구분

- **영상 추출값 / webcast-derived:** nearest raw initial altitude/speed and source event annotations.
- **제공자 계산값 / provider-computed:** horizontal/vertical velocity and downrange. Model E₀ is the difference between two downrange samples.
- **문헌 파라미터 채택 / adopted research values:** masses, Iₛₚ, areas, Cᴅ and tilt/scoring restrictions; applying them to this case is our assumption.
- **프로젝트 설계 / project choices:** 33 s fixed time, target zero velocity, flat pad, planar orientation, zero wind, initial attitude/rates, conservative common force envelope, clocks and numerical tolerances.

The raw sample is at 428.995 s, while processed state and event annotations use 429 s. They are not the same measurement channel.
Neither the exact six-degree-of-freedom ignition state nor a certified CRS-11 fuel-optimal burn duration is provided by these sources.

The three data files are vendored in [data/reference/crs11](../../data/reference/crs11), with their original license. Their SHA-256 values are in configuration and checked by `python -m project3 audit`.
