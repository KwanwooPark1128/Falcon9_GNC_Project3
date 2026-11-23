# Team B · Project 3

Compare **ZEM/ZEV and optimization-based terminal landing guidance** using public CRS-11 data, Falcon 9 specifications, and one Team 4 simulator/navigation foundation.

| Read first | Content |
|---|---|
| [Problem](docs/project3/PROBLEM.md) | Boundary conditions, the 33 s time basis, and common constraints |
| [Sources](docs/project3/SOURCES.md) | Public evidence, derived inputs, and adopted modelling assumptions |
| [Workflow and roles](docs/project3/DEVELOPMENT.md) | Responsibilities, handoffs, and deliverables |
| [Interface](docs/project3/INTERFACES.md) | Guidance inputs/outputs, frames, units, and timing |
| [Code guide](docs/project3/CODE.md) | File map, integration points, and commands |

## Responsibilities

- **Kwanwoo:** initial shared setup, optimization-based guidance, and final review of both guidance implementations.
- **Jaehyun:** ZEM/ZEV guidance implementation.
- **Anand and Philipp:** navigation, integration, scenario design, and repeated simulation tests, jointly.

**Stages 1–2 supplied by Kwanwoo:** shared configuration, typed contracts, Team 4 adapters, and a saved offline feasibility check.
**Next:** implement both guidance laws while developing navigation/integration and the repeated-test workflow. The guidance entry points intentionally raise `NotImplementedError`.

33 s comes from the dataset's landing-event annotations. It is a **project-fixed comparison time**, not a published fuel-optimal burn time. Mass and other unpublished flight quantities are declared modelling assumptions.

![Saved offline check](artifacts/project3/reference_check.png)

The figure verifies the **3-DOF research model**, not a complete native GNC landing or an exact flight reconstruction.
The saved [summary](artifacts/project3/reference_summary.json) and [CSV](artifacts/project3/reference_rollout.csv) can be reviewed without running examples.

Optional replay from the repository root; Python 3.10+, no extra packages:

```console
python -m project3 audit
python -m project3 verify
python -m unittest discover -s project3/tests -v
```

Team 4 foundation: [tiel2/RLV-Sim-2026](https://github.com/tiel2/RLV-Sim-2026), commit `30fa6c4696d9e8093e4029ada0976e01e1ce546e`.
Its C++ plant and Python GNC are retained. Project 3 settings are in [one configuration](project3/config/benchmark.json); original Team 4 defaults are separate.
