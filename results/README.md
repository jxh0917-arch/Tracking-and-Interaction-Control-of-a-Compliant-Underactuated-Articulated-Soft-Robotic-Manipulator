# Results Directory

This directory stores structured experiment outputs. It is intentionally separated from generated figures so numerical evidence can be reviewed, compared, and regenerated.

## Recommended Files

```text
results/
├── metrics_template.csv
└── README.md

artifacts/
├── figures/
│   └── .gitkeep
└── tables/
    └── .gitkeep
```

## Metrics Schema

Each row in `metrics_template.csv` represents one simulation or ablation run.

| Column | Meaning |
| --- | --- |
| `experiment_id` | Stable run identifier, for example `v3_nominal` |
| `controller` | Controller version or ablation name |
| `scenario` | Nominal, mass variation, stiffness variation, gravity variation, or ablation |
| `mean_error_m` | Mean Cartesian tracking error in metres |
| `max_error_m` | Maximum Cartesian tracking error in metres |
| `final_error_m` | Final Cartesian position error in metres |
| `contact_ratio` | Fraction of drawing-phase samples with wall contact |
| `max_torque_nm` | Maximum absolute commanded motor torque |
| `notes` | Short interpretation of the run |

## Figure Naming Convention

Use names that make comparison easy:

```text
artifacts/figures/v3_nominal_trajectory.png
artifacts/figures/v3_nominal_errors.png
artifacts/figures/controller_comparison_summary.png
artifacts/tables/controller_comparison.md
```

The current repository includes the structure and a reported-results template. Full regeneration of figures requires a local Drake/PyDrake environment.
