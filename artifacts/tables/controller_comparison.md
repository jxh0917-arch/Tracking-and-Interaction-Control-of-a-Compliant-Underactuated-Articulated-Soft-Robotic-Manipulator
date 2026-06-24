# Controller Metrics Summary

| experiment_id | controller | scenario | mean_error_m | max_error_m | final_error_m | contact_ratio | max_torque_nm | notes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| v1_switched_impedance | v1 | baseline | TBD | TBD | TBD | TBD | TBD | Early switched impedance design; fill after rerun. |
| v2_feedforward_gravity | v2 | baseline | TBD | TBD | TBD | TBD | TBD | Desired-state gravity feedforward design; fill after rerun. |
| v3_nominal | v3 | nominal | 0.018 | 0.035 | 0.015 | TBD | TBD | Reported final-controller metrics from the submitted report. |
| v3_no_normal_bias | v3_ablation | no_normal_bias | TBD | TBD | TBD | TBD | TBD | Suggested ablation: set normal_bias to zero. |
| v3_no_z_integral | v3_ablation | no_z_integral | TBD | TBD | TBD | TBD | TBD | Suggested ablation: set ki_z to zero. |
| v3_no_sea_feedforward | v3_ablation | no_sea_feedforward | TBD | TBD | TBD | TBD | TBD | Suggested ablation: replace theta_des = q + delta_des with theta_des = q_des. |
