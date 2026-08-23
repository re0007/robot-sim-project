# Scripted Demo Evaluation Report

Generated at: `2026-08-23T14:42:14+00:00`

Command:

```bash
python3 rl_training/evaluate_scripted_demo.py --profiles pinch lift_hold --settle-time 0.4 --final-hold-time 1.0
```

## Summary

| profile | pass | steps | min distance | max gripper closed | max lift height | final lift height | reason |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| pinch | yes | 8 | 0.0982 | 0.9992 | 0.0000 | 0.0000 | all checks passed |
| lift_hold | yes | 15 | 0.0383 | 0.9800 | 0.2042 | 0.2042 | all checks passed |

## Interpretation

- `pinch` is a close-only regression check: it verifies the arm reaches the cube area and the gripper closes.
- `lift_hold` is a visual engineering demo: after a grasp-like success signal, the script uses assisted Gazebo pose updates to lift and hold the cube.
- These metrics validate the current ROS/Gazebo/RL interface and scripted demo path. They do not prove a learned or fully contact-physical grasp.

## Per-Step Metrics

### `pinch`

| label | reward | ee z | cube z | distance | gripper closed | success | done |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| reset | 0.0000 | 1.1145 | 1.0000 | 0.1163 | 0.1784 | 0.0000 | 0.0000 |
| pre_grasp_hold | 0.1894 | 1.0991 | 1.0000 | 0.0992 | 0.0104 | 0.0000 | 0.0000 |
| close_1 | 0.2213 | 1.0981 | 1.0000 | 0.0982 | 0.1893 | 0.0000 | 0.0000 |
| close_2 | 0.2545 | 1.0981 | 1.0000 | 0.0982 | 0.3841 | 0.0000 | 0.0000 |
| close_3 | 0.2882 | 1.0981 | 1.0000 | 0.0982 | 0.5855 | 0.0000 | 0.0000 |
| close_4 | 5.3222 | 1.0981 | 1.0000 | 0.0982 | 0.7855 | 1.0000 | 1.0000 |
| close_5 | 5.3552 | 1.0981 | 1.0000 | 0.0982 | 0.9803 | 1.0000 | 1.0000 |
| hold | 5.3581 | 1.0981 | 1.0000 | 0.0982 | 0.9992 | 1.0000 | 1.0000 |

### `lift_hold`

| label | reward | ee z | cube z | distance | gripper closed | success | done |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| reset | 0.0000 | 1.0981 | 1.0000 | 0.0982 | 0.2882 | 0.0000 | 0.0000 |
| pre_grasp_hold | 0.1919 | 1.0981 | 1.0000 | 0.0982 | 0.0151 | 0.0000 | 0.0000 |
| close_1 | 0.2207 | 1.0981 | 1.0000 | 0.0982 | 0.1840 | 0.0000 | 0.0000 |
| close_2 | 0.2542 | 1.0981 | 1.0000 | 0.0982 | 0.3839 | 0.0000 | 0.0000 |
| close_3 | 0.2873 | 1.0981 | 1.0000 | 0.0982 | 0.5778 | 0.0000 | 0.0000 |
| close_4 | 5.3216 | 1.0981 | 1.0000 | 0.0982 | 0.7818 | 1.0000 | 1.0000 |
| close_5 | 5.3551 | 1.0981 | 1.0000 | 0.0982 | 0.9800 | 1.0000 | 1.0000 |
| lift_1 | 6.1763 | 1.1347 | 1.0878 | 0.0470 | 0.9771 | 1.0000 | 1.0000 |
| lift_2 | 6.4337 | 1.1710 | 1.1220 | 0.0490 | 0.9204 | 1.0000 | 1.0000 |
| lift_3 | 6.7468 | 1.2068 | 1.1609 | 0.0459 | 0.8939 | 1.0000 | 1.0000 |
| lift_4 | 6.9838 | 1.2422 | 1.1924 | 0.0498 | 0.8679 | 1.0000 | 1.0000 |
| hold_lift_1 | 7.0924 | 1.2422 | 1.2042 | 0.0383 | 0.8077 | 1.0000 | 1.0000 |
| hold_lift_2 | 7.0866 | 1.2422 | 1.2042 | 0.0383 | 0.7807 | 1.0000 | 1.0000 |
| hold_lift_3 | 7.0806 | 1.2422 | 1.2042 | 0.0383 | 0.7527 | 1.0000 | 1.0000 |
| final_hold | 7.0801 | 1.2422 | 1.2042 | 0.0383 | 0.7500 | 1.0000 | 1.0000 |
