# THUBO Robot Descriptions

This repository contains two MuJoCo models and one shared joint-control panel.

## Axis order

- **I_35 — YRP:** Yaw → Roll → Pitch.
- **I_36_phh — YPR:** Yaw → Pitch → Roll.

Both models have 12 joints, but the second and third axes are swapped. Joint and actuator IDs therefore differ; the shared panel resolves each model’s actual joint names and actuator mapping.

## MuJoCo screenshots

**I_35 (YRP)**

![I_35 MuJoCo model](I_35.png)

**I_36_phh (YPR)**

![I_36_phh MuJoCo model](I_36_phh.png)

## Open the model and shared panel

From this directory, run one command at a time:

```bash
unset MUJOCO_GL
python view_model.py --model I_35/RAINBOW_v2.xml
```

```bash
unset MUJOCO_GL
python view_model.py --model I_36_phh/thubo_i36_ypr.xml
```

The degree sliders set MuJoCo joint poses for visual inspection; they do not send commands to hardware.
