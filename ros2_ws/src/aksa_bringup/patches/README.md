# Local PX4 changes

AKSA needs three changes to the PX4 tree that are not committed there. Re-apply them after a reset, update or fresh clone.

| Patch | Apply inside | Base commit | What it does |
|---|---|---|---|
| px4-offboard-course-nan.patch | PX4-Autopilot | 0a441d9443 | Fixed-wing Offboard follows position setpoints instead of holding course 0 (north) |
| px4-tecs-datum-step.patch | PX4-Autopilot | 0a441d9443 | TECS re-initialises its altitude reference when the AMSL datum changes (EKF global origin arrives); without it the plane rolls ~158 m / 16 s before takeoff when the home altitude is not 0 (found 2026-12-17) |
| px4-gz-rc-cessna-cameras.patch | PX4-Autopilot/Tools/simulation/gz (submodule) | bb0b9cf974 | Adds the RGB and thermal cameras on a roll+pitch gimbal to rc_cessna (gimbal hangs 0.30 m under the body, regenerated 2026-12-07) |

From the workspace root:

```bash
P=$PWD/ros2_ws/src/aksa_bringup/patches
git -C PX4-Autopilot apply $P/px4-offboard-course-nan.patch
git -C PX4-Autopilot apply $P/px4-tecs-datum-step.patch
git -C PX4-Autopilot/Tools/simulation/gz apply $P/px4-gz-rc-cessna-cameras.patch
cd PX4-Autopilot && make px4_sitl_default
```
