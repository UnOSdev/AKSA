# Gimbal feasibility spike (2026-12-02)
Why: a body-fixed nadir camera tilts away from the orbit centre by the bank angle, so a followed target is 69-77 deg off the
camera axis (half FOV 40 deg): out of view. A stabilised camera is needed for FOLLOW (and removes the tilt in search turns).
What: rc_cessna/model.sdf (PX4 submodule, uncommitted, like the camera edit) now has gimbal_roll_joint (nose axis) and
gimbal_pitch_joint (left axis) under camera_link, driven by gz-sim JointPositionController plugins on
/model/rc_cessna_0/aksa_gimbal_roll|pitch. Node `gimbal_controller` (aksa_bringup, launch arg `gimbal:=nadir|fixed`)
turns PX4's vehicle_attitude into joint angles that keep the optical axis straight down. Inertia 5e-4, p 8, i 2, d 0.3
(first try with inertia 1e-5, p 20, d 0.4 tracked badly: tilt still followed the roll, gimbal1.csv - note that run was
also measured with the wrong frame, link poses are relative to the model).
Result gimbal2 (headless, 200 s, plane banking up to 48 deg): camera tilt from straight down median 1.0 deg, p95 2.5, max 4.0
(while banked >15 deg: median 1.7, p95 3.3, max 4.0). Without gimbal the tilt equals the bank angle. No failsafe, passes normal,
memory min 1811 MiB available. Measured from Gazebo truth poses (measure_gimbal.py).
NOT done: look-at mode (pointing at a ground target), joint state for perception geometry (perception still assumes a
body-fixed camera: with the gimbal the residual is <= 4 deg, but the image rotation about the optical axis is no longer
tied to the plane), a perception re-test with the gimbal, effect on RTF (none seen), real-world feasibility (a real gimbal
has its own limits/latency).

## Part 2: perception uses the real gimbal angles, and look-at (same day)
- Model: JointStatePublisher for both gimbal joints. `gimbal_controller` relays them as /aksa/gimbal/joint_state
  (sensor_msgs/JointState, sim-time stamp, 50 Hz) and has look-at: PointStamped on /aksa/gimbal/look_at (x north, y east, NaN = back to nadir;
  ground height from the terrain file). perception_node (param use_gimbal, default true) interpolates the joint angles at the image stamp;
  geometry.camera_pose_from_px4(..., gimbal=(roll, pitch)). Checked offline: controller command and perception geometry agree to 0.00000 deg
  in 3869 random cases within the joint limits (+-1.2 rad); the limit itself clamps.
- Flight gimbalp1 (world aksa_forest, nadir gimbal, perception on, 450 s): no failsafe; human visits 14/15 (5/5), animal 24/24 (8/8);
  42 tracks, 0 false, all labelled correctly; position error median 1.63 m, p90 2.80 m (earlier flights on this world: 1.31-1.45 m, so a
  little worse; cause not investigated, joint state time alignment is the first suspect); perception 281 MiB.
- Flight lookat1 (look-at human_2's second resting place, north 228.4 east -28.6, from about 70 s wall): camera axis vs the point,
  Gazebo truth, target within 60 deg of vertical (n=153): median error 2.4 m, p90 5.1, max 8.9. By viewing angle: 0-30 deg median 0.94 m,
  30-45 deg 2.05 m, 45-60 deg 3.41 m (plane moving 14 m/s, controller lag); beyond 60 deg the joint limit holds it and the target is lost.
  Perception detected the target person 7 times (stamps 58-61 s and 214-219 s) at off-nadir views. Coverage of everything else dropped
  (human visits 5/9, animals 4/19) because the camera stared at one point: expected, nothing else was scanning.
- Limits: sim only; one target, one flight; look-at tested on a stationary person; the pointing error of 2-3 m at 45-60 deg would matter for
  an orbit (the target must stay in the 80-deg field of view: it does with margin, error is a few degrees against a 40-degree half FOV).
