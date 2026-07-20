Lunar Exploration deploy files.

Keep PhotonVision camera calibration exports, event checklists, and match tuning notes here so
they are packaged into the robot jar backup during builds.

Elastic dashboard:
- LunarExploration-Elastic.json is served from the roboRIO deploy root.
- In Elastic, set the robot IP to 10.99.99.2, then use File > Download Layout from Robot.
- Competition layout tabs are Teleoperated, Game Mode, Start Pose, and Diagnostics.
- Keep Elastic's Auto Resize to Driver Station option enabled on the Driver Station laptop.
- The Teleoperated page is locked for match use; unlock layout only in the pit.
- The PID tuner remains available at http://10.99.99.2:5800/.

Start-pose calibration (robot must be Disabled and stationary):
1. Confirm the FMS/Driver Station alliance and station, then select the intended auto.
2. Wait for Vision Stable when using AprilTag pose. The PhotonVision coprocessor must use the
   same 2026 field layout and a measured robot-to-camera transform.
3. Use Apply Best for normal match setup. It prefers a compatible stable multi-tag pose and
   falls back to the alliance-adjusted selected-auto start pose.
4. Apply Vision and Apply Auto + FMS are explicit diagnostic choices. Clear Calibration clears
   the approval state without moving odometry.
5. Confirm Ready and Calibrated are green and inspect Current, Vision, Auto, and delta values.

FMS supplies alliance/station context, not the robot's exact field X/Y. Exact pose must come from
multi-tag vision or the selected autonomous path start. A selected path auto is blocked when no
safe matching start pose can be established.
