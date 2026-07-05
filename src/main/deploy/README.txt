Lunar Exploration deploy files.

Keep PhotonVision camera calibration exports, event checklists, and match tuning notes here so
they are packaged into the robot jar backup during builds.

Elastic dashboard:
- LunarExploration-Elastic.json is served from the roboRIO deploy root.
- In Elastic, set the robot IP to 10.99.99.2, then use File > Download Layout from Robot.
- Competition layout tabs are Teleoperated, Game Mode, and Diagnostics.
- Keep Elastic's Auto Resize to Driver Station option enabled on the Driver Station laptop.
- The Teleoperated page is locked for match use; unlock layout only in the pit.
- The PID tuner remains available at http://10.99.99.2:5800/.
