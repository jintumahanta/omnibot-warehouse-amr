# Demo video: about 3 minutes

Record with Windows Game Bar (Win + G) or OBS. Put Gazebo and RViz side by side, and keep the
terminal readable.

1. **(0:00) One-sentence intro.** "An omnidirectional warehouse robot, built from the kinematics
   up, delivering between shelves, and measured against the same robot moving like a car."
2. **(0:15) Architecture.** Show the diagram from the README for about 10 seconds.
3. **(0:30) The drivetrain.** Run the Python simulation. Point at a wheel hitting its limit and
   the robot keeping its direction because the speeds are scaled, not clipped.
4. **(1:00) The warehouse.** Show Gazebo and RViz with the map and LiDAR. Name the green pickups
   and red drop-offs.
5. **(1:20) A delivery.** Run `ros2 run omni_robot mission deliver --rounds 1 --mode omni` and
   let it finish. Narrate the printed lines, and mention the 1 cm stopping accuracy.
6. **(2:10) The comparison.** Show the results table from `docs/results/summary.md`: about half the
   turning, 10 times closer stops, not faster.
7. **(2:40) Limits and next steps.** Say plainly: the base is velocity-driven in Gazebo,
   odometry is perfect, exploration is future work.

Tips: speed up waiting time in editing, keep the whole video under 4 minutes, and put the GitHub
link in the description.
