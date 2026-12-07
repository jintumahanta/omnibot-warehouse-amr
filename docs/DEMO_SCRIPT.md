# Demo video: about 3 minutes

Record with Windows Game Bar (Win + G) or OBS. Put Gazebo and RViz side by side, and keep the
terminal readable.

1. **(0:00) One-sentence intro.** "An omnidirectional warehouse robot, designed from CAD to
   autonomous mapping, delivering between shelves, and measured against the same robot moving
   like a car."
2. **(0:15) Architecture.** Show the diagram from the README for about 10 seconds.
3. **(0:30) The drivetrain.** Run the Python simulation. Point at a wheel hitting its limit and
   the robot keeping its direction because the speeds are scaled, not clipped.
4. **(0:55) The warehouse.** Show Gazebo and RViz with the map and LiDAR. Name the green pickups
   and red drop-offs. Say that the robot moves only through wheel-floor friction.
5. **(1:15) A delivery.** Run `ros2 run omni_robot mission deliver --rounds 1 --mode omni` and
   let it finish. Narrate the printed lines.
6. **(1:55) Exploration.** Show `docs/results/exploration_map_vs_truth.png`: 96.1 % of an unknown
   warehouse mapped in 151 s, walls 5.1 cm off on average.
7. **(2:15) The comparison.** Show the results table in the README (`docs/results/summary_v2.md`):
   53 % less turning, 2.6× closer stops measured against ground truth, but not faster.
   Mention that the first version claimed 10× because it used the robot's own pose estimate.
8. **(2:40) Limits and next steps.** Say plainly: everything is simulated, the floor is flat and
   wheel odometry has no added slip noise, SLAM loop closure is off. Next: build the prototype
   and compare it with the drive test.

Tips: speed up waiting time in editing, keep the whole video under 4 minutes, and put the GitHub
link in the description.
