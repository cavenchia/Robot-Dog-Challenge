# Fixed test courses

Hand-designed courses, run with

    ros2 run lite3_gazebo_sim practice --nav nav2 --timeout 3600 --out-dir <dir> --scenario src/lite3_gazebo_sim/courses/<name>.yaml

* `curtain_shortcut_4x6.yaml` (caven, 2026-11-11): 4 x 6 cells of 1 m, 17 obstacles, 5 min.
  Without the curtain the way out runs through 19 of the 24 cells (79 %); through the curtain,
  which hangs round the bottom-right corner four cells from the start, it is 9 cells (38 %).
  The stairs are the second to last cell of every way out (flat cells either side). Picture:
  `curtain_shortcut_4x6.png`. (40 % exactly is impossible together with ~80 %: on a grid both
  ways out have the same length parity, so it is 19/9 or 20/10.)
