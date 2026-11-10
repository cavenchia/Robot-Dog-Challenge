# Grid course sim rounds (no curtains)

Courses from `ros2 run lite3_gazebo_sim grid_course --seed N`: 3 x 5 cells of 1.2 m side by side,
troughs / triangles / blocks (measured 10-16 cm, no empty slots) / stairs, explore + exit with the
real Nav2 stack. Two runs at a time in the cloud container (4 cores). Scored by `practice`.

| Round | Code | Seeds | Passed | What went wrong | Change for the next round |
|---|---|---|---|---|---|
| 1 | PR #12 head | 1, 2 | 0/2 | 1: the first frontier was across the troughs right beside the start cell; Nav2 drove on before the camera had seen them (fall 10 cm in flat gait). 2: stairs fine, then the troughs after a corner: the 1.1 m pre-stage pose put the tail in the wall of the corner cell and square-up waited for a track it never saw again (3 x 3 tries, then the blocks loop to the timeout). | Full look-around before the first goal; face the first 0.8 m of the plan before each frontier goal; nav_standoff / gateway_standoff 1.1 -> 0.85 m. |
