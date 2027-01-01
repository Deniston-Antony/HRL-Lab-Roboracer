# HRL Lab RoboRacer: autotuner, tests and real-car tools

Deniston Antony's part of the team project LamaRRacing (Racing Lab, University of Bonn, winter 2026/27, Track B).

**Website with the full report:** https://deniston-antony.github.io/HRL-Lab-Roboracer/

| Folder | Content |
|---|---|
| [`real_car/`](real_car/README.md) | ROS 2 Humble package: autotuner, race and failure tests, health monitor, car measurements, recording, lap reports |
| [`website/`](website/README.md) | The project website: plan, tasks, run guide, December report (also as [PDF](website/report.pdf)) |

`real_car` is not standalone. It runs inside the lab's racing stack, together with the MPC by Riyaz and the perception
and planner by Shan. Those parts are in the university's GitLab and not in this repository.

All results come from the simulator. Nothing has been tested on the real car yet (state: 31 December 2026).
