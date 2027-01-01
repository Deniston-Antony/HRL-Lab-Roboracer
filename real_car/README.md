# real_car

Everything around the controllers: one launch for the car and the simulator, checks and measurements on the car,
recording and reports, the autotuner, the safety monitor and the tests.

`src/real_car` in the stack repo (branch `deniston`). Works with Riyaz's MPC (`controller`), Shan's perception and
planner (`obstacle_perception`, `avoidance_planner`) and the follow-the-gap fallback (`ftg`).

| Tool (`ros2 run real_car ...`) | What it does | Where |
|---|---|---|
| `team_launch.xml` (`ros2 launch`) | the whole stack with one command | car, sim |
| `car_check` | checklist before a run: sensors, battery, localization, raceline, speed | car, sim |
| `measure` | real steering angle, delay, braking | car, sim |
| `fit_car` | the same and more from any recording: how does the car follow its commands? | laptop |
| `ftg_view` | pictures of what the fallback makes of recorded scans: gap, aim, steering, beams that hit the car itself | laptop |
| `speed` | speed ladder: `speed 50`, `speed +`, `speed -` (percent of the raceline speed) | car, sim |
| `health_monitor` | watches topics, localization, controller; asks for the fallback or brakes. Started by the launch | car, sim |
| `record` | standard recording, says what is missing in the bag | car, sim |
| `report` | recording → `report.pdf`: laps, distance to the line, solver, tracker error | laptop |
| `raceline` | raceline with the braking that the car really has | laptop |
| `autotune` | finds controller parameters (Bayesian optimisation) | **sim only** |
| `plot_study` | figures of a tuning run | laptop |
| `scenario` | copy of a map with boxes on the track | sim |
| `quick_race` | 60 races per minute without ROS: first check after a change in planner, tracker or MPC. `--ftg`: the fallback alone | laptop |
| `failure_test` | breaks the MPC, the localization or the perception while the car drives. `--race`: with boxes on the track | **sim only** |
| `race_test` | the same races in the simulator with all nodes: 5 races of 10 laps | **sim only** |
| `pure_pursuit` | simple controller, the reference for the MPC | car, sim |

Every tool explains itself at the top of its file in `real_car/`.

`rc.sh` runs all of this from the laptop, outside the container. `./rc.sh` without arguments lists the commands.
Everything it starts uses `ROS_DOMAIN_ID` 42, the autotuner and the tests use 43 to 48, the cars have 5 and 6.
So a simulator never talks to a car.

## Laptop

```bash
./rc.sh build                       # after every change (outside the stack repo it copies this folder into it first)
./rc.sh mpc                         # simulator with RViz, MPC on lab_ws26
./rc.sh race                        # ... with an opponent, perception and planner
./rc.sh sim                         # ... pure pursuit on avz2
./rc.sh run speed 80                # second terminal: any tool, here 80 % speed
./rc.sh run record test1            # record until Ctrl+C
./rc.sh run report '~/ws/data/bags/<bag>'
```

`~/ws/data` in the container is `02_RacingLab/cache/larace_lab/data` on the laptop. The MPC needs acados in the stack folder
(Riyaz's guide, commit `346d5a8ac`: newer ones want Python 3.11). Our launch file sets its paths, nobody has to source `env.sh`.

After a change in the planner, the perception, the MPC or the fallback:

```bash
./rc.sh run quick_race              # 1 min. One bad race again, step by step: --only 13 --watch
./rc.sh run quick_race --fail       # the MPC fails every 2 to 8 s, the fallback takes over, then the MPC again
./rc.sh run quick_race --ftg        # the fallback alone. --set ftg.max_speed=2: faster than it drives as fallback
./rc.sh test                        # quick races, failure tests, races in the simulator (20 min)
```

With boxes on the track (only the simulator knows them, for the car they are unknown obstacles). The opponent of `rc.sh race`
drives left of the raceline and ignores boxes, so put them on the right (negative d):

```bash
./rc.sh run scenario lab_ws26 5:-0.2 15:-0.2                       # s:d on the raceline in metres
./rc.sh race sim_map:='~/ws/data/scenarios/lab_ws26_boxes.yaml'
```

## At the track

**1. Copy the stack to the car** (laptop): `./rc.sh deploy vettel`. It builds here, copies the stack (`lab deploy`) and
builds on the car. `DRY=1 ./rc.sh deploy vettel` only prints the commands. acados goes along with everything that the MPC
needs (400 MB, slow only the first time), so the car needs no internet.

**2. Start** (car: `lab ssh vettel`, `labmain`, then `tmux`, one pane for the launch and one for the tools):

```bash
lab select_map lab_ws26
ros2 launch real_car team_launch.xml controller:=none       # sensors, localization, teleop. Nothing drives by itself
```

**3. Check.** Wheels off the ground for the first time. RViz on the laptop: `lab select_car vettel`,
`lab sim_mode false`, `lab rviz tt`, then set the start pose with "2D Pose Estimate".

```bash
ros2 run real_car car_check --teleop        # hold LB and move both sticks
ros2 run real_car car_check                 # everything else. All lines must say OK
```

**4. Measure the car** (once per car, and after changes on the chassis). Hold **RB**: it drives. Release: it brakes.
Don't touch LB meanwhile.

```bash
ros2 run real_car measure --ros-args -p mode:=circle -p steer:=0.3 -p speed:=0.8    # also ±0.1, ±0.2, ±0.4
ros2 run real_car measure --ros-args -p mode:=delay -p speed:=1.0
ros2 run real_car measure --ros-args -p mode:=brake -p speed:=2.0
```

Record the first laps too (`ros2 run real_car record first`). One minute of normal driving is enough for
`ros2 run real_car fit_car ~/ws/data/bags/<bag>`: it finds delay, servo speed, steering and braking in it.

| Value | Goes to |
|---|---|
| **width** with everything that sticks out (tape measure) | `config/car.yaml`, four values. The opponent: `detector_car.yaml` of `obstacle_perception` |
| all values of `fit_car` | `config/car_model.yaml` (then the simulator reacts like our car), `config/worlds.yaml` (value ± 30 %) |
| delay of `fit_car` + 0.03 s | `kinematic_mpc.delay` and `ftg.delay` in `config/car.yaml` |
| steering offset: `fit_car` prints the correction | `steering_angle_to_servo_offset` in `core/config/<car>/vesc.yaml`. Do this one: a car that pulls to one side by 0.02 rad drives up to 15 cm beside its line, one that drives straight 8 cm |
| wheelbase that `fit_car` prints (longer than the real one, because the car turns less than commanded) | `ftg.wheelbase` in `config/car.yaml`, `kinematic_mpc.wheelbase` in `core/config/<car>/controller.yaml` |
| other LiDAR position or bumper than in the simulator (0.27 / 0.435 / 0.145 m from the rear axle) | `ftg.lidar_x`, `ftg.nose`, `ftg.tail` in `config/car.yaml`, `lidar_x` in `tracker.yaml` of `obstacle_perception` |
| largest steering command that still changes the circle | `kinematic_mpc.delta_max` and `ftg.max_steer` in `config/car.yaml`, `max_steer` in `config/pp.yaml` |
| braking | `raceline --brake <value>` |

`circle` with `steer:=0.0` shows the steering offset. If left and right differ, that is the offset too.

**Before FTG drives for the first time** look at the same recording with `./rc.sh run ftg_view '~/ws/data/bags/<bag>'`: does
it take the right gaps, does its steering jump, do beams hit the car itself (then raise `ftg.min_range`)?

**5. Drive.** The launch starts at 50 % speed (`config/car.yaml`), the fallback at 0.7 m/s.

```bash
ros2 launch real_car team_launch.xml                    # MPC alone. race:=true with opponent and boxes
ros2 run real_car record vettel_50                      # second pane
ros2 run real_car speed +                               # 10 % more after 3 clean laps
```

| Button | |
|---|---|
| RB (hold) | autonomous. Release: the car stops after the 2 s deadman delay of the stack |
| LB (hold) | teleop, wins over everything. LB with the sticks in the middle stops the car **at once** |
| RT | emergency stop |

**6. Look at it** (laptop, after copying the bag): `./rc.sh run report '~/ws/data/bags/<bag>'`. With motion capture:
`--car /vrpn_mocap/Vettel/pose --opponent /vrpn_mocap/Rosberg/pose`.

## The real car in the simulator

The simulator follows every command almost at once. The real car does not. We know this from a recording of Schumacher in
the motion capture (EKF homework, 3 Nov 2026, 85 s with 1.4 to 2.2 m/s):

| | Simulator alone | Real car |
|---|---|---|
| dead time of the steering | 0.06 s | 0.13 s |
| speed of the servo | 3.2 rad/s | 1.6 rad/s |
| curve for the same command | 100 % | 83 %: a command of 0.5 rad gives 0.42 rad, less above 1.5 m/s |
| speeding up / braking | up to 9.5 m/s² | about 1 (in curves) / 4 m/s² |

`car_model` sits between the controller and the simulator and adds this. With it the simulated car turns like the real one
(yaw rate wrong by 0.23 instead of 0.44 rad/s). The tuner and the tests use it (`car:=true`), and each run of the tuner and
of `quick_race` gets another car from `config/worlds.yaml`. `rc.sh sim`, `mpc` and `race` drive without it.
`fit_car` was checked in the simulator, where the true values are known: it finds steering 0.84 (true 0.83), speed 1.021
(1.02), accelerating 0.99 (1.0), braking 3.84 (4.0) and the delay to 3 ms.

What follows for our car:

- **The MPC must know the delay** (`kinematic_mpc.delay`): it then plans from where the car will be when the command
  arrives. At 2 m/s the effect is small: of 120 quick races 119 end well with it and 115 without, and the car keeps 2 cm
  more distance to the opponent. It grows with the speed.
- **The hairpins of lab_ws26 need all the steering the car has** (1.23 1/m). At 1.75 m/s the real car reached that only with
  a command of 0.5 rad. The MPC and FTG stopped at 0.4 (`delta_max`, `ftg.max_steer`), our config files raise both to 0.5.
  Check it with `measure mode:=circle steer:=0.5`. If the car doesn't get
  around, drive slower there.
- **The hairpin of avz2 is too tight for it** (1.73 1/m, the real car turns at most about 1.3 1/m). It swings wide there.
- **The stack's planner brakes too late.** It assumes 12 m/s². With the measured 4 m/s² the ideal lap on avz2 takes 8.84 s,
  not 5.10 s (`avz2/plans/min_curve_b4.csv`, made with `raceline avz2 --brake 4 --accel 2 --lat 4`).

## What the car does when something fails

| Problem | Seen by | Reaction |
|---|---|---|
| MPC: exception, NaN, no solution, too slow | controller | FTG in the next tick (17 ms). After 3 s the MPC makes a trial plan: it gets the car back when that leads past everything with 10 cm of room, else FTG goes on. After 4 failures in a row FTG keeps driving until RB is pressed again |
| pose older than 0.3 s | controller | FTG until there are new poses, 1 s longer |
| scan doesn't fit the map at this pose, pose jump > 0.3 m | health monitor | FTG while it lasts, 1 s longer |
| race: no message from the tracker or the planner for 0.5 s, or they never started | health monitor | FTG while it lasts, 1 s longer: it sees boxes and cars in the scan. The MPC would be blind, or without a way past a box |
| car stands still for 2 s | health monitor | FTG backs up a little and drives around what blocks it, until the car is 1 m past the place where it stood (up to 10 s) |
| controller node hangs | health monitor | speed 0 on `/drive` |
| FTG fails too | controller | speed 0 |

The health monitor writes one line into RViz (`/controller/overlay`) and into the terminal. `react: false` in
`config/car.yaml`: it only watches.

## Tuning

```bash
./rc.sh tune                        # pure pursuit on avz2
./rc.sh tune autotune_mpc.yaml      # MPC on lab_ws26
./rc.sh tune autotune_ftg.yaml      # fallback
./rc.sh run plot_study '~/ws/data/autotune/<study>.db'      # figures
```

It starts six simulators without RViz. Nothing else should run on the laptop meanwhile: at `rtf` below 0.98 the lap
times are too long (there is a warning). Ctrl+C stops it and prints the best values so far,
`./rc.sh tune --resume '~/ws/data/autotune/<study>.db'` goes on.

One trial: set the parameters, drive 6 runs of 2 laps, score them. **Every run is in another "world"**: other delay,
servo speed, steering, braking and localization noise (`config/worlds.yaml`), because nobody knows exactly how the car differs
from the simulator. Score J = lap time + spread + largest distance to the line + nervous steering. A run that leaves the track,
gets stuck or needs the fallback costs 60 to 120 s and ends the trial.

At the end the best five trials and the hand-tuned values drive 10 runs in worlds that nobody has seen.
If all five fail somewhere, the next five follow. **Only this table decides**: the best trial of a study is partly luck.
With 3 worlds per trial and pure pursuit, all of the best five were too fast and hit a wall in 1 or 2 of 10 new worlds.

**And only for what was tuned.** FTG tuned at 2 m/s won there, but at 1 m/s it failed in 25 of 60 races on
the same track. So check a winner in other situations before you use it: another map, another speed, `quick_race`.

Everything is set in the yaml, for the fallback also two `boxes` on the track: on an empty one all values look alike. Try the result: `ros2 param load /controller ~/ws/data/autotune/<study>_best.yaml`.
The winner in 30 more worlds, or on another map (the `_compare.json` that it writes gives one more panel in `plot_study`):

```bash
./rc.sh tune --compare pp_hand.yaml '~/ws/data/autotune/<study>_best.yaml' --runs 30 --seed 9
./rc.sh tune autotune_mpc.yaml --compare '~/ws/data/autotune/<study>_best.yaml' --map avz2
```

## Day before a race

```bash
./rc.sh night <map> <braking>       # raceline for the measured braking → tuning → figures, every step timed
./rc.sh deploy vettel
```

`<braking>` is the value of `measure mode:=brake`. On the car start with `raceline:=<map>_b<braking>`.

## Results in the simulator (December 2026)

Nothing here has been on the real car yet.

| Test | Result |
|---|---|
| Pure pursuit on avz2 (`min_curve_b4`), tuned by hand → autotuned | 8.30 s → 7.54 s per lap (9 % faster), both 29 of 30 runs without failure |
| The same values on lab_ws26, a map they were not tuned on (no 2 m/s limit in pure pursuit) | 9.18 s → 8.17 s (11 % faster), both 10 of 10 runs without failure |
| MPC on lab_ws26 (2 m/s limit), Riyaz's values → best of 60 trials | 10.05 s → 9.95 s per lap (1 %), both 10 of 10 runs without failure; the four trials that were faster still got stuck in 2 of 10. In 120 quick races with boxes and opponent the tuned values touched something 7 times, his never: **his values stay** |
| FTG on lab_ws26 with two boxes at 1 to 2 m/s, values set by hand → best of 60 trials | 19.14 s → 18.49 s per lap, both 10 of 10 runs without failure. But in 660 quick races in other situations the tuned values failed 28 times, the others 19 times: the values set by hand stay |
| Races: 10 laps, slower opponent, two boxes (`race_test`, seeds 1 to 3, each twice) | **30 of 30 without contact**, 64 overtakes, laps of 10.6 to 20.7 s, at least 0.11 m to the opponent, the fallback was never needed |
| The same without ROS, 2 laps (`quick_race`) | 419 of 420 races ok on lab_ws26 and avz2, 1 stuck, no contact. With the width of the real car: 60 of 60, at half speed only 49 of 60 (first limit below) |
| The MPC fails every 2 to 8 s, FTG drives for 3 s or until the MPC has a good plan again (`quick_race --fail`) | with two boxes **180 of 180** races of 2 laps ok, 613 failures. With the opponent too: 107 of 120 ok, 459 failures: 11 times it touched the opponent, twice a wall (last but one limit below) |
| Faults in a race with two boxes, 1.5 or 7 m in front of a box (`failure_test --race`, 33 runs) | **33 of 33 as they should be, no contact.** All eleven faults of the test, also a dead tracker or planner (FTG drives after 0.50 to 0.58 s). The car drives on past the box, or stops if the controller node hangs. The MPC drives again about 1 s after the fault is over, once only after 10 s |
| Faults alone on the track (`failure_test`, four times 27 runs) | no wall in any run. FTG drives 21 to 57 ms after the test breaks the MPC, 57 to 83 ms after its solver gets too slow (three slow solves in a row) and 0.31 to 0.43 s after the last pose when the localization is dead. The MPC drives again 1 to 2 s after the poses are back. If the controller node hangs, the car stops |
| Car put 0.55 to 1.1 m in front of a box (by hand: `rc.sh race` with boxes, then "2D Pose Estimate" in RViz) | past it in 12 of 12 cases after 1.2 to 7.9 s, no contact |
| FTG alone, two boxes, 120 races of 2 laps, each with another car (`quick_race --ftg --no-opponent`) | 0.7 m/s (as the fallback): 60 of 60 ok, 1 m/s: 120 of 120, 2 m/s: 118 of 120, before the changes 79 |
| FTG alone, boxes and slower opponent (`quick_race --ftg`) | 1 m/s: 113 of 120 ok, 6 times it touched the opponent. 2 m/s: 92 of 120, before 45 |

What this work changed in the other packages, and why: `CHANGES_deniston.md` in the stack repo.

## Known limits

- **An opponent slower than 0.6 m/s counts as a box** (`v_moving` of the tracker), so we may cut in too early.
  In a test on the car it should drive at least 0.8 m/s.
- **A box that comes into view late** (hidden behind the opponent or a corner) can stop the car too close to steer
  around it. After 2 s FTG backs up and gets it out. The LiDAR doesn't see what is right behind the car: keep people away from there.
  The worst place on lab_ws26 is right behind the hairpin (s 13.0, d 0.25): 7 of 120 cars touched a box there. Don't put one there.
- **No overtaking in hairpins**, and not if we are less than 0.5 m/s faster.
- **The MPC trusts its steering.** In the closest pass of all quick races (3 mm) the car pulled to one side by 0.02 rad and turned
  more sharply than Schumacher: it ran 10 cm beside its path in a hairpin. Without the pull it keeps 5 cm, with the steering of
  Schumacher 7 cm. So do step 4 (`fit_car`) before the first race.
- **FTG has no map and does not know that the opponent moves.** It is there to bring the car on for some seconds, so it drives only
  0.7 m/s then. If the MPC fails in the middle of an overtake, FTG drives on beside the opponent and may touch it (11 times in 459 failures).
  In an open room (avz2) it does not find the way around.
- **The opponent of the tests is simple:** it follows its line at constant speed and never reacts to us.
