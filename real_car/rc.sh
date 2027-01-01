#!/usr/bin/env bash
# real_car helper. Runs on the HOST and works in the running larace_lab container.
#   ./rc.sh build              copy this folder into the stack (src/real_car) and build it
#   ./rc.sh sim  [args]        simulator with RViz: pure pursuit on avz2
#   ./rc.sh mpc  [args]        ... the kinematic MPC on lab_ws26
#   ./rc.sh race [args]        ... MPC + perception + planner, opponent on the track (sim_map:=... for boxes)
#   ./rc.sh tune [yaml] [args] autotuner: autotune.yaml (pure pursuit), autotune_mpc.yaml, autotune_ftg.yaml
#   ./rc.sh test               quick races (MPC, fallback), failure tests, then races in the simulator (about 20 min)
#   ./rc.sh run  <tool> [args] any tool of this package: report, record, raceline, plot_study, ...
#   ./rc.sh night <map> <braking>    day before a race: raceline -> tuning -> check, every step timed
#   ./rc.sh deploy <car>       build here, copy the stack to the car, build there. DRY=1 only prints the commands
#   ./rc.sh shell              shell in the container with the workspace sourced (sim domain)
# Everything here uses ROS_DOMAIN_ID 42 (SIM_DOMAIN), never the cars' 5 (vettel) or 6 (rosberg).
# Stack checkout: LAB_STACK, else the stack this folder is in (src/real_car), else ../02_RacingLab/racinglab_ws26_msd.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -d "$HERE/../core/maps" ]; then STACK="$HERE/../.."; else STACK="$HERE/../02_RacingLab/racinglab_ws26_msd"; fi
STACK="${LAB_STACK:-$STACK}"
C="${LAB_CONTAINER:-larace_lab}"
ENV="source /opt/ros/humble/setup.bash && source ~/ws/install/setup.bash && export ROS_DOMAIN_ID=${SIM_DOMAIN:-42}"
# acados for the MPC lies in the stack folder. The python packages it needs go into it too (acados/python): then
# "lab deploy" takes them along, and nothing has to be installed on the car. team_launch.xml sets the same paths
A='$HOME/ws/src/racinglab_26/acados'
ACADOS="{ [ -d $A ] && { [ -d $A/python/wrapt ] || pip install --no-deps --target $A/python deprecated==1.3.1 wrapt==2.5.2; } || echo 'No acados: the MPC will not start'; } \
  && export ACADOS_SOURCE_DIR=$A LD_LIBRARY_PATH=\$LD_LIBRARY_PATH:$A/lib PYTHONPATH=\$PYTHONPATH:$A/interfaces/acados_template:$A/python"
OPTUNA="{ python3 -c 'import optuna' 2>/dev/null || pip install 'optuna==5.1.0' 'numpy<2'; }"
TTY=$([ -t 0 ] && echo -it || echo -i)

# The { } matter: without them a "&" in the command would put ENV in the background and the rest on the car's domain
inside() { docker exec $TTY "$C" bash -ic "$ENV && $ACADOS && $OPTUNA && { $*; }"; }
launch() { inside "ros2 launch real_car team_launch.xml sim:=true $*"; }
step() {    # run a step and say how long it took
  local t0=$SECONDS; echo; echo "== $1"; shift
  "$@"; echo "== done after $(( (SECONDS - t0) / 60 )) min $(( (SECONDS - t0) % 60 )) s"
}

build() {
  [ "$HERE" -ef "$STACK/src/real_car" ] || rsync -a --delete --exclude rc.sh --exclude README.md --exclude __pycache__ "$HERE/" "$STACK/src/real_car/"
  docker exec "$C" bash -ic "$ENV && $ACADOS && cd ~/ws && colcon build --packages-select ${*:-real_car}"
}

night() {
  local map="$1" brake="$2" line="${1}_b$2"
  step "raceline for $map with $brake m/s^2 braking" inside "ros2 run real_car raceline $map --new --brake $brake --width 1.0 --name $line"
  step "tuning of the MPC (over night: add --trials 200)" inside "ros2 run real_car autotune autotune_mpc.yaml --map $map --raceline $line ${*:3}"
  step "figures" inside "ros2 run real_car plot_study \$(ls -t ~/ws/data/autotune/mpc_*.db | head -1)"
  echo
  echo "In the morning: look at the table above. The best values are in the newest mpc_*_best.yaml. Clearly better than the"
  echo "first line? Then copy its weights (w_...) into core/config/<car>/controller.yaml. margin and delay stay as measured (car.yaml)."
  echo "Then ./rc.sh deploy <car>, and start on the car with raceline:=$line"
}

deploy() {
  local car="$1" go=(); [ -z "${DRY:-}" ] || go=(echo "  would run:")
  # "lab deploy" makes the car's folder equal to this one: without acados here the car would lose its acados
  [ -d "$STACK/acados/lib" ] || { echo "No acados in $STACK: build it first (Riyaz's guide), else the MPC cannot start on the car"; exit 1; }
  # everything that our launch needs. colcon builds only what has changed
  local remote="cd ~/ws && colcon build && source install/setup.bash && ros2 pkg executables real_car | wc -l"
  step "build here" "${go[@]}" build
  step "copy to $car (lab deploy)" "${go[@]}" bash -ic "lab deploy $car"
  step "build on $car" "${go[@]}" ssh -t "larace@$car" "docker exec -it $C bash -ic \"$remote\""
  echo "Now: lab ssh $car, labmain, lab select_map <map>, ros2 launch real_car team_launch.xml"
}

case "${1:-}" in
  build)  build ;;
  sim)    launch map_name:=avz2 controller:=pure_pursuit "${@:2}" ;;
  mpc)    launch map_name:=lab_ws26 "${@:2}" ;;
  race)   # the opponent starts a bit later and ends with the launch
          inside "(sleep 8; exec \$(ros2 pkg prefix obstacle_perception)/lib/obstacle_perception/opponent_driver --ros-args -p mode:=slow -p speed_scale:=0.5 -p lead_d:=0.2) & trap \"kill \$!\" EXIT; ros2 launch real_car team_launch.xml sim:=true map_name:=lab_ws26 race:=true ${*:2}" ;;
  tune)   inside "ros2 run real_car autotune ${*:2}" ;;
  test)   inside "ros2 run real_car quick_race; ros2 run real_car quick_race --ftg --no-opponent; ros2 run real_car quick_race --fail --no-opponent; ros2 run real_car failure_test; ros2 run real_car failure_test --race; ros2 run real_car race_test" ;;
  run)    inside "ros2 run real_car ${*:2}" ;;
  night)  [ $# -ge 3 ] || { sed -n '2,14p' "$0"; exit 1; }; night "${@:2}" ;;
  deploy) [ $# -ge 2 ] || { sed -n '2,14p' "$0"; exit 1; }; deploy "$2" ;;
  shell)  docker exec -it "$C" bash -ic "$ENV && exec bash" ;;
  *)      sed -n '2,14p' "$0"; exit 1 ;;
esac
