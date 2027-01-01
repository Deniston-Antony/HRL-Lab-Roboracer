"""The simulated car without ROS: what car_model does (dead time, limits, calibration) + the dynamics of the gym.
quick_race drives with it, fit_car finds the values of a real car with it."""
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from numba import njit

from f110_gym.envs.dynamic_models import pid, vehicle_dynamics_st

DT = 0.01               # [s] step of the gym
START = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])       # x, y, steering, speed, yaw, yaw rate, slip angle


def gym_car():
    """Mass, tyres, ... of the simulated car"""
    with open(f"{get_package_share_directory('core')}/config/SIM/sim_params.yaml") as f:
        p = yaml.safe_load(f)
    return tuple(float(p[k]) for k in ('mu', 'C_Sf', 'C_Sr', 'lf', 'lr', 'h', 'm', 'I', 's_min', 's_max', 'sv_min', 'sv_max',
                                       'v_switch', 'a_max', 'v_min', 'v_max'))


def limits(car):
    """Values of car_model as a tuple for step(). 0 = no limit"""
    return tuple(float(car[k]) or 1e6 if k in ('accel', 'brake', 'steer_rate') else float(car[k]) for k in
                 ('speed_gain', 'accel', 'brake', 'steer_gain', 'steer_offset', 'max_steer', 'steer_rate'))


@njit(cache=True)
def step(x, wheels, speed, steer, limits, gym):
    """The next state x after the command (speed, steer) has arrived.
    wheels = [speed, steering, steering 1 and 2 steps ago] behind car_model, it is changed here"""
    speed_gain, accel, brake, steer_gain, steer_offset, max_steer, steer_rate = limits
    wheels[0] += min(max(speed * speed_gain - wheels[0], -brake * DT), accel * DT)
    wish = min(max(steer * steer_gain + steer_offset, -max_steer), max_steer)
    wheels[3], wheels[2] = wheels[2], wheels[1]             # the gym steers two steps late
    wheels[1] += min(max(wish - wheels[1], -steer_rate * DT), steer_rate * DT)
    acc, turn = pid(wheels[0], wheels[3], x[3], x[2], gym[11], gym[13], gym[15], gym[14])
    u = np.array([turn, acc])
    k1 = vehicle_dynamics_st(x, u, *gym)
    k2 = vehicle_dynamics_st(x + DT / 2 * k1, u, *gym)
    k3 = vehicle_dynamics_st(x + DT / 2 * k2, u, *gym)
    k4 = vehicle_dynamics_st(x + DT * k3, u, *gym)
    return x + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


@njit(cache=True)
def replay(commands, delay, limits, gym, speed, yaw_rate):
    """Speed and yaw rate of the car for recorded commands: one row (speed, steering) per step"""
    x = np.array([0.0, 0.0, commands[0, 1], speed, 0.0, yaw_rate, 0.0])
    wheels = np.array([speed, x[2], x[2], x[2]])
    out = np.empty((len(commands), 2))
    whole = int(delay / DT)
    part = delay / DT - whole
    for k in range(len(commands)):
        a, b = commands[max(k - whole, 0)], commands[max(k - whole - 1, 0)]
        x = step(x, wheels, a[0] + part * (b[0] - a[0]), a[1] + part * (b[1] - a[1]), limits, gym)
        out[k, 0], out[k, 1] = x[3], x[5]
    return out
