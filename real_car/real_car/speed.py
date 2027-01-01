"""Speed ladder: one command sets the speed of every controller that is running.

    ros2 run real_car speed            show the speed
    ros2 run real_car speed 50         50 % of the raceline speed. Start here after every change on the car
    ros2 run real_car speed +          10 % more (- = 10 % less)
More than 10 % up at once is refused (--force does it anyway). FTG as the fallback of the MPC drives 0.7 m/s at most and
never faster than the MPC, alone (controller:=ftg) it gets the same share of 2 m/s. The value is lost when the launch
is restarted: it starts at 50 % again.
"""
import sys

import rclpy
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python

FTG_MAX, FALLBACK = 2.0, 0.7     # [m/s] FTG alone at 100 %, FTG as the fallback
# node, its main controller, parameter that tells the speed, its value at 100 %, everything that is set for the share x
CONTROLLERS = [
    ('/controller', 'kinematic_mpc', 'kinematic_mpc.speed_scale', 1.0,
     lambda x: {'kinematic_mpc.speed_scale': x, 'ftg.max_speed': min(FTG_MAX * x, FALLBACK)}),
    ('/controller', 'ftg', 'ftg.max_speed', FTG_MAX, lambda x: {'ftg.max_speed': FTG_MAX * x}),
    ('/pure_pursuit', None, 'speed_scale', 1.0, lambda x: {'speed_scale': x})]


def call(node, kind, name, request):
    client = node.create_client(kind, name)
    if not client.wait_for_service(1.0):
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    return future.result()


def get(node, name, param):
    """Value of a parameter of the node `name`. None if there is no such node or parameter."""
    answer = call(node, GetParameters, f'{name}/get_parameters', GetParameters.Request(names=[param]))
    return parameter_value_to_python(answer.values[0]) if answer and answer.values else None


def running(node):
    """The controllers that are running: {node: (share of the speed now, share -> parameters)}"""
    found = {}
    for name, main_controller, param, full, values in CONTROLLERS:
        # the parameters of the other controllers exist too, they come from the yaml files
        if get(node, name, 'controller') == main_controller:
            now = get(node, name, param)
            if now is not None:
                found[name] = (now / full, values)
    return found


def main():
    args = [a for a in sys.argv[1:] if a != '--force']
    if len(args) > 1 or (args and args[0] not in ('+', '-') and not args[0].rstrip('%').isdigit()):
        sys.exit(__doc__)
    rclpy.init()
    node = Node('speed')
    controllers = running(node)
    for name, (now, values) in controllers.items():
        if not args:
            print(f'{name}: {100 * now:.0f} %')
            continue
        new = now + 0.1 if args[0] == '+' else now - 0.1 if args[0] == '-' else int(args[0].rstrip('%')) / 100
        new = round(min(max(new, 0.1), 1.0), 2)
        if new > max(now + 0.101, 0.5) and '--force' not in sys.argv:
            print(f'{name}: {100 * now:.0f} % -> {100 * new:.0f} % is more than one step. Next step: {100 * max(now + 0.1, 0.5):.0f} %')
            continue
        done = call(node, SetParameters, f'{name}/set_parameters', SetParameters.Request(
            parameters=[Parameter(k, value=float(v)).to_parameter_msg() for k, v in values(new).items()]))
        ok = done is not None and all(r.successful for r in done.results)
        print(f'{name}: {100 * now:.0f} % -> {100 * new:.0f} %' + ('' if ok else '   FAILED, the old speed is still set'))
    if not controllers:
        sys.exit('No controller is running on this ROS_DOMAIN_ID.')


if __name__ == '__main__':
    main()
