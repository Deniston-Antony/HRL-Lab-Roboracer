"""TEST ONLY: the stack's controller node, but its MAIN controller breaks on command (failure_test.py).

    ros2 topic pub --once /fault std_msgs/msg/String "data: exception"
"""
import math

from std_msgs.msg import String

from controller import controller


def exception(main):
    raise RuntimeError('fault test: exception in the main controller')


def nan(main):
    return math.nan, 0.0, math.nan


def deactivate(main):
    main.deactivate()
    return 0.0, 0.0, 0.0


FAULTS = {f.__name__: f for f in (exception, nan, deactivate)}


class FaultyController(controller.ControllerMaster):
    def __init__(self):
        super().__init__()
        self.create_subscription(String, '/fault', self.fault_cb, 1)

    def fault_cb(self, msg):
        main = self.controller_main
        main.__dict__.pop('_call_impl', None)       # back to the real controller
        if msg.data in FAULTS:
            main._call_impl = lambda: FAULTS[msg.data](main)


def main():
    controller.main(FaultyController)


if __name__ == '__main__':
    main()
