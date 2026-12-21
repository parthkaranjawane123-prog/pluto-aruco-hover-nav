import os
import time

ON = os.environ.get('ELQ_SIM_TIME', '').strip() == '1'
_t = [None]


def attach(node, timeout=120.0):
    if not ON:
        return
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock

    def on_clock(m):
        _t[0] = m.clock.sec + m.clock.nanosec * 1e-9

    node.create_subscription(Clock, '/clock', on_clock, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    t = time.time()
    while _t[0] is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - t > timeout:
            raise RuntimeError('ELQ_SIM_TIME=1 but no /clock message received')


def now():
    return _t[0] if ON and _t[0] is not None else time.time()


def to_wall(t):
    return t if not ON or _t[0] is None else time.time() + (t - _t[0])
