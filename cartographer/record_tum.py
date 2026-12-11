"""Record the map->base_link transform as a TUM file (sim time) until idle.

Cartographer publishes TF with sim stamps (bag stamps are offset by +1 s); the
offset is removed so timestamps line up with gt.tum.
"""

import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

OFFSET = 1.0


class Rec(Node):
    def __init__(self, out):
        super().__init__(
            "rec",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)],
        )
        self.buf = Buffer()
        self.lis = TransformListener(self.buf, self)
        self.f = open(out, "w")  # noqa: SIM115
        self.last = -1.0
        self.last_wall = time.time()
        self.create_timer(0.05, self.tick)

    def tick(self):
        try:
            tf = self.buf.lookup_transform("map", "base_link", Time())
        except Exception:
            return
        t = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        if t <= self.last:
            return
        self.last, self.last_wall = t, time.time()
        p, q = tf.transform.translation, tf.transform.rotation
        self.f.write(f"{t - OFFSET:.6f} {p.x} {p.y} 0 {q.x} {q.y} {q.z} {q.w}\n")
        self.f.flush()


def main():
    rclpy.init()
    n = Rec(sys.argv[1])
    while rclpy.ok() and time.time() - n.last_wall < 20:
        rclpy.spin_once(n, timeout_sec=0.1)


if __name__ == "__main__":
    main()
