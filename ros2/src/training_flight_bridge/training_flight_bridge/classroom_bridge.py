"""Connect the training PID exclusively to the ROS 2 classroom simulator."""

from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool, String

from .classroom import ClassroomFlight
from .common import TrainingBridge, run, velocity_command


class ClassroomBridge(TrainingBridge):
    def __init__(self):
        super().__init__("training_classroom_bridge")
        self.flight = ClassroomFlight()
        self.create_subscription(String, "/training/sim/state",
                                 lambda msg: self.store("sim", msg), 1)
        self.velocity = self.create_publisher(TwistStamped, "/training/sim/velocity", 1)
        self.land = self.create_publisher(Bool, "/training/sim/land", 1)
        self.create_timer(.05, self.step)

    def step(self):
        time = self.get_clock().now()
        now = time.nanoseconds * 1e-9
        state = self.fresh("sim", now, 3.)
        tracker = self.fresh("tracker", now)
        velocity = velocity_command(self.fresh("cmd", now), self.map_frame)
        previous = self.flight.phase
        phase = self.flight.update(state.data if state else "", tracker.data if tracker else "",
                                   velocity is not None and self.velocity.get_subscription_count() > 0)
        self.velocity.publish(self.setpoint_message(time, velocity if phase == "ACTIVE" else None))
        if phase in ("LANDING", "ABORT_LANDING"):
            self.land.publish(Bool(data=True))
        self.report(previous, phase)


def main(args=None):
    run(ClassroomBridge, args)
