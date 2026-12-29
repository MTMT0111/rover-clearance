"""Feedback control for the two Gazebo routes. All times are simulation nanoseconds."""

from math import atan2, hypot, pi, remainder, tau

from rover_clearance.geometry import Pose, signed_gap

OPERATOR = Pose(1.2, .2, 0.)
ANCHOR = Pose(1., -.5, 0.)
INSPECTION = Pose(1.2, 1., 0.)
MARGIN = .10
GUARD = MARGIN + .04
ZERO = (0., 0.)
ROUTES = {
    'direct': [('inspect', INSPECTION, False)],
    'guarded': [('inspect', INSPECTION, False)],
    'detour': [('reverse', Pose(.6, -.5, 0.), True),
               ('pass', Pose(.6, 1., pi/2), False),
               ('inspect', INSPECTION, False)],
}


def steer(p, goal, reverse=False):
    """Turn towards a waypoint, drive and align to its requested yaw."""
    dx, dy = goal.x - p.x, goal.y - p.y
    distance = hypot(dx, dy)
    if distance <= .012:
        angle = remainder(goal.yaw - p.yaw, tau)
        if abs(angle) <= .035:
            return ZERO
        speed = 0.
    else:
        heading = atan2(dy, dx) + (pi if reverse else 0.)
        angle = remainder(heading - p.yaw, tau)
        speed = min(.18, 1.7 * distance) if abs(angle) < .13 else 0.
        if reverse:
            speed = -speed
    return speed, max(-.8, min(.8, 2.5 * angle))


class Controller:
    """Both drive to the work area, then A holds while B approaches inspection."""

    def __init__(self, route):
        self.legs = [('approach', ANCHOR, False)] + ROUTES[route]
        self.brake_trigger = GUARD if route == 'guarded' else MARGIN
        self.index = 0
        self.phase = 'approach'
        self.stop_ns = None
        self.events = []

    def change(self, phase, stamp, a, b):
        self.phase = phase
        self.events.append(dict(phase=phase, stamp_ns=stamp, a=vars(a), b=vars(b)))

    def step(self, stamp, a, b):
        if self.stop_ns is not None:
            return ZERO, ZERO
        if signed_gap(a, b) <= self.brake_trigger:
            stop = 'guard_stop' if self.brake_trigger > MARGIN else 'margin_stop'
            self.change(stop, stamp, a, b)
            self.stop_ns = stamp
            return ZERO, ZERO
        _, target, reverse = self.legs[self.index]
        cmd_a = steer(a, OPERATOR) if self.index == 0 else ZERO
        cmd_b = steer(b, target, reverse)
        if cmd_a == cmd_b == ZERO:
            self.index += 1
            if self.index == len(self.legs):
                self.change('arrived', stamp, a, b)
                self.stop_ns = stamp
            else:
                self.change(self.legs[self.index][0], stamp, a, b)
        return cmd_a, cmd_b
