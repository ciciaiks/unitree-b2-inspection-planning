"""Scan-only obstacle motion estimates and a rectangular B2 velocity guard.

Positions are metres in odom; times are sensor stamps in seconds. No scenario
geometry, model states, waypoints or trial events are inputs to this module.
"""
from collections import deque
import math

import numpy as np


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def clusters(points):
    """Group adjacent rays by range continuity. Keep the visible box in odom."""
    if len(points) < 5:
        return []
    groups = np.split(points, np.flatnonzero(
        np.linalg.norm(np.diff(points, axis=0), axis=1) > .18) + 1)
    if len(groups) > 1 and np.linalg.norm(points[0]-points[-1]) < .18:
        groups[0] = np.vstack((groups.pop(), groups[0]))
    objects = []
    for group in groups:
        if len(group) < 5:
            continue
        lo, hi = group.min(axis=0), group.max(axis=0)
        width = np.linalg.norm(hi-lo)
        if .14 <= width <= 3.35:
            objects.append(((lo+hi)*.5, hi-lo))
    return objects


def match(current, previous, dt):
    center, size = current
    best, result = float('inf'), None
    for pos, extent in previous:
        change = np.linalg.norm(extent-size)
        distance = np.linalg.norm(center-pos)
        if change > .13+.15*np.linalg.norm(size) or distance > 1.85*dt+.045:
            continue
        if distance+change < best:
            best, result = distance+change, (center-pos)/dt
    return result


class CrossingGuard:
    """Use independent short and long displacement estimates to reject occlusion."""
    def __init__(self):
        self.history = deque()
        self.hold_until = -1.
        self.last_motion = -1.
        self.last_target = None
        self.last_scan = -1.
        self.reason = ''

    def observe(self, stamp, points, pose):
        origin, rot = np.array(pose[:2]), rotation(pose[2])
        world = points @ rot.T + origin
        objects = clusters(world)
        if stamp < self.last_scan:
            self.__init__()
        self.last_scan = stamp
        while self.history and stamp-self.history[0][0] > .65:
            self.history.popleft()
        old = self.history[0] if self.history else None
        middle = next((s for s in reversed(self.history) if stamp-s[0] >= .24), None)
        self.history.append((stamp, objects, world))
        if not old or not middle or stamp-old[0] < .45:
            return
        for obj in objects:
            center, extent = obj
            x, y = (center-origin) @ rot
            if not (.38 < x < 4.8 and abs(y) < 5.0):
                continue
            v = match(obj, old[1], stamp-old[0])
            recent = match(obj, middle[1], stamp-middle[0])
            if v is None or recent is None or np.linalg.norm(v-recent) > .42:
                continue
            vx, vy = v @ rot
            if abs(vy) < .21 or abs(vy) < abs(vx)*.52:
                continue
            # A shrinking visible slice of a fixed wall can also move its
            # centroid. Require fresh returns away from the old surface.
            near = world[np.all(abs(world-center) <= extent*.5+.025, axis=1)]
            if not len(near) or not len(old[2]):
                continue
            sample = near[::max(1, len(near)//20)]
            delta = sample[:, None, :] - old[2][None, :, :]
            novel = (delta**2).sum(axis=2).min(axis=1) > .105**2
            if novel.mean() < .21:
                continue
            # Estimated entry into the swept lane of the robot. A large
            # vehicle can occupy it before its centre crosses the centreline.
            half_x, half_y = .5*(extent @ abs(rot))
            lane = .28 + .40 + half_y
            entry = max(0., abs(y)-lane) / abs(vy)
            if (y*vy >= 0 and abs(y)>lane) or entry > 5.5:
                continue
            ahead = x + vx*entry
            # Once stopped, the predicted travel distance shrinks. Keep
            # following the same approaching object through that transition.
            tracked = (self.last_target is not None and stamp-self.last_motion < 4.2
                       and np.linalg.norm(center-self.last_target) < .48)
            if not tracked and not .15 < ahead < 1.95+half_x+.45*entry:
                continue
            self.last_motion = stamp
            self.hold_until = max(self.hold_until, stamp+min(6., entry+1.35))
            self.last_target = center
            self.reason = f'横穿 x={x:.2f} y={y:.2f} vy={vy:.2f} 预计入道={entry:.1f}s'

        # A crossing object can stop in the lane. Keep yielding while its
        # returns persist, then hand stationary blockages back to Nav2.
        if self.last_target is not None and stamp-self.last_motion < 4.2:
            for center, extent in objects:
                if np.linalg.norm(center-self.last_target) > .42:
                    continue
                x, y = (center-origin) @ rot
                if x > 0 and abs(y) <= .86+.5*(extent @ abs(rot))[1]:
                    self.hold_until = max(self.hold_until, stamp+.6)
                    self.last_target = center
                break

    def yielding(self, stamp):
        return stamp < self.hold_until


def swept_scale(points, vx, vy, wz, half_length, half_width):
    """Scale only commands reducing clearance; permit a retreat or opening turn."""
    if not len(points):
        return 1.
    speed = math.hypot(vx, vy)
    closing = speed + abs(wz)*math.hypot(half_length, half_width)
    if closing < 1e-4:
        return 1.
    edge = np.array([half_length, half_width])

    def clearance(p):
        d = np.abs(p)-edge
        return np.linalg.norm(np.maximum(d, 0.), axis=1) + np.minimum(d.max(axis=1), 0.)

    initial = clearance(points)
    # Short horizon follows the commanded arc. DWB handles the longer detour.
    horizon = .22 + max(speed/.60, abs(wz)/1.2)*.5
    scale = 1.
    for t in np.linspace(horizon/5, horizon, 5):
        angle = t*wz
        if abs(wz) < 1e-5:
            shift = np.array([vx*t, vy*t])
        else:
            a, b = math.sin(angle)/wz, (1-math.cos(angle))/wz
            shift = np.array([a*vx-b*vy, b*vx+a*vy])
        predicted = clearance((points-shift) @ rotation(angle))
        if np.any((predicted < .135) & (predicted < initial-.001)):
            scale = min(scale, max(0., t/horizon-.2))
    return scale
