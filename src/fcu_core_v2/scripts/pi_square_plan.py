#!/usr/bin/env python3
"""Generate a square route for offline review; never connects to the FCU."""

import argparse
import json
import math


class RouteAbort(RuntimeError):
    """A route observation violates its declared bounds."""


def square_waypoints(side_m=1.0, altitude_m=1.0, heading_deg=0.0,
                     origin_x_m=0.0, origin_y_m=0.0):
    """Return five local XY/Z corners, including the starting corner twice.

    XY is relative to the takeoff point. The caller must establish the flight
    controller's actual local frame before using these coordinates for flight.
    """
    if not all(math.isfinite(v) for v in (side_m, altitude_m, heading_deg,
                                          origin_x_m, origin_y_m)):
        raise ValueError('all route values must be finite')
    if side_m <= 0 or altitude_m <= 0:
        raise ValueError('side and altitude must be positive')
    angle = math.radians(heading_deg)
    forward = (side_m * math.cos(angle), side_m * math.sin(angle))
    left = (-side_m * math.sin(angle), side_m * math.cos(angle))
    offsets = ((0.0, 0.0), forward,
               (forward[0] + left[0], forward[1] + left[1]),
               left, (0.0, 0.0))
    return [(origin_x_m + dx, origin_y_m + dy, altitude_m)
            for dx, dy in offsets]


class SquareRouteTracker:
    """Offline waypoint-arrival logic; does not publish or send commands."""

    def __init__(self, waypoints, arrival_radius_m=0.9,
                 dwell_s=2.0, leg_timeout_s=20.0,
                 altitude_tolerance_m=0.5, boundary_margin_m=1.0):
        if len(waypoints) != 5 or waypoints[0] != waypoints[-1]:
            raise ValueError('expected a four-leg closed square')
        limits = (arrival_radius_m, dwell_s, leg_timeout_s,
                  altitude_tolerance_m, boundary_margin_m)
        if not all(math.isfinite(value) and value > 0 for value in limits):
            raise ValueError('route limits must be positive and finite')
        if not all(math.isfinite(value) for point in waypoints for value in point):
            raise ValueError('waypoints must be finite')
        self.waypoints = tuple(waypoints)
        self.arrival_radius_m = arrival_radius_m
        self.dwell_s = dwell_s
        self.leg_timeout_s = leg_timeout_s
        self.altitude_tolerance_m = altitude_tolerance_m
        self.boundary_margin_m = boundary_margin_m
        self.current_index = 1
        self.leg_started_at = None
        self.inside_since = None
        self.last_time = None

    def observe(self, now_s, x_m, y_m, z_m):
        if not all(math.isfinite(value) for value in (now_s, x_m, y_m, z_m)):
            raise RouteAbort('non-finite position or time')
        if self.last_time is not None and now_s < self.last_time:
            raise RouteAbort('observation time moved backward')
        self.last_time = now_s
        if self.current_index >= len(self.waypoints):
            return {'stage': 'complete', 'next_index': None}
        origin = self.waypoints[0]
        farthest_corner = max(math.hypot(px - origin[0], py - origin[1])
                              for px, py, _ in self.waypoints)
        if math.hypot(x_m - origin[0], y_m - origin[1]) > (
                farthest_corner + self.boundary_margin_m):
            raise RouteAbort('outside square route boundary')
        if abs(z_m - origin[2]) > self.altitude_tolerance_m:
            raise RouteAbort('outside altitude band')
        if self.leg_started_at is None:
            self.leg_started_at = now_s
        if now_s - self.leg_started_at > self.leg_timeout_s:
            raise RouteAbort('waypoint timeout')
        target = self.waypoints[self.current_index]
        distance = math.hypot(x_m - target[0], y_m - target[1])
        if distance <= self.arrival_radius_m:
            if self.inside_since is None:
                self.inside_since = now_s
            if now_s - self.inside_since >= self.dwell_s:
                self.current_index += 1
                self.inside_since = None
                self.leg_started_at = now_s
                if self.current_index >= len(self.waypoints):
                    return {'stage': 'complete', 'next_index': None}
        else:
            self.inside_since = None
        return {'stage': 'tracking', 'next_index': self.current_index,
                'distance_to_target_m': distance}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side-m', type=float, default=1.0)
    parser.add_argument('--altitude-m', type=float, default=1.0)
    parser.add_argument('--heading-deg', type=float, default=0.0)
    parser.add_argument('--origin-x-m', type=float, default=0.0)
    parser.add_argument('--origin-y-m', type=float, default=0.0)
    args = parser.parse_args()
    route = square_waypoints(args.side_m, args.altitude_m, args.heading_deg,
                             args.origin_x_m, args.origin_y_m)
    print(json.dumps({
        'mode': 'offline_plan_only',
        'coordinate_frame': 'caller-supplied local XY; FCU frame unverified',
        'waypoints_m': route,
    }, indent=2))


if __name__ == '__main__':
    main()
