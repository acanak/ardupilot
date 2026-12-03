#!/usr/bin/env python3
'''
Fly ArduPilot SITL on the JSBSim F-22 model

SITL is started with "--model JSON:127.0.0.1" and sends its servo
outputs here. Each packet moves JSBSim on by one step and the new state
goes back, so the two stay in step with each other.

Outputs (the same layout as the plane-fbwx frames of the SITL plane):
  1 aileron             5 right tail half (with --surfaces)
  2 elevator            6 left flaperon (with --surfaces)
  3 throttle            8 right flaperon (with --surfaces)
  4 rudder              9 nozzle pitch, or left nozzle with --nozzle-pair
                       10 nozzle yaw, or right nozzle with --nozzle-pair

The aircraft starts on the runway. Its fuel is kept full and the gear
goes up after take off, there is no landing.
'''
import argparse
import json
import math
import os
import socket
import struct
import sys

import jsbsim

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from model import make_root  # noqa: E402

FT = 0.3048


class F22:
    def __init__(self, root, args):
        self.args = args
        self.fdm = jsbsim.FGFDMExec(root)
        self.fdm.set_debug_level(0)
        if not self.fdm.load_model("f22direct"):
            raise RuntimeError("could not load the aircraft")
        self.reset()

    def reset(self):
        f = self.fdm
        for name in ("elevator-rad", "aileron-rad", "rudder-rad", "flap-norm",
                     "lef-rad", "throttle-norm", "nozzle-left-pitch-rad",
                     "nozzle-right-pitch-rad", "nozzle-yaw-rad"):
            f["ext/" + name] = 0
        f["ic/terrain-elevation-ft"] = self.args.home_alt / FT
        f["ic/lat-geod-deg"] = 0
        f["ic/long-gc-deg"] = 0
        f["ic/psi-true-deg"] = self.args.heading
        f["ic/h-agl-ft"] = 7.6
        f["ic/vt-fps"] = 0
        f["ic/theta-deg"] = 0
        f["gear/gear-cmd-norm"] = 1
        f["gear/gear-pos-norm"] = 1
        f.run_ic()
        f["propulsion/set-running"] = -1
        self.north = 0.0
        self.east = 0.0
        self.time = 0.0

    @staticmethod
    def angle(pwm):
        '''a servo output as -1 to 1'''
        if pwm == 0:
            return 0.0
        return max(-1.0, min(1.0, (pwm - 1500) / 500.0))

    def set_controls(self, pwm):
        f = self.fdm
        a = self.angle
        aileron = a(pwm[0])
        elevator = a(pwm[1])
        if self.args.surfaces:
            # the same mixing as the SITL plane with split surfaces
            tail_left = a(pwm[1])
            tail_right = a(pwm[4])
            flap_left = a(pwm[5])
            flap_right = a(pwm[7])
            elevator = (tail_left + tail_right) * 0.5
            tail_roll = (tail_right - tail_left) * 0.25
            if self.args.elevrev:
                tail_roll = -tail_roll
            aileron += tail_roll + (flap_left + flap_right) * 0.25
            # opposite demands on the flaperons lower both flaps
            f["ext/flap-norm"] = max(0.0, (flap_left - flap_right) * 0.5)
        rudder = a(pwm[3])
        if self.args.elevrev:
            elevator = -elevator
            rudder = -rudder
        # JSBSim: a positive elevator lowers the nose, a positive
        # rudder yaws to the left
        f["ext/elevator-rad"] = -elevator * 0.5236
        f["ext/aileron-rad"] = max(-1.0, min(1.0, aileron)) * 0.436
        f["ext/rudder-rad"] = -rudder * 0.5236
        throttle = 0.0 if pwm[2] == 0 else max(0.0, min(1.0, (pwm[2] - 1000) / 1000.0))
        f["ext/throttle-norm"] = throttle
        # a positive nozzle angle in JSBSim lowers the nose
        n1 = a(pwm[8]) * 0.349
        n2 = a(pwm[9]) * 0.349
        if self.args.nozzle_pair:
            f["ext/nozzle-left-pitch-rad"] = -n1
            f["ext/nozzle-right-pitch-rad"] = -n2
            f["ext/nozzle-yaw-rad"] = 0
        else:
            f["ext/nozzle-left-pitch-rad"] = -n1
            f["ext/nozzle-right-pitch-rad"] = -n1
            f["ext/nozzle-yaw-rad"] = -n2
        # leading edge flaps follow the angle of attack as on the aircraft
        alpha = f["aero/alpha-rad"]
        f["ext/lef-rad"] = max(0.0, min(0.6108, 1.4 * alpha))

    def step(self, dt):
        f = self.fdm
        f.set_dt(dt)
        f["propulsion/tank[0]/contents-lbs"] = 9350
        f["propulsion/tank[1]/contents-lbs"] = 9350
        # the gear goes up after take off and stays up
        if f["position/h-agl-ft"] * FT > 15:
            f["gear/gear-pos-norm"] = 0
        # hold the aircraft on the brakes until the throttle is opened
        brake = 1.0 if f["ext/throttle-norm"] < 0.1 and f["velocities/vg-fps"] * FT < 20 else 0.0
        for name in "left", "right":
            f["fcs/%s-brake-cmd-norm" % name] = brake
        f.run()
        self.time += dt
        self.north += f["velocities/v-north-fps"] * FT * dt
        self.east += f["velocities/v-east-fps"] * FT * dt

    def state(self):
        f = self.fdm
        mass = f["inertia/mass-slugs"]
        accel = [f["forces/fb%s-total-lbs" % axis] / mass * FT for axis in "xyz"]
        down = -(f["position/h-sl-ft"] * FT - self.start_alt())
        return {
            "timestamp": self.time,
            "imu": {
                "gyro": [f["velocities/p-rad_sec"], f["velocities/q-rad_sec"], f["velocities/r-rad_sec"]],
                "accel_body": accel,
            },
            "position": [self.north, self.east, down],
            "attitude": [f["attitude/phi-rad"], f["attitude/theta-rad"], f["attitude/psi-rad"]],
            "velocity": [f["velocities/v-north-fps"] * FT, f["velocities/v-east-fps"] * FT, f["velocities/v-down-fps"] * FT],
        }

    def start_alt(self):
        # height of the centre of gravity with the aircraft on its wheels
        return self.args.home_alt + 1.69


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=9002)
    parser.add_argument("--root", default=None, help="directory for the JSBSim files")
    parser.add_argument("--heading", type=float, default=0)
    parser.add_argument("--surfaces", action="store_true", help="split tail and flaperon outputs")
    parser.add_argument("--elevrev", action="store_true", help="elevator and rudder outputs reversed")
    parser.add_argument("--home-alt", type=float, default=0, help="height of the ground above sea level (m)")
    parser.add_argument("--nozzle-pair", action="store_true", help="left and right nozzle outputs")
    parser.add_argument("--log", default=None, help="write the state to this file at 50Hz")
    args = parser.parse_args()

    root = args.root or os.path.join(os.path.dirname(os.path.abspath(__file__)), "jsbsim-root")
    aircraft = F22(make_root(root), args)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", args.port))
    last_frame = -1
    reply = None
    log = open(args.log, "w") if args.log else None
    print("JSBSim F-22 waiting for SITL on port %u" % args.port, flush=True)
    while True:
        data, address = sock.recvfrom(1024)
        if len(data) == 40:
            magic, rate, frame = struct.unpack("<HHI", data[:8])
            count = 16
        elif len(data) == 72:
            magic, rate, frame = struct.unpack("<HHI", data[:8])
            count = 32
        else:
            continue
        if magic not in (18458, 29569):
            continue
        pwm = struct.unpack("<%uH" % count, data[8:])
        if frame < last_frame:
            # SITL has been restarted
            aircraft.reset()
            reply = None
        elif frame == last_frame and reply is not None:
            # SITL did not get the last state
            sock.sendto(reply, address)
            continue
        last_frame = frame
        aircraft.set_controls(pwm)
        aircraft.step(1.0 / max(rate, 100))
        state = aircraft.state()
        reply = ("\n" + json.dumps(state, separators=(",", ":")) + "\n").encode()
        sock.sendto(reply, address)
        if log is not None and frame % max(1, rate // 50) == 0:
            f = aircraft.fdm
            log.write("%.3f %.2f %.2f %.2f %.3f %.3f %.3f %.3f\n" % (
                aircraft.time, f["aero/alpha-deg"], f["aero/beta-deg"],
                f["velocities/vt-fps"] * FT, f["ext/elevator-rad"],
                f["ext/aileron-rad"], f["ext/throttle-norm"],
                f["propulsion/engine/thrust-lbs"]))


if __name__ == "__main__":
    main()
