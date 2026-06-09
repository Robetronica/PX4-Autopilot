#!/usr/bin/env python3
"""OFFBOARD horizontal-flight demo for the Holybro Kakute H7 Mini PX4 HITL setup.

Drives an arm/takeoff/hover/fly/land loop entirely from streamed OFFBOARD
position setpoints (SET_POSITION_TARGET_LOCAL_NED), so it works regardless of
which high-level MAV_CMDs the flight controller supports.

Sequence:
    connect -> wait for EKF2 / local position -> stream setpoints ->
    switch OFFBOARD -> arm -> take off in place -> fly a horizontal square ->
    return to the start point -> AUTO.LAND -> disarm.

Connects to a MAVLink UDP endpoint (default udpin:127.0.0.1:14540) exposed by
the host-side HITL bridge / simulator. In the Kakute HITL topology the sim
sensor/motor data rides USB-CDC while this offboard/SDK link is a separate UDP
fan-out (companion :14540, QGC :14550). Bring the sim + bridge up first, e.g.:

    ./Tools/simulation/jmavsim/jmavsim_run.sh -q -s -d /dev/ttyACM0 -b 921600 -r 250
    ./Tools/HIL/kakuteh7mini_offboard_flight.py
"""

import argparse
import math
import threading
import time

from pymavlink import mavutil

# PX4 custom flight modes. HEARTBEAT.custom_mode packs main mode in bits 16-23
# and the auto sub-mode in bits 24-31; DO_SET_MODE takes them as param2/param3.
PX4_MAIN_MODE_AUTO = 4
PX4_MAIN_MODE_OFFBOARD = 6
PX4_SUB_MODE_AUTO_LAND = 6

# SET_POSITION_TARGET_LOCAL_NED type_mask: control x, y, z and yaw; ignore the
# velocity, acceleration and yaw-rate fields (and don't treat accel as force).
TM = mavutil.mavlink
POSITION_YAW_TYPEMASK = (
    TM.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | TM.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | TM.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | TM.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | TM.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | TM.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | TM.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)


class SetpointStreamer(threading.Thread):
    """Continuously streams the current LOCAL_NED position setpoint.

    PX4 requires a steady (>2 Hz) stream of setpoints both *before* OFFBOARD is
    engaged and for the whole time it stays engaged, otherwise it drops into a
    failsafe. This thread streams at 20 Hz; the main thread just moves the
    shared target point around.
    """

    def __init__(self, master, yaw_rad=0.0, rate_hz=20.0):
        super().__init__(daemon=True)
        self._master = master
        self._yaw = yaw_rad
        self._period = 1.0 / rate_hz
        self._lock = threading.Lock()
        self._target = (0.0, 0.0, 0.0)  # (north, east, down) in metres
        self._running = True

    def set_target(self, north, east, down):
        with self._lock:
            self._target = (north, east, down)

    def stop(self):
        self._running = False

    def run(self):
        while self._running:
            with self._lock:
                north, east, down = self._target
            self._master.mav.set_position_target_local_ned_send(
                0,  # time_boot_ms (autopilot ignores it here)
                self._master.target_system,
                self._master.target_component,
                TM.MAV_FRAME_LOCAL_NED,
                POSITION_YAW_TYPEMASK,
                north, east, down,
                0.0, 0.0, 0.0,        # velocity (ignored)
                0.0, 0.0, 0.0,        # acceleration (ignored)
                self._yaw, 0.0,       # yaw, yaw_rate (rate ignored)
            )
            time.sleep(self._period)


def wait_local_position(master, warmup_s, timeout_s):
    """Block until EKF2 has converged enough to publish a sane local position."""
    print(f"Waiting for EKF2 / local position (>= {warmup_s:.0f}s warm-up)...")
    start = time.monotonic()
    last = None
    good = 0
    while time.monotonic() - start < timeout_s:
        msg = master.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=2)
        if msg is None:
            continue
        last = msg
        if all(math.isfinite(v) for v in (msg.x, msg.y, msg.z)):
            good += 1
        if good >= 10 and time.monotonic() - start >= warmup_s:
            print(f"  local position OK: N={msg.x:.2f} E={msg.y:.2f} D={msg.z:.2f}")
            return msg
    raise TimeoutError(
        "EKF2 did not produce a stable local position in time "
        f"(last={last})"
    )


def request_stream(master, msg_id, rate_hz):
    """Ask the autopilot to emit `msg_id` at the given rate (best effort)."""
    master.mav.command_long_send(
        master.target_system, master.target_component,
        TM.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        msg_id, int(1e6 / rate_hz), 0, 0, 0, 0, 0,
    )


def set_mode(master, main_mode, sub_mode=0):
    master.mav.command_long_send(
        master.target_system, master.target_component,
        TM.MAV_CMD_DO_SET_MODE, 0,
        TM.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        main_mode, sub_mode, 0, 0, 0, 0,
    )


def wait_main_mode(master, main_mode, timeout_s=10):
    start = time.monotonic()
    while time.monotonic() - start < timeout_s:
        hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        if hb is None:
            continue
        if (hb.custom_mode >> 16) & 0xFF == main_mode:
            return True
    return False


def arm(master, timeout_s=10):
    print("Arming...")
    start = time.monotonic()
    while time.monotonic() - start < timeout_s:
        master.mav.command_long_send(
            master.target_system, master.target_component,
            TM.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1, 0, 0, 0, 0, 0, 0,
        )
        hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        if hb and (hb.base_mode & TM.MAV_MODE_FLAG_SAFETY_ARMED):
            print("  armed")
            return True
    raise TimeoutError("vehicle did not arm")


def goto(master, streamer, north, east, down, tol=0.7, timeout_s=40):
    """Command a setpoint and block until the vehicle reaches it."""
    streamer.set_target(north, east, down)
    print(f"  -> goto N={north:+.1f} E={east:+.1f} D={down:+.1f}")
    start = time.monotonic()
    while time.monotonic() - start < timeout_s:
        msg = master.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=2)
        if msg is None:
            continue
        err = math.dist((msg.x, msg.y, msg.z), (north, east, down))
        if err < tol:
            print(f"     reached (err={err:.2f} m)")
            return
    print(f"     WARNING: timed out before reaching setpoint (last err={err:.2f} m)")


def fly(master, alt, side, hover_s):
    streamer = SetpointStreamer(master)

    # Capture the take-off point and fly everything relative to it.
    p0 = master.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=5)
    n0, e0 = (p0.x, p0.y) if p0 else (0.0, 0.0)
    down = -alt  # NED: up is negative
    print(f"Take-off origin: N={n0:.2f} E={e0:.2f}; target altitude {alt:.1f} m")

    # Pre-stream the take-off setpoint so OFFBOARD can be accepted.
    streamer.set_target(n0, e0, down)
    streamer.start()
    time.sleep(1.0)

    print("Switching to OFFBOARD...")
    set_mode(master, PX4_MAIN_MODE_OFFBOARD)
    if not wait_main_mode(master, PX4_MAIN_MODE_OFFBOARD):
        raise RuntimeError("OFFBOARD mode was not accepted")
    print("  OFFBOARD engaged")

    arm(master)

    print(f"Climbing to {alt:.1f} m...")
    goto(master, streamer, n0, e0, down, tol=0.6, timeout_s=30)
    time.sleep(hover_s)

    # Horizontal square: out, across, back, return to start.
    print(f"Flying a {side:.0f} m horizontal square...")
    corners = [
        (n0 + side, e0),
        (n0 + side, e0 + side),
        (n0, e0 + side),
        (n0, e0),
    ]
    for north, east in corners:
        goto(master, streamer, north, east, down)
        time.sleep(1.0)

    print(f"Back at start; hovering {hover_s:.0f} s before landing...")
    goto(master, streamer, n0, e0, down)
    time.sleep(hover_s)

    print("Switching to AUTO.LAND...")
    set_mode(master, PX4_MAIN_MODE_AUTO, PX4_SUB_MODE_AUTO_LAND)
    if not wait_main_mode(master, PX4_MAIN_MODE_AUTO):
        print("  WARNING: AUTO.LAND not confirmed; stopping setpoints anyway")
    # Only stop the OFFBOARD stream once we have left OFFBOARD, or PX4 failsafes.
    streamer.stop()
    streamer.join(timeout=2)

    print("Waiting for touchdown / disarm...")
    start = time.monotonic()
    while time.monotonic() - start < 60:
        hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        if hb and not (hb.base_mode & TM.MAV_MODE_FLAG_SAFETY_ARMED):
            print("  disarmed — flight complete")
            return
    print("  WARNING: still armed after 60 s")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="udpin:127.0.0.1:14540",
                    help="MAVLink endpoint (default: jMAVSim SDK port)")
    ap.add_argument("--alt", type=float, default=5.0, help="take-off altitude [m]")
    ap.add_argument("--side", type=float, default=10.0, help="square side length [m]")
    ap.add_argument("--hover", type=float, default=5.0, help="hover dwell time [s]")
    ap.add_argument("--warmup", type=float, default=30.0,
                    help="minimum EKF2 warm-up before arming [s]")
    args = ap.parse_args()

    print(f"Connecting to {args.url} ...")
    master = mavutil.mavlink_connection(args.url)
    master.wait_heartbeat()
    print(f"Heartbeat from system {master.target_system} "
          f"component {master.target_component}")

    request_stream(master, TM.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20)
    wait_local_position(master, args.warmup, timeout_s=max(args.warmup + 60, 90))

    try:
        fly(master, args.alt, args.side, args.hover)
    except (TimeoutError, RuntimeError) as exc:
        print(f"ABORT: {exc}")
        print("Attempting AUTO.LAND failsafe...")
        set_mode(master, PX4_MAIN_MODE_AUTO, PX4_SUB_MODE_AUTO_LAND)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
