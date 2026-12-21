"""Single CAN owner. No enable/disable, no automatic error reset."""

import time
import numpy as np
from .arm import Arm, review, ref, arr
from real_robot.settings import load
from real_robot.can_bus import MotorBus
from real_robot.mit_servo import NativeMITServo


def measured(bus, active):
    bus.drain()
    now = time.monotonic()
    h = bus.config
    states = [bus.states[m["tx"]] for m in h["motors"]]
    for s in states:
        if now - s["received_monotonic"] > h["feedback_timeout_s"] or s[
            "status"
        ] not in ((1,) if active else (0, 1)):
            raise RuntimeError("反馈过期、未使能或电机故障")
        if max(s["mos_c"], s["rotor_c"]) >= h["max_temperature_c"]:
            raise RuntimeError("电机过热")
    return (
        *[arr([s[key] for s in states], 7) for key in ("q", "velocity", "torque")],
        min(s["received_monotonic"] for s in states),
    )


class Reader:
    def __init__(self, path):
        self.bus = MotorBus(load(path))
        self.bus.inspect()
        self.bus.validate_parameters()

    def state(self):
        self.bus.refresh()
        time.sleep(0.008)
        return measured(self.bus, False)

    def close(self):
        self.bus.close()


def servo(pipe, c, hw, poses):
    import signal

    signal.signal(signal.SIGINT, signal.SIG_IGN)  # parent requests a latched hold
    review(c)
    robot = Arm(c)
    h = load(hw, live=True, calibration_panel=True)
    physics = dict(
        torque_limits=robot.limits.tolist(), vmax=[0.14] * 7, max_target_lead_rad=0.015
    )
    motor = NativeMITServo(h, physics, robot.lo + 0.02, robot.hi - 0.02)
    path = [arr(c["start_q_rad"], 7)] + [arr(v, 7) for v in poses]
    durations = [robot.path(a, b) for a, b in zip(path, path[1:])]
    bus = MotorBus(h, allow_control=True)
    try:
        bus.inspect()
        bus.validate_parameters(live=True)
        bus.refresh()
        time.sleep(0.01)
        q, v, t, _ = measured(bus, True)
        robot.check(q)
        if max(abs(q - path[0])) > 0.01 or max(abs(v)) > 0.02:
            raise RuntimeError("非审核起点")
        path[0] = q
        durations[0] = robot.path(q, path[1])
        bus.drain()
        bus.refresh()
        time.sleep(0.008)
        idx = 0
        start = None
        heartbeat = time.monotonic()
        ready = False
        aborted = False
        while True:
            now = time.monotonic()
            q, v, t, ts = measured(bus, True)
            if pipe.poll():
                cmd = pipe.recv()
                heartbeat = now
                if cmd == "end":
                    break
                if cmd == "next":
                    if (
                        aborted
                        or start is not None
                        or idx >= len(durations)
                        or not ready
                    ):
                        raise RuntimeError("非法动作")
                    start = now
                if cmd == "stop":
                    start = None
                    aborted = True
                    path[idx] = q.copy()
            if now - heartbeat > 0.65:
                raise RuntimeError("主机心跳中断")
            if start is None:
                target, vel = path[idx], np.zeros(7)
            else:
                target, vel = ref(path[idx], path[idx + 1], now - start, durations[idx])
                if now - start >= durations[idx]:
                    idx += 1
                    start = None
            if np.max(abs(target - q)) > 0.04 or np.max(abs(v)) > 0.3:
                raise RuntimeError("跟踪误差或速度超限")
            robot.check(q)
            motor.accept(target, vel, robot.d.qfrc_bias.copy(), q, now)
            packets = motor.tick(q, v, now, t)
            if motor.fault:
                raise RuntimeError(motor.fault)
            bus.mit_commands(packets)
            if not ready or now - last_send > 0.012:
                pipe.send((idx, start is None, q, v, t, ts))
                last_send = now
                ready = True
            time.sleep(max(0, 1 / h["servo_hz"] - (time.monotonic() - now)))
    finally:
        # No re-enable after watchdog trip. Mechanical support is mandatory.
        bus.close()
