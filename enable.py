"""Enable the reBot B601-RS, hold its current pose, optionally move to a target pose.

Usage (stop motorbridge-gateway / close Studio first; only one program can own can0):
    pixi run enable                                   # hold current pose, Ctrl-C to disable
    pixi run enable --goto 0,0.5,0.5,0,0,0,0          # move to joint targets (rad), then hold
    pixi run enable --kp 0 --kd 0.5                   # limp + damped (support the arm!)
    pixi run python enable.py --selftest              # offline check of setpoint math
"""

import argparse
import math
import sys
import time

# Joint -> RobStride model. J1-J3 are RS06, J4-J7 (incl. gripper) are RS00.
MODELS = {1: "rs-06", 2: "rs-06", 3: "rs-06", 4: "rs-00", 5: "rs-00", 6: "rs-00", 7: "rs-00"}
HOST_ID = 0xFD
MECH_POS_PARAM = 0x7019  # load-side mechanical position (rad), readable while disabled
MAX_POS_MISMATCH = 0.2  # rad; abort if param read and first state frame disagree by more


def setpoint(t: float, start: list[float], goal: list[float], duration: float) -> list[float]:
    """Smooth (cosine) interpolation from start to goal; zero velocity at both ends."""
    if duration <= 0 or t >= duration:
        return list(goal)
    s = 0.5 - 0.5 * math.cos(math.pi * max(t, 0.0) / duration)
    return [a + (b - a) * s for a, b in zip(start, goal)]


def gain_ramp(t: float, gain: float, ramp_s: float) -> float:
    """Ramp a gain from 0 to `gain` over `ramp_s` seconds, so a bad hold target pulls gently."""
    return gain if ramp_s <= 0 else gain * min(1.0, max(t, 0.0) / ramp_s)


def _selftest() -> None:
    assert setpoint(0, [0, 1], [2, 3], 2) == [0, 1]
    assert setpoint(5, [0, 1], [2, 3], 2) == [2, 3]
    mid = setpoint(1, [0, 1], [2, 3], 2)
    assert abs(mid[0] - 1) < 1e-9 and abs(mid[1] - 2) < 1e-9
    assert setpoint(0.1, [0], [1], 0) == [1]
    assert gain_ramp(0, 10, 1) == 0 and gain_ramp(0.5, 10, 1) == 5 and gain_ramp(3, 10, 1) == 10
    print("selftest ok")


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--channel", default="can0")
    # ponytail: conservative defaults picked without tuning; raise kp if joints sag, lower if they buzz.
    p.add_argument("--kp", type=float, default=10.0, help="MIT stiffness (Nm/rad)")
    p.add_argument("--kd", type=float, default=1.0, help="MIT damping (Nm*s/rad)")
    p.add_argument("--ramp", type=float, default=1.5, help="seconds to ramp kp from 0")
    p.add_argument("--goto", help="7 comma-separated joint targets in rad (J1..J7)")
    p.add_argument("--vmax", type=float, default=0.3, help="max joint speed for --goto (rad/s)")
    p.add_argument("--hz", type=float, default=100.0)
    p.add_argument("--selftest", action="store_true")
    args = p.parse_args()

    if args.selftest:
        _selftest()
        return 0

    goal = None
    if args.goto:
        goal = [float(x) for x in args.goto.split(",")]
        if len(goal) != len(MODELS):
            p.error(f"--goto needs {len(MODELS)} values, got {len(goal)}")

    from motorbridge import Controller, Mode

    with Controller(args.channel) as ctrl:
        motors = {j: ctrl.add_robstride_motor(j, HOST_ID, m) for j, m in MODELS.items()}

        # 1. Read positions while still disabled; also proves every joint is online.
        mech = {}
        for j, m in motors.items():
            try:
                mech[j] = m.robstride_get_param_f32(MECH_POS_PARAM, timeout_ms=300)
            except Exception as e:  # noqa: BLE001 - any failure means "don't enable"
                print(f"J{j} not responding ({e}); is the gateway/Studio still running? Aborting.")
                return 1
        print("positions (disabled):", " ".join(f"J{j}={v:+.3f}" for j, v in mech.items()))

        try:
            # 2. Enable, then hold where each joint actually is.
            for m in motors.values():
                m.clear_error()
                try:
                    m.ensure_mode(Mode.MIT, 1000)
                except Exception as e:  # noqa: BLE001 - CLI also continues on this
                    print(f"[warn] ensure_mode: {e}")
            for m in motors.values():
                m.enable()

            hold = []
            for j, m in motors.items():
                st = None
                for _ in range(50):
                    st = m.get_state()
                    if st is not None:
                        break
                    m.send_mit(0.0, 0.0, 0.0, 0.0, 0.0)  # zero-torque frame to elicit a state reply
                    time.sleep(0.01)
                pos = st.pos if st is not None else mech[j]
                if abs(pos - mech[j]) > MAX_POS_MISMATCH:
                    print(f"J{j}: state pos {pos:+.3f} != param pos {mech[j]:+.3f}; aborting.")
                    return 1
                hold.append(pos)

            duration = 0.0
            if goal is not None:
                duration = max(abs(g - h) for g, h in zip(goal, hold)) / args.vmax
                print(f"moving to {goal} over {duration:.1f}s")
            print(f"enabled: kp={args.kp} kd={args.kd}. Ctrl-C to disable (support the arm first).")

            # 3. Control loop.
            dt = 1.0 / args.hz
            t0 = time.monotonic()
            next_print = 0.0
            while True:
                t = time.monotonic() - t0
                kp = gain_ramp(t, args.kp, args.ramp)
                # Start the move only after stiffness is fully ramped.
                target = setpoint(t - args.ramp, hold, goal, duration) if goal else hold
                for (j, m), q in zip(motors.items(), target):
                    m.send_mit(q, 0.0, kp, args.kd, 0.0)
                states = {j: m.get_state() for j, m in motors.items()}
                faults = {j: s.fault_code for j, s in states.items() if s is not None and s.fault_code}
                if faults:
                    print(f"fault codes {faults}; disabling.")
                    return 1
                if t >= next_print:
                    next_print = t + 0.5
                    print(" ".join(
                        f"J{j}:{s.pos:+.2f}rad {s.torq:+.1f}Nm" if s else f"J{j}:--"
                        for j, s in states.items()
                    ))
                time.sleep(max(0.0, dt - ((time.monotonic() - t0) - t)))
        except KeyboardInterrupt:
            print("\nCtrl-C")
        finally:
            for m in motors.values():
                try:
                    m.disable()
                except Exception as e:  # noqa: BLE001 - keep disabling the rest
                    print(f"[warn] disable: {e}")
            print("disabled")
    return 0


if __name__ == "__main__":
    sys.exit(main())
