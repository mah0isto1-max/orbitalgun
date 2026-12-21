# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "lupa>=2"]
# ///
"""Run with uv run tests/flight.py. Simulates the Lua program, not block collisions."""

import math
import re
from pathlib import Path
import numpy as np
from lupa.lua52 import LuaRuntime

PROGRAM = (Path(__file__).resolve().parents[1] / "missile.lua").read_text(encoding="utf8")
# Rounded measurements from the 83-unit Sable build. Body +Y points to the nose.
INERTIA = np.array([[797.73, 0, 0], [0, 111.774, 1.757], [0, 1.757, 797.31]])
AXES = [(1, 0), (-1, 0), (0, 1), (0, -1)]
MOUNTS = [(x, -3.76, z) for x, z in AXES] + [
    (-x / 2, arm, -z / 2) for arm in (-4.15, 3.72) for x, z in AXES
]
DIRECTION = [(0, 1, 0)] * 4 + [(x, 0, z) for x, z in AXES] * 2
TORQUE = np.cross(MOUNTS, DIRECTION)
CAP = np.array([400.] * 4 + [120.] * 8)


def rotation(q):
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def flight(distance, heading, interval=.10, lag=.05, *, move=False, pad_y=-55.,
           target_y=None, legacy=False, interactive=False, port=None):
    lua = LuaRuntime()
    api = lua.globals()
    log = []
    pad = np.array([3029.5, pad_y, 1307.])
    position = pad.copy() if not move else np.array([-200., 410., 300.])
    goal = pad + [distance * math.cos(heading), 0, distance * math.sin(heading)]
    if target_y is not None:
        goal[1] = target_y
    velocity, spin = np.zeros(3), np.zeros(3)
    q = np.array([0., 0., 0., 1.])
    previous = np.zeros(12)
    spool, last = np.zeros(4), np.zeros(4)
    inverse = np.linalg.inv(INERTIA)
    elapsed = 0.
    top = pad_y
    impact = None
    max_slip = 0.
    history = []
    held_ticks = 5 if move else 0
    released_at = interval * held_ticks
    pin_writes = []
    shell_height = None

    def set_output(pin, value):
        assert pin == 1
        pin_writes.append((elapsed, value))
        if value:
            assert velocity[1] < 0 and np.all(previous[:4] == 0)
            if port == "error":
                raise RuntimeError("disconnected")

    def vec(v):
        return lua.table(x=float(v[0]), y=float(v[1]), z=float(v[2]))

    def state():
        orientation = vec(q)
        orientation.w = float(q[3])
        computer = position + .8 * rotation(q)[:, 1]
        if port == "off_target":
            computer[0] += 40
        return lua.table(position=vec(position), velocity=vec(velocity), orientation=orientation,
                         computerPosition=vec(computer) if port != "no_position" else None,
                         angularVelocity=vec(np.degrees(rotation(q) @ spin)), mass=83)

    def advance(commands):
        nonlocal elapsed, previous
        thrust = np.array([commands[i+1] for i in range(len(CAP))])
        assert np.all((thrust >= -1e-6) & (thrust <= CAP + 1e-6))
        for a, b in [(4, 5), (6, 7), (8, 9), (10, 11)]:
            assert min(thrust[a], thrust[b]) < 1e-6
        # Paired RCS may rotate the ship but must never push it sideways.
        assert np.max(np.abs(thrust[4:] @ DIRECTION[4:])) < 1e-8
        history.append((position.copy(), thrust))
        if len(history) <= held_ticks:
            # Move the assembled ship again after the first engine commands.
            if len(history) == 3:
                position[:] = pad
            elapsed += interval
            return
        simulate(thrust, interval)
        previous = thrust

    def simulate(thrust, seconds):
        nonlocal elapsed, spool, last, top, impact, max_slip, shell_height
        for i in range(round(seconds * 40)):
            assert elapsed < 220, "Flight timed out"
            f = (previous if i < round(lag * 40) else thrust).copy()
            if i % 2 == 0:
                # Create: Propulsion keeps the previous setting while fading out.
                on = f[:4] > 0
                spool = np.clip(spool + np.where(on, .1, -.1), 0, 1)
                last = np.where(on, f[:4], last)
            f[:4] = spool * last
            if velocity[1] < 0 and elapsed > released_at + 1:
                assert np.max(f[:4]) < 1e-6, "Residual main thrust during descent"
            spin[:] += (inverse @ (f @ TORQUE - np.cross(spin, INERTIA @ spin))) / 40
            x, y, z = spin / 80
            q[:] += np.array([[0,z,-y,x], [-z,0,x,y], [y,-x,0,z], [-x,-y,-z,0]]) @ q
            q[:] /= np.linalg.norm(q)
            body = rotation(q)
            velocity[:] += (body @ (f @ DIRECTION) / 83 - .09 * velocity - [0,11,0]) / 40
            position[:] += velocity / 40
            elapsed += .025
            # Model a direct CEE port and a CBC block update two game ticks later.
            if pin_writes and pin_writes[-1][1] and shell_height is None:
                if elapsed - pin_writes[-1][0] >= .10 - 1e-6:
                    shell_height = position[1] + 6.8 * body[1, 1] - goal[1]
            if position[1] < pad_y and elapsed < released_at + 1:
                position[1], velocity[1] = pad_y, 0
            if position[1] < 400 and velocity[1] >= 0:
                assert np.linalg.norm((position - pad)[::2]) < 1e-6
                assert body[1, 1] > .999999
            top = max(top, position[1])
            speed = np.linalg.norm(velocity)
            if speed > 2:
                slip = math.acos(np.clip(body[:,1] @ velocity / speed, -1, 1))
                max_slip = max(max_slip, math.degrees(slip))
            nose = position + 6.3 * body[:,1]
            if elapsed > released_at + 2 and nose[1] <= goal[1] and velocity[1] < 0:
                impact = math.hypot(*(nose - goal)[::2])
                velocity[1] = 0
                break

    nozzles = lua.table_from([
        lua.table(id=i+1, position=vec(p), direction=vec(DIRECTION[i]), maxThrust=float(CAP[i]),
                  type="thruster" if i < 4 else "rcs_thruster")
        for i, p in enumerate(MOUNTS)
    ])
    api.ship = lua.table(isOnShip=lambda: True, getState=state,
                         getInertiaTensor=lambda: lua.table_from(INERTIA.tolist(), recursive=True))
    api.thrusters = lua.table(list=lambda: nozzles, setAll=advance, release=lambda: None)
    if port is not None:
        api.cee = lua.table(
            getPortCount=lambda pin: {"missing": 0, "shared": 2}.get(port, 1),
            isPortPowered=lambda pin: port != "unpowered" and not (port == "outage" and elapsed > 1),
            setOutput=set_output,
        )
    api.save = log.append
    api.os.clock = lambda: elapsed
    lua.execute("""
        function noop() end
        term={clear=noop,setCursorPos=noop}
        print=noop
        textutils={serialize=function() return "" end}
        fs={exists=function() return false end,
            open=function() return {writeLine=save,close=noop,flush=noop} end}
        os.getComputerID=function() return 5 end
        parallel={waitForAny=function(f) f() end}
    """)
    def sleep(seconds):
        if history and impact is None:
            simulate(previous, seconds)
    api.sleep = sleep
    args = [float(goal[0]), float(goal[2])]
    if interactive:
        answers = iter([str(v) for v in args] + ["" if target_y is None else str(target_y)])
        def read():
            position[:] = [900., 455., -200.]
            return next(answers)
        api.read = read
        api.write = lambda _: None
        lua.execute(PROGRAM)
        assert next(answers, None) is None
    else:
        if legacy:
            args.append(200)
            if target_y is not None:
                args.append(target_y)
        elif target_y is not None:
            args.append(f"y={target_y}")
        lua.execute(PROGRAM, *args)
    assert "ok=true" in log[-1] and "IMPACT!" in log[-1], log[-1]
    launch, = [line for line in log if line.startswith("LAUNCH:")]
    assert f"({pad[0]:.2f}, {pad_y:.2f}, {pad[2]:.2f})" in launch, launch
    assert f"groundY={goal[1]:.2f} | APOGEE=1300" in launch, launch
    rows = [line.split()[2] for line in log if re.match(r"^\d+ [0-9.]+ ", line)]
    assert len(rows) == len(history)
    phases = []
    for phase, (pos, thrust) in zip(rows, history):
        if not phases or phase != phases[-1]:
            phases.append(phase)
        if phase == "BOOST":
            assert pos[1] >= 400
        if phase in ("COAST", "DIVE"):
            assert np.all(thrust[:4] == 0)
    assert phases == ["VERTICAL", "BOOST", "COAST", "DIVE"], phases
    if port == "ready":
        assert sum(value for _, value in pin_writes) == 1 and not pin_writes[-1][1], pin_writes
        assert shell_height is not None and abs(shell_height - 10) <= 2.7, shell_height
        assert sum("WIRED pin=1 SENT" in line for line in log) == 1
    elif port == "error":
        assert sum(value for _, value in pin_writes) == 1 and not pin_writes[-1][1]
        assert any("WIRED set error=" in line for line in log)
        assert not any("WIRED pin=1 SENT" in line for line in log)
    else:
        assert not any(value for _, value in pin_writes), pin_writes
        if port == "off_target":
            assert any("WIRED pin=1 SKIPPED" in line for line in log)
    assert abs(top - 1300) < 1, top
    assert impact is not None and impact < 2, impact
    assert max_slip < 90, max_slip
    if distance == 452:
        assert max_slip < 15 and elapsed < 52
    signal = f"Y+{shell_height:.2f}" if port == "ready" else str(port)
    print(f"{distance:6.1f} blocks, lag {lag:.2f}s, peak {top:.2f}, max slip {max_slip:.1f} deg, "
          f"nose offset {impact:.2f}, time {elapsed:.1f}s, port {signal}")
    return log


if __name__ == "__main__":
    flight(452, 1.249)
    flight(452, 1.249, lag=.10, legacy=True, port="missing")
    flight(695, -1.557, target_y=70, move=True, pad_y=90, port="ready")
    flight(100, .42, legacy=True, target_y=-35, port="unpowered")
    flight(math.hypot(1109.5, 674), math.atan2(-674, -1109.5), lag=.10,
           pad_y=-55.3, move=True, interactive=True, port="ready")
    flight(1925, 2.7, port="shared")
    flight(8000, -3.2, interval=.15, port="outage")
    flight(2081.65, -2.832, lag=.10, pad_y=-55.29, target_y=-60, port="ready")
    flight(452, 0, port="no_position")
    flight(452, .2, port="error")
    flight(695, .7, port="off_target")
