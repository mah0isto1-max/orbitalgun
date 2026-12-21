# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "lupa>=2"]
# ///
"""Run with uv run tests/flight.py. Simulates the Lua program, not block collisions."""

import math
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


def flight(distance, peak, heading, interval=.10, lag=.05):
    lua = LuaRuntime()
    api = lua.globals()
    log = []
    position = np.array([0., -55., 0.])
    goal = np.array([distance * math.cos(heading), -55., distance * math.sin(heading)])
    velocity, spin = np.zeros(3), np.zeros(3)
    q = np.array([0., 0., 0., 1.])
    previous = np.zeros(12)
    spool, last = np.zeros(4), np.zeros(4)
    inverse = np.linalg.inv(INERTIA)
    elapsed = 0.
    top = position[1]
    impact = None
    max_slip = 0.

    def vec(v):
        return lua.table(x=float(v[0]), y=float(v[1]), z=float(v[2]))

    def state():
        orientation = vec(q)
        orientation.w = float(q[3])
        return lua.table(position=vec(position), velocity=vec(velocity), orientation=orientation,
                         angularVelocity=vec(np.degrees(rotation(q) @ spin)), mass=83)

    def advance(commands):
        nonlocal elapsed, previous, spool, last, top, impact, max_slip
        thrust = np.array([commands[i+1] for i in range(len(CAP))])
        assert np.all((thrust >= -1e-6) & (thrust <= CAP + 1e-6))
        for a, b in [(4, 5), (6, 7), (8, 9), (10, 11)]:
            assert min(thrust[a], thrust[b]) < 1e-6
        for i in range(round(interval * 40)):
            assert elapsed < 220, "Flight timed out"
            f = (previous if i < round(lag * 40) else thrust).copy()
            if i % 2 == 0:
                # Create: Propulsion keeps the previous setting while fading out.
                on = f[:4] > 0
                spool = np.clip(spool + np.where(on, .1, -.1), 0, 1)
                last = np.where(on, f[:4], last)
            f[:4] = spool * last
            spin[:] += (inverse @ (f @ TORQUE - np.cross(spin, INERTIA @ spin))) / 40
            x, y, z = spin / 80
            q[:] += np.array([[0,z,-y,x], [-z,0,x,y], [y,-x,0,z], [-x,-y,-z,0]]) @ q
            q[:] /= np.linalg.norm(q)
            body = rotation(q)
            velocity[:] += (body @ (f @ DIRECTION) / 83 - .09 * velocity - [0,11,0]) / 40
            position[:] += velocity / 40
            elapsed += .025
            if position[1] < -55 and elapsed < 1:
                position[1], velocity[1] = -55, 0
            top = max(top, position[1])
            speed = np.linalg.norm(velocity)
            if speed > 2:
                slip = math.acos(np.clip(body[:,1] @ velocity / speed, -1, 1))
                max_slip = max(max_slip, math.degrees(slip))
            nose = position + 6.3 * body[:,1]
            if elapsed > 2 and nose[1] <= goal[1] and velocity[1] < 0:
                impact = math.hypot(*(nose - goal)[::2])
                velocity[1] = 0
                break
        previous = thrust

    nozzles = lua.table_from([
        lua.table(id=i+1, position=vec(p), direction=vec(DIRECTION[i]), maxThrust=float(CAP[i]),
                  type="thruster" if i < 4 else "rcs_thruster")
        for i, p in enumerate(MOUNTS)
    ])
    api.ship = lua.table(isOnShip=lambda: True, getState=state,
                         getInertiaTensor=lambda: lua.table_from(INERTIA.tolist(), recursive=True))
    api.thrusters = lua.table(list=lambda: nozzles, setAll=advance, release=lambda: None)
    api.save = log.append
    api.os.clock = lambda: elapsed
    lua.execute("""
        function noop() end
        term={clear=noop,setCursorPos=noop}
        print=noop
        sleep=noop
        textutils={serialize=function() return "" end}
        fs={exists=function() return false end,
            open=function() return {writeLine=save,close=noop,flush=noop} end}
        os.getComputerID=function() return 5 end
        parallel={waitForAny=function(f) f() end}
    """)
    lua.execute(PROGRAM, float(goal[0]), float(goal[2]), peak, float(goal[1]))
    assert "ok=true" in log[-1] and "IMPACT!" in log[-1], log[-1]
    assert any("PROFILE ARC" in line for line in log)
    assert abs(top - peak) < 6, top
    assert impact is not None and impact < 2, impact
    assert max_slip < 90, max_slip
    if distance == 452 and peak == 1000:
        assert max_slip < 15 and elapsed < 50
        assert any("PHASE -> COAST" in line for line in log)
    print(f"{distance:4} blocks, Y={peak}: peak {top:.1f}, max slip {max_slip:.1f} deg, "
          f"nose offset {impact:.2f}, time {elapsed:.1f}s")


if __name__ == "__main__":
    flight(452, 1000, 1.249)
    flight(452, 1000, 1.249, lag=.10)
    flight(695, 200, -1.557)
    flight(100, 1000, .42)
    flight(1925, 200, 2.7)
    flight(8000, 40, -3.2, interval=.15)
