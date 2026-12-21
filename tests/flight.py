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
# Rounded Sable measurements. Body +Y points to the nose.
INERTIA = np.array([[797.73, 0, 0], [0, 111.774, 1.757], [0, 1.757, 797.31]])
WIRED_INERTIA = np.array([[860.047, 0, 0], [0, 128.538, 6.367], [0, 6.367, 849.080]])
AXES = [(1, 0), (-1, 0), (0, 1), (0, -1)]
MOUNTS = [(x, -3.76, z) for x, z in AXES] + [
    (-x / 2, arm, -z / 2) for arm in (-4.15, 3.72) for x, z in AXES
]
DIRECTION = [(0, 1, 0)] * 4 + [(x, 0, z) for x, z in AXES] * 2
WIRED_MOUNTS = [(x, -3.92, z+.04) for x, z in AXES] + [
    (-x / 2, arm, .04-z / 2) for arm in (-4.31, 3.56) for x, z in AXES
]
CAP = np.array([400.] * 4 + [120.] * 8)


def rotation(q):
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def flight(distance, heading, interval=.10, lag=.05, *, move=False, pad_y=-55.,
           target_y=None, legacy=False, interactive=False, port=None,
           timer_lag=0., disk_full=False, wired_build=False, cable=None):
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
    if wired_build:
        mass, inertia, mounts, computer_y = 85.75, WIRED_INERTIA, WIRED_MOUNTS, .62
    else:
        mass, inertia, mounts, computer_y = 83., INERTIA, MOUNTS, .8
    inverse = np.linalg.inv(inertia)
    torque = np.cross(mounts, DIRECTION)
    pc_offset = np.array([0., computer_y, .04 if wired_build else 0.])
    shell_offset = pc_offset + [0., 6., 0.]
    # The wired build has off-centre mains. The RCS reaches full power
    # before the mains do during the simulated start on an unlocked pad.
    drift_limit = .1 if wired_build else 1e-6
    vertical_limit = math.cos(math.radians(.5)) if wired_build else .999999
    elapsed = 0.
    top = pad_y
    impact = None
    max_slip = 0.
    history = []
    held_ticks = 5 if move else 0
    released_at = interval * held_ticks
    pin_writes = []
    shell_height = None
    signal_height = None
    timer_waits = []
    released = []

    def set_output(pin, value):
        nonlocal signal_height
        assert pin == 1
        pin_writes.append((elapsed, value))
        if value:
            assert velocity[1] < 0 and np.all(previous[:4] == 0)
            signal_height = position[1] + rotation(q)[1] @ shell_offset - goal[1]
            if port == "error":
                raise RuntimeError("disconnected")
            if port == "rejected":
                return False

    def vec(v):
        return lua.table(x=float(v[0]), y=float(v[1]), z=float(v[2]))

    def state():
        orientation = vec(q)
        orientation.w = float(q[3])
        computer = position + rotation(q) @ pc_offset
        if port == "off_target":
            computer[0] += 40
        if port == "partial_position":
            computer[1] = np.nan
        return lua.table(position=vec(position), velocity=vec(velocity), orientation=orientation,
                         computerPosition=vec(computer) if port != "no_position" else None,
                         angularVelocity=vec(np.degrees(rotation(q) @ spin)), mass=mass)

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
        if impact is None:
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
            spin[:] += (inverse @ (f @ torque - np.cross(spin, inertia @ spin))) / 40
            x, y, z = spin / 80
            q[:] += np.array([[0,z,-y,x], [-z,0,x,y], [y,-x,0,z], [-x,-y,-z,0]]) @ q
            q[:] /= np.linalg.norm(q)
            body = rotation(q)
            velocity[:] += (body @ (f @ DIRECTION) / mass - .09 * velocity - [0,11,0]) / 40
            position[:] += velocity / 40
            elapsed += .025
            # Model a direct CEE port and a CBC block update two game ticks later.
            if pin_writes and pin_writes[-1][1] and shell_height is None:
                if elapsed - pin_writes[-1][0] >= .10 - 1e-6:
                    shell_height = position[1] + body[1] @ shell_offset - goal[1]
            if position[1] < pad_y and elapsed < released_at + 1:
                position[1], velocity[1] = pad_y, 0
            if position[1] < 400 and velocity[1] >= 0:
                drift = np.linalg.norm((position - pad)[::2])
                assert drift < drift_limit, (elapsed, drift)
                assert body[1, 1] > vertical_limit, (elapsed, body[1, 1])
            top = max(top, position[1])
            speed = np.linalg.norm(velocity)
            if speed > 2:
                slip = math.acos(np.clip(body[:,1] @ velocity / speed, -1, 1))
                max_slip = max(max_slip, math.degrees(slip))
            nose = position + body @ shell_offset
            if elapsed > released_at + 2 and nose[1] <= goal[1] and velocity[1] < 0:
                impact = math.hypot(*(nose - goal)[::2])
                velocity[1] = 0
                break

    nozzles = lua.table_from([
        lua.table(id=i+1, position=vec(p), direction=vec(DIRECTION[i]), maxThrust=float(CAP[i]),
                  type="thruster" if i < 4 else "rcs_thruster")
        for i, p in enumerate(mounts)
    ])
    api.ship = lua.table(isOnShip=lambda: True, getState=state,
                         getInertiaTensor=lambda: lua.table_from(inertia.tolist(), recursive=True))
    api.thrusters = lua.table(list=lambda: nozzles, setAll=advance, release=lambda: released.append(elapsed))
    if port is not None:
        api.cee = lua.table(
            getPortCount=lambda pin: {"missing": 0, "shared": 2}.get(port, 1),
            isPortPowered=lambda pin: port != "unpowered" and not (port == "outage" and elapsed > 1),
            setOutput=set_output,
        )
    def save(line):
        if disk_full and len(log) >= 100:
            raise RuntimeError("Out of space")
        log.append(line)

    api.save = save
    api.os.clock = lambda: elapsed
    lua.execute("""
        function noop() end
        colors={black=1,white=2,gray=3,cyan=4,blue=5,red=6,orange=7,yellow=8,lime=9,lightGray=10}
        keys={x=1,e=2,r=3,l=4}
        function screen(w,h,color)
            local x,y,fg,bg
            local t={getSize=function() return w,h end,isColor=function() return color end,
                clear=function() end,setCursorPos=function(a,b) x,y=a,b end,
                setBackgroundColor=function(c) bg=c end,setTextColor=function(c) fg=c end}
            function t.clear() t.rows={} end
            function t.write(s)
                assert(x>=1 and y>=1 and y<=h and x+#s-1<=w,s)
                assert(fg and bg and fg~=bg)
                if not color then assert(fg+bg==3) end
                t.rows[y]=s
            end
            function t.find(s)
                for i,v in pairs(t.rows) do if v:find(s,1,true) then return i end end
            end
            return t
        end
        term=screen(51,19,true)
        print=noop
        textutils={serialize=function() return "" end}
        fs={exists=function() return false end,
            open=function() return {writeLine=save,close=noop,flush=noop} end}
        os.getComputerID=function() return 5 end
        parallel={waitForAny=function(f) f() end}
    """)
    def sleep(seconds):
        if history and impact is None:
            timer_waits.append(seconds)
            simulate(previous, seconds + timer_lag)
    api.sleep = sleep
    args = [float(goal[0]), float(goal[2])]
    if cable:
        harness = Path(__file__).with_name("cable.lua").read_text(encoding="utf8")
        lua.execute(harness, PROGRAM, cable, *map(str, args), "" if target_y is None else str(target_y))
        assert "CABLE command accepted from PC #9" in log
    elif interactive:
        fields = [str(v) for v in args] + ["" if target_y is None else str(target_y)]
        answers = iter(["bad"] + fields + fields)
        lua.execute("""
            local step=0
            function os.pullEvent()
                step=step+1
                if step==1 then
                    assert(term.find("ONBOARD") and term.find("GROUND LINK"))
                    return "char","1"
                end
                assert(term.find("LAUNCH"))
                if step==2 then return "char","e" end
                return "key",keys.l,false
            end
        """)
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
    assert released[-1] == elapsed and impact is not None, log[-1]
    if disk_full:
        assert len(log) == 100 and sum(value for _, value in pin_writes) == 1
        assert not pin_writes[-1][1]
        print("Full CraftOS disk: completed, output low and engines released")
        return log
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
        assert shell_height is not None and abs(shell_height - 7) <= 2.7, shell_height
        sent, = [line for line in log if "WIRED pin=1 SENT" in line]
        assert "event=SENT" in log[log.index(sent)+1]
        fields = dict(item.split("=") for item in sent.split() if "=" in item)
        assert abs(float(fields["signalHeight"]) - signal_height) < .1, sent
        assert abs(float(fields["expected"]) - shell_height) < .1, sent
    elif port in ("error", "rejected"):
        assert sum(value for _, value in pin_writes) == 1 and not pin_writes[-1][1]
        assert any("WIRED set error=" in line for line in log)
        assert not any("WIRED pin=1 SENT" in line for line in log)
    else:
        assert not any(value for _, value in pin_writes), pin_writes
        if port == "off_target":
            assert any("WIRED pin=1 SKIPPED" in line and "reason=distance" in line for line in log)
        if timer_lag:
            assert timer_waits and any("reason=late" in line for line in log)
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
    flight(math.hypot(504.65, 31.11), math.atan2(31.11, -504.65), lag=.10,
           pad_y=-55.13, target_y=-55, port="ready", wired_build=True)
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
    flight(695, -1.557, target_y=70, move=True, pad_y=90, port="late", timer_lag=.15)
    flight(452, .2, port="rejected")
    flight(452, .2, port="partial_position")
    flight(452, .2, port="ready", disk_full=True)
    flight(695, -1.557, target_y=70, pad_y=90, port="ready", cable="cee")
    flight(452, .2, port="ready", cable="modem")
