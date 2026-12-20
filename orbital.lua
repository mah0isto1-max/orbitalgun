-- ============================================================================
-- orbital.lua (v2.0) — Orbital Cannon Hover & TVC Flight Controller
-- Fixed from v1.0 orbital.log:
--   1. Replaced iterative solver (which splayed T1/T2 outward +-22 deg in X
--      and starved Z-gimbal!) with exact closed-form 2-thruster TVC allocation:
--      ZERO wasted X-splay, 100% gimbal budget available for Pitch & Yaw!
--   2. Scaled attitude PID to actual inertia tensor (Ixx=298, Iyy=83, Izz=284)
--      at 5 Hz (dt=0.20s): KP_TILT=220, KD_TILT=380, KP_YAW=70, KD_YAW=105,
--      MAX_TORQUE_TILT=240, MAX_TORQUE_YAW=120.
--   3. Added fuel tank telemetry (left/right platinum_fluid_vessel) and
--      clamped setVector return logging.
--
-- Usage:
--   orbital        -> hover at world Y = 60.0
--   orbital 80     -> hover at world Y = 80.0
--   orbital +15    -> hover 15 blocks above current Y
--
-- Controls:
--   Space / LeftShift : +1m / -1m target altitude
--   PageUp / PageDown : +5m / -5m target altitude
--   Q / E             : rotate Yaw left / right (15 deg)
--   H                 : re-lock current X/Z position
--   L                 : smooth landing
--   X / Ctrl+T        : immediate emergency stop (thrusters.release)
-- ============================================================================

local VERSION          = "2.0"
local DEFAULT_TARGET_Y = 60.0
local MAX_CLIMB_VEL    = 2.5   -- m/s max ascent speed
local MAX_DESCENT_VEL  = 2.0   -- m/s max descent speed
local LAND_SPEED       = 0.65  -- m/s landing speed
local MAX_GIMBAL_DEG   = 22.0  -- gimbal cone limit (deg)
local MIN_THRUST_EACH  = 80.0  -- min vertical thrust per thruster (pN) to keep TVC authority
local MAX_LOG_TICKS    = 600   -- ~2 min at 5 Hz
local ABORT_TILT_DEG   = 80.0  -- emergency cutoff if flipped
local RECOVER_TILT_DEG = 25.0  -- focus 100% on uprighting above this tilt

-- Attitude PID (tuned for Ixx=298, Izz=284, Iyy=83 at dt=0.20s, zeta~0.75)
local KP_TILT         = 220.0
local KD_TILT         = 380.0
local KP_YAW          = 70.0
local KD_YAW          = 105.0
local MAX_TORQUE_TILT = 240.0
local MAX_TORQUE_YAW  = 120.0

-- Altitude PID
local KP_ALT = 1.0
local KD_ALT = 2.4
local KI_ALT = 0.25

-- Horizontal Position Hold PID (via gentle attitude tilt)
local KP_POS     = 0.25
local KD_VEL     = 1.40
local MAX_TILT_A = 1.10  -- max lateral accel via tilt (~5.7 deg at g=11)

-- ---------- CLI Arguments ----------
local args = { ... }
local cliTargetY = nil
local cliRelY = nil
if args[1] then
  local s = tostring(args[1])
  if s:sub(1, 1) == "+" or s:sub(1, 1) == "-" then
    cliRelY = tonumber(s)
  else
    cliTargetY = tonumber(s)
  end
end

-- ---------- Logger ----------
local LOG_PATH = "orbital.log"
local logFile = fs.open(LOG_PATH, "w")
local function logLine(s)
  if logFile then logFile.writeLine(s) end
end
local function flushLog()
  if logFile then logFile.flush() end
end

local function fmtVec(v)
  if not v then return "nil" end
  return string.format("(%.3f,%.3f,%.3f)", v.x or 0, v.y or 0, v.z or 0)
end

local function fmtQuat(q)
  if not q then return "nil" end
  return string.format("(%.4f,%.4f,%.4f,%.4f)", q.x or 0, q.y or 0, q.z or 0, q.w or 0)
end

-- ---------- Math ----------
local function clamp(v, lo, hi)
  if v < lo then return lo elseif v > hi then return hi end
  return v
end

local function cross(a, b)
  return {
    x = a.y * b.z - a.z * b.y,
    y = a.z * b.x - a.x * b.z,
    z = a.x * b.y - a.y * b.x,
  }
end

local function normalize(v)
  local len = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
  if len < 1e-6 then return { x = 0, y = 1, z = 0 } end
  return { x = v.x / len, y = v.y / len, z = v.z / len }
end

local function quatRotate(q, v)
  local qx, qy, qz, qw = q.x, q.y, q.z, q.w
  local tx = 2 * (qy * v.z - qz * v.y)
  local ty = 2 * (qz * v.x - qx * v.z)
  local tz = 2 * (qx * v.y - qy * v.x)
  return {
    x = v.x + qw * tx + (qy * tz - qz * ty),
    y = v.y + qw * ty + (qz * tx - qx * tz),
    z = v.z + qw * tz + (qx * ty - qy * tx),
  }
end

local function quatRotateInv(q, v)
  return quatRotate({ x = -q.x, y = -q.y, z = -q.z, w = q.w }, v)
end

local function wrapAngle(a)
  while a > math.pi do a = a - 2 * math.pi end
  while a < -math.pi do a = a + 2 * math.pi end
  return a
end

local function getYaw(fwd)
  return math.atan2(-fwd.z, fwd.x)
end

-- ---------- API & Hardware Diagnostics ----------
logLine("================================================================")
logLine("ORBITAL CANNON CONTROLLER v" .. VERSION .. " | Computer ID: " .. tostring(os.getComputerID()))
logLine("================================================================")

if not ship or not thrusters then
  logLine("FATAL: Missing 'ship' or 'thrusters' API (Create: Propulsion).")
  flushLog()
  if logFile then logFile.close() end
  error("Missing 'ship' or 'thrusters' API (Create: Propulsion).")
end

if not ship.isOnShip() then
  logLine("FATAL: Computer is not on an assembled ship!")
  flushLog()
  if logFile then logFile.close() end
  error("Cannon is not assembled as a ship!")
end

pcall(thrusters.release)

-- Inspect CEE
local function readPowerStatus()
  local info = { v = nil, pin2V = nil, analog2 = nil }
  if not cee then return info end
  local okV, volts = pcall(cee.getPowerVoltage)
  if okV then info.v = tonumber(volts) end
  local okS2, s2v = pcall(cee.getSignalVoltage, 2)
  if okS2 then info.pin2V = tonumber(s2v) end
  local okA2, a2 = pcall(cee.getAnalogInput, 2)
  if okA2 then info.analog2 = tonumber(a2) end
  return info
end

if cee then
  local pwr = readPowerStatus()
  logLine(string.format("CEE: V=%.2f pin2V=%s analog2=%s",
    pwr.v or -1, tostring(pwr.pin2V), tostring(pwr.analog2)))
end

-- Inspect fuel tanks on left/right
local tankL = peripheral.wrap("left")
local tankR = peripheral.wrap("right")
local function readTankPct(tank)
  if not tank or not tank.tanks then return nil end
  local ok, ts = pcall(tank.tanks)
  if ok and type(ts) == "table" and ts[1] then
    local amt = tonumber(ts[1].amount) or 0
    local cap = tonumber(ts[1].capacity) or 0
    if cap > 0 then return (amt / cap) * 100.0, amt, cap end
    return nil, amt, cap
  end
  return nil
end

do
  local pL, aL, cL = readTankPct(tankL)
  local pR, aR, cR = readTankPct(tankR)
  logLine(string.format("FUEL0: L=%s (%s/%s) R=%s (%s/%s)",
    pL and string.format("%.1f%%", pL) or "-", tostring(aL), tostring(cL),
    pR and string.format("%.1f%%", pR) or "-", tostring(aR), tostring(cR)))
end

-- ---------- Ship & Thrusters Dump ----------
local st0 = ship.getState()
local rawMass0 = tonumber(st0.mass) or 0
local grav0 = st0.gravity or { x = 0, y = -11.0, z = 0 }
local p0 = st0.position or { x = 0, y = 0, z = 0 }
local q0 = st0.orientation or { x = 0, y = 0, z = 0, w = 1 }

logLine("=== SHIP INITIAL STATE ===")
logLine(string.format("rawMass=%.4f gravity=%s pos0=%s quat0=%s",
  rawMass0, fmtVec(grav0), fmtVec(p0), fmtQuat(q0)))
if ship.getInertiaTensor then
  local okI, inertia = pcall(ship.getInertiaTensor)
  if okI and inertia then
    logLine("inertia=" .. textutils.serialize(inertia):gsub("\n", " "))
  end
end

local rawList = thrusters.list()
if #rawList == 0 then
  logLine("FATAL: thrusters.list() is empty!")
  flushLog()
  if logFile then logFile.close() end
  error("thrusters.list() is empty!")
end

logLine("=== THRUSTERS (" .. #rawList .. ") ===")
local vecThrusters = {}
local maxSingleThrust = 0
for i, t in ipairs(rawList) do
  local mt = tonumber(t.maxThrust) or 0
  if mt > maxSingleThrust then maxSingleThrust = mt end
  local pos = t.position or { x = 0, y = 0, z = 0 }
  local dir = normalize(t.direction or { x = 0, y = 1, z = 0 })
  local trq = t.torque or cross(pos, dir)
  logLine(string.format("#%02d id=%s type=%s vec=%s maxT=%.2f obs=%s pos=%s dir=%s trq=%s",
    i, tostring(t.id), tostring(t.type), tostring(t.vector), mt,
    tostring(t.obstruction), fmtVec(pos), fmtVec(dir), fmtVec(trq)))
  if t.vector == true then
    vecThrusters[#vecThrusters + 1] = {
      id   = t.id,
      maxT = mt,
      pos  = pos,
    }
  end
end

if #vecThrusters ~= 2 then
  logLine("FATAL: Expected 2 vector thrusters, found " .. #vecThrusters)
  flushLog()
  if logFile then logFile.close() end
  error("Expected 2 vector thrusters, found " .. #vecThrusters)
end

-- Sort the 2 thrusters along their separation axis (X or Z)
local dxSep = math.abs(vecThrusters[2].pos.x - vecThrusters[1].pos.x)
local dzSep = math.abs(vecThrusters[2].pos.z - vecThrusters[1].pos.z)
local sepAxis = (dxSep >= dzSep) and "X" or "Z"
if sepAxis == "X" then
  if vecThrusters[1].pos.x > vecThrusters[2].pos.x then
    vecThrusters[1], vecThrusters[2] = vecThrusters[2], vecThrusters[1]
  end
else
  if vecThrusters[1].pos.z > vecThrusters[2].pos.z then
    vecThrusters[1], vecThrusters[2] = vecThrusters[2], vecThrusters[1]
  end
end

local T1, T2 = vecThrusters[1], vecThrusters[2]
local massScale = (rawMass0 > 500 and maxSingleThrust > 0 and maxSingleThrust < 5000) and 0.001 or 1.0
local mass0 = rawMass0 * massScale
local gMag0 = math.max(1.0, math.abs(grav0.y or 11.0))

logLine(string.format("CONFIG: sepAxis=%s | T1.pos=%s T2.pos=%s | mass=%.2f weight=%.1f pN",
  sepAxis, fmtVec(T1.pos), fmtVec(T2.pos), mass0, mass0 * gMag0))

local TAN_GIMBAL = math.tan(math.rad(MAX_GIMBAL_DEG))

-- ---------- Exact Closed-Form 2-Thruster TVC Allocation ----------
-- Zero wasted inward/outward splay!
-- For thrusters separated along X (x1 < x2, yAvg < 0):
--   Fy1 + Fy2 = fLocY
--   x1*Fy1 + x2*Fy2 = tz            (roll via differential thrust)
--   yAvg*(Fz1 + Fz2) - zAvg*fLocY = tx   (pitch via symmetric Z gimbal)
--   -(x1*Fz1 + x2*Fz2) = ty         (yaw via antisymmetric Z gimbal)
--   Fx1 = Fx2 = 0                   (ZERO splay!)
local function solveTwoTVC(fLocY, tx, ty, tz)
  local yAvg = 0.5 * (T1.pos.y + T2.pos.y)
  if math.abs(yAvg) < 0.05 then yAvg = (yAvg >= 0) and 0.05 or -0.05 end

  local fx1, fy1, fz1 = 0, 0, 0
  local fx2, fy2, fz2 = 0, 0, 0

  if sepAxis == "X" then
    local x1, x2 = T1.pos.x, T2.pos.x
    local dx = x2 - x1
    local zAvg = 0.5 * (T1.pos.z + T2.pos.z)

    -- 1) Vertical lift + Roll (tz)
    fy2 = (tz - x1 * fLocY) / dx
    fy1 = fLocY - fy2
    fy1 = clamp(fy1, MIN_THRUST_EACH, T1.maxT)
    fy2 = clamp(fy2, MIN_THRUST_EACH, T2.maxT)

    -- 2) Pitch (tx) + Yaw (ty) via Z gimbal
    local fySum = fy1 + fy2
    local fzSum = (tx + zAvg * fySum) / yAvg
    -- tau_y = -(x1*fz1 + x2*fz2); with fz1 + fz2 = fzSum:
    -- fz2 = (-ty - x1*fzSum) / (x2 - x1)
    fz2 = (-ty - x1 * fzSum) / dx
    fz1 = fzSum - fz2
  else
    -- Thrusters separated along Z (z1 < z2)
    local z1, z2 = T1.pos.z, T2.pos.z
    local dz = z2 - z1
    local xAvg = 0.5 * (T1.pos.x + T2.pos.x)

    -- 1) Vertical lift + Pitch (tx = -(z1*fy1 + z2*fy2))
    fy2 = (-tx - z1 * fLocY) / dz
    fy1 = fLocY - fy2
    fy1 = clamp(fy1, MIN_THRUST_EACH, T1.maxT)
    fy2 = clamp(fy2, MIN_THRUST_EACH, T2.maxT)

    -- 2) Roll (tz = -yAvg*(fx1 + fx2) + xAvg*fySum) + Yaw (ty = z1*fx1 + z2*fx2)
    local fySum = fy1 + fy2
    local fxSum = (xAvg * fySum - tz) / yAvg
    fx2 = (ty - z1 * fxSum) / dz
    fx1 = fxSum - fx2
  end

  local function finalize(thr, fx, fy, fz)
    local maxLat = fy * TAN_GIMBAL
    local lat = math.sqrt(fx * fx + fz * fz)
    if lat > maxLat and lat > 1e-9 then
      local s = maxLat / lat
      fx = fx * s
      fz = fz * s
    end
    local mag = math.sqrt(fx * fx + fy * fy + fz * fz)
    if mag > thr.maxT and mag > 1e-9 then
      local s = thr.maxT / mag
      fx = fx * s
      fy = fy * s
      fz = fz * s
      mag = thr.maxT
    end
    local dir = (mag > 1e-3) and { x = fx / mag, y = fy / mag, z = fz / mag } or { x = 0, y = 1, z = 0 }
    return mag, dir, { x = fx, y = fy, z = fz }
  end

  local mag1, dir1, F1 = finalize(T1, fx1, fy1, fz1)
  local mag2, dir2, F2 = finalize(T2, fx2, fy2, fz2)

  -- Achieved torque & force residuals for logging
  local tau1 = cross(T1.pos, F1)
  local tau2 = cross(T2.pos, F2)
  local achTx = tau1.x + tau2.x
  local achTy = tau1.y + tau2.y
  local achTz = tau1.z + tau2.z
  local terr = math.sqrt((achTx - tx)^2 + (achTy - ty)^2 + (achTz - tz)^2)
  local ferr = math.abs((F1.y + F2.y) - fLocY)

  local thrustsMap = { [T1.id] = mag1, [T2.id] = mag2 }
  local vectorsMap = { [T1.id] = dir1, [T2.id] = dir2 }
  return thrustsMap, vectorsMap, ferr, terr
end

-- ---------- Flight State ----------
local fwd0 = (st0.computerAxes and st0.computerAxes.right) or quatRotate(q0, { x = 1, y = 0, z = 0 })
local initTargetY = DEFAULT_TARGET_Y
if cliTargetY then
  initTargetY = cliTargetY
elseif cliRelY then
  initTargetY = p0.y + cliRelY
end

local state = {
  running   = true,
  mode      = "HOVER",
  targetX   = p0.x,
  targetY   = initTargetY,
  targetZ   = p0.z,
  curYaw    = getYaw(fwd0),
  targetYaw = getYaw(fwd0),
  altInt    = 0.0,
  tiltDeg   = 0.0,
  lastErr   = "OK",
  pwr       = readPowerStatus(),
  fuelL     = readTankPct(tankL),
  fuelR     = readTankPct(tankR),
  landStill = 0,
}

logLine(string.format("=== FLIGHT START | target=(%.2f, %.2f, %.2f) | yaw0=%.1f deg ===",
  state.targetX, state.targetY, state.targetZ, math.deg(state.targetYaw)))
logLine("tick dt mode | posX posY posZ | errX errY errZ | vx vy vz | tilt yaw | wx wy wz | fLocY tLoc(x,y,z) | ferr terr | cmds")
flushLog()

-- ---------- Main Flight Loop ----------
local function flightLoop()
  local tick = 0
  local prevPos = p0
  local prevClock = os.clock()
  local vx, vy, vz = 0, 0, 0

  while state.running do
    tick = tick + 1

    local st = ship.getState()
    local now = os.clock()
    local rawDt = now - prevClock
    if rawDt < 0.04 then
      sleep(0.05)
      now = os.clock()
      rawDt = now - prevClock
    end
    local dt = clamp(rawDt, 0.04, 0.5)
    prevClock = now

    local pos       = st.position
    local angVelDeg = st.angularVelocity or { x = 0, y = 0, z = 0 }
    local q         = st.orientation
    local mass      = (tonumber(st.mass) or rawMass0) * massScale
    local grav      = st.gravity or grav0
    local gMag      = math.max(1.0, math.abs(grav.y or 11.0))

    if st.velocity and st.velocity.x then
      vx, vy, vz = st.velocity.x, st.velocity.y, st.velocity.z
    else
      local rawVx = (pos.x - prevPos.x) / dt
      local rawVy = (pos.y - prevPos.y) / dt
      local rawVz = (pos.z - prevPos.z) / dt
      vx = vx * 0.25 + rawVx * 0.75
      vy = vy * 0.25 + rawVy * 0.75
      vz = vz * 0.25 + rawVz * 0.75
    end
    prevPos = pos

    -- Angular velocity in world frame (rad/s)
    local wx = math.rad(angVelDeg.x or 0)
    local wy = math.rad(angVelDeg.y or 0)
    local wz = math.rad(angVelDeg.z or 0)

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    state.tiltDeg = math.deg(math.acos(clamp(upWorld.y, -1, 1)))

    if state.tiltDeg > ABORT_TILT_DEG then
      state.lastErr = string.format("ABORT: tilt %.1f > %.0f", state.tiltDeg, ABORT_TILT_DEG)
      logLine(string.format("%04d %.2f ABORT | tilt=%.1f pos=%s", tick, dt, state.tiltDeg, fmtVec(pos)))
      flushLog()
      state.running = false
      break
    end

    local errX = state.targetX - pos.x
    local errY = state.targetY - pos.y
    local errZ = state.targetZ - pos.z

    -- Altitude controller
    local ay
    if state.mode == "LAND" then
      ay = clamp((-LAND_SPEED - vy) * KD_ALT, -3.0, 3.0)
      if math.abs(vy) < 0.08 and tick > 20 then
        state.landStill = state.landStill + 1
        if state.landStill >= 8 then
          state.lastErr = "LANDED"
          state.running = false
          break
        end
      else
        state.landStill = 0
      end
    else
      if math.abs(errY) < 6.0 then
        state.altInt = clamp(state.altInt + errY * dt, -3.0, 3.0)
      end
      local desiredVy = clamp(errY * KP_ALT, -MAX_DESCENT_VEL, MAX_CLIMB_VEL)
      ay = clamp((desiredVy - vy) * KD_ALT + state.altInt * KI_ALT, -3.5, 4.5)
    end

    -- Horizontal position hold -> desiredUp vector
    local desiredUp
    if state.tiltDeg > RECOVER_TILT_DEG then
      desiredUp = { x = 0, y = 1, z = 0 }
    else
      local ax = clamp(errX * KP_POS - vx * KD_VEL, -MAX_TILT_A, MAX_TILT_A)
      local az = clamp(errZ * KP_POS - vz * KD_VEL, -MAX_TILT_A, MAX_TILT_A)
      desiredUp = normalize({ x = ax, y = gMag, z = az })
    end

    local fLocY = math.max(MIN_THRUST_EACH * 2.0, mass * (gMag + ay) / math.max(0.60, upWorld.y))

    -- Attitude & Yaw PD in world frame -> rotate to local frame
    local tiltErr  = cross(upWorld, desiredUp)
    local fwdWorld = (st.computerAxes and st.computerAxes.right) or quatRotate(q, { x = 1, y = 0, z = 0 })
    local curYaw   = getYaw(fwdWorld)
    state.curYaw   = curYaw
    local yawErr   = wrapAngle(state.targetYaw - curYaw)

    local torqueW = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT, -MAX_TORQUE_TILT, MAX_TORQUE_TILT),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,  -MAX_TORQUE_YAW,  MAX_TORQUE_YAW),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT, -MAX_TORQUE_TILT, MAX_TORQUE_TILT),
    }
    local tLoc = quatRotateInv(q, torqueW)

    local thrustsMap, vectorsMap, ferr, terr = solveTwoTVC(fLocY, tLoc.x, tLoc.y, tLoc.z)

    -- Apply gimbal vectors & thrust
    local anyErr = nil
    local v1, v2 = vectorsMap[T1.id], vectorsMap[T2.id]
    local okV1, act1 = pcall(thrusters.setVector, T1.id, v1, "local")
    local okV2, act2 = pcall(thrusters.setVector, T2.id, v2, "local")
    if not okV1 then anyErr = "v1:" .. tostring(act1) end
    if not okV2 then anyErr = "v2:" .. tostring(act2) end

    local okT, errT = pcall(thrusters.setAll, thrustsMap)
    if not okT then anyErr = "thr:" .. tostring(errT) end
    state.lastErr = anyErr or "OK"

    if tick % 20 == 0 then
      state.pwr = readPowerStatus()
      state.fuelL = readTankPct(tankL)
      state.fuelR = readTankPct(tankR)
    end

    if tick <= MAX_LOG_TICKS then
      local a1s = (okV1 and type(act1) == "table") and string.format("(%.2f,%.2f,%.2f)", act1.x or 0, act1.y or 0, act1.z or 0) or "-"
      local a2s = (okV2 and type(act2) == "table") and string.format("(%.2f,%.2f,%.2f)", act2.x or 0, act2.y or 0, act2.z or 0) or "-"
      logLine(string.format(
        "%04d %.2f %-5s | %.2f %.2f %.2f | %+.2f %+.2f %+.2f | %+.2f %+.2f %+.2f | %.1f %.0f | %+.2f %+.2f %+.2f | %.1f (%+.1f,%+.1f,%+.1f) | %.1f %.1f | T1=%.1f%s T2=%.1f%s%s",
        tick, dt, state.mode,
        pos.x, pos.y, pos.z,
        errX, errY, errZ,
        vx, vy, vz,
        state.tiltDeg, math.deg(curYaw),
        wx, wy, wz,
        fLocY, tLoc.x, tLoc.y, tLoc.z,
        ferr, terr,
        thrustsMap[T1.id], a1s,
        thrustsMap[T2.id], a2s,
        anyErr and (" ERR=" .. anyErr) or ""
      ))
      if tick % 10 == 0 then flushLog() end
    end

    if tick % 5 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== ORBITAL CANNON v" .. VERSION .. " ===")
      print(string.format("Mode: %-5s | dt: %.2fs | Tilt: %.1f deg", state.mode, dt, state.tiltDeg))
      print(string.format("Y: %.2f / %.1f (Vy %+.2f)", pos.y, state.targetY, vy))
      print(string.format("Err X:%+.2f  Z:%+.2f | Yaw:%.0f", errX, errZ, math.deg(curYaw)))
      print(string.format("T1:%.0f T2:%.0f pN | %s", thrustsMap[T1.id], thrustsMap[T2.id], state.lastErr))
      print(string.format("V:%s | Fuel L:%s R:%s",
        state.pwr.v and string.format("%.0fV", state.pwr.v) or "-",
        state.fuelL and string.format("%.0f%%", state.fuelL) or "-",
        state.fuelR and string.format("%.0f%%", state.fuelR) or "-"))
      print("[Spc/Shf]+-1m [PgU/D]+-5m [Q/E]Yaw [L]Land [X]Off")
    end
  end
end

-- ---------- Keyboard Loop ----------
local function keyLoop()
  while state.running do
    local _, key = os.pullEvent("key")
    if key == keys.x then
      state.running = false
      break
    elseif key == keys.l then
      state.mode = "LAND"
      state.landStill = 0
    elseif key == keys.space then
      state.mode = "HOVER"
      state.targetY = state.targetY + 1.0
    elseif key == keys.leftShift or key == keys.rightShift then
      state.mode = "HOVER"
      state.targetY = state.targetY - 1.0
    elseif key == keys.pageUp then
      state.mode = "HOVER"
      state.targetY = state.targetY + 5.0
    elseif key == keys.pageDown then
      state.mode = "HOVER"
      state.targetY = state.targetY - 5.0
    elseif key == keys.q then
      state.targetYaw = wrapAngle(state.targetYaw + math.rad(15))
    elseif key == keys.e then
      state.targetYaw = wrapAngle(state.targetYaw - math.rad(15))
    elseif key == keys.h then
      local stNow = ship.getState()
      if stNow and stNow.position then
        state.targetX = stNow.position.x
        state.targetZ = stNow.position.z
      end
    end
  end
end

-- ---------- Run with Safe Cleanup ----------
local okRun, errRun = pcall(function()
  parallel.waitForAny(flightLoop, keyLoop)
end)

pcall(thrusters.release)
logLine(string.format("=== FLIGHT END ok=%s err=%s lastErr=%s ===",
  tostring(okRun), tostring(errRun), tostring(state.lastErr)))
flushLog()
if logFile then logFile.close() end

term.clear()
term.setCursorPos(1, 1)
print("=== ORBITAL CANNON STOPPED ===")
print("Thrusters released.")
print("Status: " .. tostring(state.lastErr))
if not okRun then
  print("Runtime error: " .. tostring(errRun))
end
print("Log saved to: " .. LOG_PATH .. " (PC ID: " .. tostring(os.getComputerID()) .. ")")
