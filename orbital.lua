-- ============================================================================
-- orbital.lua (v1.0) — Orbital Cannon Hover & TVC Flight Controller
-- Phase 1: Rock-solid hover at target altitude (default Y = 60.0)
--          + full diagnostic & telemetry logging to orbital.log
--
-- Hardware expected:
--   - 2 vertical Liquid Vector Thrusters (Create: Propulsion)
--     (automatically supports any additional vector / fixed / RCS thrusters)
--   - CEE Electric Computer:
--       * Signal 1: Fire Controller (inspected safely, NEVER fired in v1)
--       * Signal 2: Signal Port on Battery/Accumulator (charge telemetry)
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

local VERSION          = "1.0"
local DEFAULT_TARGET_Y = 60.0
local MAX_CLIMB_VEL    = 2.5   -- m/s max ascent speed
local MAX_DESCENT_VEL  = 2.0   -- m/s max descent speed
local LAND_SPEED       = 0.65  -- m/s landing speed
local MAX_GIMBAL_DEG   = 22.0  -- conservative gimbal cone limit for solver (deg)
local MIN_THRUST_FRAC  = 0.30  -- min vertical lift fraction to keep TVC authority
local MAX_LOG_TICKS    = 600   -- ~60s at 10 Hz
local ABORT_TILT_DEG   = 82.0  -- emergency cutoff if flipped almost upside-down
local RECOVER_TILT_DEG = 35.0  -- focus 100% on uprighting above this tilt

-- Attitude PID (conservative & well-damped for 58 kpg tall orbital cannon)
local KP_TILT    = 36.0
local KD_TILT    = 28.0
local KP_YAW     = 14.0
local KD_YAW     = 14.0
local MAX_TORQUE = 45.0

-- Altitude PID
local KP_ALT     = 1.0
local KD_ALT     = 2.4
local KI_ALT     = 0.25

-- Horizontal Position Hold PID (via gentle attitude tilt)
local KP_POS     = 0.35
local KD_VEL     = 1.60
local MAX_TILT_A = 1.20  -- max lateral accel via tilt (~6.2 deg at g=11)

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
  if logFile then
    logFile.writeLine(s)
  end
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

local function dot(a, b)
  return a.x * b.x + a.y * b.y + a.z * b.z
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

local function nearestCardinal(v)
  local ax, ay, az = math.abs(v.x), math.abs(v.y), math.abs(v.z)
  if ay >= ax and ay >= az then
    return { x = 0, y = (v.y >= 0) and 1 or -1, z = 0 }
  elseif ax >= ay and ax >= az then
    return { x = (v.x >= 0) and 1 or -1, y = 0, z = 0 }
  else
    return { x = 0, y = 0, z = (v.z >= 0) and 1 or -1 }
  end
end

local function buildOrthoBasis(d0)
  local ref = (math.abs(d0.y) < 0.9) and { x = 0, y = 1, z = 0 } or { x = 1, y = 0, z = 0 }
  local u = normalize(cross(ref, d0))
  local v = normalize(cross(d0, u))
  return u, v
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

-- Release any prior thrust/gimbal state first
pcall(thrusters.release)

-- Inspect CEE (Electric Computer, Signal 1 Fire Controller, Signal 2 Battery)
local batteryPeriph = nil
local function inspectCEE()
  if not cee then
    logLine("CEE API: not present (standard CC computer)")
    return
  end
  logLine("=== CEE DIAGNOSTICS ===")
  local okP, hasP = pcall(cee.hasPower)
  local okV, volts = pcall(cee.getPowerVoltage)
  local okW, watts = pcall(cee.getDeliveredPower)
  local okS, sState = pcall(cee.getSupplyState)
  logLine(string.format("CEE Power: hasPower=%s V=%.2f W=%.2f state=%s",
    tostring(okP and hasP), okV and tonumber(volts) or -1, okW and tonumber(watts) or -1, tostring(okS and sState)))

  for pin = 1, 2 do
    local role = (pin == 1) and "FIRE_CONTROLLER" or "BATTERY_PORT"
    local okHP, hasPer = pcall(cee.hasPeripheral, pin)
    local okPT, pType  = pcall(cee.getPeripheralType, pin)
    local okAI, aIn    = pcall(cee.getAnalogInput, pin)
    local okDI, dIn    = pcall(cee.getInput, pin)
    logLine(string.format("Pin %d (%s): hasPeriph=%s type=%s analogIn=%s digIn=%s",
      pin, role, tostring(okHP and hasPer), tostring(okPT and pType),
      tostring(okAI and aIn), tostring(okDI and dIn)))

    if okHP and hasPer then
      local okG, dev = pcall(cee.getPeripheral, pin)
      if okG and type(dev) == "table" then
        local methods = {}
        for k, v in pairs(dev) do
          if type(v) == "function" then
            methods[#methods + 1] = tostring(k)
          end
        end
        table.sort(methods)
        logLine("  Pin " .. pin .. " methods: " .. table.concat(methods, ", "))
        if pin == 2 then
          batteryPeriph = dev
        end
      end
    end
  end
end

local function readBatteryStatus()
  local info = { v = nil, pct = nil, energy = nil, cap = nil, analog = nil }
  if not cee then return info end
  local okV, volts = pcall(cee.getPowerVoltage)
  if okV then info.v = tonumber(volts) end
  local okAI, aIn = pcall(cee.getAnalogInput, 2)
  if okAI then info.analog = tonumber(aIn) end

  if batteryPeriph then
    local function tryCall(names)
      for _, n in ipairs(names) do
        if type(batteryPeriph[n]) == "function" then
          local ok, val = pcall(batteryPeriph[n])
          if ok and type(val) == "number" then return val end
        end
      end
      return nil
    end
    info.energy = tryCall({ "getEnergy", "getCharge", "getStoredEnergy", "getEnergyStored", "getStored" })
    info.cap    = tryCall({ "getEnergyCapacity", "getMaxEnergy", "getCapacity", "getMaxCharge", "getMaxEnergyStored" })
    info.pct    = tryCall({ "getChargePercent", "getPercent", "getFillLevel", "getPercentage" })
    if not info.pct and info.energy and info.cap and info.cap > 0 then
      info.pct = (info.energy / info.cap) * 100.0
    end
  end
  return info
end

inspectCEE()

-- Inspect any attached CC peripherals (e.g. bottom Lidar, modems)
local periphNames = peripheral.getNames()
logLine("=== CC PERIPHERALS (" .. #periphNames .. ") ===")
local lidarDown = nil
for _, name in ipairs(periphNames) do
  local pType = peripheral.getType(name)
  logLine("  " .. tostring(name) .. " -> " .. tostring(pType))
  if name == "bottom" then
    local p = peripheral.wrap(name)
    if p and p.raycast then lidarDown = p end
  end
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
if ship.getEuler then
  local okE, h0, pitch0, roll0 = pcall(ship.getEuler)
  if okE then
    logLine(string.format("euler0=(h=%.2f, p=%.2f, r=%.2f)", h0 or 0, pitch0 or 0, roll0 or 0))
  end
end
if st0.computerAxes then
  logLine("computerAxes: right=" .. fmtVec(st0.computerAxes.right)
    .. " up=" .. fmtVec(st0.computerAxes.up)
    .. " fwd=" .. fmtVec(st0.computerAxes.forward))
end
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
local maxSingleThrust = 0
local totalUpThrust = 0
local vectorCount = 0
local actuators = {}

local TAN_GIMBAL = math.tan(math.rad(MAX_GIMBAL_DEG))

for i, t in ipairs(rawList) do
  local mt = tonumber(t.maxThrust) or 0
  if mt > maxSingleThrust then maxSingleThrust = mt end
  local pos = t.position or { x = 0, y = 0, z = 0 }
  local dir = normalize(t.direction or { x = 0, y = 1, z = 0 })
  local trq = t.torque or cross(pos, dir)
  local isVec = (t.vector == true)

  logLine(string.format("#%02d id=%s type=%s vec=%s core=%s noz=%s maxT=%.2f obs=%s pos=%s dir=%s trq=%s",
    i, tostring(t.id), tostring(t.type), tostring(isVec), tostring(t.core),
    tostring(t.nozzle), mt, tostring(t.obstruction), fmtVec(pos), fmtVec(dir), fmtVec(trq)))

  local d0 = isVec and nearestCardinal(dir) or dir
  if d0.y > 0.5 then totalUpThrust = totalUpThrust + mt end
  if isVec then vectorCount = vectorCount + 1 end

  local u0, v0 = buildOrthoBasis(d0)
  local td = cross(pos, d0)
  local tu = cross(pos, u0)
  local tv = cross(pos, v0)

  actuators[#actuators + 1] = {
    id    = t.id,
    type  = t.type,
    isVec = isVec,
    maxT  = mt,
    pos   = pos,
    d0    = d0, u0 = u0, v0 = v0,
    td    = td, tu = tu, tv = tv,
    a     = 0.0, -- thrust along d0
    b     = 0.0, -- thrust along u0 (vector only)
    c     = 0.0, -- thrust along v0 (vector only)
  }
end

local massScale = 1.0
if rawMass0 > 500 and maxSingleThrust > 0 and maxSingleThrust < 5000 then
  massScale = 0.001
end
local mass0 = rawMass0 * massScale
local gMag0 = math.max(1.0, math.abs(grav0.y or 11.0))
local weight0 = mass0 * gMag0
logLine(string.format("SUMMARY: mass=%.3f (scale=%.4f) weight=%.2f pN | totalUpThrust=%.2f pN | TWR=%.2f | vecCount=%d",
  mass0, massScale, weight0, totalUpThrust, (weight0 > 0) and (totalUpThrust / weight0) or 0, vectorCount))

local bat0 = readBatteryStatus()
logLine(string.format("BATTERY0: V=%s pct=%s E=%s/%s analog=%s",
  tostring(bat0.v), tostring(bat0.pct), tostring(bat0.energy), tostring(bat0.cap), tostring(bat0.analog)))

-- ---------- 3D Vector + Fixed Thruster Solver (Projected Coordinate Descent) ----------
-- Priority: Torque (attitude) > Vertical Force (Y) >> Lateral Force (X, Z)
-- Lateral force weight is kept small because with 2 vertical TVC thrusters,
-- pitch torque and lateral force are coupled; attitude MUST win!
local W_FX  = 0.02
local W_FY  = 1.00
local W_FZ  = 0.02
local W_T   = 30.0
local REG_U = 1e-4

-- Precompute denominators for coordinate descent
for i = 1, #actuators do
  local m = actuators[i]
  m.denA = W_FX*m.d0.x*m.d0.x + W_FY*m.d0.y*m.d0.y + W_FZ*m.d0.z*m.d0.z
         + W_T*(m.td.x*m.td.x + m.td.y*m.td.y + m.td.z*m.td.z) + REG_U
  m.invA = 1.0 / m.denA
  if m.isVec then
    m.denB = W_FX*m.u0.x*m.u0.x + W_FY*m.u0.y*m.u0.y + W_FZ*m.u0.z*m.u0.z
           + W_T*(m.tu.x*m.tu.x + m.tu.y*m.tu.y + m.tu.z*m.tu.z) + REG_U
    m.denC = W_FX*m.v0.x*m.v0.x + W_FY*m.v0.y*m.v0.y + W_FZ*m.v0.z*m.v0.z
           + W_T*(m.tv.x*m.tv.x + m.tv.y*m.tv.y + m.tv.z*m.tv.z) + REG_U
    m.invB = 1.0 / m.denB
    m.invC = 1.0 / m.denC
  end
end

local function solveActuators(fx, fy, fz, tx, ty, tz)
  local rfx, rfy, rfz = -fx, -fy, -fz
  local rtx, rty, rtz = -tx, -ty, -tz

  -- Warm-start residual from previous tick
  for i = 1, #actuators do
    local m = actuators[i]
    local a, b, c = m.a, m.b, m.c
    if a ~= 0 then
      rfx = rfx + m.d0.x * a; rfy = rfy + m.d0.y * a; rfz = rfz + m.d0.z * a
      rtx = rtx + m.td.x * a; rty = rty + m.td.y * a; rtz = rtz + m.td.z * a
    end
    if m.isVec then
      if b ~= 0 then
        rfx = rfx + m.u0.x * b; rfy = rfy + m.u0.y * b; rfz = rfz + m.u0.z * b
        rtx = rtx + m.tu.x * b; rty = rty + m.tu.y * b; rtz = rtz + m.tu.z * b
      end
      if c ~= 0 then
        rfx = rfx + m.v0.x * c; rfy = rfy + m.v0.y * c; rfz = rfz + m.v0.z * c
        rtx = rtx + m.tv.x * c; rty = rty + m.tv.y * c; rtz = rtz + m.tv.z * c
      end
    end
  end

  for _ = 1, 24 do
    for i = 1, #actuators do
      local m = actuators[i]
      if m.maxT > 0 then
        -- 1) Update axial component a
        local gradA = W_FX*m.d0.x*rfx + W_FY*m.d0.y*rfy + W_FZ*m.d0.z*rfz
                    + W_T*(m.td.x*rtx + m.td.y*rty + m.td.z*rtz) + REG_U*m.a
        local aNew = clamp(m.a - gradA * m.invA, 0.0, m.maxT)
        local bNew, cNew = m.b, m.c

        if m.isVec then
          -- Apply tentative da to residual before updating b, c
          local da0 = aNew - m.a
          if da0 ~= 0 then
            rfx = rfx + m.d0.x*da0; rfy = rfy + m.d0.y*da0; rfz = rfz + m.d0.z*da0
            rtx = rtx + m.td.x*da0; rty = rty + m.td.y*da0; rtz = rtz + m.td.z*da0
            m.a = aNew
          end

          -- 2) Update gimbal component b
          local gradB = W_FX*m.u0.x*rfx + W_FY*m.u0.y*rfy + W_FZ*m.u0.z*rfz
                      + W_T*(m.tu.x*rtx + m.tu.y*rty + m.tu.z*rtz) + REG_U*m.b
          bNew = m.b - gradB * m.invB

          -- 3) Update gimbal component c
          local gradC = W_FX*m.v0.x*rfx + W_FY*m.v0.y*rfy + W_FZ*m.v0.z*rfz
                      + W_T*(m.tv.x*rtx + m.tv.y*rty + m.tv.z*rtz) + REG_U*m.c
          cNew = m.c - gradC * m.invC

          -- Project (aNew, bNew, cNew) onto gimbal cone & maxThrust sphere
          local maxLat = aNew * TAN_GIMBAL
          local lat = math.sqrt(bNew*bNew + cNew*cNew)
          if lat > maxLat and lat > 1e-9 then
            local s = maxLat / lat
            bNew = bNew * s
            cNew = cNew * s
          end
          local mag = math.sqrt(aNew*aNew + bNew*bNew + cNew*cNew)
          if mag > m.maxT and mag > 1e-9 then
            local s = m.maxT / mag
            aNew = aNew * s
            bNew = bNew * s
            cNew = cNew * s
          end

          local da = aNew - m.a
          local db = bNew - m.b
          local dc = cNew - m.c
          if da ~= 0 or db ~= 0 or dc ~= 0 then
            m.a = aNew; m.b = bNew; m.c = cNew
            rfx = rfx + m.d0.x*da + m.u0.x*db + m.v0.x*dc
            rfy = rfy + m.d0.y*da + m.u0.y*db + m.v0.y*dc
            rfz = rfz + m.d0.z*da + m.u0.z*db + m.v0.z*dc
            rtx = rtx + m.td.x*da + m.tu.x*db + m.tv.x*dc
            rty = rty + m.td.y*da + m.tu.y*db + m.tv.y*dc
            rtz = rtz + m.td.z*da + m.tu.z*db + m.tv.z*dc
          end
        else
          local da = aNew - m.a
          if da ~= 0 then
            m.a = aNew
            rfx = rfx + m.d0.x*da; rfy = rfy + m.d0.y*da; rfz = rfz + m.d0.z*da
            rtx = rtx + m.td.x*da; rty = rty + m.td.y*da; rtz = rtz + m.td.z*da
          end
        end
      end
    end
  end

  local thrustsMap = {}
  local vectorsMap = {}
  for i = 1, #actuators do
    local m = actuators[i]
    if m.isVec then
      local vx = m.d0.x*m.a + m.u0.x*m.b + m.v0.x*m.c
      local vy = m.d0.y*m.a + m.u0.y*m.b + m.v0.y*m.c
      local vz = m.d0.z*m.a + m.u0.z*m.b + m.v0.z*m.c
      local mag = math.sqrt(vx*vx + vy*vy + vz*vz)
      thrustsMap[m.id] = mag
      if mag > 1e-3 then
        vectorsMap[m.id] = { x = vx / mag, y = vy / mag, z = vz / mag }
      else
        vectorsMap[m.id] = { x = m.d0.x, y = m.d0.y, z = m.d0.z }
      end
    else
      thrustsMap[m.id] = m.a
    end
  end

  local ferr = math.sqrt(rfx*rfx + rfy*rfy + rfz*rfz)
  local terr = math.sqrt(rtx*rtx + rty*rty + rtz*rtz)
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
  bat       = bat0,
  landStill = 0,
}

logLine(string.format("=== FLIGHT START | target=(%.2f, %.2f, %.2f) | yaw0=%.1f deg ===",
  state.targetX, state.targetY, state.targetZ, math.deg(state.targetYaw)))
logLine("tick dt mode | posX posY posZ | errX errY errZ | vx vy vz | tilt yawDeg | wx wy wz | fLocY tLoc(x,y,z) | ferr terr | cmds")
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

    -- Velocity: prefer physics velocity if provided, else filtered finite-diff
    if st.velocity and st.velocity.x then
      vx = st.velocity.x
      vy = st.velocity.y
      vz = st.velocity.z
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

    -- Emergency flip cutoff
    if state.tiltDeg > ABORT_TILT_DEG then
      state.lastErr = string.format("ABORT: tilt %.1f deg > %.0f", state.tiltDeg, ABORT_TILT_DEG)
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
      -- Anti-windup: only integrate when near target or not saturated
      if math.abs(errY) < 6.0 then
        state.altInt = clamp(state.altInt + errY * dt, -3.0, 3.0)
      end
      local desiredVy = clamp(errY * KP_ALT, -MAX_DESCENT_VEL, MAX_CLIMB_VEL)
      ay = clamp((desiredVy - vy) * KD_ALT + state.altInt * KI_ALT, -3.5, 4.5)
    end

    -- Horizontal position hold -> desiredUp vector
    local desiredUp
    if state.tiltDeg > RECOVER_TILT_DEG then
      -- Recovery priority: pure uprighting!
      desiredUp = { x = 0, y = 1, z = 0 }
    else
      local ax = clamp(errX * KP_POS - vx * KD_VEL, -MAX_TILT_A, MAX_TILT_A)
      local az = clamp(errZ * KP_POS - vz * KD_VEL, -MAX_TILT_A, MAX_TILT_A)
      desiredUp = normalize({ x = ax, y = gMag, z = az })
    end

    -- Vertical force in ship-local frame (with minimum floor for TVC authority)
    local minLift = mass * gMag * MIN_THRUST_FRAC
    local fLocY = math.max(minLift, mass * (gMag + ay) / math.max(0.55, upWorld.y))

    -- Attitude & Yaw PD in world frame -> rotate to local frame
    local tiltErr  = cross(upWorld, desiredUp)
    local fwdWorld = (st.computerAxes and st.computerAxes.right) or quatRotate(q, { x = 1, y = 0, z = 0 })
    local curYaw   = getYaw(fwdWorld)
    state.curYaw   = curYaw
    local yawErr   = wrapAngle(state.targetYaw - curYaw)

    local torqueW = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,  -MAX_TORQUE, MAX_TORQUE),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
    }
    local tLoc = quatRotateInv(q, torqueW)

    -- Solve 3D thrust + gimbal vectors
    local thrustsMap, vectorsMap, ferr, terr = solveActuators(0.0, fLocY, 0.0, tLoc.x, tLoc.y, tLoc.z)

    -- Apply gimbal vectors first, then thrust magnitudes
    local cmdSummary = {}
    local anyErr = nil
    for i = 1, #actuators do
      local m = actuators[i]
      local tVal = thrustsMap[m.id] or 0
      if m.isVec then
        local vCmd = vectorsMap[m.id]
        local okV, resV = pcall(thrusters.setVector, m.id, vCmd, "local")
        if not okV then anyErr = "vec:" .. tostring(resV) end
        cmdSummary[#cmdSummary + 1] = string.format("T%d=%.1f(%.2f,%.2f,%.2f)",
          i, tVal, vCmd.x, vCmd.y, vCmd.z)
      else
        cmdSummary[#cmdSummary + 1] = string.format("F%d=%.1f", i, tVal)
      end
    end

    local okT, errT = pcall(thrusters.setAll, thrustsMap)
    if not okT then anyErr = "thr:" .. tostring(errT) end
    state.lastErr = anyErr or "OK"

    -- Periodic battery check
    if tick % 20 == 0 then
      state.bat = readBatteryStatus()
    end

    -- Telemetry logging
    if tick <= MAX_LOG_TICKS then
      logLine(string.format(
        "%04d %.2f %-5s | %.2f %.2f %.2f | %+.2f %+.2f %+.2f | %+.2f %+.2f %+.2f | %.1f %.0f | %+.2f %+.2f %+.2f | %.1f (%+.1f,%+.1f,%+.1f) | %.1f %.2f | %s%s",
        tick, dt, state.mode,
        pos.x, pos.y, pos.z,
        errX, errY, errZ,
        vx, vy, vz,
        state.tiltDeg, math.deg(curYaw),
        wx, wy, wz,
        fLocY, tLoc.x, tLoc.y, tLoc.z,
        ferr, terr,
        table.concat(cmdSummary, " "),
        anyErr and (" ERR=" .. anyErr) or ""
      ))
      if tick % 10 == 0 then flushLog() end
    end

    -- Terminal HUD (every 5 ticks)
    if tick % 5 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== ORBITAL CANNON v" .. VERSION .. " ===")
      print(string.format("Mode: %-5s | dt: %.2fs | Tilt: %.1f deg", state.mode, dt, state.tiltDeg))
      print(string.format("Y: %.2f / %.1f (Vy %+.2f)", pos.y, state.targetY, vy))
      print(string.format("Err X:%+.2f  Z:%+.2f", errX, errZ))
      print(string.format("Yaw: %.0f deg | Lift: %.0f pN", math.deg(curYaw), fLocY))
      local bStr = string.format("V:%s", state.bat.v and string.format("%.0fV", state.bat.v) or "-")
      if state.bat.pct then
        bStr = bStr .. string.format(" Bat:%.0f%%", state.bat.pct)
      elseif state.bat.analog then
        bStr = bStr .. string.format(" Sig2:%d/15", state.bat.analog)
      end
      print(bStr .. " | " .. state.lastErr)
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
