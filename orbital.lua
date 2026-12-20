-- ============================================================================
-- orbital.lua (v5.0) — 10 Hz 6-DOF Orbital Cannon + Remote Radio Control
-- New in v5.0:
--   - Auto-detects CEE Radio Modem (cee_radio) OR CC Wireless/Ender Modem
--     on any side or CEE pin (channel 77).
--   - Receives remote commands from control.lua:
--       goto(x, z, y), alt(y/dy), fire, follow, land, hold, yaw, stop, ping
--   - Broadcasts live telemetry (pos, target, mode, tilt, yaw, power, fuel,
--     clearance, shots) at 2 Hz back to the ground control computer!
-- ============================================================================

local VERSION           = "5.0"
local RADIO_CHANNEL     = 77    -- shared channel for CEE Radio & CC Wireless Modem
local FIRE_PIN          = 1     -- Signal 1: Create Radar Fire Controller
local BATT_PIN          = 2     -- Signal 2: Battery voltage probe (cee.getSignalVoltage)
local FIRE_PULSE_SEC    = 0.60  -- seconds to hold fireOn() per shot
local SENSOR_PINS       = { 3, 4 } -- Signal 3 & Signal 4: Lidars / Radar
local LAND_BLOCK_ID     = "minecraft:red_wool"
local LIDAR_BOTTOM_OFF  = 0.70  -- m from Lidars to ground when resting on ground (calibrated from log: pos0.y=5.98, pos.y-agl=5.28)
local DEFAULT_TARGET_Y  = 35.0  -- default hover/follow altitude (world Y)
local MAX_CLIMB_VEL     = 3.5   -- m/s max ascent speed
local MAX_DESCENT_VEL   = 2.8   -- m/s normal descent speed
local LAND_FAST_SPEED   = 4.5   -- m/s fast descent above 18m clearance
local LAND_SLOW_CLEAR   = 18.0  -- m clearance (15-20 blocks) to begin slow descent
local LAND_TOUCH_CLEAR  = 0.35  -- m clearance cutoff (~0.35 blocks above ground, max <1 block)
local MAX_FOLLOW_SPEED  = 10.0  -- m/s max horizontal follow speed
local BRAKE_DECEL       = 1.4   -- m/s^2 smooth zero-overshoot horizontal braking
local YAW_TURN_RATE     = math.rad(100.0) -- rad/s max auto-turn yaw rate
local LOST_TIMEOUT      = 3.0   -- seconds without player hit before wide search
local MAX_LOG_TICKS     = 1000  -- ~100s at 10 Hz (LAND always logged!)

-- Self-righting hysteresis (0..180 deg recovery)
local RECOVER_ENTER_DEG = 30.0
local RECOVER_EXIT_DEG  = 12.0

-- Attitude PID defaults (auto-scaled from ship inertia tensor at startup!)
local KP_TILT         = 480.0
local KD_TILT         = 600.0
local KP_YAW          = 160.0
local KD_YAW          = 200.0
local MAX_TORQUE_TILT = 650.0
local MAX_TORQUE_YAW  = 240.0

-- Altitude PID
local KP_ALT = 1.15
local KD_ALT = 2.60
local KI_ALT = 0.28

-- Horizontal Velocity/Position Control (direct 6-DOF RCS, 0 deg tilt!)
local KP_POS_SPEED = 0.85
local KV_DIRECT    = 1.90
local MAX_DIRECT_A = 2.40
local KP_POS_TILT  = 0.35
local KD_VEL_TILT  = 1.60
local MAX_TILT_A   = 1.20

-- ---------- CLI Arguments ----------
local args = { ... }
local cliTargetY, cliRelY = nil, nil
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

local function computeTiltError(upWorld, desiredUp, fallbackAxis)
  local c = cross(upWorld, desiredUp)
  local cLen = math.sqrt(c.x*c.x + c.y*c.y + c.z*c.z)
  local d = clamp(dot(upWorld, desiredUp), -1.0, 1.0)
  local angle = math.atan2(cLen, d)
  if cLen > 1e-4 then
    local s = angle / cLen
    return { x = c.x * s, y = c.y * s, z = c.z * s }, math.deg(angle)
  elseif d < 0 then
    local ax = normalize(fallbackAxis or { x = 1, y = 0, z = 0 })
    return { x = ax.x * math.pi, y = ax.y * math.pi, z = ax.z * math.pi }, 180.0
  else
    return { x = 0, y = 0, z = 0 }, 0.0
  end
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

local function readPowerStatus()
  local info = { v = nil, batV = nil, batRMS = nil, batErr = nil }
  if not cee then return info end
  local okV, volts = pcall(cee.getPowerVoltage)
  if okV then info.v = tonumber(volts) end
  if cee.getSignalVoltage then
    local okB, bv = pcall(cee.getSignalVoltage, BATT_PIN)
    if okB and tonumber(bv) then
      info.batV = tonumber(bv)
    elseif not okB then
      info.batErr = tostring(bv)
    end
  end
  if cee.getSignalRMS then
    local okR, br = pcall(cee.getSignalRMS, BATT_PIN)
    if okR and tonumber(br) then info.batRMS = tonumber(br) end
  end
  return info
end

-- Inspect Signal 1 Fire Controller (with fallback to "back")
local fireDev = nil
if cee then
  local okHP, hasP = pcall(cee.hasPeripheral, FIRE_PIN)
  local okPT, pType = pcall(cee.getPeripheralType, FIRE_PIN)
  logLine(string.format("PIN %d FIRE: hasPeriph=%s type=%s",
    FIRE_PIN, tostring(okHP and hasP), tostring(okPT and pType)))
  if okHP and hasP then
    local okG, dev = pcall(cee.getPeripheral, FIRE_PIN)
    if okG and type(dev) == "table" and (dev.fireOn or dev.setPowered) then
      fireDev = dev
    end
  end
end
if not fireDev then
  local backDev = peripheral.wrap("back")
  if backDev and (backDev.fireOn or backDev.setPowered) then
    fireDev = backDev
    logLine("PIN 1 FIRE: wrapped via 'back' side")
  end
end
local function setFireState(on)
  if not fireDev then return false end
  if on then
    if fireDev.fireOn then return pcall(fireDev.fireOn)
    elseif fireDev.setPowered then return pcall(fireDev.setPowered, true) end
  else
    if fireDev.fireOff then return pcall(fireDev.fireOff)
    elseif fireDev.setPowered then return pcall(fireDev.setPowered, false) end
  end
  return false
end
setFireState(false)

local tankL = peripheral.wrap("left")
local tankR = peripheral.wrap("right")
local function readTankMb(tank)
  if not tank or not tank.tanks then return nil end
  local ok, ts = pcall(tank.tanks)
  if ok and type(ts) == "table" and ts[1] then
    return tonumber(ts[1].amount) or 0
  end
  return nil
end

-- Inspect Signal 3 & Signal 4 Sensors (Lidars / Radar)
local sensors = {}
local downLidars = {}

if cee then
  for _, pin in ipairs(SENSOR_PINS) do
    local okHP, hasP = pcall(cee.hasPeripheral, pin)
    local okPT, pType = pcall(cee.getPeripheralType, pin)
    logLine(string.format("PIN %d SENSOR: hasPeriph=%s type=%s",
      pin, tostring(okHP and hasP), tostring(okPT and pType)))
    if okHP and hasP then
      local okG, dev = pcall(cee.getPeripheral, pin)
      if okG and type(dev) == "table" then
        if type(dev.scan) == "function" then
          local mr, ma, mn = 64.0, 90.0, 4096
          local okR, rVal = pcall(dev.getMaxRange)
          local okA, aVal = pcall(dev.getMaxAngle)
          local okN, nVal = pcall(dev.getMaxScanRays)
          local okD, ld   = pcall(dev.getDirection, "local")
          if okR and tonumber(rVal) then mr = tonumber(rVal) end
          if okA and tonumber(aVal) then ma = tonumber(aVal) end
          if okN and tonumber(nVal) then mn = tonumber(nVal) end
          local dirL = (okD and type(ld) == "table") and ld or { x = 0, y = -1, z = 0 }
          local isDown = ((dirL.y or 0) < -0.5)
          local sObj = {
            pin = pin, kind = "LIDAR", dev = dev,
            maxRange = mr, maxAngle = ma, maxRays = mn,
            dirLocal = dirL, isDown = isDown,
          }
          sensors[#sensors + 1] = sObj
          if isDown then downLidars[#downLidars + 1] = sObj end
          logLine(string.format("  PIN %d LIDAR: maxRange=%.1f maxAngle=%.1f maxRays=%d dirLocal=%s down=%s",
            pin, mr, ma, mn, fmtVec(dirL), tostring(isDown)))
        elseif type(dev.getTracks) == "function" then
          sensors[#sensors + 1] = { pin = pin, kind = "RADAR", dev = dev }
          logLine("  PIN " .. pin .. " RADAR detected")
        end
      end
    end
  end
end

if #downLidars == 0 then
  for _, s in ipairs(sensors) do
    if s.kind == "LIDAR" then downLidars[#downLidars + 1] = s end
  end
end

local sensorKind = (#sensors > 0) and (string.format("%dx%s", #sensors, sensors[1].kind)) or "NONE"

-- Auto-detect Radio / Wireless Modem (CEE Radio OR CC Wireless/Ender Modem)
local radioDev, radioKind, radioLoc = nil, "NONE", "-"
local function tryBindRadio(dev, pType, loc)
  if radioDev or type(dev) ~= "table" then return end
  local pt = string.lower(tostring(pType or ""))
  if pt == "cee_radio" or (type(dev.publish) == "function" and type(dev.setChannel) == "function") then
    radioDev, radioKind, radioLoc = dev, "CEE_RADIO", loc
    pcall(dev.setChannel, RADIO_CHANNEL)
    if dev.getMaxLevel and dev.setLevel then
      local okM, ml = pcall(dev.getMaxLevel)
      if okM and tonumber(ml) then pcall(dev.setLevel, tonumber(ml)) end
    end
  elseif pt == "modem" or (type(dev.isWireless) == "function" and type(dev.open) == "function") then
    local okW, isW = pcall(dev.isWireless)
    if okW and isW then
      radioDev, radioKind, radioLoc = dev, "MODEM", loc
      pcall(dev.open, RADIO_CHANNEL)
    end
  end
end

for _, name in ipairs(peripheral.getNames()) do
  tryBindRadio(peripheral.wrap(name), peripheral.getType(name), name)
end
if not radioDev and cee then
  local okC, pinCnt = pcall(cee.getSignalCount)
  local maxPins = (okC and tonumber(pinCnt)) or 8
  for pin = 1, maxPins do
    local okHP, hasP = pcall(cee.hasPeripheral, pin)
    if okHP and hasP then
      local okPT, pType = pcall(cee.getPeripheralType, pin)
      local okG, dev = pcall(cee.getPeripheral, pin)
      if okG then tryBindRadio(dev, pType, "pin" .. pin) end
    end
  end
end
logLine(string.format("RADIO: kind=%s loc=%s ch=%d", radioKind, radioLoc, RADIO_CHANNEL))

do
  local pwr = readPowerStatus()
  local aL = readTankMb(tankL)
  local aR = readTankMb(tankR)
  logLine(string.format("CEE Pwr=%.2fV | Bat(P%d)=%sV (RMS=%sV err=%s) | FUEL0 L=%s mB R=%s mB | FIRE=%s | SENSORS=%d (downLidars=%d)",
    pwr.v or -1, BATT_PIN,
    pwr.batV and string.format("%.2f", pwr.batV) or "nil",
    pwr.batRMS and string.format("%.2f", pwr.batRMS) or "nil",
    tostring(pwr.batErr or "none"),
    tostring(aL), tostring(aR), fireDev and "READY" or "NONE", #sensors, #downLidars))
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
  if okI and type(inertia) == "table" then
    logLine("inertia=" .. textutils.serialize(inertia):gsub("\n", " "))
    local ixx = (type(inertia[1]) == "table" and tonumber(inertia[1][1])) or 420
    local iyy = (type(inertia[2]) == "table" and tonumber(inertia[2][2])) or 130
    local izz = (type(inertia[3]) == "table" and tonumber(inertia[3][3])) or 420
    local iTilt = math.max(ixx, izz)
    KP_TILT         = clamp(1.05 * iTilt, 350.0, 950.0)
    KD_TILT         = clamp(1.45 * iTilt, 450.0, 1250.0)
    MAX_TORQUE_TILT = clamp(1.25 * iTilt, 550.0, 1100.0)
    KP_YAW          = clamp(1.25 * iyy,   120.0, 350.0)
    KD_YAW          = clamp(1.60 * iyy,   160.0, 450.0)
    MAX_TORQUE_YAW  = clamp(2.00 * iyy,   200.0, 500.0)
    logLine(string.format("AUTO-PID (Ixx=%.1f Iyy=%.1f Izz=%.1f): KP_T=%.0f KD_T=%.0f MAX_T=%.0f | KP_Y=%.0f KD_Y=%.0f",
      ixx, iyy, izz, KP_TILT, KD_TILT, MAX_TORQUE_TILT, KP_YAW, KD_YAW))
  end
end

local rawList = thrusters.list()
if #rawList == 0 then
  logLine("FATAL: thrusters.list() is empty!")
  flushLog()
  if logFile then logFile.close() end
  error("thrusters.list() is empty!")
end

local nozzles = {}
local W_FORCE  = 1.0
local W_TORQUE = 12.0
local maxSingleThrust = 0
local capPX, capNX, capPY, capNY, capPZ, capNZ = 0, 0, 0, 0, 0, 0

for _, t in ipairs(rawList) do
  local mt = tonumber(t.maxThrust) or 0
  if mt > maxSingleThrust then maxSingleThrust = mt end
  local pos = t.position or { x = 0, y = 0, z = 0 }
  local d   = t.direction or { x = 0, y = 0, z = 0 }
  local qtr = t.torque    or cross(pos, d)
  local a1, a2, a3 = d.x or 0, d.y or 0, d.z or 0
  local a4, a5, a6 = qtr.x or 0, qtr.y or 0, qtr.z or 0

  if a1 >  0.5 then capPX = capPX + mt end
  if a1 < -0.5 then capNX = capNX + mt end
  if a2 >  0.5 then capPY = capPY + mt end
  if a2 < -0.5 then capNY = capNY + mt end
  if a3 >  0.5 then capPZ = capPZ + mt end
  if a3 < -0.5 then capNZ = capNZ + mt end

  local isRcs = (tostring(t.type):find("rcs") ~= nil) or (t.nozzle ~= nil)
  if not isRcs then
    logLine(string.format("  MAIN THRUSTER: id=%s type=%s maxT=%.1f pos=%s dir=%s",
      tostring(t.id), tostring(t.type), mt, fmtVec(pos), fmtVec(d)))
  end
  local reg = isRcs and 0.08 or 1e-4

  local denom = W_FORCE * (a1*a1 + a2*a2 + a3*a3)
              + W_TORQUE * (a4*a4 + a5*a5 + a6*a6)
              + reg

  nozzles[#nozzles + 1] = {
    id    = t.id,
    isRcs = isRcs,
    maxT  = mt,
    a1 = a1, a2 = a2, a3 = a3,
    a4 = a4, a5 = a5, a6 = a6,
    reg  = reg,
    invD = 1.0 / denom,
    u    = 0.0,
  }
end

local massScale = (rawMass0 > 500 and maxSingleThrust > 0 and maxSingleThrust < 5000) and 0.001 or 1.0
local mass0 = rawMass0 * massScale
local gMag0 = math.max(1.0, math.abs(grav0.y or 11.0))
local hasDirectX = (capPX >= 80.0 and capNX >= 80.0)
local hasDirectZ = (capPZ >= 80.0 and capNZ >= 80.0)

logLine(string.format("CAPS: +X=%.0f -X=%.0f | +Y=%.0f -Y=%.0f | +Z=%.0f -Z=%.0f | directX=%s directZ=%s",
  capPX, capNX, capPY, capNY, capPZ, capNZ, tostring(hasDirectX), tostring(hasDirectZ)))
logLine(string.format("SUMMARY: mass=%.2f weight=%.1f pN | TWR=%.2f | nozzles=%d",
  mass0, mass0 * gMag0, (mass0 * gMag0 > 0) and (capPY / (mass0 * gMag0)) or 0, #nozzles))

-- ---------- Fast Convex Projected Coordinate Descent 6-DOF Solver ----------
local function solveNozzles(fx, fy, fz, tx, ty, tz)
  local r1, r2, r3 = -fx, -fy, -fz
  local r4, r5, r6 = -tx, -ty, -tz

  for i = 1, #nozzles do
    local n = nozzles[i]
    local u = n.u
    if u > 0 then
      r1 = r1 + n.a1 * u; r2 = r2 + n.a2 * u; r3 = r3 + n.a3 * u
      r4 = r4 + n.a4 * u; r5 = r5 + n.a5 * u; r6 = r6 + n.a6 * u
    end
  end

  local omega = 1.4
  for _ = 1, 80 do
    for i = 1, #nozzles do
      local n = nozzles[i]
      if n.maxT > 0 then
        local grad = W_FORCE * (n.a1*r1 + n.a2*r2 + n.a3*r3)
                   + W_TORQUE * (n.a4*r4 + n.a5*r5 + n.a6*r6)
                   + n.reg * n.u
        local uNew = n.u - omega * grad * n.invD
        if uNew < 0 then uNew = 0 elseif uNew > n.maxT then uNew = n.maxT end
        local du = uNew - n.u
        if du ~= 0 then
          n.u = uNew
          r1 = r1 + n.a1 * du; r2 = r2 + n.a2 * du; r3 = r3 + n.a3 * du
          r4 = r4 + n.a4 * du; r5 = r5 + n.a5 * du; r6 = r6 + n.a6 * du
        end
      end
    end
  end

  local out = {}
  local mainSum, rcsSum = 0, 0
  for i = 1, #nozzles do
    local n = nozzles[i]
    out[n.id] = n.u
    if n.isRcs then rcsSum = rcsSum + n.u else mainSum = mainSum + n.u end
  end
  local ferr = math.sqrt(r1*r1 + r2*r2 + r3*r3)
  local terr = math.sqrt(r4*r4 + r5*r5 + r6*r6)
  return out, ferr, terr, mainSum, rcsSum
end

-- ---------- Flight State ----------
local fwd0 = (st0.computerAxes and st0.computerAxes.forward) or quatRotate(q0, { x = 0, y = 0, z = -1 })
local initTargetY = DEFAULT_TARGET_Y
if cliTargetY then
  initTargetY = cliTargetY
elseif cliRelY then
  initTargetY = p0.y + cliRelY
end

local state = {
  running      = true,
  mode         = "HOVER", -- "HOVER" | "LAND_SEARCH" | "LAND"
  followOn     = (sensorKind ~= "NONE"),
  recovering   = false,
  curPos       = p0,
  targetX      = p0.x,
  targetY      = initTargetY,
  targetZ      = p0.z,
  curYaw       = getYaw(fwd0),
  targetYaw    = getYaw(fwd0),
  altInt       = 0.0,
  tiltIntX     = 0.0,
  tiltIntZ     = 0.0,
  tiltDeg      = 0.0,
  lastErr      = "OK",
  pwr          = readPowerStatus(),
  fuelL        = readTankMb(tankL),
  fuelR        = readTankMb(tankR),
  -- Player tracking state
  playerPos    = nil,
  playerName   = nil,
  playerDist   = nil,
  lastSeenAt   = -999,
  scanCount    = 0,
  sensorErr    = "OK",
  -- Precision Red Wool landing state
  padFound     = false,
  padX         = nil,
  padY         = nil,
  padZ         = nil,
  agl          = nil,     -- raw straight-down Lidar distance
  clearance    = nil,     -- agl - LIDAR_BOTTOM_OFF (true height of barrel tip!)
  belowBlock   = nil,     -- block ID directly below Lidar
  landYaw      = nil,     -- snapped 90-deg cardinal yaw for square landing
  touchTicks   = 0,
  stillTicks   = 0,
  lastLandY    = nil,
  -- Cannon firing state (Signal 1 Fire Controller)
  firing       = false,
  fireUntil    = 0.0,
  shotsFired   = 0,
  -- Remote radio link state
  lastRadioCmd = nil,
  lastCmdSeq   = -1,
  lastRadioAt  = -999,
}

local function triggerFire(source)
  if fireDev then
    state.shotsFired = state.shotsFired + 1
    state.firing = true
    state.fireUntil = os.clock() + FIRE_PULSE_SEC
    setFireState(true)
    local stNow = ship.getState()
    logLine(string.format("%s FIRED CANNON #%d! pos=%s tilt=%.1f mass=%.2f",
      tostring(source or "USER"), state.shotsFired, fmtVec(stNow and stNow.position), state.tiltDeg,
      stNow and tonumber(stNow.mass) or 0))
    flushLog()
    return true
  else
    logLine(tostring(source or "USER") .. " PRESSED FIRE, but no Fire Controller on Pin 1 / back!")
    flushLog()
    return false
  end
end

local function buildTelemetry()
  local p = state.curPos or p0
  local modeLabel = state.recovering and "FLIP!"
    or (state.mode == "LAND" and "LAND")
    or (state.mode == "LAND_SEARCH" and "LPAD")
    or (state.followOn and (state.playerPos and "TRACK" or "SRCH") or "HOVER")
  local hDist = math.sqrt((state.targetX - p.x)^2 + (state.targetZ - p.z)^2)
  return {
    proto   = "orbital_tel",
    ver     = VERSION,
    id      = os.getComputerID(),
    mode    = modeLabel,
    x       = math.floor(p.x * 10 + 0.5) / 10,
    y       = math.floor(p.y * 10 + 0.5) / 10,
    z       = math.floor(p.z * 10 + 0.5) / 10,
    tx      = math.floor(state.targetX * 10 + 0.5) / 10,
    ty      = math.floor(state.targetY * 10 + 0.5) / 10,
    tz      = math.floor(state.targetZ * 10 + 0.5) / 10,
    hDist   = math.floor(hDist * 10 + 0.5) / 10,
    tilt    = math.floor(state.tiltDeg * 10 + 0.5) / 10,
    yaw     = math.floor(math.deg(state.curYaw) + 0.5),
    clr     = state.clearance and (math.floor(state.clearance * 10 + 0.5) / 10) or nil,
    pwrV    = state.pwr.v and (math.floor(state.pwr.v * 10 + 0.5) / 10) or nil,
    batV    = state.pwr.batV and (math.floor(state.pwr.batV * 10 + 0.5) / 10) or nil,
    fuelL   = state.fuelL,
    fuelR   = state.fuelR,
    shots   = state.shotsFired,
    firing  = state.firing,
    fireRdy = (fireDev ~= nil),
    pad     = state.padFound,
    player  = state.playerName,
    lastCmd = state.lastRadioCmd,
  }
end

local function sendTelemetry()
  if not radioDev then return end
  local tel = buildTelemetry()
  if radioKind == "CEE_RADIO" then
    pcall(radioDev.publish, "tel", tel)
  elseif radioKind == "MODEM" then
    pcall(radioDev.transmit, RADIO_CHANNEL, RADIO_CHANNEL, tel)
  end
end

local function handleRemoteCmd(msg)
  if type(msg) ~= "table" or msg.proto ~= "orbital_cmd" then return end
  local seq = tonumber(msg.seq)
  if seq and seq == state.lastCmdSeq then return end
  if seq then state.lastCmdSeq = seq end

  local cmd = tostring(msg.cmd or "")
  state.lastRadioCmd = cmd
  state.lastRadioAt  = os.clock()
  logLine(string.format("RADIO CMD [%s] seq=%s args=%s", cmd, tostring(seq), textutils.serialize(msg):gsub("\n", " ")))
  flushLog()

  if cmd == "goto" then
    local nx, nz, ny = tonumber(msg.x), tonumber(msg.z), tonumber(msg.y)
    if nx and nz then
      state.mode = "HOVER"
      state.followOn = false
      state.targetX = nx
      state.targetZ = nz
      if ny then state.targetY = ny end
    end
  elseif cmd == "alt" then
    local ny, dy = tonumber(msg.y), tonumber(msg.dy)
    state.mode = "HOVER"
    if ny then
      state.targetY = ny
    elseif dy then
      state.targetY = state.targetY + dy
    end
  elseif cmd == "fire" then
    triggerFire("RADIO")
  elseif cmd == "follow" then
    state.mode = "HOVER"
    if msg.on ~= nil then
      state.followOn = (msg.on == true)
    else
      state.followOn = not state.followOn
    end
  elseif cmd == "land" then
    state.mode = "LAND_SEARCH"
    state.followOn = false
    state.padFound = false
    state.padX, state.padY, state.padZ = nil, nil, nil
    state.landYaw = nil
    state.touchTicks = 0
    state.stillTicks = 0
    state.lastLandY = nil
  elseif cmd == "hold" then
    state.mode = "HOVER"
    state.followOn = false
    local stNow = ship.getState()
    if stNow and stNow.position then
      state.targetX = stNow.position.x
      state.targetZ = stNow.position.z
    end
  elseif cmd == "yaw" then
    local deg = tonumber(msg.deg)
    if deg then
      state.targetYaw = wrapAngle(math.rad(deg))
    end
  elseif cmd == "stop" then
    state.lastErr = "REMOTE STOP"
    state.running = false
  end
  sendTelemetry()
end

local function radioLoop()
  if not radioDev then
    while state.running do sleep(1.0) end
    return
  end
  while state.running do
    local ev, p1, p2, p3, p4, p5 = os.pullEvent()
    if ev == "modem_message" then
      -- p1=side, p2=ch, p3=replyCh, p4=msg, p5=dist
      if p2 == RADIO_CHANNEL then handleRemoteCmd(p4) end
    elseif ev == "cee_radio_state" then
      -- p1=ch, p2=sender, p3=key, p4=value, p5=dist
      if p3 == "cmd" then handleRemoteCmd(p4) end
    elseif ev == "cee_radio" or ev == "radio_message" then
      if type(p4) == "table" then handleRemoteCmd(p4)
      elseif type(p3) == "table" then handleRemoteCmd(p3)
      elseif type(p2) == "table" then handleRemoteCmd(p2) end
    end
  end
end

local function telemetryLoop()
  while state.running do
    if radioDev then sendTelemetry() end
    sleep(0.5)
  end
end

logLine(string.format("=== FLIGHT START | target=(%.2f, %.2f, %.2f) | follow=%s | yaw0=%.1f deg ===",
  state.targetX, state.targetY, state.targetZ, tostring(state.followOn), math.deg(state.targetYaw)))
logLine("tick dt mode | posX posY posZ | errX errY errZ | vx vy vz | tilt yaw | fLoc(x,y,z) tLoc(x,y,z) | ferr terr | main rcs | info")
flushLog()

-- ---------- Parallel Sensor Coroutine (Dual Lidars on Signal 3 & 4) ----------
local function sensorLoop()
  local rayErrLogged = false
  while state.running do
    local now = os.clock()
    local pos = state.curPos

    if #sensors > 0 and not state.recovering then
      -- === MODE A: LANDING / SEARCHING FOR RED WOOL ===
      if state.mode == "LAND_SEARCH" or state.mode == "LAND" then
        if #downLidars > 0 then
          -- 1) Straight-down raycast on ALL downward Lidars -> take min distance (safest!)
          local bestAgl = nil
          local bestBlock = nil
          local sawWoolBelow = false
          for _, s in ipairs(downLidars) do
            local okRay, hit = pcall(s.dev.raycast, {
              range    = math.min(64.0, s.maxRange),
              blocks   = true,
              entities = false,
              players  = false,
              ownShip  = false,
            })
            if okRay and type(hit) == "table" and hit.distance then
              local d = tonumber(hit.distance)
              local bid = (hit.block and hit.block.id) or tostring(hit.type or "")
              if bid == LAND_BLOCK_ID then sawWoolBelow = true end
              if d and (not bestAgl or d < bestAgl) then
                bestAgl = d
                bestBlock = bid
              end
            elseif not okRay and not rayErrLogged then
              rayErrLogged = true
              logLine(string.format("RAYCAST ERR (pin %d): %s", s.pin, tostring(hit)))
              flushLog()
            end
          end

          if bestAgl then
            state.agl = bestAgl
            state.clearance = bestAgl - LIDAR_BOTTOM_OFF
            state.belowBlock = sawWoolBelow and LAND_BLOCK_ID or bestBlock
          else
            state.agl = nil
            state.clearance = nil
            state.belowBlock = nil
          end

          -- 2) Scan with ALL downward Lidars at MAXIMUM range/angle/rays and merge unique red_wool blocks!
          local padDistH = (state.padX and state.padZ)
            and math.sqrt((state.padX - pos.x)^2 + (state.padZ - pos.z)^2) or 999
          local useZoom = (state.padFound and padDistH < 4.0)

          local woolBlocks = {}
          local closest = nil
          local closestD2 = math.huge
          local refX = (state.padFound and state.padX) or pos.x
          local refZ = (state.padFound and state.padZ) or pos.z
          local anyScanOk = false
          local lastErrMsg = nil

          for _, s in ipairs(downLidars) do
            local okS, hits = pcall(s.dev.scan, {
              range    = s.maxRange,
              angle    = useZoom and math.min(30.0, s.maxAngle) or s.maxAngle,
              rays     = s.maxRays,
              blocks   = true,
              entities = false,
              players  = false,
              ownShip  = false,
              include  = { LAND_BLOCK_ID },
            })
            state.scanCount = state.scanCount + 1
            if okS and type(hits) == "table" then
              anyScanOk = true
              for _, h in ipairs(hits) do
                local bid = h.block and h.block.id
                if bid == LAND_BLOCK_ID and h.position then
                  local bx = math.floor(h.position.x) + 0.5
                  local by = math.floor(h.position.y) + 1.0
                  local bz = math.floor(h.position.z) + 0.5
                  local key = bx .. "," .. bz
                  if not woolBlocks[key] then
                    woolBlocks[key] = { x = bx, y = by, z = bz }
                  end
                  local dx, dz = bx - refX, bz - refZ
                  local d2 = dx*dx + dz*dz
                  if d2 < closestD2 then
                    closestD2 = d2
                    closest = { x = bx, y = by, z = bz }
                  end
                end
              end
            else
              lastErrMsg = string.format("P%d:%s", s.pin, tostring(hits))
            end
          end

          if anyScanOk then
            -- If already locked onto a pad, ignore far-away other pads (> 6m away)
            if state.padFound and closest and closestD2 > 36.0 then
              closest = nil
            end
            if closest then
              -- Exact bounding-box center of all red wool blocks merged from all Lidars!
              local minX, maxX = closest.x, closest.x
              local minZ, maxZ = closest.z, closest.z
              local cnt = 0
              for _, b in pairs(woolBlocks) do
                local dx, dz = b.x - closest.x, b.z - closest.z
                if dx*dx + dz*dz <= 36.0 then
                  if b.x < minX then minX = b.x end
                  if b.x > maxX then maxX = b.x end
                  if b.z < minZ then minZ = b.z end
                  if b.z > maxZ then maxZ = b.z end
                  cnt = cnt + 1
                end
              end
              if cnt > 0 then
                local cx = 0.5 * (minX + maxX)
                local cy = closest.y
                local cz = 0.5 * (minZ + maxZ)
                if not state.padFound then
                  logLine(string.format("RED WOOL PAD FOUND at (%.2f, %.2f, %.2f) blocks=%d (from %d lidars)",
                    cx, cy, cz, cnt, #downLidars))
                  flushLog()
                end
                state.padFound = true
                if state.padX then
                  state.padX = state.padX * 0.5 + cx * 0.5
                  state.padY = cy
                  state.padZ = state.padZ * 0.5 + cz * 0.5
                else
                  state.padX, state.padY, state.padZ = cx, cy, cz
                end
                state.targetX = state.padX
                state.targetZ = state.padZ
                state.sensorErr = string.format("PAD(%d) clr=%.2f", cnt, state.clearance or -1)
              end
            elseif not state.padFound then
              state.sensorErr = "NO RED WOOL!"
            end
          else
            state.sensorErr = "LAND_ERR:" .. tostring(lastErrMsg)
          end
        else
          state.sensorErr = "NEED LIDAR FOR LAND"
        end
        sleep(0.08) -- fast updates during landing!

      -- === MODE B: PLAYER TRACKING (ALL SENSORS ON PIN 3 & 4) ===
      elseif state.followOn then
        local best = nil
        local bestDistSq = math.huge
        local locked = state.playerPos and ((now - state.lastSeenAt) < LOST_TIMEOUT)
        local totalHits = 0
        local lastErr = nil

        for _, s in ipairs(sensors) do
          if s.kind == "LIDAR" then
            local opts = {
              range    = s.maxRange,
              players  = true,
              entities = true,
              blocks   = false,
              ownShip  = false,
            }

            local skipThisLidar = false
            if locked then
              local dx = state.playerPos.x - pos.x
              local dy = state.playerPos.y - pos.y
              local dz = state.playerPos.z - pos.z
              local dLen = math.sqrt(dx*dx + dy*dy + dz*dz)
              local okDir, sensorDirW = pcall(s.dev.getDirection, "world")
              local aimAngle = math.min(28.0, s.maxAngle)
              if dLen > 1.0 and okDir and type(sensorDirW) == "table" then
                local aim = { x = dx / dLen, y = dy / dLen, z = dz / dLen }
                local sDir = normalize(sensorDirW)
                local offDeg = math.deg(math.acos(clamp(dot(aim, sDir), -1.0, 1.0)))
                if offDeg + aimAngle < 88.0 then
                  opts.direction = aim
                  opts.frame = "world"
                  opts.angle = aimAngle
                  opts.rays  = s.maxRays
                elseif offDeg < 88.0 then
                  opts.angle = s.maxAngle
                  opts.rays  = s.maxRays
                else
                  -- Player is outside this lidar's hemisphere; skip so another lidar can track faster
                  skipThisLidar = (#sensors > 1)
                end
              else
                opts.angle = s.maxAngle
                opts.rays  = s.maxRays
              end
            else
              opts.angle = s.maxAngle
              opts.rays  = s.maxRays
            end

            if not skipThisLidar then
              local ok, hits = pcall(s.dev.scan, opts)
              state.scanCount = state.scanCount + 1
              if ok and type(hits) == "table" then
                totalHits = totalHits + #hits
                for _, h in ipairs(hits) do
                  local ent = h.entity
                  local hType = string.lower(tostring(h.type or ""))
                  local eType = ent and string.lower(tostring(ent.type or ent.id or "")) or ""
                  local isPlayer = (hType == "player") or (eType == "minecraft:player") or (ent and ent.name ~= nil and eType:find("player") ~= nil)
                  if isPlayer then
                    local p = (ent and ent.position) or h.position
                    if p and p.x then
                      local dx, dy, dz = p.x - pos.x, p.y - pos.y, p.z - pos.z
                      local d2 = dx*dx + dy*dy + dz*dz
                      if d2 < bestDistSq then
                        bestDistSq = d2
                        best = {
                          x = p.x, y = p.y, z = p.z,
                          name = (ent and ent.name) or "player",
                          dist = math.sqrt(d2),
                          pin  = s.pin,
                        }
                      end
                    end
                  end
                end
              else
                lastErr = string.format("P%d:%s", s.pin, tostring(hits))
              end
            end

          elseif s.kind == "RADAR" then
            local ok, tracks = pcall(s.dev.getTracks)
            state.scanCount = state.scanCount + 1
            if ok and type(tracks) == "table" then
              totalHits = totalHits + #tracks
              for _, t in ipairs(tracks) do
                local cat = string.upper(tostring(t.category or ""))
                local et  = string.lower(tostring(t.entityType or ""))
                if (cat == "PLAYER" or et == "minecraft:player") and t.position then
                  local dx = (t.position.x or 0) - pos.x
                  local dy = (t.position.y or 0) - pos.y
                  local dz = (t.position.z or 0) - pos.z
                  local d2 = dx*dx + dy*dy + dz*dz
                  if d2 < bestDistSq then
                    bestDistSq = d2
                    best = {
                      x = t.position.x or 0,
                      y = t.position.y or 0,
                      z = t.position.z or 0,
                      name = tostring(t.name or t.id or "player"),
                      dist = math.sqrt(d2),
                      pin  = s.pin,
                    }
                  end
                end
              end
            else
              lastErr = string.format("P%d:%s", s.pin, tostring(tracks))
            end
          end

          -- If we already got a fresh player lock from the first sensor, no need to double-scan
          if best and locked then break end
        end

        state.sensorErr = lastErr and ("ERR:" .. lastErr) or ("OK(" .. totalHits .. ")")

        if best then
          local wasNew = (state.playerPos == nil)
          state.playerPos  = { x = best.x, y = best.y, z = best.z }
          state.playerName = best.name
          state.playerDist = best.dist
          state.lastSeenAt = now
          state.targetX = best.x
          state.targetZ = best.z
          if wasNew then
            logLine(string.format("LOCKED PLAYER %s via PIN %d at (%.2f, %.2f, %.2f) dist=%.1fm",
              tostring(best.name), best.pin or 0, best.x, best.y, best.z, best.dist))
            flushLog()
          end
        elseif state.playerPos and (now - state.lastSeenAt) > LOST_TIMEOUT then
          logLine("LOST PLAYER LOCK (holding last position)")
          flushLog()
          state.playerPos  = nil
          state.playerDist = nil
        end
        sleep(0.15)
      else
        sleep(0.25)
      end
    else
      sleep(0.20)
    end
  end
end

-- ---------- Main Control Loop (10 Hz) ----------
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
    local dt = clamp(rawDt, 0.04, 0.4)
    prevClock = now

    local pos       = st.position
    state.curPos    = pos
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
      vx = vx * 0.2 + rawVx * 0.8
      vy = vy * 0.2 + rawVy * 0.8
      vz = vz * 0.2 + rawVz * 0.8
    end
    prevPos = pos

    local wx = math.rad(angVelDeg.x or 0)
    local wy = math.rad(angVelDeg.y or 0)
    local wz = math.rad(angVelDeg.z or 0)

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    local xAxisW  = quatRotate(q, { x = 1, y = 0, z = 0 })
    local zAxisW  = quatRotate(q, { x = 0, y = 0, z = 1 })

    local errX = state.targetX - pos.x
    local errY = state.targetY - pos.y
    local errZ = state.targetZ - pos.z
    local hDist = math.sqrt(errX * errX + errZ * errZ)

    local tiltDegNow = math.deg(math.acos(clamp(upWorld.y, -1.0, 1.0)))
    if not state.recovering and tiltDegNow > RECOVER_ENTER_DEG then
      state.recovering = true
    elseif state.recovering and tiltDegNow < RECOVER_EXIT_DEG then
      state.recovering = false
    end

    local fwdWorld = (st.computerAxes and st.computerAxes.forward) or quatRotate(q, { x = 0, y = 0, z = -1 })
    local curYaw   = getYaw(fwdWorld)
    state.curYaw   = curYaw

    -- Snap targetYaw to nearest 90-deg cardinal angle when landing for square alignment!
    if (state.mode == "LAND_SEARCH" or state.mode == "LAND") and not state.recovering then
      if not state.landYaw then
        local qStep = math.pi * 0.5
        state.landYaw = wrapAngle(math.floor((curYaw / qStep) + 0.5) * qStep)
      end
      state.targetYaw = state.landYaw
    elseif not state.recovering and hDist > 2.5 then
      local goalYaw = math.atan2(-errZ, errX)
      local dYaw = wrapAngle(goalYaw - state.targetYaw)
      local maxStep = YAW_TURN_RATE * dt
      state.targetYaw = wrapAngle(state.targetYaw + clamp(dYaw, -maxStep, maxStep))
    end

    local yawErrDeg = math.abs(math.deg(wrapAngle(state.targetYaw - curYaw)))
    local hSpd = math.sqrt(vx * vx + vz * vz)

    -- Transition LAND_SEARCH -> LAND once centered & aligned square over red wool pad
    if state.mode == "LAND_SEARCH" and not state.recovering then
      if state.padFound and hDist < 0.25 and hSpd < 0.25 and tiltDegNow < 1.5 and yawErrDeg < 2.5 then
        state.mode = "LAND"
        state.touchTicks = 0
        state.stillTicks = 0
        state.lastLandY = pos.y
        logLine(string.format("CENTERED & ALIGNED OVER RED WOOL (hDist=%.2fm, yawErr=%.1f, clr=%s) -> STARTING DESCENT",
          hDist, yawErrDeg, state.clearance and string.format("%.2f", state.clearance) or "nil"))
        flushLog()
      end
    end

    -- Altitude controller
    local ay
    if state.mode == "LAND" and not state.recovering then
      local clr = state.clearance
      local onWool = (state.belowBlock == LAND_BLOCK_ID)

      -- Touchdown detection: Lidar clearance <= 0.35m (agl <= 4.35m) OR resting still near ground
      local yMoved = state.lastLandY and math.abs(pos.y - state.lastLandY) or 99
      state.lastLandY = pos.y
      if clr and clr <= LAND_TOUCH_CLEAR then
        state.touchTicks = state.touchTicks + 1
      else
        state.touchTicks = 0
      end
      if clr and clr <= 0.85 and yMoved < 0.025 then
        state.stillTicks = state.stillTicks + 1
      else
        state.stillTicks = 0
      end

      if state.touchTicks >= 2 or state.stillTicks >= 4 then
        state.lastErr = string.format("LANDED ON RED WOOL (agl=%.2fm clr=%.2fm)", state.agl or 0, clr or 0)
        logLine(string.format("%04d LANDED! agl=%.2f clr=%.2f block=%s pos=%s",
          tick, state.agl or 0, clr or 0, tostring(state.belowBlock), fmtVec(pos)))
        flushLog()
        state.running = false
        break
      end

      -- Safety: if drifted off red wool or misaligned below 18m clearance, pause descent & re-align!
      if clr and clr < LAND_SLOW_CLEAR and ((not onWool and hDist > 0.35) or hDist > 0.65 or yawErrDeg > 5.0) then
        ay = clamp((0.0 - vy) * KD_ALT, -3.0, 3.0)
      else
        local desVy
        if not clr or clr > LAND_SLOW_CLEAR then
          -- Fast descent above 18m clearance
          desVy = -LAND_FAST_SPEED
        else
          -- Smooth progressive slow descent from 18m down to 0m (2.2 m/s -> 0.45 m/s)
          desVy = -clamp(0.40 + clr * 0.10, 0.45, 2.2)
        end
        ay = clamp((desVy - vy) * KD_ALT, -4.5, 4.5)
      end
    else
      if not state.recovering and math.abs(errY) < 2.0 and math.abs(vy) < 1.2 then
        state.altInt = clamp(state.altInt + errY * dt, -2.5, 2.5)
      end
      local maxDesc = (errY < -2.5) and 6.0 or MAX_DESCENT_VEL
      local desiredVy = clamp(errY * KP_ALT, -maxDesc, MAX_CLIMB_VEL)
      -- Active upward recoil suppression: cut main engines & blast 100% -Y RCS while moving UP!
      if not state.recovering and vy > 0.5 and (vy - desiredVy) > 1.2 then
        state.altInt = 0.0
        local maxDownA = gMag + (capNY / math.max(1.0, mass))
        ay = clamp((desiredVy - vy) * 8.0, -maxDownA, 5.0)
      else
        ay = clamp((desiredVy - vy) * KD_ALT + state.altInt * KI_ALT, -4.0, 5.0)
      end
    end

    -- Compute desired forces & desiredUp
    local fLocX, fLocY, fLocZ
    local desiredUp

    if state.recovering then
      desiredUp = { x = 0, y = 1, z = 0 }
      local fWorld = { x = 0, y = mass * (gMag + clamp(ay, -2.0, 3.0)), z = 0 }
      local fLoc = quatRotateInv(q, fWorld)
      fLocX, fLocY, fLocZ = fLoc.x, fLoc.y, fLoc.z
    else
      local xHoriz = normalize({ x = xAxisW.x, y = 0, z = xAxisW.z })
      local zHoriz = normalize({ x = zAxisW.x, y = 0, z = zAxisW.z })

      local desVxW, desVzW = 0.0, 0.0
      if hDist > 0.02 then
        local maxSpd = (state.mode == "LAND") and 3.0 or MAX_FOLLOW_SPEED
        local brakeSpd = math.sqrt(2.0 * BRAKE_DECEL * hDist)
        local desSpd   = math.min(maxSpd, hDist * KP_POS_SPEED, brakeSpd)
        desVxW = (errX / hDist) * desSpd
        desVzW = (errZ / hDist) * desSpd
      end

      local dVx = desVxW - vx
      local dVz = desVzW - vz
      local dVLocX = dVx * xHoriz.x + dVz * xHoriz.z
      local dVLocZ = dVx * zHoriz.x + dVz * zHoriz.z

      local tiltAx, tiltAz = 0.0, 0.0
      fLocX, fLocZ = 0.0, 0.0

      -- Scale down horizontal RCS push when tilted so attitude stabilization always wins!
      local tiltPriorityScale = clamp(1.0 - math.max(0.0, tiltDegNow - 3.0) / 10.0, 0.25, 1.0)
      local effMaxDirectA = MAX_DIRECT_A * tiltPriorityScale

      if hasDirectX and hasDirectZ then
        local aLocX = dVLocX * KV_DIRECT
        local aLocZ = dVLocZ * KV_DIRECT
        local aMag  = math.sqrt(aLocX * aLocX + aLocZ * aLocZ)
        if aMag > effMaxDirectA then
          local s = effMaxDirectA / aMag
          aLocX = aLocX * s
          aLocZ = aLocZ * s
        end
        fLocX = mass * aLocX
        fLocZ = mass * aLocZ
      else
        if hasDirectX then
          local aLocX = clamp(dVLocX * KV_DIRECT, -effMaxDirectA, effMaxDirectA)
          fLocX = mass * aLocX
        else
          local errLocX = errX * xHoriz.x + errZ * xHoriz.z
          local velLocX = vx   * xHoriz.x + vz   * xHoriz.z
          local aLocX = clamp(errLocX * KP_POS_TILT - velLocX * KD_VEL_TILT, -MAX_TILT_A, MAX_TILT_A)
          tiltAx = tiltAx + xHoriz.x * aLocX
          tiltAz = tiltAz + xHoriz.z * aLocX
        end

        if hasDirectZ then
          local aLocZ = clamp(dVLocZ * KV_DIRECT, -effMaxDirectA, effMaxDirectA)
          fLocZ = mass * aLocZ
        else
          local errLocZ = errX * zHoriz.x + errZ * zHoriz.z
          local velLocZ = vx   * zHoriz.x + vz   * zHoriz.z
          local aLocZ = clamp(errLocZ * KP_POS_TILT - velLocZ * KD_VEL_TILT, -MAX_TILT_A, MAX_TILT_A)
          tiltAx = tiltAx + zHoriz.x * aLocZ
          tiltAz = tiltAz + zHoriz.z * aLocZ
        end
      end

      desiredUp = normalize({ x = tiltAx, y = gMag, z = tiltAz })
      fLocY = mass * (gMag + ay) / math.max(0.55, upWorld.y)
    end

    local tiltErr, tiltDeg = computeTiltError(upWorld, desiredUp, { x = xAxisW.x, y = 0, z = xAxisW.z })
    state.tiltDeg = tiltDeg
    local yawErr = state.recovering and 0.0 or wrapAngle(state.targetYaw - curYaw)

    -- Attitude integral trim (cancels asymmetric thrust / fuel imbalance / CoM shift!)
    if not state.recovering and tiltDeg < 15.0 then
      local kiTilt = 0.35 * KP_TILT
      state.tiltIntX = clamp(state.tiltIntX + tiltErr.x * kiTilt * dt, -260.0, 260.0)
      state.tiltIntZ = clamp(state.tiltIntZ + tiltErr.z * kiTilt * dt, -260.0, 260.0)
    else
      state.tiltIntX = state.tiltIntX * 0.85
      state.tiltIntZ = state.tiltIntZ * 0.85
    end

    local torqueW = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT + state.tiltIntX, -MAX_TORQUE_TILT, MAX_TORQUE_TILT),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,                   -MAX_TORQUE_YAW,  MAX_TORQUE_YAW),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT + state.tiltIntZ, -MAX_TORQUE_TILT, MAX_TORQUE_TILT),
    }
    local tLoc = quatRotateInv(q, torqueW)

    local thrustsMap, ferr, terr, mainSum, rcsSum = solveNozzles(fLocX, fLocY, fLocZ, tLoc.x, tLoc.y, tLoc.z)

    local okT, errT = pcall(thrusters.setAll, thrustsMap)
    state.lastErr = okT and "OK" or tostring(errT)

    -- Periodically refresh thruster maxThrust (handles mid-flight refueling / fuel changes!)
    if tick % 25 == 0 then
      local okL, freshList = pcall(thrusters.list)
      if okL and type(freshList) == "table" then
        local byId = {}
        for _, ft in ipairs(freshList) do byId[ft.id] = tonumber(ft.maxThrust) or 0 end
        for i = 1, #nozzles do
          local newMt = byId[nozzles[i].id]
          if newMt ~= nil then
            nozzles[i].maxT = newMt
            if nozzles[i].u > newMt then nozzles[i].u = newMt end
          end
        end
      end
    end

    -- Auto-release Fire Controller after pulse duration
    if state.firing and now >= state.fireUntil then
      setFireState(false)
      state.firing = false
      logLine(string.format("%04d FIRE OFF (shot #%d done | mass=%.2f)", tick, state.shotsFired, mass))
      flushLog()
    end

    if tick % 10 == 0 then
      state.pwr = readPowerStatus()
    end
    if tick % 50 == 0 then
      state.fuelL = readTankMb(tankL)
      state.fuelR = readTankMb(tankR)
    end

    local modeLabel = state.recovering and "FLIP!"
      or (state.mode == "LAND" and "LAND")
      or (state.mode == "LAND_SEARCH" and "LPAD")
      or (state.followOn and (state.playerPos and "TRACK" or "SRCH") or "HOVER")

    if tick <= MAX_LOG_TICKS or state.mode == "LAND" or state.mode == "LAND_SEARCH" then
      local infoStr
      if state.mode == "LAND" or state.mode == "LAND_SEARCH" then
        infoStr = string.format("clr=%s agl=%s %s",
          state.clearance and string.format("%.2f", state.clearance) or "-",
          state.agl and string.format("%.2f", state.agl) or "-",
          tostring(state.belowBlock or "-"))
      else
        infoStr = state.playerPos and string.format("%.1fm", state.playerDist or 0) or "-"
      end
      logLine(string.format(
        "%04d %.2f %-5s | %.2f %.2f %.2f | %+.2f %+.2f %+.2f | %+.2f %+.2f %+.2f | %.1f %.0f | (%+.0f,%.0f,%+.0f) (%+.1f,%+.1f,%+.1f) | %.1f %.1f | %.0f %.0f | %s",
        tick, dt, modeLabel,
        pos.x, pos.y, pos.z,
        errX, errY, errZ,
        vx, vy, vz,
        state.tiltDeg, math.deg(curYaw),
        fLocX, fLocY, fLocZ,
        tLoc.x, tLoc.y, tLoc.z,
        ferr, terr, mainSum, rcsSum, infoStr
      ))
      if tick % 15 == 0 then flushLog() end
    end

    if tick % 8 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== ORBITAL CANNON v" .. VERSION .. " ===")
      print(string.format("Mode: %-5s | dt:%.2fs | Tilt:%.1f Yaw:%.0f", modeLabel, dt, state.tiltDeg, math.deg(curYaw)))
      if state.mode == "LAND" or state.mode == "LAND_SEARCH" then
        print(string.format("Clr:%s (AGL:%s) Err:%.2fm",
          state.clearance and string.format("%.2fm", state.clearance) or "---",
          state.agl and string.format("%.1f", state.agl) or "-", hDist))
        print(string.format("Pad:%s | Below:%s",
          state.padFound and "RED_WOOL" or "SEARCH", tostring(state.belowBlock or "---")))
      else
        print(string.format("Y: %.2f / %.1f (Vy %+.2f)", pos.y, state.targetY, vy))
        if state.playerPos then
          print(string.format("Target: %s (%.1fm) %s", tostring(state.playerName or "PL"), state.playerDist or 0, state.sensorErr))
        else
          print(string.format("Sensor(%s): %s | scans:%d", sensorKind, state.sensorErr, state.scanCount))
        end
      end
      local batV = (state.pwr.batV and math.abs(state.pwr.batV) > 0.05) and state.pwr.batV
        or (state.pwr.batRMS and state.pwr.batRMS > 0.05) and state.pwr.batRMS
        or state.pwr.batV
      local fireStatus = not fireDev and "NONE" or (state.firing and "FIRING!" or ("RDY#" .. state.shotsFired))
      print(string.format("Bat(P2):%s | Pwr:%s | Fuel:%s/%s",
        batV and string.format("%.1fV", batV) or "-",
        state.pwr.v and string.format("%.0fV", state.pwr.v) or "-",
        state.fuelL and string.format("%.0fk", state.fuelL / 1000) or "-",
        state.fuelR and string.format("%.0fk", state.fuelR / 1000) or "-"))
      print(string.format("Fire(P1):%-7s | Radio:%s(%s)", fireStatus, radioKind, radioLoc))
      print("[R]Fire [F]Fol [L]Land [Spc/Shf]Y [X]Off")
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
    elseif key == keys.r or key == keys.enter then
      triggerFire("USER")
    elseif key == keys.l then
      state.mode = "LAND_SEARCH"
      state.followOn = false
      state.padFound = false
      state.padX, state.padY, state.padZ = nil, nil, nil
      state.landYaw = nil
      state.touchTicks = 0
      state.stillTicks = 0
      state.lastLandY = nil
      logLine("USER PRESSED [L]: Starting Red Wool precision landing search")
      flushLog()
    elseif key == keys.f then
      state.mode = "HOVER"
      state.followOn = not state.followOn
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
      state.mode = "HOVER"
      state.followOn = false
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
  parallel.waitForAny(flightLoop, sensorLoop, keyLoop, radioLoop, telemetryLoop)
end)

setFireState(false)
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
