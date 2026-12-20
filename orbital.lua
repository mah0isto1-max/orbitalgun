-- ============================================================================
-- orbital.lua (v4.3) — 10 Hz 6-DOF Orbital Cannon (Dual Lidar Pin 3 + Pin 4)
-- New in v4.3:
--   1. Dual Lidar / Sensor Fusion on Signal 3 AND Signal 4:
--      - Automatically discovers & logs sensors on both Pin 3 and Pin 4.
--      - Player tracking scans with the best-aimed / all connected sensors.
--      - Red Wool landing fuses raycast (min clearance) and unique wool blocks
--        from all downward Lidars so the cannon barrel never blinds the pad!
--   2. Inertia-Adaptive Attitude PID + Anti-Oscillation Horizontal Cap:
--      - Auto-scales KP_TILT/KD_TILT/KP_YAW/KD_YAW from ship.getInertiaTensor()
--        so adding blocks/lidars never causes underdamped tilt oscillations.
--      - 2D-vector horizontal acceleration cap (2.6 m/s^2) + tilt-priority
--        scaling eliminates the ±4m / 15-deg oscillation seen in v4.2.
--
-- Controls:
--   F                 : toggle Player Follow (TRACK/SRCH <-> HOVER)
--   L                 : precision land on Red Wool pad (via Pin 3 & 4 Lidars)
--   Space / LeftShift : +1m / -1m target altitude
--   PageUp / PageDown : +5m / -5m target altitude
--   Q / E             : manual Yaw left / right (15 deg)
--   H                 : hold current X/Z position (turns Follow/Land off)
--   X / Ctrl+T        : immediate emergency stop (thrusters.release)
-- ============================================================================

local VERSION           = "4.3"
local SENSOR_PINS       = { 3, 4 } -- Signal 3 & Signal 4: Lidars / Radar
local LAND_BLOCK_ID     = "minecraft:red_wool"
local LIDAR_BOTTOM_OFF  = 4.0   -- blocks of cannon barrel extending BELOW the Lidars
local DEFAULT_TARGET_Y  = 35.0  -- default hover/follow altitude (world Y)
local MAX_CLIMB_VEL     = 3.5   -- m/s max ascent speed
local MAX_DESCENT_VEL   = 2.8   -- m/s normal descent speed
local LAND_FAST_SPEED   = 4.5   -- m/s fast descent above 18m clearance
local LAND_SLOW_CLEAR   = 18.0  -- m clearance (15-20 blocks) to begin slow descent
local LAND_TOUCH_CLEAR  = 0.35  -- m clearance cutoff for immediate engine stop
local MAX_FOLLOW_SPEED  = 10.0  -- m/s max horizontal follow speed
local BRAKE_DECEL       = 2.2   -- m/s^2 horizontal braking decel (matches MAX_DIRECT_A)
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
local KP_POS_SPEED = 1.10
local KV_DIRECT    = 1.85
local MAX_DIRECT_A = 2.60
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
  local info = { v = nil }
  if not cee then return info end
  local okV, volts = pcall(cee.getPowerVoltage)
  if okV then info.v = tonumber(volts) end
  return info
end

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

do
  local pwr = readPowerStatus()
  local aL = readTankMb(tankL)
  local aR = readTankMb(tankR)
  logLine(string.format("CEE V=%.2f | FUEL0 L=%s mB R=%s mB | SENSORS=%d (downLidars=%d)",
    pwr.v or -1, tostring(aL), tostring(aR), #sensors, #downLidars))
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
local W_TORQUE = 40.0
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

  for _ = 1, 30 do
    for i = 1, #nozzles do
      local n = nozzles[i]
      if n.maxT > 0 then
        local grad = W_FORCE * (n.a1*r1 + n.a2*r2 + n.a3*r3)
                   + W_TORQUE * (n.a4*r4 + n.a5*r5 + n.a6*r6)
                   + n.reg * n.u
        local uNew = n.u - grad * n.invD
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
}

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

          -- 2) Scan with ALL downward Lidars and merge unique red_wool block centers!
          local padDistH = (state.padX and state.padZ)
            and math.sqrt((state.padX - pos.x)^2 + (state.padZ - pos.z)^2) or 999
          local scanAngle = (state.padFound and padDistH < 3.0) and 24.0 or 75.0
          local scanRays  = (state.padFound and padDistH < 3.0) and 384 or 768

          local woolBlocks = {}
          local closest = nil
          local closestD2 = math.huge
          local anyScanOk = false
          local lastErrMsg = nil

          for _, s in ipairs(downLidars) do
            local okS, hits = pcall(s.dev.scan, {
              range    = math.min(64.0, s.maxRange),
              angle    = math.min(scanAngle, s.maxAngle),
              rays     = math.min(scanRays, s.maxRays),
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
                  local dx, dz = bx - pos.x, bz - pos.z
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
            else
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
              range    = math.min(64.0, s.maxRange),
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
              local aimAngle = math.min(26.0, s.maxAngle)
              if dLen > 1.0 and okDir and type(sensorDirW) == "table" then
                local aim = { x = dx / dLen, y = dy / dLen, z = dz / dLen }
                local sDir = normalize(sensorDirW)
                local offDeg = math.deg(math.acos(clamp(dot(aim, sDir), -1.0, 1.0)))
                if offDeg + aimAngle < 88.0 then
                  opts.direction = aim
                  opts.frame = "world"
                  opts.angle = aimAngle
                  opts.rays  = math.min(512, s.maxRays)
                elseif offDeg < 88.0 then
                  opts.angle = math.min(80.0, s.maxAngle)
                  opts.rays  = math.min(768, s.maxRays)
                else
                  -- Player is outside this lidar's hemisphere; skip so another lidar can track faster
                  skipThisLidar = (#sensors > 1)
                end
              else
                opts.angle = math.min(80.0, s.maxAngle)
                opts.rays  = math.min(768, s.maxRays)
              end
            else
              opts.angle = math.min(80.0, s.maxAngle)
              opts.rays  = math.min(768, s.maxRays)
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
      if state.padFound and hDist < 0.22 and hSpd < 0.30 and tiltDegNow < 1.5 and yawErrDeg < 2.5 then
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
      local desiredVy = clamp(errY * KP_ALT, -MAX_DESCENT_VEL, MAX_CLIMB_VEL)
      ay = clamp((desiredVy - vy) * KD_ALT + state.altInt * KI_ALT, -4.0, 5.0)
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

    local torqueW = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT, -MAX_TORQUE_TILT, MAX_TORQUE_TILT),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,  -MAX_TORQUE_YAW,  MAX_TORQUE_YAW),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT, -MAX_TORQUE_TILT, MAX_TORQUE_TILT),
    }
    local tLoc = quatRotateInv(q, torqueW)

    local thrustsMap, ferr, terr, mainSum, rcsSum = solveNozzles(fLocX, fLocY, fLocZ, tLoc.x, tLoc.y, tLoc.z)

    local okT, errT = pcall(thrusters.setAll, thrustsMap)
    state.lastErr = okT and "OK" or tostring(errT)

    if tick % 50 == 0 then
      state.pwr = readPowerStatus()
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
      print(string.format("Main:%.0f RCS:%.0f | V:%s | Fuel:%s/%s",
        mainSum, rcsSum,
        state.pwr.v and string.format("%.0fV", state.pwr.v) or "-",
        state.fuelL and string.format("%.0fk", state.fuelL / 1000) or "-",
        state.fuelR and string.format("%.0fk", state.fuelR / 1000) or "-"))
      print("[F]Follow [L]LandWool [Spc/Shf]+-1m [X]Off")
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
  parallel.waitForAny(flightLoop, sensorLoop, keyLoop)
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
