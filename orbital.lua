-- ============================================================================
-- orbital.lua (v4.0) — 10 Hz 6-DOF Orbital Cannon + Signal 3 Player Tracking
-- New in v4.0:
--   1. Default altitude = 35.0 (override via CLI: `orbital 60` or `orbital +15`).
--   2. Signal 3 Player Tracking (parallel sensorLoop, never blocks 10 Hz flight!):
--      - Automatically supports Create: Propulsion Lidar (`lidar.scan` with
--        two-stage wide search + tight player lock) AND Create Radar (`getTracks`).
--      - Flies smoothly directly above the player (0.0 deg dead-vertical barrel!)
--        using sqrt-braking velocity control (up to 10 m/s, zero overshoot).
--   3. Smooth hysteresis on 0..180 deg self-righting (enter >30 deg, exit <12 deg).
--
-- Controls:
--   F                 : toggle Player Follow (FOLLOW / HOVER)
--   Space / LeftShift : +1m / -1m target altitude
--   PageUp / PageDown : +5m / -5m target altitude
--   Q / E             : rotate Yaw left / right (15 deg)
--   H                 : hold current X/Z position (turns Follow off)
--   L                 : smooth landing
--   X / Ctrl+T        : immediate emergency stop (thrusters.release)
-- ============================================================================

local VERSION          = "4.0"
local SENSOR_PIN       = 3     -- Signal 3: Lidar (or Radar) for player tracking
local DEFAULT_TARGET_Y = 35.0  -- default hover/follow altitude (world Y)
local MAX_CLIMB_VEL    = 3.5   -- m/s max ascent speed
local MAX_DESCENT_VEL  = 2.5   -- m/s max descent speed
local LAND_SPEED       = 0.65  -- m/s landing speed
local MAX_FOLLOW_SPEED = 10.0  -- m/s max horizontal follow speed
local BRAKE_DECEL      = 3.5   -- m/s^2 horizontal braking decel
local LOST_TIMEOUT     = 4.0   -- seconds without player hit before wide search
local MAX_LOG_TICKS    = 800   -- ~80s at 10 Hz

-- Self-righting hysteresis (0..180 deg recovery)
local RECOVER_ENTER_DEG = 30.0
local RECOVER_EXIT_DEG  = 12.0

-- Attitude PID (critically damped for Ixx~405, Izz~389, Iyy~121 at 10 Hz)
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
local KP_POS_SPEED = 1.20  -- desired speed per meter of horizontal error
local KV_DIRECT    = 2.20  -- velocity tracking gain (m/s^2 per m/s error)
local MAX_DIRECT_A = 4.20  -- max direct RCS lateral accel (m/s^2)
local KP_POS_TILT  = 0.35  -- fallback tilt axis (only if no RCS on that axis)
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

-- True 0..180 deg angle-axis rotation error from upWorld to desiredUp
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

-- Inspect Signal 3 Sensor (Lidar or Radar)
local sensorDev = nil
local sensorKind = "NONE" -- "LIDAR" | "RADAR" | "NONE"
local lidarMaxRange = 64.0
local lidarMaxAngle = 85.0
local lidarMaxRays  = 1024

if cee then
  local okHP, hasP = pcall(cee.hasPeripheral, SENSOR_PIN)
  local okPT, pType = pcall(cee.getPeripheralType, SENSOR_PIN)
  logLine(string.format("PIN %d SENSOR: hasPeriph=%s type=%s",
    SENSOR_PIN, tostring(okHP and hasP), tostring(okPT and pType)))
  if okHP and hasP then
    local okG, dev = pcall(cee.getPeripheral, SENSOR_PIN)
    if okG and type(dev) == "table" then
      sensorDev = dev
      local methods = {}
      for k, v in pairs(dev) do
        if type(v) == "function" then methods[#methods + 1] = tostring(k) end
      end
      table.sort(methods)
      logLine("  Pin " .. SENSOR_PIN .. " methods: " .. table.concat(methods, ", "))
      if type(dev.scan) == "function" then
        sensorKind = "LIDAR"
        local okR, mr = pcall(dev.getMaxRange)
        local okA, ma = pcall(dev.getMaxAngle)
        local okN, mn = pcall(dev.getMaxScanRays)
        local okD, ld = pcall(dev.getDirection, "local")
        if okR and tonumber(mr) then lidarMaxRange = tonumber(mr) end
        if okA and tonumber(ma) then lidarMaxAngle = tonumber(ma) end
        if okN and tonumber(mn) then lidarMaxRays  = tonumber(mn) end
        logLine(string.format("  LIDAR specs: maxRange=%.1f maxAngle=%.1f maxRays=%d dirLocal=%s",
          lidarMaxRange, lidarMaxAngle, lidarMaxRays, okD and fmtVec(ld) or "nil"))
      elseif type(dev.getTracks) == "function" then
        sensorKind = "RADAR"
        logLine("  RADAR detected on Pin " .. SENSOR_PIN)
      end
    end
  end
end

do
  local pwr = readPowerStatus()
  local aL = readTankMb(tankL)
  local aR = readTankMb(tankR)
  logLine(string.format("CEE V=%.2f | FUEL0 L=%s mB R=%s mB | SENSOR=%s",
    pwr.v or -1, tostring(aL), tostring(aR), sensorKind))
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
local nozzles = {}
local W_FORCE  = 1.0
local W_TORQUE = 24.0
local maxSingleThrust = 0
local capPX, capNX, capPY, capNY, capPZ, capNZ = 0, 0, 0, 0, 0, 0

for i, t in ipairs(rawList) do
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
local fwd0 = (st0.computerAxes and st0.computerAxes.right) or quatRotate(q0, { x = 1, y = 0, z = 0 })
local initTargetY = DEFAULT_TARGET_Y
if cliTargetY then
  initTargetY = cliTargetY
elseif cliRelY then
  initTargetY = p0.y + cliRelY
end

local state = {
  running      = true,
  mode         = "HOVER", -- "HOVER" | "LAND"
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
  landStill    = 0,
  -- Player tracking state
  playerPos    = nil,
  playerName   = nil,
  playerDist   = nil,
  lastSeenAt   = -999,
  scanCount    = 0,
  sensorErr    = "OK",
}

logLine(string.format("=== FLIGHT START | target=(%.2f, %.2f, %.2f) | follow=%s | yaw0=%.1f deg ===",
  state.targetX, state.targetY, state.targetZ, tostring(state.followOn), math.deg(state.targetYaw)))
logLine("tick dt mode | posX posY posZ | errX errY errZ | vx vy vz | tilt yaw | fLoc(x,y,z) tLoc(x,y,z) | ferr terr | main rcs | pl")
flushLog()

-- ---------- Parallel Sensor Coroutine (Signal 3 Lidar / Radar) ----------
local function sensorLoop()
  local loggedFirstScan = false
  while state.running do
    if sensorDev and state.followOn and state.mode ~= "LAND" and not state.recovering then
      local now = os.clock()
      local pos = state.curPos
      local best = nil
      local bestDistSq = math.huge

      if sensorKind == "LIDAR" then
        local locked = state.playerPos and ((now - state.lastSeenAt) < LOST_TIMEOUT)
        local opts = {
          range    = math.min(64.0, lidarMaxRange),
          players  = true,
          entities = true,
          blocks   = false,
          ownShip  = false,
        }

        if locked then
          -- Tight high-density tracking cone aimed at player's last known position
          local dx = state.playerPos.x - pos.x
          local dy = state.playerPos.y - pos.y
          local dz = state.playerPos.z - pos.z
          local dLen = math.sqrt(dx*dx + dy*dy + dz*dz)
          local okDir, sensorDirW = pcall(sensorDev.getDirection, "world")
          local aimAngle = math.min(20.0, lidarMaxAngle)
          if dLen > 1.0 and okDir and type(sensorDirW) == "table" then
            local aim = { x = dx / dLen, y = dy / dLen, z = dz / dLen }
            local sDir = normalize(sensorDirW)
            local offDeg = math.deg(math.acos(clamp(dot(aim, sDir), -1.0, 1.0)))
            if offDeg + aimAngle < 88.0 then
              opts.direction = aim
              opts.frame = "world"
              opts.angle = aimAngle
              opts.rays  = math.min(384, lidarMaxRays)
            else
              -- Player near edge of sensor FOV: use wide cone along sensor axis
              opts.angle = math.min(80.0, lidarMaxAngle)
              opts.rays  = math.min(768, lidarMaxRays)
            end
          else
            opts.angle = math.min(80.0, lidarMaxAngle)
            opts.rays  = math.min(768, lidarMaxRays)
          end
        else
          -- Wide search cone along sensor axis
          opts.angle = math.min(80.0, lidarMaxAngle)
          opts.rays  = math.min(768, lidarMaxRays)
        end

        local ok, hits = pcall(sensorDev.scan, opts)
        state.scanCount = state.scanCount + 1
        if ok and type(hits) == "table" then
          state.sensorErr = "OK(" .. #hits .. ")"
          if not loggedFirstScan then
            loggedFirstScan = true
            logLine(string.format("SENSOR FIRST SCAN: ok=true hits=%d sample=%s",
              #hits, hits[1] and textutils.serialize(hits[1]):gsub("\n", " ") or "nil"))
            flushLog()
          end
          for _, h in ipairs(hits) do
            local ent = h.entity
            local hType = string.lower(tostring(h.type or ""))
            local eType = ent and string.lower(tostring(ent.type or ent.id or "")) or ""
            local isPlayer = (hType == "player") or (eType == "minecraft:player") or (ent and ent.name ~= nil and eType:find("player") ~= nil)
            if isPlayer then
              local p = (ent and ent.position) or h.position
              if p and p.x then
                local dx = p.x - pos.x
                local dy = p.y - pos.y
                local dz = p.z - pos.z
                local d2 = dx*dx + dy*dy + dz*dz
                if d2 < bestDistSq then
                  bestDistSq = d2
                  best = {
                    x = p.x, y = p.y, z = p.z,
                    name = (ent and ent.name) or "player",
                    dist = math.sqrt(d2),
                  }
                end
              end
            end
          end
        else
          state.sensorErr = "ERR:" .. tostring(hits)
          if not loggedFirstScan then
            loggedFirstScan = true
            logLine("SENSOR SCAN ERR: " .. tostring(hits))
            flushLog()
          end
        end

      elseif sensorKind == "RADAR" then
        local ok, tracks = pcall(sensorDev.getTracks)
        state.scanCount = state.scanCount + 1
        if ok and type(tracks) == "table" then
          state.sensorErr = "OK(" .. #tracks .. ")"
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
                }
              end
            end
          end
        else
          state.sensorErr = "ERR:" .. tostring(tracks)
        end
      end

      if best then
        local wasNew = (state.playerPos == nil)
        state.playerPos  = { x = best.x, y = best.y, z = best.z }
        state.playerName = best.name
        state.playerDist = best.dist
        state.lastSeenAt = now
        -- Smoothly update horizontal target to player's X/Z
        state.targetX = best.x
        state.targetZ = best.z
        if wasNew then
          logLine(string.format("LOCKED PLAYER %s at (%.2f, %.2f, %.2f) dist=%.1fm",
            tostring(best.name), best.x, best.y, best.z, best.dist))
          flushLog()
        end
      elseif state.playerPos and (now - state.lastSeenAt) > LOST_TIMEOUT then
        logLine("LOST PLAYER LOCK (holding last position)")
        flushLog()
        state.playerPos  = nil
        state.playerDist = nil
      end
    end
    sleep(0.20)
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

    local tiltDegNow = math.deg(math.acos(clamp(upWorld.y, -1.0, 1.0)))
    if not state.recovering and tiltDegNow > RECOVER_ENTER_DEG then
      state.recovering = true
    elseif state.recovering and tiltDegNow < RECOVER_EXIT_DEG then
      state.recovering = false
    end

    -- Altitude controller
    local ay
    if state.mode == "LAND" and not state.recovering then
      ay = clamp((-LAND_SPEED - vy) * KD_ALT, -3.0, 3.0)
      if math.abs(vy) < 0.08 and tick > 20 then
        state.landStill = state.landStill + 1
        if state.landStill >= 10 then
          state.lastErr = "LANDED"
          state.running = false
          break
        end
      else
        state.landStill = 0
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

      -- Smooth sqrt-braking horizontal velocity target (zero overshoot even at 10 m/s!)
      local hDist = math.sqrt(errX * errX + errZ * errZ)
      local desVxW, desVzW = 0.0, 0.0
      if hDist > 0.02 then
        local brakeSpd = math.sqrt(2.0 * BRAKE_DECEL * hDist)
        local desSpd   = math.min(MAX_FOLLOW_SPEED, hDist * KP_POS_SPEED, brakeSpd)
        desVxW = (errX / hDist) * desSpd
        desVzW = (errZ / hDist) * desSpd
      end

      local dVx = desVxW - vx
      local dVz = desVzW - vz
      local dVLocX = dVx * xHoriz.x + dVz * xHoriz.z
      local dVLocZ = dVx * zHoriz.x + dVz * zHoriz.z

      local tiltAx, tiltAz = 0.0, 0.0
      fLocX, fLocZ = 0.0, 0.0

      if hasDirectX then
        local aLocX = clamp(dVLocX * KV_DIRECT, -MAX_DIRECT_A, MAX_DIRECT_A)
        fLocX = mass * aLocX
      else
        local errLocX = errX * xHoriz.x + errZ * xHoriz.z
        local velLocX = vx   * xHoriz.x + vz   * xHoriz.z
        local aLocX = clamp(errLocX * KP_POS_TILT - velLocX * KD_VEL_TILT, -MAX_TILT_A, MAX_TILT_A)
        tiltAx = tiltAx + xHoriz.x * aLocX
        tiltAz = tiltAz + xHoriz.z * aLocX
      end

      if hasDirectZ then
        local aLocZ = clamp(dVLocZ * KV_DIRECT, -MAX_DIRECT_A, MAX_DIRECT_A)
        fLocZ = mass * aLocZ
      else
        local errLocZ = errX * zHoriz.x + errZ * zHoriz.z
        local velLocZ = vx   * zHoriz.x + vz   * zHoriz.z
        local aLocZ = clamp(errLocZ * KP_POS_TILT - velLocZ * KD_VEL_TILT, -MAX_TILT_A, MAX_TILT_A)
        tiltAx = tiltAx + zHoriz.x * aLocZ
        tiltAz = tiltAz + zHoriz.z * aLocZ
      end

      desiredUp = normalize({ x = tiltAx, y = gMag, z = tiltAz })
      fLocY = mass * (gMag + ay) / math.max(0.55, upWorld.y)
    end

    -- True 0..180 deg angle-axis attitude error + Yaw PD
    local tiltErr, tiltDeg = computeTiltError(upWorld, desiredUp, { x = xAxisW.x, y = 0, z = xAxisW.z })
    state.tiltDeg = tiltDeg

    local fwdWorld = (st.computerAxes and st.computerAxes.right) or xAxisW
    local curYaw   = getYaw(fwdWorld)
    state.curYaw   = curYaw
    local yawErr   = state.recovering and 0.0 or wrapAngle(state.targetYaw - curYaw)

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
      or (state.followOn and (state.playerPos and "TRACK" or "SRCH") or "HOVER")

    if tick <= MAX_LOG_TICKS then
      local plStr = state.playerPos and string.format("%.1fm", state.playerDist or 0) or "-"
      logLine(string.format(
        "%04d %.2f %-5s | %.2f %.2f %.2f | %+.2f %+.2f %+.2f | %+.2f %+.2f %+.2f | %.1f %.0f | (%+.0f,%.0f,%+.0f) (%+.1f,%+.1f,%+.1f) | %.1f %.1f | %.0f %.0f | %s",
        tick, dt, modeLabel,
        pos.x, pos.y, pos.z,
        errX, errY, errZ,
        vx, vy, vz,
        state.tiltDeg, math.deg(curYaw),
        fLocX, fLocY, fLocZ,
        tLoc.x, tLoc.y, tLoc.z,
        ferr, terr, mainSum, rcsSum, plStr
      ))
      if tick % 15 == 0 then flushLog() end
    end

    if tick % 8 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== ORBITAL CANNON v" .. VERSION .. " ===")
      print(string.format("Mode: %-5s | dt:%.2fs | Tilt:%.1f", modeLabel, dt, state.tiltDeg))
      print(string.format("Y: %.2f / %.1f (Vy %+.2f)", pos.y, state.targetY, vy))
      print(string.format("Err X:%+.2f Z:%+.2f | Main:%.0f RCS:%.0f", errX, errZ, mainSum, rcsSum))
      if state.playerPos then
        print(string.format("Target: %s (%.1fm) %s", tostring(state.playerName or "PL"), state.playerDist or 0, state.sensorErr))
      else
        print(string.format("Sensor(%s): %s | scans:%d", sensorKind, state.sensorErr, state.scanCount))
      end
      print(string.format("V:%s | Fuel L:%s R:%s",
        state.pwr.v and string.format("%.0fV", state.pwr.v) or "-",
        state.fuelL and string.format("%.0fk", state.fuelL / 1000) or "-",
        state.fuelR and string.format("%.0fk", state.fuelR / 1000) or "-"))
      print("[F]Follow [Spc/Shf]+-1m [Q/E]Yaw [L]Land [X]Off")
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
      state.followOn = false
      state.landStill = 0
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
