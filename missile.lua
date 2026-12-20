-- ============================================================================
-- missile.lua (v1.7) — Guided Ballistic Missile (1 Main Engine + 1 Top RCS)
-- Mission Profile:
--   1. BOOST  : Launch STRICTLY VERTICALLY on the spot (holding launchX, launchZ)
--               all the way up to APOGEE_Y (default 400).
--   2. CRUISE : Hold APOGEE_Y and fly horizontally to (targetX, targetZ),
--               braking smoothly to a dead stop directly over the target.
--   3. FLIP   : Cut main engine, pitch 180 deg via top RCS so HE shell nose
--               points STRAIGHT DOWN.
--   4. DIVE   : Vertical guided dive (nose/HE shell down) centered over target
--               with zero-overshoot braking and instant impact cutoff!
--
-- Usage:
--   missile <targetX> <targetZ> [apogeeY]
--   (or run `missile` with no args to type coordinates interactively)
--   Press [X] at any time to abort & cut engines.
-- ============================================================================

local VERSION          = "1.7"
local DEFAULT_APOGEE_Y = 400.0
local CLEAR_HEIGHT     = 8.0   -- m straight climb off pad before holding launch X/Z
local MAX_BOOST_TILT   = 12.0  -- deg max trim tilt during vertical climb on the spot
local MAX_CRUISE_TILT  = 32.0  -- deg max tilt during high-alt horizontal transit
local MAX_DIVE_TILT    = 32.0  -- deg max tilt during high-altitude dive centering
local MAX_DIVE_SPEED   = 120.0 -- m/s cap in dive (prevents >200 m/s physics/collision crash!)
local TERMINAL_LOCK_H  = 30.0  -- m above launchY: lock strictly vertical nose-down for clean HE impact
local MAX_CLIMB_SPEED  = 34.0  -- m/s max vertical ascent speed
local MAX_CRUISE_SPEED = 32.0  -- m/s max horizontal cruise speed at apogee
local FLIP_DIST_H      = 3.5   -- m horizontal distance over target to trigger 180-deg flip
local FLIP_MAX_HSPD    = 3.0   -- m/s max horizontal speed before flipping
local FLIP_DONE_DEG    = 18.0  -- deg from straight-down to begin powered dive
local MAX_LOG_TICKS    = 2000

-- ---------- Target Coordinates (CLI or Interactive) ----------
local args = { ... }
local targetX = tonumber(args[1])
local targetZ = tonumber(args[2])
local apogeeY = tonumber(args[3]) or DEFAULT_APOGEE_Y

if not targetX or not targetZ then
  term.clear()
  term.setCursorPos(1, 1)
  print("=== BALLISTIC MISSILE v" .. VERSION .. " ===")
  write("Target X: ")
  targetX = tonumber(read())
  write("Target Z: ")
  targetZ = tonumber(read())
  write("Apogee Y [400]: ")
  local ayStr = read()
  if tonumber(ayStr) then apogeeY = tonumber(ayStr) end
  if not targetX or not targetZ then
    error("Invalid coordinates! Usage: missile <X> <Z> [apogeeY]")
  end
end

-- ---------- Logger ----------
local LOG_PATH = "missile.log"
local logFile = fs.open(LOG_PATH, "w")
local function logLine(s) if logFile then logFile.writeLine(s) end end
local function flushLog() if logFile then logFile.flush() end end
local function fmtVec(v)
  if not v then return "nil" end
  return string.format("(%.2f,%.2f,%.2f)", v.x or 0, v.y or 0, v.z or 0)
end

-- ---------- Math ----------
local function clamp(v, lo, hi)
  if v < lo then return lo elseif v > hi then return hi end
  return v
end
local function dot(a, b) return a.x*b.x + a.y*b.y + a.z*b.z end
local function cross(a, b)
  return { x = a.y*b.z - a.z*b.y, y = a.z*b.x - a.x*b.z, z = a.x*b.y - a.y*b.x }
end
local function normalize(v)
  local l = math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)
  if l < 1e-6 then return { x = 0, y = 1, z = 0 } end
  return { x = v.x/l, y = v.y/l, z = v.z/l }
end
local function quatRotate(q, v)
  local qx, qy, qz, qw = q.x, q.y, q.z, q.w
  local tx = 2 * (qy*v.z - qz*v.y)
  local ty = 2 * (qz*v.x - qx*v.z)
  local tz = 2 * (qx*v.y - qy*v.x)
  return {
    x = v.x + qw*tx + (qy*tz - qz*ty),
    y = v.y + qw*ty + (qz*tx - qx*tz),
    z = v.z + qw*tz + (qx*ty - qy*tx),
  }
end
local function quatRotateInv(q, v)
  return quatRotate({ x = -q.x, y = -q.y, z = -q.z, w = q.w }, v)
end

-- Exact 0..180 deg axis-angle rotation error from curVec -> desVec
local function computeAttError(curVec, desVec, fallbackAxis)
  local c = cross(curVec, desVec)
  local cLen = math.sqrt(c.x*c.x + c.y*c.y + c.z*c.z)
  local d = clamp(dot(curVec, desVec), -1.0, 1.0)
  local angle = math.atan2(cLen, d)
  if cLen > 1e-4 then
    local s = angle / cLen
    return { x = c.x*s, y = c.y*s, z = c.z*s }, math.deg(angle)
  elseif d < 0 then
    local ax = normalize(fallbackAxis or { x = 1, y = 0, z = 0 })
    return { x = ax.x*math.pi, y = ax.y*math.pi, z = ax.z*math.pi }, 180.0
  else
    return { x = 0, y = 0, z = 0 }, 0.0
  end
end

-- ---------- API & Hardware Setup ----------
logLine("================================================================")
logLine("BALLISTIC MISSILE v" .. VERSION .. " | PC ID: " .. tostring(os.getComputerID()))
logLine(string.format("TARGET: X=%.1f Z=%.1f | APOGEE Y=%.1f", targetX, targetZ, apogeeY))
logLine("================================================================")

if not ship or not thrusters then
  logLine("FATAL: Missing 'ship' or 'thrusters' API!")
  flushLog(); if logFile then logFile.close() end
  error("Missing 'ship' or 'thrusters' API (Create: Propulsion).")
end
if not ship.isOnShip() then
  logLine("FATAL: Not on an assembled ship!")
  flushLog(); if logFile then logFile.close() end
  error("Missile is not assembled as a ship!")
end

pcall(thrusters.release)

local st0      = ship.getState()
local rawMass0 = tonumber(st0.mass) or 10.0
local grav0    = st0.gravity or { x = 0, y = -11.0, z = 0 }
local p0       = st0.position or { x = 0, y = 0, z = 0 }
local launchX  = p0.x
local launchY  = p0.y
local launchZ  = p0.z

-- Auto-scale attitude PID from inertia tensor
local KP_TILT, KD_TILT, MAX_TORQUE = 120.0, 140.0, 300.0
if ship.getInertiaTensor then
  local okI, inertia = pcall(ship.getInertiaTensor)
  if okI and type(inertia) == "table" then
    logLine("inertia=" .. textutils.serialize(inertia):gsub("\n", " "))
    local ixx = (type(inertia[1]) == "table" and tonumber(inertia[1][1])) or 60
    local izz = (type(inertia[3]) == "table" and tonumber(inertia[3][3])) or 60
    local iTilt = math.max(ixx, izz)
    KP_TILT    = clamp(2.6 * iTilt, 50.0, 1000.0)
    KD_TILT    = clamp(2.2 * iTilt, 50.0, 1100.0)
    MAX_TORQUE = clamp(4.0 * iTilt, 150.0, 1300.0)
    logLine(string.format("AUTO-PID (Ixx=%.1f Izz=%.1f): KP=%.0f KD=%.0f MAX_T=%.0f",
      ixx, izz, KP_TILT, KD_TILT, MAX_TORQUE))
  end
end

-- Build / refresh nozzles table for 1 Main + 1 Top RCS (updates CoM lever arms as fuel burns)
local nozzles = {}
local mainCap = 0.0
local maxSingle = 0.0
local W_FY = 1.0      -- axial thrust weight
local W_TQ = 35.0     -- pitch/roll torque priority (must dominate!)

local function rebuildNozzles(logDetails)
  local rawList = thrusters.list()
  if #rawList == 0 then return false end
  local prevU = {}
  for i = 1, #nozzles do prevU[nozzles[i].id] = nozzles[i].u end
  nozzles = {}
  mainCap = 0.0
  maxSingle = 0.0
  for _, t in ipairs(rawList) do
    local mt = tonumber(t.maxThrust) or 0
    if mt > maxSingle then maxSingle = mt end
    local pos = t.position  or { x = 0, y = 0, z = 0 }
    local d   = t.direction or { x = 0, y = 0, z = 0 }
    local qtr = t.torque    or cross(pos, d)
    local isRcs = (tostring(t.type):find("rcs") ~= nil) or (t.nozzle ~= nil)

    if not isRcs and (d.y or 0) > 0.5 then
      mainCap = mainCap + mt
    end
    if logDetails then
      logLine(string.format("  NOZZLE id=%s type=%s rcs=%s maxT=%.1f pos=%s dir=%s trq=%s",
        tostring(t.id), tostring(t.type), tostring(isRcs), mt, fmtVec(pos), fmtVec(d), fmtVec(qtr)))
    end

    local a2 = d.y or 0
    local a4, a6 = qtr.x or 0, qtr.z or 0
    local reg = isRcs and 0.02 or 1e-4
    local denom = W_FY * (a2 * a2) + W_TQ * (a4 * a4 + a6 * a6) + reg
    nozzles[#nozzles + 1] = {
      id = t.id, isRcs = isRcs, maxT = mt,
      a2 = a2, a4 = a4, a6 = a6,
      reg = reg, invD = 1.0 / denom, u = prevU[t.id] or 0.0,
    }
  end
  return true
end

if not rebuildNozzles(true) then
  logLine("FATAL: thrusters.list() is empty!")
  flushLog(); if logFile then logFile.close() end
  error("No thrusters found on missile!")
end

local massScale = (rawMass0 > 500 and maxSingle > 0 and maxSingle < 5000) and 0.001 or 1.0
local mass0 = rawMass0 * massScale
local gMag0 = math.max(1.0, math.abs(grav0.y or 11.0))
logLine(string.format("SUMMARY: mass=%.2f weight=%.1f mainCap=%.1f TWR=%.2f nozzles=%d",
  mass0, mass0 * gMag0, mainCap, (mass0 * gMag0 > 0) and (mainCap / (mass0 * gMag0)) or 0, #nozzles))
logLine("tick dt phase  | posX posY posZ | hDist | vx vy vz | attErr | fyLoc tLoc(x,z) | main rcs")
flushLog()

-- Fast SOR solver for (axial thrust fyLoc, pitch/roll torque txLoc, tzLoc)
-- When allowMain == false (e.g. during FLIP), main engine is strictly locked to 0!
local function solveMissile(fyLoc, txLoc, tzLoc, allowMain)
  local r2, r4, r6 = -fyLoc, -txLoc, -tzLoc
  for i = 1, #nozzles do
    local n = nozzles[i]
    if not allowMain and not n.isRcs then n.u = 0.0 end
    if n.u > 0 then
      r2 = r2 + n.a2 * n.u
      r4 = r4 + n.a4 * n.u
      r6 = r6 + n.a6 * n.u
    end
  end
  local omega = 1.35
  for _ = 1, 50 do
    for i = 1, #nozzles do
      local n = nozzles[i]
      if n.maxT > 0 and (allowMain or n.isRcs) then
        local grad = W_FY * (n.a2 * r2) + W_TQ * (n.a4 * r4 + n.a6 * r6) + n.reg * n.u
        local uNew = n.u - omega * grad * n.invD
        if uNew < 0 then uNew = 0 elseif uNew > n.maxT then uNew = n.maxT end
        local du = uNew - n.u
        if du ~= 0 then
          n.u = uNew
          r2 = r2 + n.a2 * du
          r4 = r4 + n.a4 * du
          r6 = r6 + n.a6 * du
        end
      end
    end
  end
  local out = {}
  local mSum, rSum = 0, 0
  for i = 1, #nozzles do
    local n = nozzles[i]
    out[n.id] = n.u
    if n.isRcs then rSum = rSum + n.u else mSum = mSum + n.u end
  end
  return out, mSum, rSum
end

-- ---------- Flight State ----------
local running = true
local phase = "BOOST" -- "BOOST" -> "CRUISE" -> "FLIP" -> "DIVE"
local abortReason = "OK"

local function flightLoop()
  local tick = 0
  local prevClock = os.clock()
  local prevPos = p0
  local vx, vy, vz = 0, 0, 0
  local peakDownSpd = 0.0

  while running do
    tick = tick + 1
    local st = ship.getState()
    local now = os.clock()
    local rawDt = now - prevClock
    if rawDt < 0.04 then
      sleep(0.05)
      now = os.clock()
      rawDt = now - prevClock
    end
    local dt = clamp(rawDt, 0.04, 0.35)
    prevClock = now

    local pos  = st.position
    local q    = st.orientation
    local mass = (tonumber(st.mass) or rawMass0) * massScale
    local grav = st.gravity or grav0
    local gMag = math.max(1.0, math.abs(grav.y or 11.0))

    if st.velocity and st.velocity.x then
      vx, vy, vz = st.velocity.x, st.velocity.y, st.velocity.z
    else
      vx = (pos.x - prevPos.x) / dt
      vy = (pos.y - prevPos.y) / dt
      vz = (pos.z - prevPos.z) / dt
    end
    prevPos = pos

    local angVelDeg = st.angularVelocity or { x = 0, y = 0, z = 0 }
    local wx = math.rad(angVelDeg.x or 0)
    local wy = math.rad(angVelDeg.y or 0)
    local wz = math.rad(angVelDeg.z or 0)

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })

    local errX = targetX - pos.x
    local errZ = targetZ - pos.z
    local hDist = math.sqrt(errX*errX + errZ*errZ)
    local hSpd  = math.sqrt(vx*vx + vz*vz)
    local errY  = apogeeY - pos.y

    -- ---------- Phase Transitions ----------
    if phase == "BOOST" then
      if pos.y >= apogeeY - 6.0 then
        if hDist <= FLIP_DIST_H and hSpd <= FLIP_MAX_HSPD then
          phase = "FLIP"
          rebuildNozzles(true) -- refresh CoM lever arms after fuel burn!
        else
          phase = "CRUISE"
        end
        logLine(string.format("%04d PHASE -> %s (pos=%s hDist=%.1f)", tick, phase, fmtVec(pos), hDist))
        flushLog()
      end
    elseif phase == "CRUISE" then
      if hDist <= FLIP_DIST_H and hSpd <= FLIP_MAX_HSPD then
        phase = "FLIP"
        rebuildNozzles(true) -- refresh CoM lever arms after fuel burn!
        logLine(string.format("%04d PHASE -> FLIP (pos=%s hDist=%.1f hSpd=%.1f)", tick, fmtVec(pos), hDist, hSpd))
        flushLog()
      end
    elseif phase == "FLIP" then
      local downDeg = math.deg(math.acos(clamp(-upWorld.y, -1.0, 1.0)))
      if downDeg <= FLIP_DONE_DEG then
        phase = "DIVE"
        logLine(string.format("%04d PHASE -> DIVE! Nose down %.1f deg (pos=%s hDist=%.1f)", tick, downDeg, fmtVec(pos), hDist))
        flushLog()
      end
    end

    -- ---------- Guidance Law per Phase ----------
    local desiredUp = { x = 0, y = 1, z = 0 }
    local fyLoc = 0.0
    local flipAxis = { x = 1, y = 0, z = 0 }
    if hDist > 0.5 then
      -- Pitch forward toward target during flip!
      flipAxis = normalize(cross({ x = 0, y = 1, z = 0 }, { x = errX, y = 0, z = errZ }))
    end

    if phase == "BOOST" or phase == "CRUISE" then
      -- Vertical thrust control to reach/hold apogeeY (smooth deceleration near apogee)
      local desVy = clamp(errY * 0.65, -12.0, MAX_CLIMB_SPEED)
      local ay = clamp((desVy - vy) * 1.6, -gMag * 0.55, (mainCap / math.max(1.0, mass)) - gMag)

      -- BOOST holds (launchX, launchZ) straight up on the spot; CRUISE flies to (targetX, targetZ)!
      local ax, az = 0.0, 0.0
      if (pos.y - launchY) > CLEAR_HEIGHT then
        local refErrX = (phase == "BOOST") and (launchX - pos.x) or errX
        local refErrZ = (phase == "BOOST") and (launchZ - pos.z) or errZ
        local refDist = math.sqrt(refErrX * refErrX + refErrZ * refErrZ)

        local maxTiltDeg = (phase == "BOOST") and MAX_BOOST_TILT or MAX_CRUISE_TILT
        local maxHorizA  = gMag * math.tan(math.rad(maxTiltDeg))
        local desVx, desVz = 0.0, 0.0
        if refDist > 0.05 then
          local brakeSpd = math.sqrt(2.0 * math.max(1.5, maxHorizA * 0.45) * refDist)
          local desSpd   = math.min(MAX_CRUISE_SPEED, refDist * 0.50, brakeSpd)
          desVx = (refErrX / refDist) * desSpd
          desVz = (refErrZ / refDist) * desSpd
        end
        ax = (desVx - vx) * 1.5
        az = (desVz - vz) * 1.5
        local aMag = math.sqrt(ax*ax + az*az)
        if aMag > maxHorizA then
          local s = maxHorizA / aMag
          ax, az = ax * s, az * s
        end
      end

      local thrustVec = { x = ax, y = math.max(2.0, gMag + ay), z = az }
      desiredUp = normalize(thrustVec)
      local fMag = mass * math.sqrt(thrustVec.x^2 + thrustVec.y^2 + thrustVec.z^2)
      -- Only push main engine if roughly aligned with desiredUp
      local align = math.max(0.0, dot(upWorld, desiredUp))
      fyLoc = clamp(fMag * align, 0.0, mainCap)

    elseif phase == "FLIP" then
      -- Cut main engine & whip nose (HE shell) 180 deg straight down!
      desiredUp = { x = 0, y = -1, z = 0 }
      fyLoc = 0.0

    elseif phase == "DIVE" then
      -- Instant impact detection: once diving fast (>25 m/s), any sudden stop or bounce -> cut engines!
      if (-vy) > peakDownSpd then peakDownSpd = -vy end
      if peakDownSpd > 25.0 and vy > -5.0 then
        abortReason = string.format("IMPACT! Miss=%.1fm PeakVy=-%.1fm/s", hDist, peakDownSpd)
        logLine(string.format("%04d %s pos=%s", tick, abortReason, fmtVec(pos)))
        flushLog()
        running = false
        break
      end

      -- Vertical-Drop Guided Dive:
      -- Center over (targetX, targetZ) HIGH UP with vx=vz=0 so the final descent is
      -- 100% straight vertical nose-down into the exact bullseye!
      local hAbove = math.max(0.0, pos.y - launchY)
      local downSpdNow = math.max(0.0, -vy)
      -- Keep enough main thrust for lateral centering while off-target, then throttle down near MAX_DIVE_SPEED
      local minScale = (hDist > 2.5 or hSpd > 2.0) and 0.35 or 0.18
      local speedScale = clamp((MAX_DIVE_SPEED + 15.0 - downSpdNow) / 30.0, minScale, 1.0)
      local cmdMain = mainCap * speedScale
      local diveThrustA = math.max(6.0, (cmdMain / math.max(1.0, mass)) * 0.85)
      local ax, az = 0.0, 0.0

      local downSpd = math.max(10.0, downSpdNow)
      local aDown = math.max(5.0, gMag + diveThrustA * 0.85)
      local tGoExact = (-downSpd + math.sqrt(downSpd * downSpd + 2.0 * aDown * hAbove)) / aDown

      if hAbove > TERMINAL_LOCK_H and tGoExact > 0.35 then
        -- Smoothly taper max tilt down to 0 near TERMINAL_LOCK_H for a razor-straight vertical impact
        local taper = clamp((hAbove - TERMINAL_LOCK_H) / 60.0, 0.0, 1.0)
        local effMaxTilt = MAX_DIVE_TILT * taper
        local maxLatA = diveThrustA * math.tan(math.rad(effMaxTilt))

        -- Physics braking curve: guarantees zero overshoot when centering over (targetX, targetZ)!
        local desVx, desVz = 0.0, 0.0
        if hDist > 0.05 then
          local brakeSpd = math.sqrt(2.0 * math.max(1.2, maxLatA * 0.55) * hDist)
          local desSpd   = math.min(26.0, hDist * 0.60, brakeSpd)
          desVx = (errX / hDist) * desSpd
          desVz = (errZ / hDist) * desSpd
        end
        ax = (desVx - vx) * 1.6
        az = (desVz - vz) * 1.6

        local aMag = math.sqrt(ax*ax + az*az)
        if aMag > maxLatA then
          local s = (aMag > 1e-6) and (maxLatA / aMag) or 0.0
          ax, az = ax * s, az * s
        end
      end

      -- Point +upWorld downward & toward (ax, az) so thrust drives HE shell straight into target!
      desiredUp = normalize({ x = ax, y = -diveThrustA, z = az })
      local align = math.max(0.0, dot(upWorld, desiredUp))
      fyLoc = clamp(cmdMain * align, 0.0, mainCap)
    end

    -- ---------- Attitude Torque (Pitch & Roll only, ignore spin around Y) ----------
    local attErrW, attErrDeg = computeAttError(upWorld, desiredUp, flipAxis)
    local wWorld = { x = wx, y = wy, z = wz }
    -- Remove axial spin component along upWorld so we only damp pitch/roll tumble
    local wAxial = dot(wWorld, upWorld)
    local wPerp = {
      x = wx - upWorld.x * wAxial,
      y = wy - upWorld.y * wAxial,
      z = wz - upWorld.z * wAxial,
    }

    local torqueW
    if phase == "FLIP" then
      -- Cascade rate-limited flip controller: tracks desired pitch rate toward straight-down
      -- while actively killing 100% of sideways tumble wPerp (no KP saturation!)
      local attRad = math.sqrt(attErrW.x*attErrW.x + attErrW.y*attErrW.y + attErrW.z*attErrW.z)
      local desRate = clamp(attRad * 1.4, 0.0, 1.15) -- rad/s (~66 deg/s within RCS authority)
      local desWx, desWy, desWz = 0.0, 0.0, 0.0
      if attRad > 1e-4 then
        local s = desRate / attRad
        desWx, desWy, desWz = attErrW.x * s, attErrW.y * s, attErrW.z * s
      end
      local kRate = KD_TILT * 1.25
      torqueW = {
        x = clamp((desWx - wPerp.x) * kRate, -MAX_TORQUE, MAX_TORQUE),
        y = clamp((desWy - wPerp.y) * kRate, -MAX_TORQUE, MAX_TORQUE),
        z = clamp((desWz - wPerp.z) * kRate, -MAX_TORQUE, MAX_TORQUE),
      }
    else
      torqueW = {
        x = clamp(attErrW.x * KP_TILT - wPerp.x * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
        y = clamp(attErrW.y * KP_TILT - wPerp.y * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
        z = clamp(attErrW.z * KP_TILT - wPerp.z * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      }
    end
    local tLoc = quatRotateInv(q, torqueW)

    local allowMain = (phase ~= "FLIP") and (fyLoc > 0.5)
    local thrustsMap, mSum, rSum = solveMissile(fyLoc, tLoc.x, tLoc.z, allowMain)
    pcall(thrusters.setAll, thrustsMap)

    if tick <= MAX_LOG_TICKS then
      logLine(string.format(
        "%04d %.2f %-6s | %.1f %.1f %.1f | %.1f | %+.1f %+.1f %+.1f | %.1f | %.0f (%+.1f,%+.1f) | %.0f %.0f",
        tick, dt, phase, pos.x, pos.y, pos.z, hDist, vx, vy, vz, attErrDeg, fyLoc, tLoc.x, tLoc.z, mSum, rSum
      ))
      if tick % 15 == 0 then flushLog() end
    end

    if tick % 5 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== MISSILE v" .. VERSION .. " [" .. phase .. "] ===")
      print(string.format("Pos : %.1f, %.1f, %.1f", pos.x, pos.y, pos.z))
      print(string.format("Goal: %.1f, %.1f (%.1fm)", targetX, targetZ, hDist))
      print(string.format("Apogee: %.0f | Vy: %+.1f m/s", apogeeY, vy))
      print(string.format("AttErr: %.1f deg | Main:%.0f RCS:%.0f", attErrDeg, mSum, rSum))
      print("[X] ABORT")
    end
  end
end

local function keyLoop()
  while running do
    local _, key = os.pullEvent("key")
    if key == keys.x then
      abortReason = "USER ABORT"
      running = false
      break
    end
  end
end

local okRun, errRun = pcall(function()
  parallel.waitForAny(flightLoop, keyLoop)
end)

pcall(thrusters.release)
logLine(string.format("=== MISSILE END ok=%s err=%s reason=%s ===", tostring(okRun), tostring(errRun), abortReason))
flushLog()
if logFile then logFile.close() end

term.clear()
term.setCursorPos(1, 1)
print("=== MISSILE STOPPED ===")
print("Reason: " .. abortReason)
if not okRun then print("Error: " .. tostring(errRun)) end
