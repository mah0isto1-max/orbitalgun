-- ============================================================================
-- missile.lua (v2.1) — ICBM Ballistic Guided Missile (1 Main Engine + 1 Top RCS)
-- Mission Profile (True ICBM Trajectory + Anti-Tunneling Roof Detonation):
--   1. BOOST  : Vertical liftoff off pad, then smooth continuous gravity-turn
--               pitchover up toward apogeeY with zero-overshoot sqrt climb.
--   2. CRUISE : High-speed horizontal transit (~95 m/s), then smooth ICBM
--               reentry glide along the analytic aero-drag coast line down to
--               a ~80m terminal staging shelf above target.
--   3. PUSH   : Smooth forward-plane nose-over through the horizon (compensating
--               universal air drag and top-RCS translation impulse).
--   4. DIVE   : Low-speed (~38-45 m/s, ~1.0 block/substep) Predictive ZEM Strike!
--               Prevents high-speed physics tunneling through 1-block house roofs
--               so the front Impact/Inertia Fuze on the HE shell ALWAYS detonates!
--
-- Usage:
--   missile <targetX> <targetZ> [apogeeY] [targetY]
--   (or run `missile` with no args to type coordinates interactively)
--   Press [X] at any time to abort & cut engines.
-- ============================================================================

local VERSION          = "2.1"
local DEFAULT_CLIMB_H  = 200.0 -- default apogee height above launchY (min Y=145)
local TERMINAL_STAGE_H = 80.0  -- m above groundY: staging shelf so dive hits at ~38-45 m/s (~1.0 blk/substep)
local SHELF_DIST       = 115.0 -- m horizontal distance where reentry glide levels onto stageY
local CLEAR_HEIGHT     = 10.0  -- m straight vertical liftoff before gravity turn begins
local MAX_BOOST_TILT   = 66.0  -- deg max gravity-turn pitch during climb
local MAX_CRUISE_TILT  = 68.0  -- deg max forward tilt during high-speed horizontal transit
local MAX_DIVE_TILT    = 36.0  -- deg max steering tilt in dive
local MAX_DIVE_SPEED   = 18.0  -- m/s vernier threshold so gravity sets safe ~40 m/s roof-detonating impact!
local MAX_CLIMB_SPEED  = 46.0  -- m/s vertical ascent rate cap
local MAX_CRUISE_CAP   = 95.0  -- m/s high-speed horizontal ICBM transit cap
local PUSH_DONE_DEG    = 22.0  -- deg from straight-down to complete pushover into DIVE
local MAX_LOG_TICKS    = 3500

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
    return { x = c.x*s, y = c.y*s, z = c.z*s }, math.deg(angle), angle
  elseif d < 0 then
    local ax = normalize(fallbackAxis or { x = 1, y = 0, z = 0 })
    return { x = ax.x*math.pi, y = ax.y*math.pi, z = ax.z*math.pi }, 180.0, math.pi
  else
    return { x = 0, y = 0, z = 0 }, 0.0, 0.0
  end
end

-- ---------- Check Ship API Early (so interactive prompt shows exact Launch Y) ----------
if not ship or not thrusters then
  error("Missing 'ship' or 'thrusters' API (Create: Propulsion).")
end
if not ship.isOnShip() then
  error("Missile is not assembled as a ship!")
end

pcall(thrusters.release)

local st0      = ship.getState()
local rawMass0 = tonumber(st0.mass) or 11.5
local grav0    = st0.gravity or { x = 0, y = -11.0, z = 0 }
local p0       = st0.position or { x = 0, y = 0, z = 0 }
local launchX  = p0.x
local launchY  = p0.y
local launchZ  = p0.z

local defaultApogeeY = math.max(145.0, math.floor(launchY + DEFAULT_CLIMB_H + 0.5))
local defaultGroundY = math.floor(launchY + 0.5)

-- ---------- Target Coordinates (CLI or Interactive) ----------
local args        = { ... }
local targetX     = tonumber(args[1])
local targetZ     = tonumber(args[2])
local userApogeeY = tonumber(args[3])
local userTargetY = tonumber(args[4])

if not targetX or not targetZ then
  term.clear()
  term.setCursorPos(1, 1)
  print("=== ICBM MISSILE v" .. VERSION .. " ===")
  print(string.format("Launch: %.1f, %.1f, %.1f", launchX, launchY, launchZ))
  write("Target X: ")
  targetX = tonumber(read())
  write("Target Z: ")
  targetZ = tonumber(read())
  write("Apogee Y [" .. tostring(defaultApogeeY) .. "]: ")
  local ayStr = read()
  if tonumber(ayStr) then userApogeeY = tonumber(ayStr) end
  write("Target Y [" .. tostring(defaultGroundY) .. "]: ")
  local tyStr = read()
  if tonumber(tyStr) then userTargetY = tonumber(tyStr) end
  if not targetX or not targetZ then
    error("Invalid coordinates! Usage: missile <X> <Z> [apogeeY] [targetY]")
  end
end

local groundY = userTargetY or launchY
local reqApo  = userApogeeY or defaultApogeeY
local apogeeY = math.max(reqApo, math.max(launchY, groundY) + 75.0)

-- ---------- Logger ----------
local LOG_PATH = "missile.log"
local logFile = fs.open(LOG_PATH, "w")
local function logLine(s) if logFile then logFile.writeLine(s) end end
local function flushLog() if logFile then logFile.flush() end end
local function fmtVec(v)
  if not v then return "nil" end
  return string.format("(%.2f,%.2f,%.2f)", v.x or 0, v.y or 0, v.z or 0)
end

-- Query Sable universal drag (default 0.09 s^-1 verified in Sable DimensionPhysics)
local kDrag = 0.09
if aero and aero.getUniversalDrag then
  local okD, dVal = pcall(aero.getUniversalDrag)
  if okD and tonumber(dVal) and tonumber(dVal) >= 0 then
    kDrag = tonumber(dVal)
  end
end

local stageY           = groundY + math.min(TERMINAL_STAGE_H, apogeeY - groundY)
local descentStartDist = SHELF_DIST + math.max(320.0, (apogeeY - stageY) * 1.9)

logLine("================================================================")
logLine("ICBM MISSILE v" .. VERSION .. " | PC ID: " .. tostring(os.getComputerID()))
logLine(string.format("LAUNCH: (%.1f, %.1f, %.1f) -> TARGET: X=%.1f Z=%.1f groundY=%.1f | APOGEE=%.1f stageY=%.1f | kDrag=%.4f",
  launchX, launchY, launchZ, targetX, targetZ, groundY, apogeeY, stageY, kDrag))
logLine("================================================================")

-- Auto-scale attitude PID from inertia tensor
local iTiltRef = 126.4
local KP_TILT, KD_TILT, MAX_TORQUE = 530.0, 340.0, 570.0
if ship.getInertiaTensor then
  local okI, inertia = pcall(ship.getInertiaTensor)
  if okI and type(inertia) == "table" then
    logLine("inertia=" .. textutils.serialize(inertia):gsub("\n", " "))
    local ixx = (type(inertia[1]) == "table" and tonumber(inertia[1][1])) or 126.4
    local izz = (type(inertia[3]) == "table" and tonumber(inertia[3][3])) or 126.4
    iTiltRef   = math.max(10.0, math.max(ixx, izz))
    KP_TILT    = clamp(4.2 * iTiltRef, 50.0, 1500.0)
    KD_TILT    = clamp(2.7 * iTiltRef, 50.0, 1400.0)
    MAX_TORQUE = clamp(4.5 * iTiltRef, 150.0, 1600.0)
    logLine(string.format("AUTO-PID (Ixx=%.1f Izz=%.1f): KP=%.0f KD=%.0f MAX_T=%.0f",
      ixx, izz, KP_TILT, KD_TILT, MAX_TORQUE))
  end
end

-- Build / refresh nozzles table for 1 Main + 1 Top RCS (updates CoM lever arms as fuel burns)
local nozzles = {}
local mainCap = 0.0
local maxSingle = 0.0
local rcsMaxSingle = 120.0
local rcsArmAvg = 1.54
local W_FY = 1.0
local W_TQ = 35.0

local function rebuildNozzles(logDetails)
  local rawList = thrusters.list()
  if #rawList == 0 then return false end
  nozzles = {}
  mainCap = 0.0
  maxSingle = 0.0
  local rcsMaxFound = 0.0
  local armSum, armCnt = 0.0, 0

  for _, t in ipairs(rawList) do
    local mt = tonumber(t.maxThrust) or 0
    if mt > maxSingle then maxSingle = mt end
    local pos = t.position  or { x = 0, y = 0, z = 0 }
    local d   = t.direction or { x = 0, y = 0, z = 0 }
    local qtr = t.torque    or cross(pos, d)
    local isRcs = (tostring(t.type):find("rcs") ~= nil) or (t.nozzle ~= nil)

    if not isRcs and (d.y or 0) > 0.5 then
      mainCap = mainCap + mt
    elseif isRcs then
      if mt > rcsMaxFound then rcsMaxFound = mt end
      local arm = math.max(math.abs(qtr.x or 0), math.abs(qtr.z or 0))
      if arm > 0.05 then
        armSum = armSum + arm
        armCnt = armCnt + 1
      end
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
      reg = reg, invD = 1.0 / denom, u = 0.0,
    }
  end

  if rcsMaxFound > 0 then rcsMaxSingle = rcsMaxFound end
  if armCnt > 0 then rcsArmAvg = armSum / armCnt end
  return true
end

if not rebuildNozzles(true) then
  logLine("FATAL: thrusters.list() is empty!")
  flushLog(); if logFile then logFile.close() end
  error("No thrusters found on missile!")
end

local massScale  = (rawMass0 > 500 and maxSingle > 0 and maxSingle < 5000) and 0.001 or 1.0
local mass0      = rawMass0 * massScale
local gMag0      = math.max(1.0, math.abs(grav0.y or 11.0))
local totalDist0 = math.sqrt((targetX - launchX)^2 + (targetZ - launchZ)^2)
local vCruiseMax = clamp(totalDist0 * 0.25, 24.0, MAX_CRUISE_CAP)

logLine(string.format("SUMMARY: mass=%.2f weight=%.1f mainCap=%.1f TWR=%.2f rcsMax=%.1f rcsArm=%.2f vCruiseMax=%.1f nozzles=%d",
  mass0, mass0 * gMag0, mainCap,
  (mass0 * gMag0 > 0) and (mainCap / (mass0 * gMag0)) or 0,
  rcsMaxSingle, rcsArmAvg, vCruiseMax, #nozzles))
logLine("tick dt phase  | posX posY posZ | hDist predR | vx vy vz | attErr dwnDeg | fyLoc tLoc(x,z) | main rcs")
flushLog()

-- Exact Gauss-Seidel (omega = 1.0, u = 0 reset) solver: zero overshoot -> opposing RCS nozzles NEVER fire together!
local function solveMissile(fyLoc, txLoc, tzLoc, allowMain)
  local r2, r4, r6 = -fyLoc, -txLoc, -tzLoc
  for i = 1, #nozzles do
    nozzles[i].u = 0.0
  end
  local omega = 1.0
  for _ = 1, 30 do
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

-- Minimal vernier base thrust in dive: once descending >= 26 m/s, drops to 2.5% (10 pN)
-- so gravity (~38-44 m/s = ~1.0 block/substep) sets a clean roof-detonating impact speed!
local function diveBaseMain(downSpd)
  local speedScale = clamp((MAX_DIVE_SPEED + 8.0 - downSpd) / 20.0, 0.025, 0.35)
  return mainCap * speedScale
end

-- Forward physics predictor for PUSH & DIVE impact point (px, pz, tRem):
-- Integrates universal drag (kDrag), vernier dive throttle, attitude lag,
-- AND the exact top-RCS translation impulse during pitchover spin-up & spin-down!
local function predictPoweredDive(pos, vx, vy, vz, upW, wW, mass, gMag, mode, hasDir, dirX, dirZ)
  local px, py, pz = pos.x, pos.y, pos.z
  local pvx, pvy, pvz = vx, vy, vz
  local step = 0.1
  local curUx, curUy, curUz = upW.x, upW.y, upW.z
  local downAng = math.acos(clamp(-curUy, -1.0, 1.0))

  local wEst = (mode ~= "DIVE") and 0.75 or 0.0
  if hasDir then
    wEst = wW.x * dirZ - wW.z * dirX
  end

  local maxRcsT = math.max(30.0, rcsMaxSingle * rcsArmAvg)
  local armSafe = math.max(0.25, rcsArmAvg)
  local kRate   = KD_TILT * 1.35
  local mSafe   = math.max(1.0, mass)

  for k = 1, 180 do
    local desRate = clamp(downAng * 1.65, 0.0, 1.18)
    local tauEst  = clamp((desRate - wEst) * kRate, -maxRcsT, maxRcsT)
    wEst = wEst + (tauEst / iTiltRef) * step
    downAng = math.max(0.0, downAng - wEst * step)

    local uyEst = -math.cos(downAng)
    local sinD  = math.sin(downAng)

    local fRcsFwd = hasDir and ((tauEst / armSafe) * uyEst) or 0.0
    local fRcsY   = hasDir and (-(tauEst / armSafe) * sinD) or 0.0

    local aDown, axTh, azTh
    if mode == "DIVE" then
      local cmd  = diveBaseMain(math.max(0.0, -pvy))
      local lagW = math.exp(-(k * step) / 0.30)
      local aMag = cmd / mSafe
      aDown = gMag + aMag * math.max(0.65, -uyEst) - (fRcsY / mSafe)
      axTh  = aMag * curUx * lagW + (hasDir and (fRcsFwd * dirX / mSafe) or 0.0)
      azTh  = aMag * curUz * lagW + (hasDir and (fRcsFwd * dirZ / mSafe) or 0.0)
    else
      if uyEst < -0.25 then
        local cmd      = diveBaseMain(math.max(0.0, -pvy))
        local downFrac = clamp((-uyEst - 0.25) / 0.55, 0.0, 1.0)
        local aMag     = (cmd / mSafe) * (downFrac ^ 1.5) * 0.94
        aDown = gMag + aMag * (-uyEst) - (fRcsY / mSafe)
        if hasDir then
          local aFwdPush = aMag * sinD * 0.55 + (fRcsFwd / mSafe)
          axTh = aFwdPush * dirX
          azTh = aFwdPush * dirZ
        else
          axTh, azTh = 0.0, 0.0
        end
      else
        aDown = gMag - (fRcsY / mSafe)
        if hasDir then
          axTh = (fRcsFwd / mSafe) * dirX
          azTh = (fRcsFwd / mSafe) * dirZ
        else
          axTh, azTh = 0.0, 0.0
        end
      end
    end

    local pvxPrev, pvyPrev, pvzPrev = pvx, pvy, pvz
    pvx = pvx + (axTh - kDrag * pvx) * step
    pvy = pvy + (-aDown - kDrag * pvy) * step
    pvz = pvz + (azTh - kDrag * pvz) * step

    local npx = px + 0.5 * (pvxPrev + pvx) * step
    local npy = py + 0.5 * (pvyPrev + pvy) * step
    local npz = pz + 0.5 * (pvzPrev + pvz) * step

    if npy <= groundY and py > groundY then
      local frac = clamp((py - groundY) / math.max(1e-6, py - npy), 0.0, 1.0)
      return px + (npx - px) * frac, pz + (npz - pz) * frac, (k - 1 + frac) * step
    end
    px, py, pz = npx, npy, npz
  end

  return px, pz, 18.0
end

-- ---------- Flight State ----------
local running = true
local phase = "BOOST" -- "BOOST" -> "CRUISE" -> "PUSH" -> "DIVE"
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
    local mass = math.max(1.0, (tonumber(st.mass) or rawMass0) * massScale)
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
    local wWorld = { x = wx, y = wy, z = wz }

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    local downDeg = math.deg(math.acos(clamp(-upWorld.y, -1.0, 1.0)))

    local errX = targetX - pos.x
    local errZ = targetZ - pos.z
    local hDist  = math.sqrt(errX*errX + errZ*errZ)
    local hAbove = math.max(0.0, pos.y - groundY)
    local hClimb = math.max(0.0, pos.y - launchY)

    local hasDir = (hDist > 0.1)
    local dirX = hasDir and (errX / hDist) or 0.0
    local dirZ = hasDir and (errZ / hDist) or 0.0
    local vFwd = vx * dirX + vz * dirZ
    local vPerpX = vx - vFwd * dirX
    local vPerpZ = vz - vFwd * dirZ

    -- Predict landing point if pushover begins right now
    local predPushX, predPushZ = predictPoweredDive(
      pos, vx, vy, vz, upWorld, wWorld, mass, gMag, "PUSH", hasDir, dirX, dirZ
    )
    local reachPush = (predPushX - pos.x) * dirX + (predPushZ - pos.z) * dirZ
    local predLogReach = reachPush

    -- ---------- Phase Transitions ----------
    if phase == "BOOST" then
      if hClimb >= 50.0 and (reachPush >= hDist or hDist <= 24.0) then
        phase = "PUSH"
        rebuildNozzles(false)
        logLine(string.format("%04d PHASE -> PUSH (from BOOST pos=%s hDist=%.1f reach=%.1f vFwd=%.1f)",
          tick, fmtVec(pos), hDist, reachPush, vFwd))
        flushLog()
      elseif pos.y >= apogeeY - 10.0 or (hClimb >= 62.0 and hDist <= descentStartDist) then
        phase = "CRUISE"
        logLine(string.format("%04d PHASE -> CRUISE (pos=%s hDist=%.1f vFwd=%.1f)",
          tick, fmtVec(pos), hDist, vFwd))
        flushLog()
      end
    elseif phase == "CRUISE" then
      if reachPush >= hDist or hDist <= 24.0 then
        phase = "PUSH"
        rebuildNozzles(false)
        logLine(string.format("%04d PHASE -> PUSH (pos=%s hDist=%.1f reach=%.1f vFwd=%.1f)",
          tick, fmtVec(pos), hDist, reachPush, vFwd))
        flushLog()
      end
    elseif phase == "PUSH" then
      if downDeg <= PUSH_DONE_DEG or (vy < -24.0 and downDeg <= 32.0) then
        phase = "DIVE"
        logLine(string.format("%04d PHASE -> DIVE! downDeg=%.1f (pos=%s hDist=%.1f vy=%.1f)",
          tick, downDeg, fmtVec(pos), hDist, vy))
        flushLog()
      end
    end

    -- Impact cutoff check during descent (triggers cleanly even at low ~35 m/s roof impact speed!)
    if phase == "DIVE" or phase == "PUSH" then
      if (-vy) > peakDownSpd then peakDownSpd = -vy end
      if peakDownSpd > 15.0 and vy > -5.0 then
        abortReason = string.format("IMPACT! Miss=%.2fm PeakVy=-%.1fm/s", hDist, peakDownSpd)
        logLine(string.format("%04d %s pos=%s downDeg=%.1f", tick, abortReason, fmtVec(pos), downDeg))
        flushLog()
        running = false
        break
      end
    end

    -- ---------- Guidance Law per Phase ----------
    local desiredUp = { x = 0, y = 1, z = 0 }
    local fyLoc = 0.0
    local flipAxis = { x = 1, y = 0, z = 0 }
    if hasDir then
      flipAxis = normalize({ x = dirZ, y = 0, z = -dirX })
    end

    if phase == "BOOST" or phase == "CRUISE" then
      -- Smooth ICBM altitude profile: hold apogeeY in midcourse, then glide along smooth Hermite S-curve
      -- down to stageY (~80m above groundY) by SHELF_DIST so final dive hits at ~38-44 m/s!
      local refY
      if hDist >= descentStartDist then
        refY = apogeeY
      else
        local sFrac = clamp((hDist - SHELF_DIST) / math.max(60.0, descentStartDist - SHELF_DIST), 0.0, 1.0)
        local smoothS = sFrac * sFrac * (3.0 - 2.0 * sFrac)
        refY = stageY + (apogeeY - stageY) * smoothS
      end
      if phase == "BOOST" and totalDist0 < 260.0 then
        refY = math.min(refY, stageY + math.max(8.0, totalDist0 * 0.15))
      end

      -- Zero-overshoot square-root vertical velocity profile with drag feedforward
      local errY = refY - pos.y
      local desVy
      if errY >= 0.0 then
        desVy = math.min(MAX_CLIMB_SPEED, math.sqrt(2.0 * 5.8 * errY), errY * 0.85)
      else
        desVy = math.max(-34.0, -math.sqrt(2.0 * 5.5 * (-errY)), errY * 0.85)
      end
      local ay = clamp((desVy - vy) * 2.0 + kDrag * vy, -gMag * 0.75, (mainCap / mass) - gMag)

      local ax, az = 0.0, 0.0
      if hClimb > CLEAR_HEIGHT then
        local turnSpan = math.min(165.0, math.max(45.0, (apogeeY - launchY) * 0.75))
        local tiltRamp = clamp((hClimb - CLEAR_HEIGHT) / turnSpan, 0.0, 1.0)
        local maxTiltDeg = (phase == "BOOST") and (MAX_BOOST_TILT * tiltRamp) or MAX_CRUISE_TILT

        -- Exact analytic Sable drag coast curve dv/dx = -kDrag:
        -- Cruises at 95 m/s, then coasts smoothly via air drag to ~10 m/s at hDist=90m with ZERO backward tilt!
        local dragCoastSpd = 10.0 + (kDrag * 0.88) * math.max(0.0, hDist - 90.0)
        local desFwd = math.min(vCruiseMax, dragCoastSpd, math.max(9.0, hDist * 0.35)) * tiltRamp

        local aFwd = math.max(0.0, (desFwd - vFwd) * 1.8 + kDrag * vFwd)
        ax = dirX * aFwd - vPerpX * 2.2
        az = dirZ * aFwd - vPerpZ * 2.2

        local reqY = math.max(2.5, gMag + ay)
        local maxHorizA = reqY * math.tan(math.rad(maxTiltDeg))
        local aMag = math.sqrt(ax*ax + az*az)
        if aMag > maxHorizA and aMag > 1e-6 then
          local s = maxHorizA / aMag
          ax, az = ax * s, az * s
        end
      end

      local thrustVec = { x = ax, y = math.max(2.5, gMag + ay), z = az }
      desiredUp = normalize(thrustVec)
      local fMag = mass * math.sqrt(thrustVec.x^2 + thrustVec.y^2 + thrustVec.z^2)
      local align = math.max(0.0, dot(upWorld, desiredUp))
      fyLoc = clamp(fMag * align, 0.0, mainCap)

    elseif phase == "PUSH" then
      local predMode = (upWorld.y < -0.45) and "DIVE" or "PUSH"
      local px, pz, tRem = predictPoweredDive(
        pos, vx, vy, vz, upWorld, wWorld, mass, gMag, predMode, hasDir, dirX, dirZ
      )
      predLogReach = (px - pos.x) * dirX + (pz - pos.z) * dirZ
      local missX = targetX - px
      local missZ = targetZ - pz

      local downSpdNow  = math.max(0.0, -vy)
      local cmdMain     = diveBaseMain(downSpdNow)
      local diveThrustA = math.max(2.0, (cmdMain / mass) * math.max(0.50, -upWorld.y))

      local kZem  = (tRem > 1.1) and 0.22 or (0.22 + 0.16 * (1.1 - tRem))
      local denom = math.max(0.32, kZem * tRem * tRem)
      local ax = clamp(missX / denom, -12.0, 12.0)
      local az = clamp(missZ / denom, -12.0, 12.0)
      local aLat = math.sqrt(ax*ax + az*az)
      if aLat > diveThrustA * 0.60 then
        cmdMain     = clamp((mass * aLat) / math.sin(math.rad(34.0)), cmdMain, mainCap * 0.42)
        diveThrustA = math.max(2.0, (cmdMain / mass) * math.max(0.50, -upWorld.y))
      end

      local targetDiveUp = normalize({ x = ax, y = -diveThrustA, z = az })

      local fwdBlend = clamp((upWorld.y + 0.72) / 0.85, 0.0, 1.0)
      if fwdBlend > 0.0 and hDist > 10.0 then
        desiredUp = normalize({
          x = dirX * fwdBlend + targetDiveUp.x * (1.0 - fwdBlend),
          y = -0.45 * fwdBlend + targetDiveUp.y * (1.0 - fwdBlend),
          z = dirZ * fwdBlend + targetDiveUp.z * (1.0 - fwdBlend),
        })
      else
        desiredUp = targetDiveUp
      end

      if upWorld.y >= -0.25 then
        fyLoc = 0.0
      else
        local downFrac = clamp((-upWorld.y - 0.25) / 0.55, 0.0, 1.0)
        local align    = math.max(0.0, dot(upWorld, desiredUp))
        fyLoc = clamp(cmdMain * (downFrac ^ 1.5) * align, 0.0, mainCap)
      end

    elseif phase == "DIVE" then
      local downSpdNow = math.max(0.0, -vy)
      local cmdMain    = diveBaseMain(downSpdNow)

      local px, pz, tRem = predictPoweredDive(
        pos, vx, vy, vz, upWorld, wWorld, mass, gMag, "DIVE", hasDir, dirX, dirZ
      )
      predLogReach = (px - pos.x) * dirX + (pz - pos.z) * dirZ
      local missX = targetX - px
      local missZ = targetZ - pz

      local ax, az = 0.0, 0.0
      local taper   = clamp((hAbove - 4.0) / 18.0, 0.0, 1.0)
      local maxTilt = MAX_DIVE_TILT * taper
      if hAbove > 5.0 and tRem > 0.08 and maxTilt > 0.5 then
        local denom = math.max(0.18, 0.20 * tRem * tRem)
        ax = missX / denom
        az = missZ / denom
        local aMag   = math.sqrt(ax*ax + az*az)
        local sinMax = math.sin(math.rad(math.max(6.0, maxTilt)))
        local reqMain = (mass * aMag) / sinMax
        cmdMain = clamp(math.max(cmdMain, reqMain), cmdMain, mainCap * 0.42)
      end

      local diveThrustA = math.max(1.5, (cmdMain / mass) * math.max(0.70, -upWorld.y))
      local maxLatA     = diveThrustA * math.tan(math.rad(maxTilt))
      local aMag        = math.sqrt(ax*ax + az*az)
      if aMag > maxLatA and aMag > 1e-6 then
        local s = maxLatA / aMag
        ax, az = ax * s, az * s
      end

      -- Cut main thrust completely in final 6m once aligned so warhead strikes unaccelerated at ~40 m/s!
      if hAbove <= 6.0 then
        cmdMain = 0.0
      end

      desiredUp = normalize({ x = ax, y = -diveThrustA, z = az })
      local align = math.max(0.0, dot(upWorld, desiredUp))
      fyLoc = clamp(cmdMain * align, 0.0, mainCap)
    end

    -- ---------- Attitude Torque (Pitch & Roll only, ignore spin around axial Y) ----------
    local attErrW, attErrDeg, attRad = computeAttError(upWorld, desiredUp, flipAxis)
    local wAxial = dot(wWorld, upWorld)
    local wPerp = {
      x = wx - upWorld.x * wAxial,
      y = wy - upWorld.y * wAxial,
      z = wz - upWorld.z * wAxial,
    }

    local torqueW
    if phase == "PUSH" then
      local desRate = clamp(attRad * 1.65, 0.0, 1.18)
      local desWx, desWy, desWz = 0.0, 0.0, 0.0
      if attRad > 1e-4 then
        local s = desRate / attRad
        desWx, desWy, desWz = attErrW.x * s, attErrW.y * s, attErrW.z * s
      end
      local kRate = KD_TILT * 1.35
      local tRateX = clamp((desWx - wPerp.x) * kRate, -MAX_TORQUE, MAX_TORQUE)
      local tRateY = clamp((desWy - wPerp.y) * kRate, -MAX_TORQUE, MAX_TORQUE)
      local tRateZ = clamp((desWz - wPerp.z) * kRate, -MAX_TORQUE, MAX_TORQUE)

      local tPdX = clamp(attErrW.x * KP_TILT - wPerp.x * KD_TILT, -MAX_TORQUE, MAX_TORQUE)
      local tPdY = clamp(attErrW.y * KP_TILT - wPerp.y * KD_TILT, -MAX_TORQUE, MAX_TORQUE)
      local tPdZ = clamp(attErrW.z * KP_TILT - wPerp.z * KD_TILT, -MAX_TORQUE, MAX_TORQUE)

      local rw = clamp((attErrDeg - 22.0) / 22.0, 0.0, 1.0)
      torqueW = {
        x = tRateX * rw + tPdX * (1.0 - rw),
        y = tRateY * rw + tPdY * (1.0 - rw),
        z = tRateZ * rw + tPdZ * (1.0 - rw),
      }
    else
      torqueW = {
        x = clamp(attErrW.x * KP_TILT - wPerp.x * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
        y = clamp(attErrW.y * KP_TILT - wPerp.y * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
        z = clamp(attErrW.z * KP_TILT - wPerp.z * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      }
    end
    local tLoc = quatRotateInv(q, torqueW)

    local allowMain = (fyLoc > 0.5)
    local thrustsMap, mSum, rSum = solveMissile(fyLoc, tLoc.x, tLoc.z, allowMain)
    pcall(thrusters.setAll, thrustsMap)

    if tick <= MAX_LOG_TICKS then
      logLine(string.format(
        "%04d %.2f %-6s | %.1f %.1f %.1f | %.1f %.1f | %+.1f %+.1f %+.1f | %.1f %.1f | %.0f (%+.1f,%+.1f) | %.0f %.0f",
        tick, dt, phase, pos.x, pos.y, pos.z, hDist, predLogReach,
        vx, vy, vz, attErrDeg, downDeg, fyLoc, tLoc.x, tLoc.z, mSum, rSum
      ))
      if tick % 15 == 0 then flushLog() end
    end

    if tick % 5 == 0 then
      local hSpdNow = math.sqrt(vx*vx + vz*vz)
      term.clear()
      term.setCursorPos(1, 1)
      print("=== ICBM v" .. VERSION .. " [" .. phase .. "] ===")
      print(string.format("Pos : %.1f, %.1f, %.1f", pos.x, pos.y, pos.z))
      print(string.format("Goal: %.1f, %.1f (%.1fm)", targetX, targetZ, hDist))
      print(string.format("HSpd: %.1f | Vy: %+.1f m/s", hSpdNow, vy))
      print(string.format("Nose: %.1f deg | M:%.0f R:%.0f", downDeg, mSum, rSum))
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
