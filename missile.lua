-- ============================================================================
-- missile.lua v2.3 | Create: Propulsion + Sable
-- BOOST -> level CRUISE -> DROP (paired RCS) -> PUSH -> DIVE
-- Vertical main engines and lateral, axis-aligned RCS nozzles.
--
-- Usage:
--   missile <targetX> <targetZ> [apogeeY] [targetY]
--   (or run `missile` with no args to type coordinates interactively)
--   Press [X] at any time to abort & cut engines.
-- ============================================================================

local VERSION          = "2.3"
local DEFAULT_CLIMB_H  = 200.0 -- default apogee height above launchY (min Y=145)
local TERMINAL_STAGE_H = 80.0  -- m above groundY: staging shelf so dive hits at ~38-45 m/s (~1.0 blk/substep)
local SHELF_DIST       = 115.0 -- legacy single-RCS glide
local FLIP_HEIGHT      = 108.0 -- height above target for the unpowered turn
local DROP_RANGE       = 55.0  -- maximum horizontal range for the steep descent
local NOSE_OFFSET      = 6.0   -- estimated CoM to nose, in blocks (heavy build)
local IDLE_THROTTLE    = 0.015 -- last nonzero setting before the 10-tick fade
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

logLine("================================================================")
logLine("ICBM MISSILE v" .. VERSION .. " | PC ID: " .. tostring(os.getComputerID()))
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
    KP_TILT, KD_TILT = 4.2 * iTiltRef, 2.7 * iTiltRef
    MAX_TORQUE = 4.5 * iTiltRef
    logLine(string.format("AUTO-PID (Ixx=%.1f Izz=%.1f): KP=%.0f KD=%.0f MAX_T=%.0f",
      ixx, izz, KP_TILT, KD_TILT, MAX_TORQUE))
  end
end

-- Each signed RCS bank fires at a common fraction. Equal opposing
-- forces at opposite ends then produce torque without translation.
local nozzles, mains, banks, paired
local mainCap, maxSingle = 0, 0
local function bankIndex(axis, torque)
  return axis + (torque < 0 and 1 or 0)
end

local function rebuildNozzles(logDetails)
  local rawList = thrusters.list()
  if #rawList == 0 then return false end
  nozzles, mains, banks = {}, {}, {}
  mainCap, maxSingle = 0, 0
  for i = 1, 4 do banks[i] = {cap=0, force=0} end

  for _, t in ipairs(rawList) do
    local mt = tonumber(t.maxThrust) or 0
    if mt > maxSingle then maxSingle = mt end
    local pos = t.position  or { x = 0, y = 0, z = 0 }
    local d   = t.direction or { x = 0, y = 0, z = 0 }
    local qtr = t.torque    or cross(pos, d)
    local isRcs = (tostring(t.type):find("rcs") ~= nil) or (t.nozzle ~= nil)

    local n = {id=t.id, maxT=mt, x=qtr.x or 0, z=qtr.z or 0, u=0}
    nozzles[#nozzles+1] = n
    if not isRcs and (d.y or 0) > 0.99 then
      mainCap = mainCap + mt
      mains[#mains+1] = n
    elseif isRcs then
      local pitch = math.abs(n.x) > math.abs(n.z)
      local torque = pitch and n.x or n.z
      if math.abs(torque) > 1e-6 then
        local b = banks[bankIndex(pitch and 1 or 3, torque)]
        b.cap = b.cap + mt * math.abs(torque)
        b.force = b.force + mt * (pitch and d.z or -d.x)
        n.bank = b
      end
    end

    if logDetails then
      logLine(string.format("  NOZZLE id=%s type=%s rcs=%s maxT=%.1f pos=%s dir=%s trq=%s",
        tostring(t.id), tostring(t.type), tostring(isRcs), mt, fmtVec(pos), fmtVec(d), fmtVec(qtr)))
    end

  end
  paired = true
  for _,b in ipairs(banks) do
    if b.cap == 0 or math.abs(b.force) > 1e-5 then paired = false end
  end
  if logDetails then
    for i,b in ipairs(banks) do
      logLine(string.format("RCS %s maxTorque=%.1f netForce=%.2f",
        ({"X+","X-","Z+","Z-"})[i], b.cap, b.force))
    end
  end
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
local function limits(mass, gravity)
  local twr = mainCap / (mass * gravity)
  -- Reserve up to 15% of weight for altitude corrections.
  local reserve = math.min(1.15, 1 + 0.5*math.max(0, twr-1))
  local tilt = math.deg(math.acos(clamp(reserve / twr, 0, 1)))
  local speed = math.min(MAX_CRUISE_CAP, 100 * math.max(0, twr - 1))
  return math.min(tilt, MAX_BOOST_TILT), math.min(tilt, MAX_CRUISE_TILT),
    math.min(speed, math.max(24, totalDist0 * 0.25))
end

if mainCap <= mass0 * gMag0 or mass0 <= 0 then
  logLine("FATAL: insufficient vertical thrust or invalid mass")
  if logFile then logFile.close() end
  error("Check ship mass and main engines")
end
-- A balanced couple can turn during free fall without a lateral impulse.
local shelfHeight = paired and FLIP_HEIGHT or TERMINAL_STAGE_H
local stageY = math.min(apogeeY, groundY + shelfHeight)
local glideRange = SHELF_DIST + math.max(320.0, (apogeeY-stageY)*1.9)
-- Keep the entire approach at apogeeY. A short, steep descent under
-- power limits speed before the flip, even from a high cruise altitude.
local dropHeight = apogeeY - stageY
local brakeA = clamp(0.75*(mainCap/mass0 - gMag0), 0.5, 0.7*gMag0)
local dropTime = math.max(math.sqrt(6*dropHeight/brakeA), 1.5*dropHeight/30)
-- Short or low flights get a proportionally tighter turn.
local dropRange = math.min(DROP_RANGE, totalDist0*0.25, (apogeeY-groundY)*0.22)

local function travelFactor(seconds)
  if kDrag < 1e-6 then return seconds end
  return (1-math.exp(-kDrag*seconds))/kDrag
end

-- Sable updates velocity before position, twice per Minecraft tick.
local function fallTime(height, down, gravity)
  local elapsed = 0
  while height > 0 and elapsed < 18 do
    down = down + (gravity-kDrag*down)/40
    height, elapsed = height-down/40, elapsed+0.025
  end
  return elapsed
end

local flipSpeed = math.min(5, dropHeight/math.max(0.1, dropTime))
local coastTime = fallTime(stageY-groundY-NOSE_OFFSET, flipSpeed, gMag0) + 0.05
local entrySpeed = dropRange/travelFactor(dropTime+coastTime)

-- Cubic joining level cruise to the flip with a small downward velocity.
local function dropReference(elapsed)
  local u = clamp(elapsed/dropTime, 0, 1)
  local y = apogeeY - dropHeight*u*u*(3-2*u) + flipSpeed*dropTime*u*u*(1-u)
  local v = -6*dropHeight*u*(1-u)/dropTime + flipSpeed*u*(2-3*u)
  local a = -6*dropHeight*(1-2*u)/(dropTime*dropTime) + flipSpeed*(2-6*u)/dropTime
  return y, v, a, travelFactor(dropTime*(1-u) + coastTime)
end

logLine("Balanced RCS coast=" .. tostring(paired))
if paired then
  logLine(string.format("PROFILE levelY=%.1f dropRange=%.1f dropTime=%.2f entrySpeed=%.2f coastTime=%.2f",
    apogeeY, dropRange, dropTime, entrySpeed, coastTime))
end
logLine(string.format("LAUNCH: (%.1f, %.1f, %.1f) -> TARGET: X=%.1f Z=%.1f groundY=%.1f | APOGEE=%.1f stageY=%.1f | kDrag=%.4f",
  launchX, launchY, launchZ, targetX, targetZ, groundY, apogeeY, stageY, kDrag))
logLine("================================================================")

local boost0, cruise0, speed0 = limits(mass0, gMag0)
logLine(string.format("SUMMARY: mass=%.2f weight=%.1f mainCap=%.1f TWR=%.2f tilt=%.1f/%.1f vCruiseMax=%.1f mains=%d nozzles=%d",
  mass0, mass0*gMag0, mainCap, mainCap/(mass0*gMag0), boost0, cruise0, speed0, #mains, #nozzles))
logLine("tick dt phase  | posX posY posZ | hDist predR | vx vy vz | attErr dwnDeg | fyLoc tLoc(x,z) | main rcs")
flushLog()

-- Fix total thrust first. Gauss-Seidel on pairwise thrust transfers
-- preserves it exactly, even when every main engine is saturated.
local function solveMissile(fyLoc, txLoc, tzLoc, allowMain)
  for _,n in ipairs(nozzles) do n.u = 0.0 end
  local omega = 1.0
  local rx, rz = txLoc, tzLoc
  if allowMain then
    local fraction = clamp(fyLoc/mainCap, 0, 1)
    for _,n in ipairs(mains) do
      n.u = fraction*n.maxT
      rx, rz = rx-n.x*n.u, rz-n.z*n.u
    end
    -- Keep every engine lit at the low throttle preceding cutoff.
    -- The RCS banks take the full turn request on that single tick.
    local sweeps = paired and fraction <= IDLE_THROTTLE + 1e-6 and 0 or 12
    for sweep = 1, sweeps do
      local changed = false
      for i,a in ipairs(mains) do
        for j = i+1, #mains do
          local b = mains[j]
          local x, z = a.x-b.x, a.z-b.z
          local denom = x*x + z*z
          if denom > 1e-8 then
            local du = clamp(omega*(x*rx+z*rz)/denom,
              math.max(-a.u,b.u-b.maxT), math.min(a.maxT-a.u,b.u))
            if math.abs(du) > 1e-6 then
              a.u, b.u = a.u+du, b.u-du
              rx, rz = rx-x*du, rz-z*du
              changed = true
            end
          end
        end
      end
      if not changed then break end
    end
  end
  for i,b in ipairs(banks) do
    local request = i <= 2 and rx or rz
    b.u = b.cap > 0 and clamp((i%2 == 1 and request or -request)/b.cap, 0, 1) or 0
  end
  local out, mSum, rSum = {}, 0, 0
  for _,n in ipairs(nozzles) do
    if n.bank then
      n.u = n.maxT*n.bank.u
      rSum = rSum+n.u
    else
      mSum = mSum+n.u
    end
    out[n.id] = n.u
  end
  return out, mSum, rSum
end

-- Maximum torque along a local rotation axis and projected lateral
-- force per unit torque. A single upper RCS retains its side impulse.
local function authority(x,z)
  local bx, bz = banks[bankIndex(1,x)], banks[bankIndex(3,z)]
  local cap, ratio = math.huge, 0
  if math.abs(x) > 1e-6 then
    cap = bx.cap/math.abs(x)
    if bx.cap > 0 then ratio = x*math.abs(x)*bx.force/bx.cap end
  end
  if math.abs(z) > 1e-6 then
    cap = math.min(cap,bz.cap/math.abs(z))
    if bz.cap > 0 then ratio = ratio + z*math.abs(z)*bz.force/bz.cap end
  end
  if cap == math.huge then cap = 0 end
  return cap, ratio
end

-- Minimal vernier base thrust in dive: once descending >= 26 m/s, drops to 2.5%
-- so gravity (~38-44 m/s = ~1.0 block/substep) sets a clean roof-detonating impact speed!
local function diveBaseMain(downSpd)
  local speedScale = clamp((MAX_DIVE_SPEED + 8.0 - downSpd) / 20.0, 0.025, 0.35)
  return mainCap * speedScale
end

-- Forward physics predictor for PUSH & DIVE impact point (px, pz, tRem):
-- Integrates universal drag (kDrag), vernier dive throttle, attitude lag,
-- and signed RCS translation during pitchover spin-up & spin-down!
local function predictPoweredDive(q, pos, vx, vy, vz, upW, wW, mass, gMag, mode, hasDir, dirX, dirZ)
  local px, py, pz = pos.x, pos.y, pos.z
  local pvx, pvy, pvz = vx, vy, vz
  local step = 0.1
  local curUx, curUy, curUz = upW.x, upW.y, upW.z
  local downAng = math.acos(clamp(-curUy, -1.0, 1.0))

  local wEst = (mode ~= "DIVE") and 0.75 or 0.0
  if hasDir then
    wEst = wW.x * dirZ - wW.z * dirX
  end

  local axis = quatRotateInv(q, {x=dirZ, y=0, z=-dirX})
  local posCap, posRatio = authority(axis.x, axis.z)
  local negCap, negRatio = authority(-axis.x, -axis.z)
  local kRate   = KD_TILT * 1.35
  local mSafe   = math.max(1.0, mass)

  for k = 1, 180 do
    local desRate = clamp(downAng * 1.65, 0.0, 1.18)
    local tauEst  = clamp((desRate - wEst) * kRate, -negCap, posCap)
    wEst = wEst + (tauEst / iTiltRef) * step
    downAng = math.max(0.0, downAng - wEst * step)

    local uyEst = -math.cos(downAng)
    local sinD  = math.sin(downAng)

    local lateral = hasDir and tauEst * (tauEst >= 0 and posRatio or negRatio) or 0
    local fRcsFwd, fRcsY = lateral * uyEst, -lateral * sinD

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
local phase = "BOOST"
local abortReason = "OK"

local function flightLoop()
  local tick = 0
  local prevClock = os.clock()
  local prevPos = p0
  local vx, vy, vz = 0, 0, 0
  local peakDownSpd = 0.0
  local dropStart

  while running do
    tick = tick + 1
    local now = os.clock()
    local rawDt = now - prevClock
    if rawDt < 0.04 then
      sleep(0.05)
      now = os.clock()
      rawDt = now - prevClock
    end
    local dt = clamp(rawDt, 0.04, 0.35)
    prevClock = now

    local st = ship.getState()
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

    -- For a balanced pair this is a log-only projection of an immediate cut.
    local reachPush
    if paired then
      reachPush = vFwd * travelFactor(fallTime(hAbove-NOSE_OFFSET, -vy, gMag))
    else
      local px, pz = predictPoweredDive(
        q, pos, vx, vy, vz, upWorld, wWorld, mass, gMag, "PUSH", hasDir, dirX, dirZ
      )
      reachPush = (px-pos.x)*dirX + (pz-pos.z)*dirZ
    end
    local predLogReach = reachPush

    -- ---------- Phase Transitions ----------
    local prevPhase = phase
    if phase == "BOOST" or phase == "CRUISE" then
      if paired then
        if phase == "BOOST" and pos.y >= apogeeY - 2.0 then
          phase = "CRUISE"
        elseif phase == "CRUISE" and hDist <= math.max(0.5, dropRange + math.max(0,vFwd)*dt*0.5) then
          dropStart = now
          phase = dropTime > 0 and "DROP" or "PUSH"
        end
      elseif (phase == "CRUISE" or hClimb >= 50) and (reachPush >= hDist or hDist <= 24) then
        phase = "PUSH"
      elseif pos.y >= apogeeY - 10 or (hClimb >= 62 and hDist <= glideRange) then
        phase = "CRUISE"
      end
    elseif phase == "DROP" and now-dropStart >= dropTime then
      phase = "PUSH"
    elseif phase == "PUSH" and (downDeg <= PUSH_DONE_DEG or (vy < -24 and downDeg <= 32)) then
      phase = "DIVE"
    end
    if phase ~= prevPhase then
      if phase == "PUSH" then
        rebuildNozzles(false)
      end
      logLine(string.format("%04d PHASE -> %s (pos=%s hDist=%.2f vFwd=%.2f vy=%.2f downDeg=%.1f)",
        tick, phase, fmtVec(pos), hDist, vFwd, vy, downDeg))
      flushLog()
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

    if phase == "BOOST" or phase == "CRUISE" or phase == "DROP" then
      local refY = apogeeY
      if not paired then
        local s = clamp((hDist-SHELF_DIST)/(glideRange-SHELF_DIST), 0, 1)
        refY = stageY + dropHeight*s*s*(3-2*s)
        if phase == "BOOST" and totalDist0 < 260 then
          refY = math.min(refY, stageY + math.max(8, totalDist0*0.15))
        end
      end

      local ay, travel
      if phase == "DROP" then
        local vRef, aRef
        refY, vRef, aRef, travel = dropReference(now-dropStart)
        ay = aRef + kDrag*vy + 1.5*(refY-pos.y) + 2*(vRef-vy)
      else
        -- Slow the climb near the commanded altitude.
        local errY = refY - pos.y
        local desVy
        if errY >= 0 then
          desVy = math.min(MAX_CLIMB_SPEED, math.sqrt(2*5.8*errY), errY*0.85)
        else
          desVy = math.max(-34, -math.sqrt(-2*5.5*errY), errY*0.85)
        end
        ay = clamp((desVy-vy)*2 + kDrag*vy, -gMag*0.75, mainCap/mass-gMag)
      end

      local ax, az = 0.0, 0.0
      if hClimb > CLEAR_HEIGHT or phase == "DROP" then
        local boostTilt, cruiseTilt, vCruiseMax = limits(mass, gMag)
        local turnSpan = math.min(165.0, math.max(45.0, (apogeeY - launchY) * 0.75))
        local tiltRamp = clamp((hClimb - CLEAR_HEIGHT) / turnSpan, 0.0, 1.0)
        local maxTiltDeg = (phase == "BOOST") and (boostTilt * tiltRamp) or cruiseTilt

        if phase == "DROP" then
          ax, az = 0.65*(errX/travel-vx), 0.65*(errZ/travel-vz)
        elseif paired then
          -- Match the speed needed at the turn. Along a drag-only coast,
          -- each remaining block adds kDrag to the current speed.
          local coastSpeed = entrySpeed + kDrag*math.max(0,hDist-dropRange)
          local desFwd = math.min(vCruiseMax,coastSpeed)*tiltRamp
          local aFwd = 0.7*(desFwd-vFwd)
          if coastSpeed > vCruiseMax then aFwd = aFwd + kDrag*vFwd end
          ax, az = dirX*aFwd - 0.7*vPerpX, dirZ*aFwd - 0.7*vPerpZ
          if phase == "BOOST" then
            -- Leave room for a gradual turn instead of climbing at full
            -- throttle until the vertical speed limiter suddenly kicks in.
            local lean = math.min(22,maxTiltDeg)
            ay = math.min(ay, (mainCap/mass)*math.cos(math.rad(lean))-gMag)
          end
        else
          local dragCoastSpd = 10 + kDrag*0.88*math.max(0,hDist-90)
          local desFwd = math.min(vCruiseMax,dragCoastSpd, math.max(9,hDist*0.35))*tiltRamp
          local aFwd = math.max(0, (desFwd-vFwd)*1.8+kDrag*vFwd)
          ax, az = dirX*aFwd - 2.2*vPerpX, dirZ*aFwd - 2.2*vPerpZ
        end

        local reqY = math.max(2.5, gMag + ay)
        local maxHorizA = math.min(reqY * math.tan(math.rad(maxTiltDeg)),
          math.sqrt(math.max(0, (mainCap/mass)^2 - reqY^2)))
        local aMag = math.sqrt(ax*ax + az*az)
        if aMag > maxHorizA and aMag > 1e-6 then
          local s = maxHorizA / aMag
          ax, az = ax * s, az * s
        end
      end

      local thrustVec = { x = ax, y = math.max(2.5, gMag + ay), z = az }
      desiredUp = normalize(thrustVec)
      if paired then
        -- Hold vertical thrust as the body tilts into and out of cruise.
        fyLoc = clamp(mass*thrustVec.y/math.max(0.4,upWorld.y),0,mainCap)
      else
        local fMag = mass * math.sqrt(dot(thrustVec, thrustVec))
        fyLoc = clamp(fMag * dot(upWorld, desiredUp), 0.0, mainCap)
      end

    elseif paired then
      desiredUp = {x=0,y=-1,z=0}
      -- Propulsion fades the last nonzero throttle over ten game ticks.
      if prevPhase ~= phase and phase == "PUSH" then fyLoc = mainCap*IDLE_THROTTLE end
    elseif phase == "PUSH" then
      local predMode = (upWorld.y < -0.45) and "DIVE" or "PUSH"
      local px, pz, tRem = predictPoweredDive(
        q, pos, vx, vy, vz, upWorld, wWorld, mass, gMag, predMode, hasDir, dirX, dirZ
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
        q, pos, vx, vy, vz, upWorld, wWorld, mass, gMag, "DIVE", hasDir, dirX, dirZ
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
    if paired and (phase == "PUSH" or phase == "DIVE") then
      -- A nearly vertical rocket has no well-defined shortest turn axis.
      if downDeg > 175 and hasDir then
        attErrW = {x=flipAxis.x*attRad,y=0,z=flipAxis.z*attRad}
      end
      local axis = quatRotateInv(q,normalize(attErrW))
      local brake = authority(-axis.x,-axis.z)/iTiltRef
      local lag = 0.15 + 0.5*dt
      local stopRate = math.sqrt(2*brake*attRad + (brake*lag)^2) - brake*lag
      local rate = math.min(1.5, attRad*3, stopRate)
      local gain = rate/math.max(attRad,1e-6)
      local k = iTiltRef*math.min(5.5, 0.7/dt)
      torqueW = {
        x=k*(attErrW.x*gain-wPerp.x),
        y=k*(attErrW.y*gain-wPerp.y),
        z=k*(attErrW.z*gain-wPerp.z),
      }
    elseif phase == "PUSH" then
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
