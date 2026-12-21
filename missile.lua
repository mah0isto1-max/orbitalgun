-- ============================================================================
-- missile.lua v2.9 | Create: Propulsion + Sable
-- VERTICAL -> BOOST -> COAST -> DIVE. All Y values are world coordinates.
-- Usage: missile <targetX> <targetZ> [y=<targetY>] or run with no arguments.
-- Cable: missile ground <rocketID> [modem] | missile receive [groundID] [modem]
-- Use a dedicated CEE data cable on Signal 2, or two wired CC modems.
-- Old calls with a numeric third argument still mean X Z apogee [targetY].
-- The apogee argument is ignored, so no old script can change the ground Y.
-- Optional CBC Wired Fuze: dedicate CEE Signal 1 to one powered Signal Port.
-- Press X at any time to abort and release the engines and signal.
-- ============================================================================

local VERSION = "2.9"
local TURN_Y = 400
local APOGEE_Y = 1300
local FUZE_PIN = 1
local BURST_HEIGHT = 7       -- blocks above target Y
local BURST_RADIUS = 10      -- horizontal tolerance in blocks
local SHELL_OFFSET = 6       -- PC 5 at local Y=128, nose shell at Y=134
local GAME_TICK = 1/20
local PORT_DELAY = 2*GAME_TICK -- estimate for CEE and CBC block updates
local IDLE_THROTTLE = 0.015 -- final BOOST command before the ten-tick fade
local MAX_BOOST_TILT = 66.0
local MAX_SPEED = 95.0
local MAX_LOG_TICKS = 3500

-- ---------- Math ----------
local function finite(n)
  return type(n) == "number" and math.abs(n) < math.huge
end
local function validVec(v)
  return type(v) == "table" and finite(v.x) and finite(v.y) and finite(v.z)
end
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

-- ---------- Terminal layout (CraftOS uses single-byte characters) ----------
local ui = {}
local C = colors
function ui.ink(fg,bg)
  bg = bg or C.black
  if not term.isColor() then
    bg = bg == C.black and C.black or C.white
    fg = bg == C.black and C.white or C.black
  end
  term.setBackgroundColor(bg)
  term.setTextColor(fg)
end

function ui.line(row,text,fg,bg,center)
  local n = ui.width
  text = text:sub(1,n)
  local pad = center and math.floor((n-#text)/2) or 0
  ui.ink(fg or C.white,bg)
  term.setCursorPos(ui.left,ui.top+row)
  term.write(string.rep(" ",pad)..text..string.rep(" ",n-pad-#text))
  ui.ink(C.white)
end

function ui.page(title,tag)
  local w,h = term.getSize()
  ui.width = math.min(41,w-2)
  ui.left = math.floor((w-ui.width)/2)+1
  ui.top = math.max(1,math.floor((h-13)/2)+1)
  ui.ink(C.white)
  term.clear()
  ui.line(0," "..title..string.rep(" ",math.max(1,ui.width-#title-#tag-2))..tag.." ",C.black,C.cyan)
end

function ui.hit(row,ev,a,b,c)
  return ev=="mouse_click" and a==1 and c==ui.top+row and b>=ui.left and b<ui.left+ui.width
end

function ui.field(row,label,value)
  local v = tostring(value)
  ui.line(row," "..label..string.rep(" ",math.max(1,ui.width-#label-#v-3))..v.." ",C.white,C.gray)
end

function ui.target(x,z,y)
  ui.field(4,"X",x)
  ui.field(6,"Z",z)
  ui.field(8,"Y",y=="" and "Launch height" or y)
end

function ui.finish(message,fg)
  ui.line(2,"GROUND LINK",C.lightGray,nil,true)
  ui.line(10,message,fg,nil,true)
  term.setCursorPos(1,select(2,term.getSize()))
end

function ui.exit()
  ui.ink(C.white)
  term.clear()
  term.setCursorPos(1,1)
end

function ui.mode()
  ui.page("ORBITAL","PC #"..os.getComputerID())
  ui.line(2,"CONTROL MODE",C.lightGray,nil,true)
  ui.line(4,"  1    ONBOARD",C.white,C.blue)
  ui.line(5,"       Enter coordinates here",C.lightGray)
  ui.line(8,"  2    GROUND LINK",C.white,C.blue)
  ui.line(9,"       Receive from ground",C.lightGray)
  ui.line(12,"[X] Exit",C.lightGray,nil,true)
  while true do
    local ev,a,b,c = os.pullEvent()
    if (ev=="char" and a=="1") or ui.hit(4,ev,a,b,c) then return "local" end
    if (ev=="char" and a=="2") or ui.hit(8,ev,a,b,c) then return "receive" end
    if (ev=="key" and a==keys.x) or ui.hit(12,ev,a,b,c) then return end
  end
end

local function readTarget(title,tag)
  ui.page(title,tag)
  ui.line(2,"TARGET COORDINATES",C.lightGray,nil,true)
  ui.line(12,"Blank Y = launch Y  /  X quit",C.lightGray,nil,true)
  local function input(row,label)
    while true do
      ui.line(row," "..label.."   ",C.black,C.white)
      ui.ink(C.black,C.white)
      term.setCursorPos(ui.left+5,ui.top+row)
      local raw = read()
      ui.ink(C.white)
      if not raw or raw:lower()=="x" then return end
      local n = tonumber(raw)
      if (label=="Y" and raw=="") or (finite(n) and #raw<=ui.width-6 and (label~="Y" or n<APOGEE_Y)) then
        ui.field(row,label,raw=="" and "Launch height" or n)
        ui.line(10,"")
        return raw
      end
      ui.line(10,#raw>ui.width-6 and "Value too long" or
        (label=="Y" and "Y must be below "..APOGEE_Y or "Enter a number"),C.orange,nil,true)
    end
  end
  for i,label in ipairs({"X","Z","Y"}) do ui.field(2+i*2,label,"-") end
  local x = input(4,"X")
  local z = x and input(6,"Z")
  local y = z and input(8,"Y")
  if y then return tonumber(x),tonumber(z),y end
end

function ui.review(title,tag,x,z,y,status,ready,footer)
  ui.page(title,tag)
  ui.line(2,status,ready and C.lime or C.yellow,nil,true)
  ui.target(x,z,y)
  if ready then ui.line(10,"[L]  LAUNCH",C.white,C.red,true) end
  ui.line(12,footer,C.lightGray,nil,true)
end

function ui.launch(ev,a,b,c)
  return (ev=="key" and a==keys.l and not b) or ui.hit(10,ev,a,b,c)
      or (ev=="cee_button" and a=="event")
end

function ui.action(footer,ev,a,b,c)
  if ev=="char" and a:lower()=="e" then return "E" end
  if ev=="key" and a==keys.x then return "X" end
  if ev=="key" and a==keys.r then return "R" end
  if ui.hit(12,ev,a,b,c) then
    local col = b-ui.left-math.floor((ui.width-#footer)/2)+1
    for start,key,label in footer:gmatch("()%[(%u)%] (%a+)") do
      if col>=start and col<start+4+#label then return key end
    end
  end
end

function ui.onboard()
  local footer = "[E] Edit    [X] Exit"
  while true do
    local x,z,y = readTarget("ONBOARD","LOCAL")
    if not x then return end
    ui.review("ONBOARD","LOCAL",x,z,y,"CHECK TARGET",true,footer)
    while true do
      local ev,a,b,c = os.pullEvent()
      if ui.launch(ev,a,b,c) then return x,z,y end
      local action = ui.action(footer,ev,a,b,c)
      if action=="X" then return end
      if action=="E" then break end
    end
  end
end

local function validTarget(x,z,y)
  return finite(x) and finite(z) and (y == nil or y == "" or
    (finite(tonumber(y)) and tonumber(y) < APOGEE_Y))
end

-- The cable carries only coordinates and short status messages. No programs
-- are transferred. IDs filter traffic on a trusted, dedicated game network.
local function cableConsole(args)
  local ground = args[1] == "ground"
  local id = os.getComputerID()
  local useModem = args[#args] == "modem"
  if useModem then table.remove(args) end
  local peer = tonumber(args[2])
  if #args > 2 or (ground or args[2]) and
      (not finite(peer) or peer < 0 or peer%1 ~= 0 or peer == id) then
    error("Usage: ground <rocketID> [modem] or receive [groundID] [modem]")
  end
  local pin, channel = 2, 42805
  local modem, side, opened
  if useModem then
    for _,name in ipairs(redstone.getSides()) do
      if peripheral.getType(name) == "modem" then
        local m = peripheral.wrap(name)
        if m and not m.isWireless() then
          if modem then error("Connect only one wired modem to this computer") end
          modem,side = m,name
        end
      end
    end
    if not modem then error("Attach a wired CC modem directly to the computer") end
    opened = not modem.isOpen(channel)
    if opened then modem.open(channel) end
  elseif not cee or not cee.send then
    error("Missing CEE API. For wired CC modems add 'modem' to both commands.")
  end

  local function token()
    return string.format("%.0f-%d", os.epoch("utc"), math.random(100000,999999))
  end

  local function send(to, kind, request, data)
    local msg = table.concat({"OG28",id,to,kind,request,data}, "|")
    if modem then return pcall(modem.transmit,channel,channel,msg) end
    local ok,n = pcall(cee.send,pin,msg)
    return ok and type(n) == "number" and n > 0
  end

  local function packet(event,a,b,c,d)
    local raw
    if modem then
      if event ~= "modem_message" or a ~= side or b ~= channel or c ~= channel then return end
      raw = d
    else
      if event ~= "cee_message" or a ~= pin then return end
      raw = c
    end
    if type(raw) ~= "string" or #raw > 200 then return end
    local from,to,kind,req,data = raw:match("^OG28|(%d+)|(%d+)|(%u+)|(%d+%-%d+)|(.+)$")
    from = tonumber(from)
    if tonumber(to) ~= id or not finite(from) or from == id then return end
    if (peer and peer ~= from) or (not modem and b ~= from) then return end
    return kind,from,req,data
  end

  local function header()
    ui.page("GROUND LINK","PC #"..id)
    ui.line(2,modem and ("Wired modem / "..side) or "CEE  /  Signal 2",C.lightGray,nil,true)
    ui.line(12,"[X] Exit",C.lightGray,nil,true)
  end

  local function receiver()
    local pending
    local function idle()
      pending = nil
      header()
      ui.line(6,"WAITING FOR GROUND",C.yellow,nil,true)
      if peer then ui.line(8,"Ground PC #"..peer,C.lightGray,nil,true) end
    end
    idle()
    while true do
      local ev,a,b,c,d = os.pullEvent()
      if (ev=="key" and a==keys.x) or ui.hit(12,ev,a,b,c) then return end
      if pending and os.clock() >= pending.expires then idle() end
      local kind,from,req,data = packet(ev,a,b,c,d)
      if kind == "PREP" and (not pending or from == pending.from) then
        local x,z,y = data:match("^([^|]+)|([^|]+)|([^|]*)$")
        x,z = tonumber(x),tonumber(z)
        if not validTarget(x,z,y) then
          send(from,"ERR",req,"Invalid coordinates")
        elseif not ship.isOnShip() then
          send(from,"ERR",req,"Assemble the rocket first")
        else
          pending = {from=from,req=req,key=token(),expires=os.clock()+60,x=x,z=z,y=y}
          os.startTimer(60)
          header()
          ui.target(x,z,y)
          ui.line(10,"Ready  /  Ground #"..from,C.lime,nil,true)
          if not send(from,"READY",req,pending.key) then idle() end
        end
      elseif pending and from == pending.from and req == pending.req and data == pending.key then
        if kind == "CANCEL" then
          idle()
        elseif kind == "START" then
          if not ship.isOnShip() then
            send(from,"ERR",req,"Ship detached")
            idle()
          else
            -- Consume the request once. From here on flight is entirely local.
            send(from,"ACK",req,pending.key)
            return {pending.x,pending.z,pending.y ~= "" and ("y=" .. pending.y) or nil},from
          end
        end
      end
    end
  end

  local function answer(req, wanted, key)
    local timer = os.startTimer(4)
    while true do
      local ev,a,b,c,d = os.pullEvent()
      if ev == "timer" and a == timer then return nil,"No reply" end
      local kind,_,request,data = packet(ev,a,b,c,d)
      if request == req and (kind == "ERR" or (kind == wanted and (not key or key == data))) then
        os.cancelTimer(timer)
        if kind == "ERR" then return nil,data end
        return data
      end
    end
  end

  local function station()
    local x,z,y
    local tag = "PC #"..peer
    local footer = "[E] Edit   [R] Retry   [X] Exit"
    local function review(status,ready)
      ui.review("GROUND",tag,x,z,y,status,ready,footer)
    end
    while true do
      if not x then
        x,z,y = readTarget("GROUND",tag)
        if not x then return ui.exit() end
      end
      review("Checking link...")
      local req = token()
      local key,err
      if send(peer,"PREP",req,table.concat({x,z,y},"|")) then
        key,err = answer(req,"READY")
      else
        err = "No receiver on cable"
      end
      review(key and "READY  /  60 s" or err,key)
      local timer = key and os.startTimer(60)
      while true do
        local ev,a,b,c = os.pullEvent()
        local action = ui.action(footer,ev,a,b,c)
        if timer and ev=="timer" and a==timer then
          key,timer = nil,nil
          review("Expired  /  R to retry")
        elseif action then
          if timer then os.cancelTimer(timer) end
          if key then send(peer,"CANCEL",req,key) end
          if action=="X" then return ui.exit() end
          if action=="E" then x = nil end
          break
        elseif key and ui.launch(ev,a,b,c) then
          os.cancelTimer(timer)
          ui.review("GROUND",tag,x,z,y,"Sending command...",false,"")
          if not send(peer,"START",req,key) then
            ui.finish("Send failed. Check onboard PC.",C.orange)
          else
            local ack,why = answer(req,"ACK",key)
            ui.finish(ack and "Command accepted" or ("Unconfirmed: "..why),ack and C.lime or C.orange)
          end
          return
        end
      end
    end
  end

  local ok,result,from = pcall(ground and station or receiver)
  if opened then pcall(modem.close,channel) end
  if not ok then error(result,0) end
  return result,from
end

local args = {...}
if args[1] == "ground" then cableConsole(args) return end
if not ship or not thrusters then
  error("Missing ship or thrusters API (Create: Propulsion).")
end
local groundID
if #args==0 then
  local mode = ui.mode()
  if not mode then return ui.exit() end
  if mode=="receive" then args[1]=mode end
end
if args[1] == "receive" then
  args,groundID = cableConsole(args)
  if not args then return ui.exit() end
end
if not ship.isOnShip() then error("Assemble the ship first.") end
pcall(thrusters.release)

local targetX, targetZ = tonumber(args[1]), tonumber(args[2])
local targetYArg
if #args == 0 then
  targetX,targetZ,targetYArg = ui.onboard()
  if not targetX then return ui.exit() end
elseif args[3] and tonumber(args[3]) then
  targetYArg = args[4]
  print("Ignoring legacy apogee. Fixed peak Y=" .. APOGEE_Y)
elseif args[3] then
  targetYArg = tostring(args[3]):match("^[yY]=(.+)$")
  if not targetYArg or args[4] then error("Usage: missile <X> <Z> [y=<targetY>]") end
end
local userTargetY = tonumber(targetYArg)
if not validTarget(targetX,targetZ,targetYArg) or #args > 4 then
  error("Usage: missile <X> <Z> [y=<targetY>]")
end

-- The ship can be moved while the operator enters coordinates.
local function readState()
  local st = ship.getState()
  if not st or not validVec(st.position) then error("Invalid ship position") end
  if not validVec(st.orientation) or not finite(st.orientation.w) then error("Invalid ship orientation") end
  return st
end

if not ship.isOnShip() then error("Ship detached during setup.") end
local st0 = readState()
local rawMass0 = assert(tonumber(st0.mass), "Missing ship mass")
local grav0 = st0.gravity or {x=0, y=-11, z=0}
local p0 = st0.position
local launchX, launchY, launchZ = p0.x, p0.y, p0.z
local groundY = userTargetY or launchY
if math.max(launchY,groundY) >= APOGEE_Y then
  error("Launch and target must be below Y=" .. APOGEE_Y)
end

-- ---------- Logger ----------
local LOG_PATH = "missile.log"
-- Preserve the preceding flight when there is room on the CraftOS disk.
local function backupLog()
  if not fs.exists(LOG_PATH) or fs.getSize(LOG_PATH) > 200000 then return end
  local free = fs.getFreeSpace("/")
  if type(free) == "number" and free < 450000 then return end
  local src = fs.open(LOG_PATH, "r")
  if not src then return end
  local previous = src.readAll()
  src.close()
  local dst = fs.open("missile.previous.log", "w")
  if dst then
    dst.write(previous or "")
    dst.close()
  end
end
pcall(backupLog)
-- A full CraftOS disk must not interrupt flight or prevent cleanup.
local opened, handle = pcall(fs.open, LOG_PATH, "w")
local logFile = opened and handle or nil
local function closeLog()
  if logFile then pcall(logFile.close) end
  logFile = nil
end
local function logLine(s)
  if logFile and not pcall(logFile.writeLine, s) then closeLog() end
end
local function flushLog()
  if logFile and not pcall(logFile.flush) then closeLog() end
end
local function fmtVec(v)
  if not v then return "nil" end
  return string.format("(%.2f,%.2f,%.2f)", v.x or 0, v.y or 0, v.z or 0)
end

-- ---------- CEE Signal Port ----------
local wire = {status="OFF"}
local function setPort(high)
  if not cee or not cee.setOutput then return false end
  local ok, result = pcall(cee.setOutput, FUZE_PIN, high)
  -- The CEE local-pin fast path returns no value on success.
  if not ok or result == false then
    logLine("WIRED set error=" .. tostring(result))
    return false
  end
  wire.high = high
  return true
end

local function checkPort()
  if not cee or not cee.getPortCount or not cee.isPortPowered or not cee.setOutput then
    return "NO CEE"
  end
  local count = cee.getPortCount(FUZE_PIN)
  if count ~= 1 then return "PORTS=" .. tostring(count) end
  if not setPort(false) then return "ERROR" end
  if not cee.isPortPowered(FUZE_PIN) then return "NO POWER" end
  return "READY"
end

local function inspectPort()
  local ok, status = pcall(checkPort)
  wire.status = ok and status or "ERROR"
  logLine(string.format("WIRED pin=%d status=%s height=%d offset=%d delay=%.2f%s",
    FUZE_PIN, wire.status, BURST_HEIGHT, SHELL_OFFSET, PORT_DELAY,
    ok and "" or " err=" .. tostring(status)))
  flushLog()
end

local function resetPort()
  if wire.high and setPort(false) then logLine("WIRED output=0") end
end

local function updatePort(tick, sampleAt, st, up, vx, vy, vz)
  if wire.high and sampleAt >= wire.resetAt then resetPort() end
  -- CEE queries run on the server thread. Recheck once, well before the
  -- last few ticks, and use the next fresh position after those calls.
  if not wire.checked then
    if st.position.y-groundY >= 200 then return end
    wire.checked = true
    inspectPort()
    return
  end
  if wire.status ~= "READY" or vy >= 0 then return end
  -- ship.position is the moving centre of mass. The two block centres
  -- stay six blocks apart even when adding the port changes the mass.
  local pc = st.computerPosition
  if not validVec(pc) then
    wire.status = "NO PC POS"
    logLine("WIRED disabled: missing computerPosition")
    return
  end
  local height = pc.y + SHELL_OFFSET*up.y - groundY
  -- Poll intervals vary. Schedule the nearest game tick inside the next
  -- two ticks instead of assuming the last interval will repeat.
  local untilSignal = (height - BURST_HEIGHT)/(-vy) - PORT_DELAY
  local ticks = math.max(0, math.floor(untilSignal/GAME_TICK + 0.5))
  if ticks > 2 then return end
  if ticks > 0 then sleep(ticks*GAME_TICK) end
  local now = os.clock()
  local waited = math.max(0, now-sampleAt)
  local delay = waited + PORT_DELAY
  local signalHeight = height + vy*waited
  local expected = signalHeight + vy*PORT_DELAY
  local dx = pc.x + SHELL_OFFSET*up.x + vx*delay - targetX
  local dz = pc.z + SHELL_OFFSET*up.z + vz*delay - targetZ
  local distance = math.sqrt(dx*dx + dz*dz)
  local reason
  if expected <= 0 then reason = "late"
  elseif up.y >= 0 then reason = "orientation"
  elseif distance > BURST_RADIUS then reason = "distance" end
  if reason then
    wire.status = "SKIPPED"
  elseif setPort(true) then
    wire.status, wire.resetAt = "SENT", now + 5*GAME_TICK
  else
    -- A failed write may have reached the mod. Clear it without retrying high.
    wire.status, wire.high, wire.resetAt = "ERROR", true, now
    resetPort()
  end
  -- This records a requested signal, not confirmation of a CBC explosion.
  logLine(string.format("%04d WIRED pin=%d %s sampleHeight=%.2f wait=%.2f signalHeight=%.2f expected=%.2f hDist=%.2f%s",
    tick, FUZE_PIN, wire.status, height, waited, signalHeight, expected, distance,
    reason and " reason=" .. reason or ""))
  return true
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
if groundID then logLine("CABLE command accepted from PC #" .. groundID) end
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
local nozzles, mains, banks, transfers, paired
local mainCap, maxSingle = 0, 0
local function bankIndex(axis, torque)
  return axis + (torque < 0 and 1 or 0)
end

local function rebuildNozzles()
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
      n.idle = mt*IDLE_THROTTLE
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

    logLine(string.format("  NOZZLE id=%s type=%s rcs=%s maxT=%.1f pos=%s dir=%s trq=%s",
      tostring(t.id), tostring(t.type), tostring(isRcs), mt, fmtVec(pos), fmtVec(d), fmtVec(qtr)))
  end
  -- Cache the fixed geometry once, preserving Gauss-Seidel sweep order.
  transfers = {}
  for i,a in ipairs(mains) do
    for j = i+1, #mains do
      local b = mains[j]
      local x,z = a.x-b.x, a.z-b.z
      local denom = x*x + z*z
      if denom > 1e-8 then
        transfers[#transfers+1] = {a=a, b=b, x=x, z=z, denom=denom}
      end
    end
  end
  paired = true
  for i,b in ipairs(banks) do
    if b.cap == 0 or math.abs(b.force) > 1e-5 then paired = false end
    logLine(string.format("RCS %s maxTorque=%.1f netForce=%.2f",
      ({"X+","X-","Z+","Z-"})[i], b.cap, b.force))
  end
  return true
end

if not rebuildNozzles() then
  logLine("FATAL: thrusters.list() is empty!")
  closeLog()
  error("No thrusters found on missile!")
end

local massScale  = (rawMass0 > 500 and maxSingle > 0 and maxSingle < 5000) and 0.001 or 1.0
local mass0      = rawMass0 * massScale
local gMag0      = math.max(1.0, math.abs(grav0.y or 11.0))
local function limits(mass, gravity, distance)
  local twr = mainCap / (mass * gravity)
  local reserve = math.min(1.15, 1 + 0.5*math.max(0, twr-1))
  local tilt = math.deg(math.acos(clamp(reserve / twr, 0, 1)))
  local speed = math.min(MAX_SPEED, 100 * math.max(0, twr-1))
  return math.min(tilt, MAX_BOOST_TILT), math.min(speed, math.max(24, distance*0.25))
end

if mainCap <= mass0 * gMag0 or mass0 <= 0 then
  logLine("FATAL: insufficient vertical thrust or invalid mass")
  closeLog()
  error("Check ship mass and main engines")
end
logLine(string.format("PROFILE ARC verticalY=%d peakY=%d RCS=attitude-only balanced=%s",
  TURN_Y, APOGEE_Y, tostring(paired)))
logLine(string.format("SUMMARY: mass=%.2f weight=%.1f mainCap=%.1f TWR=%.2f mains=%d nozzles=%d kDrag=%.4f",
  mass0,mass0*gMag0,mainCap,mainCap/(mass0*gMag0),#mains,#nozzles,kDrag))
inspectPort()
logLine("tick dt phase | posX posY posZ | hDist predR | vx vy vz | attErr dwnDeg | fyLoc tLoc(x,z) | main rcs | noseVsVelocity")
flushLog()

-- Fix total thrust first. Gauss-Seidel on pairwise thrust transfers
-- preserves it exactly, even when every main engine is saturated.
local function solveMissile(fyLoc, txLoc, tzLoc, allowMain)
  for _,n in ipairs(nozzles) do n.u = 0.0 end
  local omega = 1.0
  local rx, rz = txLoc, tzLoc
  if allowMain then
    local fraction = clamp(fyLoc/mainCap, IDLE_THROTTLE, 1)
    for _,n in ipairs(mains) do
      n.u = fraction*n.maxT
      rx, rz = rx-n.x*n.u, rz-n.z*n.u
    end
    -- Zero starts a ten-tick fade of the previous command in the mod.
    -- Keep all mains lit throughout BOOST, including during a turn.
    local sweeps = fraction <= IDLE_THROTTLE + 1e-6 and 0 or 12
    for sweep = 1, sweeps do
      local changed = false
      for _,pair in ipairs(transfers) do
        local a,b,x,z = pair.a,pair.b,pair.x,pair.z
        local du = clamp(omega*(x*rx+z*rz)/pair.denom,
          math.max(a.idle-a.u,b.u-b.maxT), math.min(a.maxT-a.u,b.u-b.idle))
        if math.abs(du) > 1e-6 then
          a.u, b.u = a.u+du, b.u-du
          rx, rz = rx-x*du, rz-z*du
          changed = true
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

-- Maximum torque along a local rotation axis.
local function authority(x,z)
  local cap = math.huge
  if math.abs(x) > 1e-6 then
    cap = banks[bankIndex(1,x)].cap/math.abs(x)
  end
  if math.abs(z) > 1e-6 then
    cap = math.min(cap,banks[bankIndex(3,z)].cap/math.abs(z))
  end
  return cap == math.huge and 0 or cap
end

-- Paired-RCS flight. For a constant command over t seconds the Sable
-- displacement is oldVelocity*F + (thrust/mass + gravity)*G.
local step = 1/40
local retention = 1-kDrag*step
local decay = kDrag > 1e-6 and -math.log(retention)/step or 0
local function motion(t)
  if decay == 0 then return t, t*(t+step)*0.5, 1 end
  local r = math.exp(-decay*t)
  local f = retention*(1-r)/kDrag
  return f, (t-f)/kDrag, r
end

local function rise(v, g)
  if v <= 0 then return 0, 0 end
  local t = decay == 0 and v/g or math.log(1+kDrag*v/g)/decay
  local f, b = motion(t)
  return v*f - g*b, t
end

local function fallTime(h, g, down)
  h, down = math.max(0,h), down or 0
  local lo, hi = 0, math.sqrt(2*h/g) + kDrag*h/g + 1
  for i = 1, 18 do
    local mid = (lo+hi)*0.5
    local f, b = motion(mid)
    if g*b + down*f < h then lo = mid else hi = mid end
  end
  return (lo+hi)*0.5
end

-- Solve the vertical part first. The remaining climb after engine cutoff
-- and the fall from the peak then define the horizontal travel time.
local function burnCommand(t, dy, vy, g, fall, ex, ez, vx, vz)
  local f, b, r = motion(t)
  -- Three Newton updates solve for upward velocity at cutoff.
  local d = b*retention/f
  local h = dy - vy*f + vy*r*d
  local v = math.max(0, 2*h/(d+math.sqrt(d*d+2*math.max(0,h)/g)))
  for i = 1, 3 do
    local extra, top = rise(v, g)
    v = math.max(0, v + (h-v*d-extra)/(d+motion(top)))
  end
  local _, top = rise(v, g)
  local coast = motion(top+fall)
  local travel = f + r*coast
  local leverage = b + f*coast/retention
  local ax = (ex-vx*travel)/leverage
  local az = (ez-vz*travel)/leverage
  local ay = g + (v-vy*r)*retention/f
  return ax, ay, az, vx*r+ax*f/retention, vz*r+az*f/retention
end

local function guideArc(state, phase, pos, vx, vy, vz, ex, ez, dist, mass, g, dt, up, airborne)
  if not airborne then
    return "VERTICAL", {x=0, y=1, z=0}, mainCap, 0
  end
  local height = APOGEE_Y-pos.y
  local extra, top = rise(vy,g)
  if not state.fall or state.gravity ~= g then
    state.fall, state.gravity = fallTime(APOGEE_Y-groundY,g), g
  end
  local fh = motion(top+state.fall)
  local reach = (vx*ex+vz*ez)*fh/math.max(0.01,dist)
  if phase == "VERTICAL" then
    if pos.y < TURN_Y then
      -- Hold the launch column. No target-dependent tilt below TURN_Y.
      local ax = clamp(0.3*(launchX-pos.x)-0.9*vx, -0.6, 0.6)
      local az = clamp(0.3*(launchZ-pos.z)-0.9*vz, -0.6, 0.6)
      return phase, normalize({x=ax, y=mainCap/mass, z=az}), mainCap, reach
    end
    state.distance = dist
    phase = "BOOST"
  end

  if phase == "BOOST" and not state.cut and vy > 0 and height > 0 then
    local cap = mainCap/mass
    local tilt, speedLimit = limits(mass,g,state.distance)
    local tanMax = math.tan(math.rad(tilt))
    -- Find a feasible remaining burn time within the thrust, tilt
    -- and horizontal speed limits. Reuse the preceding upper bound.
    local lo, hi = 0, state.window or math.max(10, 2*dist/math.max(1,speedLimit) + height/25)
    for i = 1, 14 do
      local t = (lo+hi)*0.5
      local x,y,z,ux,uz = burnCommand(t,height,vy,g,state.fall,ex,ez,vx,vz)
      if x*x+y*y+z*z > (cap*0.95)^2 or x*x+z*z > (tanMax*y)^2 or ux*ux+uz*uz > speedLimit^2 then
        lo = t
      else
        hi = t
      end
    end
    state.window = hi + 0.5
    local ax,ay,az = burnCommand(math.max(0.5,hi),height,vy,g,state.fall,ex,ez,vx,vz)
    -- Spread the climb across long flights. Keep some height in reserve
    -- for the last seconds so the engines finish fading before descent.
    local margin = height-extra
    if hi > 1.5 then
      local reserve = clamp((hi-8)*30, 0, 120) * clamp((30-margin/hi)/20, 0, 1)
      local slope = math.max(1, (margin-reserve)/hi)
      if slope < vy then
        ay = math.max(g*0.75, g + kDrag*vy + 0.45*(slope-vy))
      end
    end
    local lag = state.lag or 0.05
    local lift = state.lift or cap
    -- Account for queued commands and the low setting held during
    -- the ten-tick shutdown (9/10 through 0/10 at 20 Hz).
    local residual = cap * IDLE_THROTTLE * (dt + 0.225) * up.y
    local climbFactor = motion(top)
    local burnLeft = margin / math.max(0.01, climbFactor)
    -- Near the peak, a one-tick range overshoot must not restart
    -- the burn solver with a negative horizontal thrust request.
    local advance = math.max(0, (vx*ex+vz*ez)/math.max(0.01,dist))
    local atRange = margin < 1 and vy < 5 and reach+advance*(lag+0.5*dt)*lift/g >= dist
    local requested = (burnLeft - lag*lift - residual)/dt
    if not state.finishing and not atRange and (requested > cap*IDLE_THROTTLE or hi > 1.5) then
      local cmd = normalize({x=ax,y=ay,z=az})
      if hi < 0.6 and state.last then
        cmd = state.last
        ay = math.min(lift, requested)
        state.finishing = requested <= lift
      end
      state.last, state.lift = cmd, ay
      return phase, cmd, clamp(mass*ay/math.max(0.4,up.y),0,mainCap), reach
    end
    -- Propulsion fades the last nonzero command over ten game ticks.
    -- Finish BOOST with a low setting. Never restart after cutoff.
    state.cut = true
    logLine(string.format("CUTOFF coastPeakBeforeFade=%.2f range=%.2f predicted=%.2f",pos.y+extra,dist,reach))
    return phase, state.last or up, mainCap*IDLE_THROTTLE, reach
  end

  phase = (phase == "DIVE" or vy <= 0) and "DIVE" or "COAST"
  -- Use measured velocity, not line of sight: the tangent rotates
  -- continuously through the top of the arc. Smooth near-zero speeds
  -- where a vertical trajectory would otherwise flip in a single tick.
  local hSpeed = math.sqrt(vx*vx+vz*vz)
  local forward = math.max(hSpeed, 10)
  local dx,dz = state.dx or 1, state.dz or 0
  if hSpeed > 0.15 then
    dx,dz = vx/hSpeed, vz/hSpeed
    state.dx,state.dz = dx,dz
  end
  local blend = math.max(0,1-math.abs(vy)/35)
  local virtualSpeed = hSpeed + (forward-hSpeed)*blend
  local tangent = normalize({x=dx*virtualSpeed, y=vy, z=dz*virtualSpeed})
  local rate = g*virtualSpeed/(virtualSpeed^2+vy^2)
  local omega = {x=dz*rate,y=0,z=-dx*rate}

  -- Projected range is telemetry only. The RCS controller receives
  -- attitude and angular rate, never a translation command.
  local remaining = top + fallTime(pos.y+extra-groundY,g,math.max(0,-vy))
  reach = (vx*ex+vz*ez)*motion(remaining)/math.max(0.01,dist)
  return phase, tangent, 0, reach, omega
end

-- The first throttle change after the turn reveals the command delay.
local function measureLag(arc, vx, vy, vz, gMag, dt)
  local s = arc.sample
  local f, _, r = motion(dt)
  local k = retention/f
  local ax,ay,az = (vx-s.vx*r)*k,(vy-s.vy*r)*k+gMag,(vz-s.vz*r)*k
  local measured = math.sqrt(ax*ax+ay*ay+az*az)
  arc.lag = dt * clamp((measured-s.new)/(s.old-s.new), 0, 1)
  logLine(string.format("COMMAND delay=%.3fs",arc.lag))
  arc.sample = nil
end

-- Pitch and roll only. Ignore spin around the ship's local Y axis.
local function attitudeTorque(q, upWorld, desiredUp, angular, rateRef, flipAxis, dt)
  local angVelDeg = validVec(angular) and angular or { x = 0, y = 0, z = 0 }
  local wx = math.rad(angVelDeg.x)
  local wy = math.rad(angVelDeg.y)
  local wz = math.rad(angVelDeg.z)
  local wWorld = { x = wx, y = wy, z = wz }

  local attErrW, attErrDeg, attRad = computeAttError(upWorld, desiredUp, flipAxis)
  local wAxial = dot(wWorld, upWorld)
  local wPerp = {
    x = wx - upWorld.x * wAxial,
    y = wy - upWorld.y * wAxial,
    z = wz - upWorld.z * wAxial,
  }

  local torqueW
  if rateRef then
    -- Track the changing tangent, including the turn through apogee.
    -- Leave time to arrest a large rotation on shallow flights.
    local axis = quatRotateInv(q, normalize(attErrW))
    local brake = authority(-axis.x,-axis.z)/iTiltRef
    local lag = 0.15 + dt*0.5
    local stopRate = math.sqrt(2*brake*attRad + (brake*lag)^2) - brake*lag
    local gain = math.min(2.6, stopRate/math.max(1e-6,attRad))
    local k = iTiltRef * math.min(5.0, 0.7/dt)
    torqueW = {
      x=k*(rateRef.x + gain*attErrW.x-wPerp.x),
      y=k*(rateRef.y + gain*attErrW.y-wPerp.y),
      z=k*(rateRef.z + gain*attErrW.z-wPerp.z),
    }
  else
    torqueW = {
      x = clamp(attErrW.x * KP_TILT - wPerp.x * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      y = clamp(attErrW.y * KP_TILT - wPerp.y * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      z = clamp(attErrW.z * KP_TILT - wPerp.z * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
    }
  end
  return quatRotateInv(q, torqueW), attErrDeg
end

-- ---------- Flight State ----------
local running = true
local phase = "VERTICAL"
local abortReason = "OK"

local function flightLoop()
  local tick = 0
  local prevClock = os.clock()
  local prevPos = p0
  local vx, vy, vz = 0, 0, 0
  local peakDownSpd = 0.0
  local peakY, maxSlip, tailTime = launchY, 0, 0
  local arc, airborne = {}, false
  local diveSlip = 0

  local function logSummary(event)
    logLine(string.format("FLIGHT peakY=%.2f maxSlip=%.1f tailFirst=%.2fs diveSlip=%.1f event=%s",
      peakY, maxSlip, tailTime, diveSlip, event))
    flushLog()
  end
  while running do
    tick = tick + 1
    local now = os.clock()
    local rawDt = now - prevClock
    if rawDt < 0.04 then
      sleep(GAME_TICK)
      now = os.clock()
      rawDt = now - prevClock
    end
    local dt = clamp(rawDt, 0.04, 0.35)
    prevClock = now

    local st = readState()
    local sampleAt = os.clock()
    local pos  = st.position
    local q    = st.orientation
    local mass = math.max(1.0, (tonumber(st.mass) or rawMass0) * massScale)
    local grav = st.gravity or grav0
    local gMag = math.max(1.0, math.abs(grav.y or 11.0))

    if validVec(st.velocity) then
      vx, vy, vz = st.velocity.x, st.velocity.y, st.velocity.z
    else
      vx = (pos.x - prevPos.x) / dt
      vy = (pos.y - prevPos.y) / dt
      vz = (pos.z - prevPos.z) / dt
    end
    -- While held on a pad, keep following moves, including changes
    -- made after the first thrust command. Freeze only on liftoff.
    if not airborne then
      local moved = math.abs(pos.x-prevPos.x) > 0.5 or math.abs(pos.z-prevPos.z) > 0.5
        or math.abs(pos.y-prevPos.y) > 2
      if moved or vy <= 0.01 then
        launchX,launchY,launchZ = pos.x,pos.y,pos.z
        groundY = userTargetY or launchY
        peakY = launchY
      elseif vy > 0.5 then
        airborne = true
        logLine(string.format("LAUNCH: (%.2f, %.2f, %.2f) -> TARGET: X=%.2f Z=%.2f groundY=%.2f | APOGEE=%d",
          launchX,launchY,launchZ,targetX,targetZ,groundY,APOGEE_Y))
        flushLog()
      end
      if math.max(pos.y,groundY) >= APOGEE_Y then error("Start above fixed peak") end
    end
    prevPos = pos

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    local downDeg = math.deg(math.acos(clamp(-upWorld.y, -1.0, 1.0)))

    local errX = targetX - pos.x
    local errZ = targetZ - pos.z
    local hDist  = math.sqrt(errX*errX + errZ*errZ)
    peakY = math.max(peakY, pos.y)
    local hasDir = hDist > 0.1
    local dirX = hasDir and errX/hDist or 0
    local dirZ = hasDir and errZ/hDist or 0
    local vFwd = vx*dirX + vz*dirZ
    local prevPhase = phase
    local desiredUp, fyLoc, predLogReach, rateRef
    if arc.sample then measureLag(arc, vx, vy, vz, gMag, dt) end
    phase, desiredUp, fyLoc, predLogReach, rateRef = guideArc(
      arc,phase,pos,vx,vy,vz,errX,errZ,hDist,mass,gMag,dt,upWorld,airborne)
    if phase == "BOOST" and not arc.cut and not arc.lag and arc.thrust and validVec(st.velocity)
        and math.abs(arc.thrust-fyLoc) > 0.04*mainCap then
      arc.sample = {vx=vx,vy=vy,vz=vz,old=arc.thrust/mass,new=fyLoc/mass}
    end
    arc.thrust = fyLoc
    if phase ~= prevPhase then
      logLine(string.format("%04d PHASE -> %s (pos=%s hDist=%.2f vFwd=%.2f vy=%.2f downDeg=%.1f)",
        tick, phase, fmtVec(pos), hDist, vFwd, vy, downDeg))
      flushLog()
    end

    -- An abrupt stop during descent ends the flight. Check it before the port.
    if phase == "DIVE" then
      if (-vy) > peakDownSpd then peakDownSpd = -vy end
      if peakDownSpd > 15.0 and vy > -5.0 then
        abortReason = string.format("IMPACT! Miss=%.2fm PeakVy=-%.1fm/s", hDist, peakDownSpd)
        logLine(string.format("%04d %s pos=%s downDeg=%.1f", tick, abortReason, fmtVec(pos), downDeg))
        logSummary("IMPACT")
        running = false
        break
      end
    end

    local speed = math.sqrt(vx*vx + vy*vy + vz*vz)
    local slip = speed > 1 and math.deg(math.acos(clamp(
      (upWorld.x*vx + upWorld.y*vy + upWorld.z*vz)/speed, -1, 1))) or 0
    if speed > 2 then
      maxSlip = math.max(maxSlip, slip)
      if slip > 90 then tailTime = tailTime + dt end
    end
    if phase == "DIVE" then
      diveSlip = math.max(diveSlip, slip)
      -- Save the summary before the nose block can remove the computer.
      if updatePort(tick, sampleAt, st, upWorld, vx, vy, vz) then logSummary(wire.status) end
    end

    local flipAxis = { x = 1, y = 0, z = 0 }
    if hasDir and phase == "BOOST" then
      flipAxis = normalize({ x = dirZ, y = 0, z = -dirX })
    end

    local tLoc, attErrDeg = attitudeTorque(q, upWorld, desiredUp, st.angularVelocity, rateRef, flipAxis, dt)
    local allowMain = (phase == "VERTICAL" or phase == "BOOST") and fyLoc > 0.5
    local thrustsMap, mSum, rSum = solveMissile(fyLoc, tLoc.x, tLoc.z, allowMain)
    local okSet, errSet = pcall(thrusters.setAll, thrustsMap)
    if not okSet then error("thrusters.setAll: " .. tostring(errSet)) end

    if tick <= MAX_LOG_TICKS then
      logLine(string.format(
        "%04d %.2f %-6s | %.1f %.1f %.1f | %.1f %.1f | %+.1f %+.1f %+.1f | %.1f %.1f | %.0f (%+.1f,%+.1f) | %.0f %.0f | %.1f",
        tick, dt, phase, pos.x, pos.y, pos.z, hDist, predLogReach,
        vx, vy, vz, attErrDeg, downDeg, fyLoc, tLoc.x, tLoc.z, mSum, rSum, slip
      ))
      if tick % 15 == 0 then flushLog() end
    end

    if tick % 5 == 0 then
      if not ui.inFlight then
        ui.page("FLIGHT",groundID and "GROUND" or "ONBOARD")
        ui.line(12,"[X] Abort",C.orange,nil,true)
        ui.inFlight = true
      end
      ui.line(2,phase,C.cyan,nil,true)
      ui.field(4,"Altitude",string.format("%.1f",pos.y))
      ui.field(6,"Distance XZ",string.format("%.1f",hDist))
      ui.field(8,"Vertical speed",string.format("%+.1f /s",vy))
      ui.line(10,logFile and ("Signal 1  /  "..wire.status) or "Log unavailable",C.lightGray,nil,true)
    end
  end
end

local function keyLoop()
  while running do
    local ev,a,b,c = os.pullEvent()
    if (ev=="key" and a==keys.x) or (ui.inFlight and ui.action("[X] Abort",ev,a,b,c)=="X") then
      abortReason = "USER ABORT"
      running = false
      break
    end
  end
end

local okRun, errRun = pcall(function()
  parallel.waitForAny(flightLoop, keyLoop)
end)

resetPort()
pcall(thrusters.release)
logLine(string.format("=== MISSILE END ok=%s err=%s reason=%s ===", tostring(okRun), tostring(errRun), abortReason))
flushLog()
closeLog()

ui.page("FLIGHT","STOPPED")
ui.line(5,abortReason,C.white,nil,true)
if not okRun then printError(tostring(errRun)) end
term.setCursorPos(1,select(2,term.getSize()))
