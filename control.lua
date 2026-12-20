-- ============================================================================
-- control.lua (v5.0) — Remote Ground Control Console for Orbital Cannon
-- Works with CEE Radio Modem + Antenna (cee_radio) OR CC Wireless/Ender Modem
-- on any side or CEE pin (Channel 77).
--
-- Commands:
--   go <x> <z> [y]  (or just: <x> <z> [y]) : fly to world X, Z (and optional Y)
--   y <alt>  /  +5  /  -5                  : set or adjust target altitude
--   fire     /  f                          : FIRE CANNON!
--   follow   /  fl                         : toggle Player Follow
--   land     /  l                          : precision land on Red Wool
--   hold     /  h                          : hold current X/Z position
--   yaw <deg>                              : rotate cannon to heading (deg)
--   stop                                   : emergency stop cannon engines
--   ping                                   : request telemetry
--   help                                   : show commands
--   exit                                   : close console (cannon keeps flying)
-- ============================================================================

local VERSION       = "5.0"
local RADIO_CHANNEL = 77

-- ---------- Auto-detect Radio / Wireless Modem ----------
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

if not radioDev then
  error("No Wireless/Ender Modem or CEE Radio found! Attach a modem/antenna and retry.")
end

-- ---------- State ----------
local running = true
local seq = math.floor(os.epoch("utc") % 100000)
local tel = nil
local lastTelAt = -999
local lastDist = nil
local statusMsg = "Ready. Type 'help' for commands."
local cmdHistory = {}

local function sendCmd(cmdTable)
  seq = seq + 1
  cmdTable.proto = "orbital_cmd"
  cmdTable.seq   = seq
  if radioKind == "CEE_RADIO" then
    local ok, res = pcall(radioDev.publish, "cmd", cmdTable)
    if not ok then statusMsg = "TX ERR: " .. tostring(res) end
  else
    pcall(radioDev.transmit, RADIO_CHANNEL, RADIO_CHANNEL, cmdTable)
  end
end

-- ---------- UI Drawing (top 7 lines, preserves input cursor!) ----------
local function drawHeader()
  local cx, cy = term.getCursorPos()
  local w, _ = term.getSize()
  local function putLine(row, text)
    term.setCursorPos(1, row)
    term.clearLine()
    term.write(text:sub(1, w))
  end

  local age = os.clock() - lastTelAt
  local linkStr = (tel and age < 2.5) and "LINK OK" or (tel and string.format("STALE %.0fs", age) or "NO SIGNAL")
  putLine(1, string.format("== ORBITAL CTRL v%s [%s] ==", VERSION, linkStr))
  putLine(2, string.format("Radio: %s (%s) Ch:%d%s",
    radioKind, radioLoc, RADIO_CHANNEL,
    lastDist and string.format(" Dist:%.0fm", lastDist) or ""))

  if tel then
    putLine(3, string.format("Mode:%-5s Tilt:%.1f Yaw:%d Shots:%d%s",
      tostring(tel.mode or "?"), tonumber(tel.tilt) or 0, tonumber(tel.yaw) or 0,
      tonumber(tel.shots) or 0, tel.firing and " [FIRE!]" or ""))
    putLine(4, string.format("Pos : X=%.1f Y=%.1f Z=%.1f",
      tonumber(tel.x) or 0, tonumber(tel.y) or 0, tonumber(tel.z) or 0))
    putLine(5, string.format("Goal: X=%.1f Y=%.1f Z=%.1f (%.1fm)",
      tonumber(tel.tx) or 0, tonumber(tel.ty) or 0, tonumber(tel.tz) or 0, tonumber(tel.hDist) or 0))
    local fL = tel.fuelL and string.format("%.0fk", tel.fuelL / 1000) or "-"
    local fR = tel.fuelR and string.format("%.0fk", tel.fuelR / 1000) or "-"
    putLine(6, string.format("Pwr:%sV Fuel:%s/%s Clr:%s",
      tel.pwrV and string.format("%.0f", tel.pwrV) or "-",
      fL, fR, tel.clr and string.format("%.1fm", tel.clr) or "-"))
  else
    putLine(3, "Waiting for cannon telemetry...")
    putLine(4, "Make sure orbital.lua v5.0 is running")
    putLine(5, "and both antennas are on Ch " .. RADIO_CHANNEL)
    putLine(6, "")
  end
  putLine(7, string.rep("-", w))
  putLine(8, statusMsg)
  term.setCursorPos(cx, cy)
end

-- ---------- Receiver Coroutine ----------
local function rxLoop()
  local function acceptTel(msg, dist)
    if type(msg) == "table" and msg.proto == "orbital_tel" then
      tel = msg
      lastTelAt = os.clock()
      if tonumber(dist) then lastDist = tonumber(dist) end
      drawHeader()
    end
  end

  while running do
    local ev, p1, p2, p3, p4, p5 = os.pullEvent()
    if ev == "modem_message" then
      if p2 == RADIO_CHANNEL then acceptTel(p4, p5) end
    elseif ev == "cee_radio_state" then
      if p3 == "tel" then acceptTel(p4, p5) end
    elseif ev == "cee_radio" or ev == "radio_message" then
      if type(p4) == "table" then acceptTel(p4, p5)
      elseif type(p3) == "table" then acceptTel(p3, p4)
      elseif type(p2) == "table" then acceptTel(p2, p3) end
    end
  end
end

local function refreshLoop()
  while running do
    drawHeader()
    sleep(0.5)
  end
end

-- ---------- Command Input Loop ----------
local function splitWords(s)
  local out = {}
  for tok in string.gmatch(s, "%S+") do out[#out + 1] = tok end
  return out
end

local function inputLoop()
  local _, h = term.getSize()
  local promptRow = math.max(10, h)
  term.clear()
  drawHeader()
  sendCmd({ cmd = "ping" })

  while running do
    term.setCursorPos(1, promptRow)
    term.clearLine()
    term.write("> ")
    local line = read(nil, cmdHistory)
    if not line then break end
    line = line:match("^%s*(.-)%s*$")
    if #line > 0 then
      cmdHistory[#cmdHistory + 1] = line
      local p = splitWords(line)
      local c = string.lower(p[1] or "")

      -- Shortcut: typing "<x> <z> [y]" directly
      if tonumber(p[1]) and tonumber(p[2]) then
        local x, z, y = tonumber(p[1]), tonumber(p[2]), tonumber(p[3])
        sendCmd({ cmd = "goto", x = x, z = z, y = y })
        statusMsg = string.format("Sent GOTO X=%.1f Z=%.1f%s", x, z, y and (" Y=" .. y) or "")
      elseif c == "go" or c == "goto" or c == "fly" then
        local x, z, y = tonumber(p[2]), tonumber(p[3]), tonumber(p[4])
        if x and z then
          sendCmd({ cmd = "goto", x = x, z = z, y = y })
          statusMsg = string.format("Sent GOTO X=%.1f Z=%.1f%s", x, z, y and (" Y=" .. y) or "")
        else
          statusMsg = "Usage: go <x> <z> [y]"
        end
      elseif c == "y" or c == "alt" then
        local v = p[2]
        if v and (v:sub(1, 1) == "+" or v:sub(1, 1) == "-") and tonumber(v) then
          sendCmd({ cmd = "alt", dy = tonumber(v) })
          statusMsg = "Sent ALT " .. v .. "m"
        elseif tonumber(v) then
          sendCmd({ cmd = "alt", y = tonumber(v) })
          statusMsg = "Sent ALT Y=" .. v
        else
          statusMsg = "Usage: y <height>  or  y +5 / y -5"
        end
      elseif (c:sub(1, 1) == "+" or c:sub(1, 1) == "-") and tonumber(c) then
        sendCmd({ cmd = "alt", dy = tonumber(c) })
        statusMsg = "Sent ALT " .. c .. "m"
      elseif c == "fire" or c == "f" or c == "shoot" then
        sendCmd({ cmd = "fire" })
        statusMsg = "FIRE COMMAND SENT!"
      elseif c == "follow" or c == "fl" then
        local onArg = nil
        if p[2] == "on" or p[2] == "1" then onArg = true
        elseif p[2] == "off" or p[2] == "0" then onArg = false end
        sendCmd({ cmd = "follow", on = onArg })
        statusMsg = "Sent FOLLOW toggle"
      elseif c == "land" or c == "l" then
        sendCmd({ cmd = "land" })
        statusMsg = "Sent LAND (Red Wool)"
      elseif c == "hold" or c == "h" then
        sendCmd({ cmd = "hold" })
        statusMsg = "Sent HOLD position"
      elseif c == "yaw" then
        local d = tonumber(p[2])
        if d then
          sendCmd({ cmd = "yaw", deg = d })
          statusMsg = "Sent YAW " .. d .. " deg"
        else
          statusMsg = "Usage: yaw <degrees>"
        end
      elseif c == "stop" or c == "kill" then
        sendCmd({ cmd = "stop" })
        statusMsg = "EMERGENCY STOP SENT!"
      elseif c == "ping" then
        sendCmd({ cmd = "ping" })
        statusMsg = "Ping sent..."
      elseif c == "help" or c == "?" then
        statusMsg = "go X Z [Y] | y H | fire | land | follow | hold | stop"
      elseif c == "exit" or c == "quit" then
        running = false
        break
      else
        statusMsg = "Unknown cmd: " .. c .. " (type 'help')"
      end
      drawHeader()
    end
  end
end

local ok, err = pcall(function()
  parallel.waitForAny(rxLoop, refreshLoop, inputLoop)
end)

term.clear()
term.setCursorPos(1, 1)
print("Orbital Control closed.")
if not ok then print("Error: " .. tostring(err)) end
