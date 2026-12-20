-- ============================================================================
-- control.lua (v5.1) — Tactical HUD & Remote Console for Orbital Cannon
-- Features:
--   - Clean color-coded HUD (works on CC Advanced / Standard / Pocket / CEE)
--   - Real-time Signal Quality meter (RF margin / distance / link freshness)
--   - Visual Fuel bars, Power, Mode badge, Position / Target / Attitude
--   - Clickable Quick-Action Buttons ([FIRE!] [LAND] [FOLLOW] [HOLD] [Y+-5] [STOP])
--   - Command prompt for coordinates & manual commands (with Up/Down history)
-- ============================================================================

local VERSION       = "5.1"
local RADIO_CHANNEL = 77
local MAX_TANK_MB   = 48000 -- reference tank size for fuel bars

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

-- ---------- Theme & Helpers ----------
local isColor = term.isColor and term.isColor() or false
local C_BG      = colors.black
local C_PANEL   = isColor and colors.gray or colors.black
local C_HDR_BG  = isColor and colors.blue or colors.white
local C_HDR_FG  = isColor and colors.white or colors.black
local C_TEXT    = colors.white
local C_DIM     = isColor and colors.lightGray or colors.white
local C_CYAN    = isColor and colors.cyan or colors.white
local C_GREEN   = isColor and colors.lime or colors.white
local C_YELLOW  = isColor and colors.yellow or colors.white
local C_ORANGE  = isColor and colors.orange or colors.white
local C_RED     = isColor and colors.red or colors.white
local C_DARKRED = isColor and colors.red or colors.white

local function setCol(fg, bg)
  term.setTextColor(fg or C_TEXT)
  term.setBackgroundColor(bg or C_BG)
end

local function clamp(v, lo, hi)
  if v < lo then return lo elseif v > hi then return hi end
  return v
end

-- ---------- State ----------
local running    = true
local seq        = math.floor(os.epoch("utc") % 100000)
local tel        = nil
local lastTelAt  = -999
local lastDist   = nil
local lastMargin = nil
local statusMsg  = "Ready. Click a button or enter X Z [Y]."
local statusCol  = C_DIM
local cmdHistory = {}
local buttons    = {} -- { x1, x2, y, label, bg, fg, action }

local function setStatus(msg, col)
  statusMsg = msg
  statusCol = col or C_CYAN
end

local function sendCmd(cmdTable)
  seq = seq + 1
  cmdTable.proto = "orbital_cmd"
  cmdTable.seq   = seq
  if radioKind == "CEE_RADIO" then
    local ok, res = pcall(radioDev.publish, "cmd", cmdTable)
    if not ok then setStatus("Ошибка TX: " .. tostring(res), C_RED) end
  else
    pcall(radioDev.transmit, RADIO_CHANNEL, RADIO_CHANNEL, cmdTable)
  end
end

-- ---------- Signal Quality Calculation ----------
local function getSignalInfo()
  if not tel then
    return 0, "NO SIG", C_RED
  end
  local age = os.clock() - lastTelAt
  if age > 4.0 then
    return 0, "LOST", C_RED
  end

  local q = 100
  -- Freshness penalty
  if age > 1.2 then
    q = q - math.floor((age - 1.2) * 35)
  end
  -- RF margin (CEE Radio) or distance factor (CC Modem)
  if lastMargin ~= nil then
    -- margin >= 20 -> 100%, margin 0 -> ~30%
    local mq = clamp(math.floor(30 + lastMargin * 3.5), 10, 100)
    q = math.min(q, mq)
  elseif lastDist ~= nil and lastDist > 0 then
    -- Wireless modem gentle falloff over 384m
    local dq = clamp(math.floor(100 - (lastDist / 384.0) * 65), 20, 100)
    q = math.min(q, dq)
  end

  q = clamp(q, 0, 100)
  local col = (q >= 75) and C_GREEN or ((q >= 40) and C_YELLOW or C_RED)
  local txt = string.format("%d%%", q)
  return q, txt, col
end

local function makeBar(pct, width)
  local filled = math.floor(clamp(pct, 0, 100) / 100 * width + 0.5)
  return string.rep("|", filled) .. string.rep(".", width - filled)
end

-- ---------- HUD Drawing (preserves input cursor!) ----------
local function drawHUD()
  local cx, cy = term.getCursorPos()
  local w, h = term.getSize()
  local compact = (w < 40)

  local function clearRow(row, bg)
    setCol(C_TEXT, bg or C_BG)
    term.setCursorPos(1, row)
    term.write(string.rep(" ", w))
  end

  -- 1) TOP HEADER BAR
  clearRow(1, C_HDR_BG)
  term.setCursorPos(2, 1)
  setCol(C_HDR_FG, C_HDR_BG)
  term.write(compact and "ORBITAL" or ("ORBITAL CANNON v" .. VERSION))

  local sigQ, sigTxt, sigCol = getSignalInfo()
  local bars = makeBar(sigQ, 5)
  local distStr = (lastDist and lastDist > 0) and string.format(" %.0fm", lastDist) or ""
  local rightText = string.format("[%s] %s%s ", bars, sigTxt, distStr)
  term.setCursorPos(math.max(1, w - #rightText + 1), 1)
  setCol(sigCol, C_HDR_BG)
  term.write(rightText)

  -- 2) TELEMETRY PANEL (Rows 2..8)
  for r = 2, 8 do clearRow(r, C_BG) end

  if tel then
    local mode = tostring(tel.mode or "?")
    local modeCol = C_GREEN
    if mode == "TRACK" or mode == "SRCH" then modeCol = C_CYAN
    elseif mode == "LAND" or mode == "LPAD" then modeCol = C_YELLOW
    elseif mode == "FLIP!" then modeCol = C_RED end

    -- Row 3: Mode + Attitude + Cannon status
    term.setCursorPos(2, 3)
    setCol(C_DIM, C_BG); term.write("MODE  ")
    setCol(C_BG, modeCol); term.write(" " .. mode .. " ")
    setCol(C_DIM, C_BG); term.write("  Tilt:")
    setCol((tonumber(tel.tilt) or 0) > 5 and C_YELLOW or C_TEXT, C_BG)
    term.write(string.format("%.1f", tonumber(tel.tilt) or 0))
    if not compact then
      setCol(C_DIM, C_BG); term.write("  Yaw:")
      setCol(C_TEXT, C_BG); term.write(string.format("%d", tonumber(tel.yaw) or 0))
    end

    -- Row 4: Current Position
    term.setCursorPos(2, 4)
    setCol(C_DIM, C_BG); term.write("POS   ")
    setCol(C_TEXT, C_BG)
    term.write(string.format("X:%-6.1f Y:%-5.1f Z:%-6.1f",
      tonumber(tel.x) or 0, tonumber(tel.y) or 0, tonumber(tel.z) or 0))

    -- Row 5: Target Position + Distance
    local hDist = tonumber(tel.hDist) or 0
    term.setCursorPos(2, 5)
    setCol(C_DIM, C_BG); term.write("GOAL  ")
    setCol(C_CYAN, C_BG)
    term.write(string.format("X:%-6.1f Y:%-5.1f Z:%-6.1f",
      tonumber(tel.tx) or 0, tonumber(tel.ty) or 0, tonumber(tel.tz) or 0))
    if not compact then
      setCol(hDist < 0.5 and C_GREEN or C_YELLOW, C_BG)
      term.write(hDist < 0.5 and " [OK]" or string.format(" (%.0fm)", hDist))
    end

    -- Row 6: Fuel Bars
    local fL = tonumber(tel.fuelL) or 0
    local fR = tonumber(tel.fuelR) or 0
    local pL = clamp(fL / MAX_TANK_MB * 100, 0, 100)
    local pR = clamp(fR / MAX_TANK_MB * 100, 0, 100)
    local colL = (fL < 3000) and C_RED or ((fL < 10000) and C_YELLOW or C_GREEN)
    local colR = (fR < 3000) and C_RED or ((fR < 10000) and C_YELLOW or C_GREEN)
    term.setCursorPos(2, 6)
    setCol(C_DIM, C_BG); term.write("FUEL  L[")
    setCol(colL, C_BG); term.write(makeBar(pL, compact and 4 or 7))
    setCol(C_DIM, C_BG); term.write(string.format("]%2.0fk R[", fL / 1000))
    setCol(colR, C_BG); term.write(makeBar(pR, compact and 4 or 7))
    setCol(C_DIM, C_BG); term.write(string.format("]%2.0fk", fR / 1000))

    -- Row 7: Power + Cannon + Clearance
    term.setCursorPos(2, 7)
    setCol(C_DIM, C_BG); term.write("PWR   ")
    local v = tonumber(tel.batV) or tonumber(tel.pwrV)
    setCol((v and v < 120) and C_RED or C_GREEN, C_BG)
    term.write(v and string.format("%.0fV", v) or "---")

    setCol(C_DIM, C_BG); term.write("   GUN: ")
    if tel.firing then
      setCol(C_TEXT, C_RED); term.write(" FIRING! ")
    elseif tel.fireRdy then
      setCol(C_GREEN, C_BG); term.write("READY")
      setCol(C_DIM, C_BG); term.write(" #" .. tostring(tel.shots or 0))
    else
      setCol(C_RED, C_BG); term.write("NONE")
    end

    if tel.clr and not compact then
      setCol(C_DIM, C_BG); term.write("  CLR:")
      setCol(C_YELLOW, C_BG); term.write(string.format("%.1fm", tonumber(tel.clr) or 0))
    end
  else
    term.setCursorPos(2, 4)
    setCol(C_YELLOW, C_BG)
    term.write("Waiting for cannon signal (Ch " .. RADIO_CHANNEL .. ")...")
    term.setCursorPos(2, 6)
    setCol(C_DIM, C_BG)
    term.write("Radio: " .. radioKind .. " (" .. radioLoc .. ")")
  end

  -- 3) SEPARATOR
  term.setCursorPos(1, 9)
  setCol(C_PANEL, C_BG)
  term.write(string.rep("-", w))

  -- 4) CLICKABLE QUICK-ACTION BUTTONS (Rows 10 & 12)
  clearRow(10, C_BG)
  clearRow(11, C_BG)
  clearRow(12, C_BG)
  buttons = {}

  local function addBtnRow(row, specs)
    local x = 2
    for _, b in ipairs(specs) do
      local lbl = " " .. b[1] .. " "
      if x + #lbl - 1 <= w then
        term.setCursorPos(x, row)
        setCol(b[3], b[2])
        term.write(lbl)
        buttons[#buttons + 1] = {
          x1 = x, x2 = x + #lbl - 1, y = row,
          action = b[4],
        }
        x = x + #lbl + 1
      end
    end
  end

  addBtnRow(10, {
    { "FIRE!",  C_RED,    C_TEXT, function() sendCmd({ cmd = "fire" });   setStatus("FIRE COMMAND SENT!", C_RED) end },
    { "LAND",   C_ORANGE, C_BG,   function() sendCmd({ cmd = "land" });   setStatus("Landing on Red Wool...", C_YELLOW) end },
    { "FOLLOW", C_CYAN,   C_BG,   function() sendCmd({ cmd = "follow" }); setStatus("Follow mode toggled", C_CYAN) end },
    { "HOLD",   C_GREEN,  C_BG,   function() sendCmd({ cmd = "hold" });   setStatus("Holding current X/Z", C_GREEN) end },
    { "STOP",   C_PANEL,  C_RED,  function() sendCmd({ cmd = "stop" });   setStatus("EMERGENCY STOP SENT!", C_RED) end },
  })

  addBtnRow(12, {
    { "Y +5",   C_PANEL,  C_TEXT, function() sendCmd({ cmd = "alt", dy = 5 });  setStatus("Altitude +5m", C_CYAN) end },
    { "Y -5",   C_PANEL,  C_TEXT, function() sendCmd({ cmd = "alt", dy = -5 }); setStatus("Altitude -5m", C_CYAN) end },
    { "Y=35",   C_PANEL,  C_TEXT, function() sendCmd({ cmd = "alt", y = 35 });  setStatus("Altitude -> 35m", C_CYAN) end },
    { "Y=60",   C_PANEL,  C_TEXT, function() sendCmd({ cmd = "alt", y = 60 });  setStatus("Altitude -> 60m", C_CYAN) end },
    { "PING",   C_PANEL,  C_DIM,  function() sendCmd({ cmd = "ping" });         setStatus("Ping sent...", C_DIM) end },
  })

  -- 5) STATUS LINE & PROMPT HINT
  local hintRow = math.max(15, h - 2)
  local statRow = hintRow - 1
  clearRow(statRow, C_BG)
  term.setCursorPos(2, statRow)
  setCol(statusCol, C_BG)
  term.write(statusMsg:sub(1, w - 2))

  clearRow(hintRow, C_BG)
  term.setCursorPos(2, hintRow)
  setCol(C_DIM, C_BG)
  term.write(compact and "X Z [Y] | y H | fire | exit" or "Cmd: X Z [Y] | y 60 | yaw 90 | fire | land | exit")

  setCol(C_TEXT, C_BG)
  term.setCursorPos(cx, cy)
end

-- ---------- Receiver Coroutine ----------
local function rxLoop()
  local function acceptTel(msg, dist, margin)
    if type(msg) == "table" and msg.proto == "orbital_tel" then
      tel = msg
      lastTelAt = os.clock()
      if tonumber(dist) then lastDist = tonumber(dist) end
      if tonumber(margin) then lastMargin = tonumber(margin) end
      drawHUD()
    end
  end

  while running do
    local ev, p1, p2, p3, p4, p5, p6 = os.pullEvent()
    if ev == "modem_message" then
      if p2 == RADIO_CHANNEL then acceptTel(p4, p5, nil) end
    elseif ev == "cee_radio_state" then
      if p3 == "tel" then acceptTel(p4, p5, p6) end
    elseif ev == "cee_radio" or ev == "radio_message" then
      if type(p4) == "table" then acceptTel(p4, p5, p6)
      elseif type(p3) == "table" then acceptTel(p3, p4, p5)
      elseif type(p2) == "table" then acceptTel(p2, p3, p4) end
    end
  end
end

-- ---------- Mouse Click Coroutine (Clickable Buttons!) ----------
local function clickLoop()
  while running do
    local _, _, mx, my = os.pullEvent("mouse_click")
    for _, b in ipairs(buttons) do
      if my == b.y and mx >= b.x1 and mx <= b.x2 then
        b.action()
        drawHUD()
        break
      end
    end
  end
end

local function refreshLoop()
  while running do
    drawHUD()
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
  local promptRow = h
  setCol(C_TEXT, C_BG)
  term.clear()
  drawHUD()
  sendCmd({ cmd = "ping" })

  while running do
    term.setCursorPos(1, promptRow)
    setCol(C_CYAN, C_BG)
    term.clearLine()
    term.write("> ")
    setCol(C_TEXT, C_BG)
    local line = read(nil, cmdHistory)
    if not line then break end
    line = line:match("^%s*(.-)%s*$")
    if #line > 0 then
      cmdHistory[#cmdHistory + 1] = line
      local p = splitWords(line)
      local c = string.lower(p[1] or "")

      if tonumber(p[1]) and tonumber(p[2]) then
        local x, z, y = tonumber(p[1]), tonumber(p[2]), tonumber(p[3])
        sendCmd({ cmd = "goto", x = x, z = z, y = y })
        setStatus(string.format("GOTO -> X:%.1f Z:%.1f%s", x, z, y and (" Y:" .. y) or ""), C_GREEN)
      elseif c == "go" or c == "goto" or c == "fly" then
        local x, z, y = tonumber(p[2]), tonumber(p[3]), tonumber(p[4])
        if x and z then
          sendCmd({ cmd = "goto", x = x, z = z, y = y })
          setStatus(string.format("GOTO -> X:%.1f Z:%.1f%s", x, z, y and (" Y:" .. y) or ""), C_GREEN)
        else
          setStatus("Usage: go <X> <Z> [Y]", C_YELLOW)
        end
      elseif c == "y" or c == "alt" then
        local v = p[2]
        if v and (v:sub(1, 1) == "+" or v:sub(1, 1) == "-") and tonumber(v) then
          sendCmd({ cmd = "alt", dy = tonumber(v) })
          setStatus("Altitude " .. v .. "m", C_CYAN)
        elseif tonumber(v) then
          sendCmd({ cmd = "alt", y = tonumber(v) })
          setStatus("Altitude -> " .. v .. "m", C_CYAN)
        else
          setStatus("Usage: y <alt> or y +5 / -5", C_YELLOW)
        end
      elseif (c:sub(1, 1) == "+" or c:sub(1, 1) == "-") and tonumber(c) then
        sendCmd({ cmd = "alt", dy = tonumber(c) })
        setStatus("Altitude " .. c .. "m", C_CYAN)
      elseif c == "fire" or c == "f" or c == "shoot" then
        sendCmd({ cmd = "fire" })
        setStatus("FIRE COMMAND SENT!", C_RED)
      elseif c == "follow" or c == "fl" then
        local onArg = nil
        if p[2] == "on" or p[2] == "1" then onArg = true
        elseif p[2] == "off" or p[2] == "0" then onArg = false end
        sendCmd({ cmd = "follow", on = onArg })
        setStatus("Follow mode toggled", C_CYAN)
      elseif c == "land" or c == "l" then
        sendCmd({ cmd = "land" })
        setStatus("Landing on Red Wool...", C_YELLOW)
      elseif c == "hold" or c == "h" then
        sendCmd({ cmd = "hold" })
        setStatus("Holding current X/Z", C_GREEN)
      elseif c == "yaw" then
        local d = tonumber(p[2])
        if d then
          sendCmd({ cmd = "yaw", deg = d })
          setStatus("Yaw -> " .. d .. " deg", C_CYAN)
        else
          setStatus("Usage: yaw <deg>", C_YELLOW)
        end
      elseif c == "stop" or c == "kill" then
        sendCmd({ cmd = "stop" })
        setStatus("EMERGENCY STOP SENT!", C_RED)
      elseif c == "ping" then
        sendCmd({ cmd = "ping" })
        setStatus("Ping sent...", C_DIM)
      elseif c == "exit" or c == "quit" then
        running = false
        break
      else
        setStatus("Unknown cmd: " .. c, C_YELLOW)
      end
      drawHUD()
    end
  end
end

local ok, err = pcall(function()
  parallel.waitForAny(rxLoop, clickLoop, refreshLoop, inputLoop)
end)

setCol(C_TEXT, C_BG)
term.clear()
term.setCursorPos(1, 1)
print("Orbital Control closed.")
if not ok then print("Error: " .. tostring(err)) end
