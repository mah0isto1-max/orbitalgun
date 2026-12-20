-- ============================================================================
-- control.lua (v5.2) — Tactical HUD + Autonomous Parabolic Dish Auto-Tracker
-- Hardware on Ground Control Computer:
--   - Signal 1 (Pin 1) : CEE Radio Modem (cee_radio) -> Channel 77
--   - Signal 2 (Pin 2) : Horizontal Controller (YawController / RSC)
--   - Left side        : Vertical Controller (PitchController / RSC)
--
-- Features:
--   - Autonomous Dish Tracking via radio.getLastAim() / getLastBearing()
--     (needs NOTHING from the other side — works purely from RF bearing!)
--   - Auto-Scan sweep when signal is lost until lock is re-acquired
--   - Clean color-coded HUD: Signal Quality %, Fuel bars, Power, Mode, Pos/Goal
--   - Clickable Quick-Action Buttons + Command Prompt
-- ============================================================================

local VERSION       = "5.7"
local RADIO_CHANNEL = 77
local RADIO_PIN     = 1      -- Signal 1: Radio Modem
local YAW_PIN       = 2      -- Signal 2: Horizontal (Yaw) Controller
local PITCH_SIDE    = "left" -- Left side: Vertical (Pitch) Controller
local MAX_TANK_MB   = 48000  -- reference tank size for fuel bars

-- ---------- Diagnostic Logger (control.log) ----------
local logFile = fs.open("control.log", "w")
local function logLine(s)
  if logFile then logFile.writeLine(string.format("[%.2f] %s", os.clock(), tostring(s))) end
end
local function flushLog()
  if logFile then logFile.flush() end
end
local function listMethods(dev)
  if type(dev) ~= "table" then return "nil" end
  local m = {}
  for k, v in pairs(dev) do
    if type(v) == "function" then m[#m + 1] = tostring(k) end
  end
  table.sort(m)
  return table.concat(m, ",")
end

logLine("=== ORBITAL CONTROL v" .. VERSION .. " | PC ID: " .. tostring(os.getComputerID()) .. " ===")
for _, name in ipairs(peripheral.getNames()) do
  local dev = peripheral.wrap(name)
  logLine(string.format("SIDE %-8s type=%s methods=[%s]",
    name, tostring(peripheral.getType(name)), listMethods(dev)))
end
if cee then
  local okC, pinCnt = pcall(cee.getSignalCount)
  local maxPins = (okC and tonumber(pinCnt)) or 8
  local okV, volts = pcall(cee.getPowerVoltage)
  logLine(string.format("CEE Pwr=%sV pins=%d", okV and string.format("%.1f", tonumber(volts) or 0) or "nil", maxPins))
  for pin = 1, maxPins do
    local okHP, hasP = pcall(cee.hasPeripheral, pin)
    local _, pt = pcall(cee.getPeripheralType, pin)
    if okHP and hasP then
      local okG, dev = pcall(cee.getPeripheral, pin)
      logLine(string.format("PIN %d         type=%s methods=[%s]",
        pin, tostring(pt), okG and listMethods(dev) or "ERR"))
    else
      logLine(string.format("PIN %d         hasPeriph=false", pin))
    end
  end
end
flushLog()

-- Dish Auto-Track tuning
local AIM_DEADBAND_DEG = 1.5   -- deg: don't jitter if within 1.5 deg
local AIM_GAIN         = 0.70  -- proportional step fraction (smooth, no overshoot)
local AIM_MAX_STEP_DEG = 25.0  -- max deg adjustment per update
local PITCH_MIN_DEG    = -15.0
local PITCH_MAX_DEG    = 85.0
local SCAN_AFTER_SEC   = 4.0   -- start sweeping if no signal for >4s

-- ---------- Helpers ----------
local function clamp(v, lo, hi)
  if v < lo then return lo elseif v > hi then return hi end
  return v
end

local function wrap180(deg)
  while deg > 180 do deg = deg - 360 end
  while deg < -180 do deg = deg + 360 end
  return deg
end

-- ---------- Auto-detect Radio, Yaw Controller (Pin 2), Pitch Controller (Left) ----------
local radioDev, radioKind, radioLoc = nil, "NONE", "-"
local yawDev, yawKind, yawLoc       = nil, "NONE", "-"
local pitchDev, pitchKind, pitchLoc = nil, "NONE", "-"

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

local function classifyCtrl(dev)
  if type(dev) ~= "table" then return nil end
  if type(dev.setAngle) == "function" then return "ANGLE" end
  if type(dev.rotate) == "function" and type(dev.isRunning) == "function" then return "GEAR" end
  if type(dev.setTargetSpeed) == "function" then return "SPEED" end
  return nil
end

-- 1) Priority bindings on user's exact ports: Pin 1 (Radio), Pin 2 (Yaw), Left (Pitch)
if cee then
  local ok1, h1 = pcall(cee.hasPeripheral, RADIO_PIN)
  if ok1 and h1 then
    local _, pt = pcall(cee.getPeripheralType, RADIO_PIN)
    local okG, dev = pcall(cee.getPeripheral, RADIO_PIN)
    if okG then tryBindRadio(dev, pt, "pin" .. RADIO_PIN) end
  end
  local ok2, h2 = pcall(cee.hasPeripheral, YAW_PIN)
  if ok2 and h2 then
    local okG, dev = pcall(cee.getPeripheral, YAW_PIN)
    local k = okG and classifyCtrl(dev)
    if k then yawDev, yawKind, yawLoc = dev, k, "pin" .. YAW_PIN end
  end
end

do
  local devL = peripheral.wrap(PITCH_SIDE)
  local k = classifyCtrl(devL)
  if k then pitchDev, pitchKind, pitchLoc = devL, k, PITCH_SIDE end
end

-- 2) Fallback scan on all sides & CEE pins if anything wasn't found on default port
for _, name in ipairs(peripheral.getNames()) do
  local dev = peripheral.wrap(name)
  local pt = string.lower(tostring(peripheral.getType(name) or ""))
  tryBindRadio(dev, pt, name)
  if not yawDev and pt:find("yaw") and classifyCtrl(dev) then
    yawDev, yawKind, yawLoc = dev, classifyCtrl(dev), name
  elseif not pitchDev and pt:find("pitch") and classifyCtrl(dev) then
    pitchDev, pitchKind, pitchLoc = dev, classifyCtrl(dev), name
  end
end
if cee then
  local okC, pinCnt = pcall(cee.getSignalCount)
  local maxPins = (okC and tonumber(pinCnt)) or 8
  for pin = 1, maxPins do
    local okHP, hasP = pcall(cee.hasPeripheral, pin)
    if okHP and hasP then
      local _, pt = pcall(cee.getPeripheralType, pin)
      local pts = string.lower(tostring(pt or ""))
      local okG, dev = pcall(cee.getPeripheral, pin)
      if okG then
        tryBindRadio(dev, pts, "pin" .. pin)
        if not yawDev and pts:find("yaw") and classifyCtrl(dev) then
          yawDev, yawKind, yawLoc = dev, classifyCtrl(dev), "pin" .. pin
        elseif not pitchDev and pts:find("pitch") and classifyCtrl(dev) then
          pitchDev, pitchKind, pitchLoc = dev, classifyCtrl(dev), "pin" .. pin
        end
      end
    end
  end
end

if not radioDev then
  logLine("FATAL: No Radio/Modem found!")
  flushLog()
  if logFile then logFile.close() end
  error("No Radio/Modem found on Pin 1 or any side! Check power (>=110V) and cables.")
end

logLine(string.format("BOUND: radio=%s(%s) | yaw=%s(%s) | pitch=%s(%s)",
  radioKind, radioLoc, yawKind, yawLoc, pitchKind, pitchLoc))
if radioKind == "CEE_RADIO" then
  local function g(fn) if fn then local ok, v = pcall(fn); return ok and tostring(v) or ("ERR:"..tostring(v)) end return "-" end
  logLine(string.format("CEE_RADIO status: isOn=%s canTx=%s hasTx=%s hasRx=%s ch=%s lvl=%s/%s range=%s err=%s",
    g(radioDev.isOn), g(radioDev.canTransmit), g(radioDev.hasTransmitAntenna), g(radioDev.hasReceiveAntenna),
    g(radioDev.getChannel), g(radioDev.getLevel), g(radioDev.getMaxLevel), g(radioDev.getRange), g(radioDev.getLastError)))
end
flushLog()

-- ---------- Dish Controller Helpers ----------
local dish = {
  autoTrack   = (yawDev ~= nil or pitchDev ~= nil),
  scanning    = false,
  yawCmd      = 0.0,
  pitchCmd    = 25.0,
  yawSign     = 1.0,  -- flip via 'invy' if horizontal axis is inverted
  pitchSign   = -1.0, -- inverted by default (flip via 'invp' if needed)
  yawOffset   = 0.0,  -- adjust via 'offy <deg>' (only for ANGLE controllers)
  pitchOffset = 0.0,  -- adjust via 'offp <deg>' (only for ANGLE controllers)
  lastBrgY    = nil,
  lastBrgP    = nil,
  lastAimAt   = -999,
  scanYaw     = 0.0,
  scanIdx     = 1,
  scanPitches = { 25.0, 50.0, 5.0 },
}

-- Load saved dish calibration if present
if fs.exists("dish.cfg") then
  local f = fs.open("dish.cfg", "r")
  if f then
    local ok, cfg = pcall(textutils.unserialize, f.readAll())
    f.close()
    if ok and type(cfg) == "table" then
      if tonumber(cfg.yawSign)     then dish.yawSign     = tonumber(cfg.yawSign) end
      if tonumber(cfg.pitchSign)   then dish.pitchSign   = tonumber(cfg.pitchSign) end
      if tonumber(cfg.yawOffset)   then dish.yawOffset   = tonumber(cfg.yawOffset) end
      if tonumber(cfg.pitchOffset) then dish.pitchOffset = tonumber(cfg.pitchOffset) end
    end
  end
end

local function saveDishCfg()
  local f = fs.open("dish.cfg", "w")
  if f then
    f.write(textutils.serialize({
      yawSign = dish.yawSign, pitchSign = dish.pitchSign,
      yawOffset = dish.yawOffset, pitchOffset = dish.pitchOffset,
    }))
    f.close()
  end
end

local function readCtrlAngle(dev, kind, fallback)
  if dev and kind == "ANGLE" and dev.getAngle then
    local ok, a = pcall(dev.getAngle)
    if ok and tonumber(a) then return tonumber(a) end
  end
  return fallback
end

local function setDishAngles(yawDeg, pitchDeg)
  if yawDeg ~= nil then
    local targetY = yawDeg % 360
    if yawDev and yawKind == "ANGLE" then
      dish.yawCmd = targetY
      local ok, err = pcall(yawDev.setAngle, dish.yawCmd)
      if not ok then logLine("YAW setAngle ERR: " .. tostring(err)); flushLog() end
    elseif yawDev and yawKind == "GEAR" then
      local okR, busy = pcall(yawDev.isRunning)
      if okR and not busy then
        local delta = wrap180(targetY - dish.yawCmd)
        local steps = math.floor(math.abs(delta) + 0.5)
        if steps >= 1 then
          local dir = (delta >= 0) and 1 or -1
          local ok, err = pcall(yawDev.rotate, steps, dir)
          if ok then
            dish.yawCmd = (dish.yawCmd + dir * steps) % 360
            logLine(string.format("GEAR YAW rotate(%d, %d) -> %.1f", steps, dir, dish.yawCmd))
            flushLog()
          else
            logLine("YAW rotate ERR: " .. tostring(err)); flushLog()
          end
        end
      end
    else
      dish.yawCmd = targetY
    end
  end
  if pitchDeg ~= nil then
    local targetP = clamp(pitchDeg, PITCH_MIN_DEG, PITCH_MAX_DEG)
    if pitchDev and pitchKind == "ANGLE" then
      dish.pitchCmd = targetP
      local ok, err = pcall(pitchDev.setAngle, dish.pitchCmd)
      if not ok then logLine("PITCH setAngle ERR: " .. tostring(err)); flushLog() end
    elseif pitchDev and pitchKind == "GEAR" then
      local okR, busy = pcall(pitchDev.isRunning)
      if okR and not busy then
        local delta = targetP - dish.pitchCmd
        local steps = math.floor(math.abs(delta) + 0.5)
        if steps >= 1 then
          local dir = (delta >= 0) and 1 or -1
          local ok, err = pcall(pitchDev.rotate, steps, dir)
          if ok then
            dish.pitchCmd = clamp(dish.pitchCmd + dir * steps, PITCH_MIN_DEG, PITCH_MAX_DEG)
            logLine(string.format("GEAR PITCH rotate(%d, %d) -> %.1f", steps, dir, dish.pitchCmd))
            flushLog()
          else
            logLine("PITCH rotate ERR: " .. tostring(err)); flushLog()
          end
        end
      end
    else
      dish.pitchCmd = targetP
    end
  end
end

-- Initialize dish angles from current controller readings (GEAR starts at 0,0)
dish.yawCmd   = (yawKind == "ANGLE") and readCtrlAngle(yawDev, yawKind, 0.0) or 0.0
dish.pitchCmd = (pitchKind == "ANGLE") and readCtrlAngle(pitchDev, pitchKind, 25.0) or 0.0

-- ---------- Theme ----------
local isColor  = term.isColor and term.isColor() or false
local C_BG     = colors.black
local C_PANEL  = isColor and colors.gray or colors.black
local C_HDR_BG = isColor and colors.blue or colors.white
local C_HDR_FG = isColor and colors.white or colors.black
local C_TEXT   = colors.white
local C_DIM    = isColor and colors.lightGray or colors.white
local C_CYAN   = isColor and colors.cyan or colors.white
local C_GREEN  = isColor and colors.lime or colors.white
local C_YELLOW = isColor and colors.yellow or colors.white
local C_ORANGE = isColor and colors.orange or colors.white
local C_RED    = isColor and colors.red or colors.white

local function setCol(fg, bg)
  term.setTextColor(fg or C_TEXT)
  term.setBackgroundColor(bg or C_BG)
end

-- ---------- State ----------
local running    = true
local seq        = math.floor(os.epoch("utc") % 100000)
local tel        = nil
local lastTelAt  = -999
local lastDist   = nil
local lastMargin = nil
local statusMsg  = "Ready. Dish auto-track " .. (dish.autoTrack and "ON" or "OFF") .. "."
local statusCol  = C_DIM
local cmdHistory = {}
local buttons    = {}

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
    if not ok then setStatus("TX ERR: " .. tostring(res), C_RED) end
  else
    pcall(radioDev.transmit, RADIO_CHANNEL, RADIO_CHANNEL, cmdTable)
  end
end

-- ---------- Signal Quality Calculation ----------
local function getSignalInfo()
  local age = os.clock() - math.max(lastTelAt, dish.lastAimAt)
  if not tel and dish.lastAimAt < 0 then
    return 0, "NO SIG", C_RED
  end
  if age > 4.0 then
    return 0, "LOST", C_RED
  end

  local q = 100
  if age > 1.2 then
    q = q - math.floor((age - 1.2) * 35)
  end
  if lastMargin ~= nil then
    local mq = clamp(math.floor(30 + lastMargin * 3.5), 10, 100)
    q = math.min(q, mq)
  elseif lastDist ~= nil and lastDist > 0 then
    local dq = clamp(math.floor(100 - (lastDist / 384.0) * 65), 20, 100)
    q = math.min(q, dq)
  end

  q = clamp(q, 0, 100)
  local col = (q >= 75) and C_GREEN or ((q >= 40) and C_YELLOW or C_RED)
  return q, string.format("%d%%", q), col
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

    -- Row 2: Mode + Attitude
    term.setCursorPos(2, 2)
    setCol(C_DIM, C_BG); term.write("MODE  ")
    setCol(C_BG, modeCol); term.write(" " .. mode .. " ")
    setCol(C_DIM, C_BG); term.write("  Tilt:")
    setCol((tonumber(tel.tilt) or 0) > 5 and C_YELLOW or C_TEXT, C_BG)
    term.write(string.format("%.1f", tonumber(tel.tilt) or 0))
    if not compact then
      setCol(C_DIM, C_BG); term.write("  Yaw:")
      setCol(C_TEXT, C_BG); term.write(string.format("%d", tonumber(tel.yaw) or 0))
    end

    -- Row 3: Current Position
    term.setCursorPos(2, 3)
    setCol(C_DIM, C_BG); term.write("POS   ")
    setCol(C_TEXT, C_BG)
    term.write(string.format("X:%-6.1f Y:%-5.1f Z:%-6.1f",
      tonumber(tel.x) or 0, tonumber(tel.y) or 0, tonumber(tel.z) or 0))

    -- Row 4: Target Position
    local hDist = tonumber(tel.hDist) or 0
    term.setCursorPos(2, 4)
    setCol(C_DIM, C_BG); term.write("GOAL  ")
    setCol(C_CYAN, C_BG)
    term.write(string.format("X:%-6.1f Y:%-5.1f Z:%-6.1f",
      tonumber(tel.tx) or 0, tonumber(tel.ty) or 0, tonumber(tel.tz) or 0))
    if not compact then
      setCol(hDist < 0.5 and C_GREEN or C_YELLOW, C_BG)
      term.write(hDist < 0.5 and " [OK]" or string.format(" (%.0fm)", hDist))
    end

    -- Row 5: Fuel Bars
    local fL = tonumber(tel.fuelL) or 0
    local fR = tonumber(tel.fuelR) or 0
    local pL = clamp(fL / MAX_TANK_MB * 100, 0, 100)
    local pR = clamp(fR / MAX_TANK_MB * 100, 0, 100)
    local colL = (fL < 3000) and C_RED or ((fL < 10000) and C_YELLOW or C_GREEN)
    local colR = (fR < 3000) and C_RED or ((fR < 10000) and C_YELLOW or C_GREEN)
    term.setCursorPos(2, 5)
    setCol(C_DIM, C_BG); term.write("FUEL  L[")
    setCol(colL, C_BG); term.write(makeBar(pL, compact and 4 or 7))
    setCol(C_DIM, C_BG); term.write(string.format("]%2.0fk R[", fL / 1000))
    setCol(colR, C_BG); term.write(makeBar(pR, compact and 4 or 7))
    setCol(C_DIM, C_BG); term.write(string.format("]%2.0fk", fR / 1000))

    -- Row 6: Power + Cannon + Clearance
    term.setCursorPos(2, 6)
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
    term.setCursorPos(2, 3)
    setCol(C_YELLOW, C_BG)
    term.write(dish.scanning and "Scanning sky for signal (Ch " .. RADIO_CHANNEL .. ")..."
      or ("Waiting for signal on Ch " .. RADIO_CHANNEL .. "..."))
    term.setCursorPos(2, 5)
    setCol(C_DIM, C_BG)
    term.write("Radio:" .. radioLoc .. " Yaw:" .. yawLoc .. " Pitch:" .. pitchLoc)
  end

  -- Row 8: Dish Auto-Tracker Status
  term.setCursorPos(2, 8)
  setCol(C_DIM, C_BG); term.write("DISH  ")
  if not yawDev and not pitchDev then
    setCol(C_DIM, C_BG); term.write("No controllers (Pin2/Left)")
  else
    local dTag = not dish.autoTrack and "MAN" or (dish.scanning and "SCAN" or "LOCK")
    local dCol = not dish.autoTrack and C_DIM or (dish.scanning and C_YELLOW or C_GREEN)
    setCol(C_BG, dCol); term.write(" " .. dTag .. " ")
    setCol(C_TEXT, C_BG)
    term.write(string.format(" Y:%3.0f P:%+3.0f", dish.yawCmd, dish.pitchCmd))
    if dish.lastBrgY and not compact then
      setCol(C_DIM, C_BG)
      term.write(string.format(" (brg %.0f/%+.0f)", dish.lastBrgY, dish.lastBrgP or 0))
    end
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
        buttons[#buttons + 1] = { x1 = x, x2 = x + #lbl - 1, y = row, action = b[4] }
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
    { dish.autoTrack and "TRK:ON" or "TRK:OF",
      dish.autoTrack and C_GREEN or C_PANEL,
      dish.autoTrack and C_BG or C_DIM,
      function()
        dish.autoTrack = not dish.autoTrack
        dish.scanning = false
        setStatus("Dish Auto-Track: " .. (dish.autoTrack and "ON" or "OFF"), C_CYAN)
      end
    },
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
  term.write(compact and "X Z [Y] | offy D | invy/p"
    or "Cmd: X Z [Y] | y 60 | offy 90 | invy | invp | exit")

  setCol(C_TEXT, C_BG)
  term.setCursorPos(cx, cy)
end

-- ---------- Autonomous Dish Auto-Track & Sweep Coroutine ----------
local function dishTrackLoop()
  local lastScanStepAt = -999
  local lastGearYawAt  = -999
  local lastGearPitchAt = -999
  local lastStateTick  = -1
  local logTick        = 0

  while running do
    local now = os.clock()
    logTick = logTick + 1

    -- 1) Poll CEE Radio states() so telemetry & signal freshness stay alive even when cannon hovers still!
    if radioKind == "CEE_RADIO" and radioDev.states then
      local okSt, list = pcall(radioDev.states)
      if okSt and type(list) == "table" then
        for _, entry in ipairs(list) do
          if type(entry) == "table" and entry.key == "tel" and type(entry.value) == "table" then
            local t = tonumber(entry.tick) or 0
            if t ~= lastStateTick then
              lastStateTick = t
              tel = entry.value
              lastTelAt = now
              if tonumber(entry.distance) and tonumber(entry.distance) > 0 then
                lastDist = tonumber(entry.distance)
              end
              if tonumber(entry.margin) then
                lastMargin = tonumber(entry.margin)
              end
            end
          end
        end
      end
    end

    -- 2) Read RF bearing relative to the dish on the Sable bearing!
    if radioKind == "CEE_RADIO" and radioDev.getLastBearing then
      local ok, by, bp, _, bd, bm = pcall(radioDev.getLastBearing)
      if ok and tonumber(by) and tonumber(bp) then
        dish.lastBrgY = tonumber(by)
        dish.lastBrgP = tonumber(bp)
        dish.lastAimAt = now
        if tonumber(bd) and tonumber(bd) > 0 then lastDist = tonumber(bd) end
        if tonumber(bm) then lastMargin = tonumber(bm) end
      end
      if logTick % 15 == 1 then
        logLine(string.format("TRACK: errY=%.1f errP=%.1f dist=%s m=%s | scan=%s | Y=%.1f P=%.1f",
          dish.lastBrgY and wrap180(dish.lastBrgY) or 0,
          dish.lastBrgP or 0,
          tostring(lastDist), tostring(lastMargin),
          tostring(dish.scanning), dish.yawCmd, dish.pitchCmd))
        flushLog()
      end
    end

    if dish.autoTrack and (yawDev or pitchDev) then
      if dish.lastBrgY and dish.lastBrgP and not dish.scanning then
        -- === SMOOTH CLOSED-LOOP RELATIVE TRACKING ===
        -- On a rotating Sable bearing, wrap180(brgY) and brgP are the angular errors to the target!
        local errY = wrap180(dish.lastBrgY)
        local errP = clamp(dish.lastBrgP, -85.0, 85.0)

        -- Horizontal (Yaw) axis
        if yawDev and yawKind == "GEAR" then
          local okR, busy = pcall(yawDev.isRunning)
          if okR and not busy and (now - lastGearYawAt) >= 0.45 and math.abs(errY) > 2.0 then
            local step = clamp(dish.yawSign * errY * 0.60, -18.0, 18.0)
            local deg = math.floor(math.abs(step) + 0.5)
            if deg >= 1 then
              local dir = (step >= 0) and 1 or -1
              local ok, err = pcall(yawDev.rotate, deg, dir)
              if ok then
                dish.yawCmd = (dish.yawCmd + dir * deg) % 360
                lastGearYawAt = now
                logLine(string.format("GEAR YAW err=%.1f -> rotate(%d, %d) | Y=%.0f", errY, deg, dir, dish.yawCmd))
                flushLog()
              end
            end
          end
        elseif yawDev and yawKind == "ANGLE" then
          local goalY = (dish.yawOffset + dish.yawSign * dish.lastBrgY) % 360.0
          if math.abs(wrap180(goalY - dish.yawCmd)) > 0.5 then setDishAngles(goalY, nil) end
        elseif yawDev and yawKind == "SPEED" then
          local rpm = (math.abs(errY) > 2.0) and clamp(dish.yawSign * errY * 0.7, -32, 32) or 0
          pcall(yawDev.setTargetSpeed, rpm)
        end

        -- Vertical (Pitch) axis
        if pitchDev and pitchKind == "GEAR" then
          local okR, busy = pcall(pitchDev.isRunning)
          if okR and not busy and (now - lastGearPitchAt) >= 0.45 and math.abs(errP) > 2.0 then
            local step = clamp(dish.pitchSign * errP * 0.60, -14.0, 14.0)
            local deg = math.floor(math.abs(step) + 0.5)
            if deg >= 1 then
              local dir = (step >= 0) and 1 or -1
              local ok, err = pcall(pitchDev.rotate, deg, dir)
              if ok then
                dish.pitchCmd = clamp(dish.pitchCmd + dir * deg, -90.0, 90.0)
                lastGearPitchAt = now
                logLine(string.format("GEAR PITCH err=%.1f -> rotate(%d, %d) | P=%.0f", errP, deg, dir, dish.pitchCmd))
                flushLog()
              end
            end
          end
        elseif pitchDev and pitchKind == "ANGLE" then
          local goalP = clamp(dish.pitchOffset + dish.pitchSign * dish.lastBrgP, PITCH_MIN_DEG, PITCH_MAX_DEG)
          if math.abs(goalP - dish.pitchCmd) > 0.5 then setDishAngles(nil, goalP) end
        elseif pitchDev and pitchKind == "SPEED" then
          local rpm = (math.abs(errP) > 2.0) and clamp(dish.pitchSign * errP * 0.7, -24, 24) or 0
          pcall(pitchDev.setTargetSpeed, rpm)
        end

      elseif not dish.lastBrgY or dish.scanning then
        -- === AUTO-SCAN SWEEP (only when no signal yet or manual 'scan') ===
        dish.scanning = true
        if (now - lastScanStepAt) >= 1.20 then
          lastScanStepAt = now
          dish.scanYaw = (dish.scanYaw + 35.0) % 360.0
          if dish.scanYaw < 35.0 then
            dish.scanIdx = (dish.scanIdx % #dish.scanPitches) + 1
          end
          if yawKind == "ANGLE" or pitchKind == "ANGLE" or yawKind == "GEAR" or pitchKind == "GEAR" then
            setDishAngles(dish.scanYaw, dish.scanPitches[dish.scanIdx])
          end
          if yawDev and yawKind == "SPEED" then pcall(yawDev.setTargetSpeed, 16) end
          if pitchDev and pitchKind == "SPEED" then pcall(pitchDev.setTargetSpeed, 0) end
          sendCmd({ cmd = "ping" })
        end
        if dish.lastBrgY and (now - lastTelAt) < 2.0 then
          dish.scanning = false
        end
      end
    else
      if yawDev and yawKind == "SPEED" then pcall(yawDev.setTargetSpeed, 0) end
      if pitchDev and pitchKind == "SPEED" then pcall(pitchDev.setTargetSpeed, 0) end
    end

    sleep(0.20)
  end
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

-- ---------- Mouse Click Coroutine ----------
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
          setStatus("Cannon Yaw -> " .. d .. " deg", C_CYAN)
        else
          setStatus("Usage: yaw <deg>", C_YELLOW)
        end
      elseif c == "aim" then
        local dy, dp = tonumber(p[2]), tonumber(p[3])
        if dy then
          dish.autoTrack = false
          dish.scanning = false
          setDishAngles(dy, dp)
          setStatus(string.format("Manual Dish -> Y:%.0f P:%.0f", dish.yawCmd, dish.pitchCmd), C_CYAN)
        else
          setStatus("Usage: aim <yaw> [pitch]", C_YELLOW)
        end
      elseif c == "invy" then
        dish.yawSign = -dish.yawSign
        saveDishCfg()
        setStatus("Dish Yaw sign=" .. (dish.yawSign > 0 and "+1" or "-1") .. " (saved)", C_YELLOW)
      elseif c == "invp" then
        dish.pitchSign = -dish.pitchSign
        saveDishCfg()
        setStatus("Dish Pitch sign=" .. (dish.pitchSign > 0 and "+1" or "-1") .. " (saved)", C_YELLOW)
      elseif c == "offy" then
        local d = tonumber(p[2])
        if d then
          dish.yawOffset = d
          saveDishCfg()
          setStatus("Dish Yaw offset=" .. d .. " deg (saved)", C_YELLOW)
        else
          setStatus("Usage: offy <deg> (e.g. 0, 90, 180, -90)", C_YELLOW)
        end
      elseif c == "zero" then
        dish.yawCmd = 0.0
        dish.pitchCmd = 0.0
        setStatus("Dish zeroed at current pos (Y=0 P=0)", C_GREEN)
      elseif c == "offp" then
        local d = tonumber(p[2])
        if d then
          dish.pitchOffset = d
          saveDishCfg()
          setStatus("Dish Pitch offset=" .. d .. " deg (saved)", C_YELLOW)
        else
          setStatus("Usage: offp <deg>", C_YELLOW)
        end
      elseif c == "track" then
        dish.autoTrack = not dish.autoTrack
        dish.scanning = false
        setStatus("Dish Auto-Track: " .. (dish.autoTrack and "ON" or "OFF"), C_CYAN)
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
  parallel.waitForAny(rxLoop, dishTrackLoop, clickLoop, refreshLoop, inputLoop)
end)

if yawDev and yawKind == "SPEED" then pcall(yawDev.setTargetSpeed, 0) end
if pitchDev and pitchKind == "SPEED" then pcall(pitchDev.setTargetSpeed, 0) end
logLine("=== CONTROL END ok=" .. tostring(ok) .. " err=" .. tostring(err) .. " ===")
flushLog()
if logFile then logFile.close() end
setCol(C_TEXT, C_BG)
term.clear()
term.setCursorPos(1, 1)
print("Orbital Control closed.")
if not ok then print("Error: " .. tostring(err)) end
