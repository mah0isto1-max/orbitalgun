-- ============================================================================
-- diag_tvc.lua — 2.5-second TVC Gimbal Sign & Response Diagnostic
-- Logs to diag_tvc.log:
--   Phase 1 (0.0-0.6s): Straight hover (0, 1, 0)
--   Phase 2 (0.6-1.6s): Both thrusters +Z gimbal (0, 0.94, +0.34)
--   Phase 3 (1.6-2.6s): Both thrusters -Z gimbal (0, 0.94, -0.34)
--   End: thrusters.release()
-- ============================================================================

local f = fs.open("diag_tvc.log", "w")
local function log(s) f.writeLine(s); f.flush() end
local function fv(v)
  if not v then return "nil" end
  return string.format("(%.3f,%.3f,%.3f)", v.x or 0, v.y or 0, v.z or 0)
end

pcall(thrusters.release)
local list = thrusters.list()
local t1, t2 = list[1], list[2]
if not t1 or not t2 then
  log("FATAL: need 2 thrusters, got " .. #list)
  f.close()
  error("Need 2 thrusters")
end

local mass = ship.getMass()
local grav = ship.getGravity("world")
local hoverEach = (mass * math.abs(grav.y or 11.0)) * 0.5
log(string.format("=== DIAG TVC | mass=%.2f hoverEach=%.1f ===", mass, hoverEach))
log("T1 id=" .. t1.id .. " pos=" .. fv(t1.position) .. " dir=" .. fv(t1.direction) .. " core=" .. tostring(t1.core))
log("T2 id=" .. t2.id .. " pos=" .. fv(t2.position) .. " dir=" .. fv(t2.direction) .. " core=" .. tostring(t2.core))

print("Running 2.5s TVC test...")
local ok, err = pcall(function()
  for step = 1, 15 do
    local phase, vec
    if step <= 3 then
      phase = "ZERO"
      vec = { x = 0, y = 1.0, z = 0 }
    elseif step <= 9 then
      phase = "PLUS_Z"
      vec = { x = 0, y = 0.94, z = 0.34 }
    else
      phase = "MINUS_Z"
      vec = { x = 0, y = 0.94, z = -0.34 }
    end

    local ok1, ret1 = pcall(thrusters.setVector, t1.id, vec, "local")
    local ok2, ret2 = pcall(thrusters.setVector, t2.id, vec, "local")
    pcall(thrusters.setAll, { [t1.id] = hoverEach, [t2.id] = hoverEach })

    local g1 = thrusters.get(t1.id)
    local g2 = thrusters.get(t2.id)
    local nf = thrusters.getNetForce("local")
    local nt = thrusters.getNetTorque("local")
    local angL = ship.getAngularVelocity("local")
    local velL = ship.getVelocity("local")

    log(string.format(
      "%02d %-7s | ret1=%s | curD1=%s curD2=%s | netF=%s netT=%s | angL=%s velL=%s",
      step, phase,
      ok1 and fv(ret1) or tostring(ret1),
      g1 and fv(g1.direction) or "nil",
      g2 and fv(g2.direction) or "nil",
      fv(nf), fv(nt), fv(angL), fv(velL)
    ))
  end
end)

pcall(thrusters.release)
log("=== END ok=" .. tostring(ok) .. " err=" .. tostring(err) .. " ===")
f.close()
print("Done! Saved diag_tvc.log")
