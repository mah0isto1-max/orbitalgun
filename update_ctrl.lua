-- ============================================================================
-- update_ctrl.lua — Pull latest control.lua from GitHub and run it
-- ============================================================================
local URL = "https://raw.githubusercontent.com/mah0isto1-max/orbitalgun/main/control.lua?t=" .. tostring(os.epoch("utc"))
local FILE = "control.lua"

print("Downloading latest " .. FILE .. "...")
if fs.exists(FILE) then
  fs.delete(FILE)
end
local ok = shell.run("wget", URL, FILE)
if not ok or not fs.exists(FILE) then
  error("Failed to download " .. URL)
end
print("Updated! Launching...")
shell.run(FILE)
