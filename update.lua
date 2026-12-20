-- ============================================================================
-- update.lua — Pull latest orbital.lua from GitHub and run it
-- ============================================================================
local URL = "https://raw.githubusercontent.com/mah0isto1-max/orbitalgun/main/orbital.lua?t=" .. tostring(os.epoch("utc"))
local FILE = "orbital.lua"

print("Downloading latest " .. FILE .. "...")
if fs.exists(FILE) then
  fs.delete(FILE)
end
local ok = shell.run("wget", URL, FILE)
if not ok or not fs.exists(FILE) then
  error("Failed to download " .. URL)
end
print("Updated! Launching...")
local args = { ... }
local unpackFn = table.unpack or unpack
shell.run(FILE, unpackFn(args))
