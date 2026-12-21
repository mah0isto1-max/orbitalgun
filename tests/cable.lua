-- Two isolated CC terminals with explicit delivery, loss and replay of packets.
local program, mode, x, z, y = ...
local queue, inputs = {}, {x,z,y,x,z,y}
local function machine(id)
  local timer, open = 0, id == 9
  local env = setmetatable({}, {__index=_G})
  env.os = setmetatable({
    getComputerID=function() return id end, epoch=function() return 123456 end,
    pullEvent=coroutine.yield, cancelTimer=noop,
    startTimer=function() timer=timer+1 return timer end
  }, {__index=os})
  env.term=mode=="cee" and screen(35,13,false) or screen(51,19,true)
  env.write=noop
  env.read=function() return assert(table.remove(inputs,1)) end
  if id == 9 then env.ship,env.thrusters=false,false end
  if mode == "cee" then
    env.cee=setmetatable({send=function(pin,msg)
      assert(pin==2)
      table.insert(queue,{"cee_message",pin,id,msg})
      return 1
    end},{__index=cee})
  else
    env.redstone={getSides=function() return {"left"} end}
    env.peripheral={getType=function() return "modem" end,wrap=function()
      return {isWireless=function() return false end,isOpen=function() return open end,
        open=function() open=true end,close=function() open=false end,
        transmit=function(ch,reply,msg)
          assert(open)
          table.insert(queue,{"modem_message","left",ch,reply,msg})
        end}
    end}
  end
  local co=coroutine.create(assert(load(program,"missile.lua","t",env)))
  function env.step(...)
    local ok,why=coroutine.resume(co,...)
    assert(ok,tostring(why))
    if coroutine.status(co)=="dead" then
      assert(open==(id==9))
      return true
    end
    return false
  end
  function env.deliver()
    return env.step(table.unpack(assert(table.remove(queue,1))))
  end
  env.timeout=function() return env.step("timer",timer) end
  return env
end

local rocket,ground=machine(5),machine(9)
local transport=mode=="modem" and mode or nil
if mode=="cee" then
  assert(not rocket.step())
  assert(not rocket.step("mouse_click",1,5,assert(rocket.term.find("GROUND LINK"))))
else
  assert(not rocket.step("receive","9",transport))
end
assert(rocket.term.find("WAITING FOR GROUND"))
assert(not ground.step("ground","5",transport))
-- Drop PREP, then retry. No button may send START before READY.
table.remove(queue,1)
assert(not ground.timeout())
assert(not ground.term.find("LAUNCH"))
assert(not ground.step("key",ground.keys.l,false) and #queue==0)
assert(not ground.step("key",ground.keys.r))
local bad={table.unpack(queue[1])}
bad[2]=mode=="cee" and 1 or "right"
assert(not rocket.step(table.unpack(bad)) and #queue==1)
assert(not rocket.deliver())
local stale={table.unpack(queue[1])}
stale[#stale]=stale[#stale]:gsub("5|9|READY","9|5|START")
assert(stale[#stale]:find("9|5|START"))
if mode=="cee" then stale[3]=9 end
assert(not ground.deliver())
local actions=assert(ground.term.find("[E] Edit"))
assert(not ground.step("mouse_click",1,mode=="cee" and 4 or 12,actions))
assert(not rocket.deliver()) -- CANCEL
assert(not rocket.step(table.unpack(stale)) and #queue==1)
assert(not rocket.deliver()) -- new PREP
assert(not rocket.step(table.unpack(stale)) and #queue==1)
assert(not ground.deliver())
assert(not ground.step("key",ground.keys.l,true))
assert(not ground.step("cee_button","screen"))
assert(not ground.step("mouse_click",1,2,6) and #queue==0)
if mode=="cee" then
  assert(not ground.step("cee_button","event"))
else
  assert(not ground.step("mouse_click",1,15,assert(ground.term.find("LAUNCH"))))
end
assert(rocket.deliver()) -- finishes simulated flight without further messages
assert(ground.deliver() and ground.term.find("Command accepted") and #queue==0)
