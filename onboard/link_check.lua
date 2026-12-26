-- Smarter link check. Runs on the drone, inside ArduPilot.
--
-- ArduPilot's own failsafe asks "when did I last hear the operator?", so one
-- lucky heartbeat resets it. This script asks "how many heartbeats arrived
-- lately?" and returns home when there are too few. It works next to the
-- built-in failsafe, which still handles a complete loss faster.

local WINDOW_MS = 20000    -- look at the last 20 s
local MIN_HEARD = 7        -- of about 20 heartbeats; fewer means a bad link
local SPACING_MS = 500     -- messages closer than this count once (bursts)
local EVERY_MS = 100

local AUTO, GUIDED, RTL = 3, 4, 6

local heard = {}           -- arrival times inside the window
local last_seen = 0
local judge_from = nil     -- a full window must pass after this moment
local returned = false     -- we sent the drone home and it is not flying a mission yet

local function update()
  local now = millis():toint()
  local seen = gcs:last_seen():toint()
  if seen == 0 then        -- no operator has ever connected
    return update, EVERY_MS
  end
  judge_from = judge_from or now

  if seen ~= last_seen then
    last_seen = seen
    if #heard == 0 or seen - heard[#heard] >= SPACING_MS then
      heard[#heard + 1] = seen
    end
  end
  while #heard > 0 and now - heard[1] > WINDOW_MS do
    table.remove(heard, 1)
  end

  local mode = vehicle:get_mode()
  if not arming:is_armed() or (mode ~= AUTO and mode ~= GUIDED) then
    -- After a return, an operator who resumes the mission gets a full new window.
    if returned then judge_from = now end
    return update, EVERY_MS
  end
  returned = false

  if now - judge_from >= WINDOW_MS and #heard < MIN_HEARD then
    if vehicle:set_mode(RTL) then
      returned = true
      gcs:send_text(2, string.format("Link check: %d/20 heartbeats, going home", #heard))
    end
  end
  return update, EVERY_MS
end

gcs:send_text(6, "Link check: running")
return update()
