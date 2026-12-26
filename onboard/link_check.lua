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

local announce_at = 0

local function update()
  local now = millis():toint()
  if now >= announce_at and now < 20000 then    -- repeated, in case nobody listens yet
    gcs:send_text(6, "Link check: running")
    announce_at = now + 2000
  end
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
    -- A new flight, or a mission resumed after a return, gets a full new window.
    -- Without this, a drone that waited on the ground with a bad link would turn
    -- back as soon as its motors start, even though the link is good again.
    if returned or not arming:is_armed() then judge_from = now end
    return update, EVERY_MS
  end
  returned = false

  if now - judge_from >= WINDOW_MS and #heard < MIN_HEARD then
    if vehicle:set_mode(RTL) then
      returned = true
      gcs:send_text(2, string.format("Link check: %d/%d heartbeats, going home", #heard, WINDOW_MS // 1000))
    end
  end
  return update, EVERY_MS
end

return update()
