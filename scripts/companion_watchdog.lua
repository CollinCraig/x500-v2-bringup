--[[
  companion_watchdog.lua

  Watches the MAVLink HEARTBEAT of the companion computer (Raspberry Pi 5 on
  TELEM2) while the vehicle is in GUIDED mode.

  If no heartbeat from the configured system and component arrives for longer
  than WDG_TIMEOUT_MS, the script takes the vehicle out of GUIDED:
    - to WDG_ACT_MODE (default 5, LOITER), or
    - to WDG_LOWB_MODE (default 9, LAND) when the battery is at or below the
      low thresholds (BATT_LOW_VOLT, BATT_LOW_MAH) or a battery failsafe is
      active.
  A pilot mode change always wins: outside GUIDED the watchdog does nothing.
  Each GUIDED entry gives the companion one full timeout, except after the
  watchdog has acted: the companion then counts as lost until a heartbeat
  arrives after that, and GUIDED entered again before it (even within one
  update, with no other mode seen in between) is left at once, with no new
  timeout.

  Only LOITER, RTL, LAND and BRAKE are accepted as targets; any other mode
  number, a fraction, NaN or infinity falls back to LAND. Only heartbeats
  that arrive on the MAVLink channel WDG_CHAN count. Whole-number parameters
  (channel, IDs, modes, flags) count only as exact, finite whole numbers, the
  same rule as the preflight tool: WDG_CHAN 1.9999999 is invalid (no
  heartbeat counts, so GUIDED is left), never channel 1. A battery voltage
  that is not a number, 0 V or outside 5 to 30 V never enters the filter;
  2 s of such samples count as a low battery. Once per second the script
  sends the counter WDG_ALIVE (NAMED_VALUE_FLOAT) so that a ground tool can
  see that it runs.

  Deploy: copy to /APM/scripts/ on the autopilot SD card. Needs SCR_ENABLE,1.
  ArduCopter 4.7.x. See scripts/README.md.
--]]

local MAV_SEVERITY = {EMERGENCY=0, ALERT=1, CRITICAL=2, ERROR=3, WARNING=4, NOTICE=5, INFO=6, DEBUG=7}

-- The parameter table key must be used by only one script on the autopilot.
local PARAM_TABLE_KEY = 150
local PARAM_TABLE_PREFIX = "WDG_"

local UPDATE_MS = 100
local RETRY_MS = 1000
local LOW_VOLT_HOLD_MS = 3000 -- filtered voltage must stay low this long
local BAD_DATA_HOLD_MS = 2000 -- invalid voltage samples for this long count as low battery
local BAD_DATA_REPEAT_MS = 5000
local VOLTS_MIN = 5.0         -- plausible pack voltage, V
local VOLTS_MAX = 30.0
local HEARTBEAT_MSGID = 0
local RX_QUEUE_LEN = 20
local MAX_MSGS_PER_UPDATE = 20

local MODE_GUIDED = 4
local MODE_LAND = 9
local TIMEOUT_DEFAULT_MS = 1500
local TIMEOUT_MAX_MS = 10000  -- documented range of WDG_TIMEOUT_MS
-- modes the watchdog may switch to: LOITER, RTL, LAND, BRAKE
local ALLOWED_TARGETS = {[5] = true, [6] = true, [9] = true, [17] = true}
local MODE_NAMES = {[0]="STABILIZE", [2]="ALT_HOLD", [3]="AUTO", [4]="GUIDED", [5]="LOITER",
                    [6]="RTL", [9]="LAND", [16]="POSHOLD", [17]="BRAKE", [21]="SMART_RTL"}

local function bind_param(name)
   local p = Parameter()
   assert(p:init(name), string.format("WDG: could not find parameter %s", name))
   return p
end

local function bind_add_param(name, idx, default_value)
   assert(param:add_param(PARAM_TABLE_KEY, idx, name, default_value),
          string.format("WDG: could not add parameter %s", name))
   return bind_param(PARAM_TABLE_PREFIX .. name)
end

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 8), "WDG: could not add parameter table")

--[[
  // @Param: WDG_ENABLE
  // @DisplayName: Companion watchdog enable
  // @Description: 0 disables the watchdog. 1 enables it.
  // @Values: 0:Disabled,1:Enabled
--]]
local WDG_ENABLE = bind_add_param("ENABLE", 1, 1)

--[[
  // @Param: WDG_SYSID
  // @DisplayName: Companion MAVLink system ID
  // @Description: System ID of the companion HEARTBEAT. The Pi 5 vision node uses the vehicle system ID.
  // @Range: 1 255
--]]
local WDG_SYSID = bind_add_param("SYSID", 2, 1)

--[[
  // @Param: WDG_COMPID
  // @DisplayName: Companion MAVLink component ID
  // @Description: Component ID of the companion HEARTBEAT. 191 is MAV_COMP_ID_ONBOARD_COMPUTER. 0 accepts any component of WDG_SYSID.
  // @Range: 0 255
--]]
local WDG_COMPID = bind_add_param("COMPID", 3, 191)

--[[
  // @Param: WDG_TIMEOUT_MS
  // @DisplayName: Companion heartbeat timeout
  // @Description: Time without a companion HEARTBEAT, in GUIDED, before the watchdog acts.
  // @Range: 500 10000
  // @Units: ms
--]]
local WDG_TIMEOUT_MS = bind_add_param("TIMEOUT_MS", 4, 1500)

--[[
  // @Param: WDG_ACT_MODE
  // @DisplayName: Mode on companion loss
  // @Description: Flight mode number to switch to when the companion is lost in GUIDED. 5 is LOITER. Only 5 (LOITER), 6 (RTL), 9 (LAND) and 17 (BRAKE) are accepted; any other value lands.
--]]
local WDG_ACT_MODE = bind_add_param("ACT_MODE", 5, 5)

--[[
  // @Param: WDG_LOWB_MODE
  // @DisplayName: Mode on companion loss with a low battery
  // @Description: Flight mode number to switch to when the companion is lost in GUIDED and the battery is low. 9 is LAND. Only 5, 6, 9 and 17 are accepted; any other value lands.
--]]
local WDG_LOWB_MODE = bind_add_param("LOWB_MODE", 6, 9)

--[[
  // @Param: WDG_ARMED_ONLY
  // @DisplayName: Act only when armed
  // @Description: 1: the watchdog acts only when the vehicle is armed. 0: it also acts when disarmed (bench test).
  // @Values: 0:Armed and disarmed,1:Armed only
--]]
local WDG_ARMED_ONLY = bind_add_param("ARMED_ONLY", 7, 1)

--[[
  // @Param: WDG_CHAN
  // @DisplayName: Companion MAVLink channel
  // @Description: MAVLink channel on which the companion heartbeat must arrive. Channels are numbered in the order of the serial ports that run MAVLink: with SERIAL0, SERIAL1 and SERIAL2 on MAVLink, TELEM2 is channel 2. -1 accepts any channel.
  // @Range: -1 15
--]]
local WDG_CHAN = bind_add_param("CHAN", 8, 2)

local BATT_LOW_VOLT = bind_param("BATT_LOW_VOLT")
local BATT_LOW_MAH = bind_param("BATT_LOW_MAH")

-- state
local last_hb_ms = nil        -- time of the last companion heartbeat
local guided_since_ms = nil   -- time of the present GUIDED entry, nil outside GUIDED
local next_retry_ms = 0       -- earliest time of the next mode change attempt
local retry_reported = false  -- one failure message per trip
local lost_reported = false   -- the watchdog acted: the companion is lost until a heartbeat arrives after that
local lost_since_ms = nil     -- time the watchdog decided that the companion is lost
local config_warned = false   -- one message for invalid channel or IDs
local volt_filt = nil         -- low-pass battery voltage
local low_volt_since_ms = nil -- start of sustained low filtered voltage
local bad_since_ms = nil      -- start of invalid voltage samples
local last_bad_msg_ms = nil
local target_warned = false   -- one message per trip for a refused target mode number
local alive = 0
local last_alive_ms = nil

-- true for a number inside [low, high]. NaN and infinity fail the compares.
local function in_range(value, low, high)
   return value ~= nil and value >= low and value <= high
end

-- true for a number that is not NaN and not infinite
local function finite(value)
   return type(value) == "number" and value == value and value > -math.huge and value < math.huge
end

-- an exact, finite whole number as a Lua integer, else nil. 1.9999999 is
-- nil, not 1: the preflight tool compares these parameters exactly too.
local function int_value(value)
   if not finite(value) or value ~= math.floor(value) then
      return nil
   end
   return math.floor(value)
end

-- a number for a message: never an error, also for NaN and infinity
local function num_text(value)
   if type(value) ~= "number" then
      return tostring(value)
   end
   if value ~= value then
      return "nan"
   end
   if not finite(value) then
      return value > 0 and "inf" or "-inf"
   end
   return string.format("%.6g", value)
end

local function mode_name(mode)
   return MODE_NAMES[mode] or ("mode " .. num_text(mode))
end

-- WDG_TIMEOUT_MS inside two update periods to 10 s, 1500 ms if not a number
local function timeout_ms_value()
   local value = WDG_TIMEOUT_MS:get()
   if not finite(value) then
      return TIMEOUT_DEFAULT_MS
   end
   return math.floor(math.min(math.max(value, 2 * UPDATE_MS), TIMEOUT_MAX_MS))
end

--[[
  Read system ID and component ID from the packed mavlink_message_t that
  mavlink:receive_chan() returns. Stock ArduPilot 4.7 has a 1 byte system ID
  (291 byte structure). Builds with the 32 bit system ID layout pass 298
  bytes or more.
--]]
local function decode_source(message)
   if #message >= 298 then
      local sysid = string.unpack("<I4", message, 8)
      local compid = string.unpack("<B", message, 12)
      local msgid = string.unpack("<I3", message, 13)
      return sysid, compid, msgid
   end
   local sysid, compid = string.unpack("<BB", message, 8)
   local msgid = string.unpack("<I3", message, 10)
   return sysid, compid, msgid
end

-- channel and IDs of the companion; nil for an invalid value (then no
-- heartbeat counts, the cautious side: the watchdog leaves GUIDED)
local function companion_config()
   local chan = int_value(WDG_CHAN:get())
   local sysid = int_value(WDG_SYSID:get())
   local compid = int_value(WDG_COMPID:get())
   if not in_range(chan, -1, 15) or not in_range(sysid, 1, 255) or not in_range(compid, 0, 255) then
      return nil
   end
   return chan, sysid, compid
end

local function is_companion(sysid, compid, chan)
   local want_chan, want_sys, want_comp = companion_config()
   if want_chan == nil then
      if not config_warned then
         gcs:send_text(MAV_SEVERITY.CRITICAL, "WDG: WDG_CHAN/SYSID/COMPID invalid")
         config_warned = true
      end
      return false
   end
   if want_chan >= 0 and chan ~= want_chan then
      return false
   end
   if sysid ~= want_sys then
      return false
   end
   return want_comp == 0 or compid == want_comp
end

-- drain the receive queue and note the newest companion heartbeat
local function read_heartbeats()
   for _ = 1, MAX_MSGS_PER_UPDATE do
      local message, chan, timestamp_ms = mavlink:receive_chan()
      if message == nil then
         return
      end
      local sysid, compid, msgid = decode_source(message)
      if msgid == HEARTBEAT_MSGID and is_companion(sysid, compid, chan) then
         last_hb_ms = timestamp_ms:toint()
      end
   end
end

local function update_voltage_filter(now_ms)
   local volt = battery:voltage(0)
   if not in_range(volt, VOLTS_MIN, VOLTS_MAX) then
      -- NaN, infinity, 0 V or out of range: not a pack voltage. It does not
      -- enter the filter and it does not restart the low-voltage hold.
      if bad_since_ms == nil then
         bad_since_ms = now_ms
      end
      if arming:is_armed() and now_ms - bad_since_ms >= BAD_DATA_HOLD_MS
         and (last_bad_msg_ms == nil or now_ms - last_bad_msg_ms >= BAD_DATA_REPEAT_MS) then
         gcs:send_text(MAV_SEVERITY.CRITICAL, "WDG: battery data invalid")
         last_bad_msg_ms = now_ms
      end
      return
   end
   bad_since_ms = nil
   last_bad_msg_ms = nil
   if volt_filt ~= nil and volt_filt ~= volt_filt then
      volt_filt = nil
   end
   if volt_filt == nil then
      volt_filt = volt
   else
      -- about 1 s time constant at the 100 ms update rate
      volt_filt = volt_filt + 0.1 * (volt - volt_filt)
   end
   local low_volt = BATT_LOW_VOLT:get()
   if finite(low_volt) and low_volt > 0 and volt_filt <= low_volt then
      if low_volt_since_ms == nil then
         low_volt_since_ms = now_ms
      end
   else
      low_volt_since_ms = nil
   end
end

-- true when the battery is at or below the low thresholds
local function battery_is_low(now_ms)
   if battery:num_instances() < 1 then
      return false
   end
   if battery:has_failsafed() then
      return true
   end
   if bad_since_ms ~= nil and (now_ms - bad_since_ms) >= BAD_DATA_HOLD_MS then
      -- no usable voltage: LAND is the cautious choice
      return true
   end
   if low_volt_since_ms ~= nil and (now_ms - low_volt_since_ms) >= LOW_VOLT_HOLD_MS then
      return true
   end
   local low_mah = BATT_LOW_MAH:get()
   local consumed = battery:consumed_mah(0)
   local capacity = battery:pack_capacity_mah(0)
   if finite(low_mah) and low_mah > 0 and finite(consumed) and finite(capacity) and capacity > 0 then
      if capacity - consumed <= low_mah then
         return true
      end
   end
   return false
end

-- a target mode from a parameter, LAND when the value is not on the list,
-- not a whole number, NaN or infinite
local function target_mode(mode_param, name)
   local raw = mode_param:get()
   local mode = int_value(raw)
   if mode ~= nil and ALLOWED_TARGETS[mode] then
      return mode
   end
   if not target_warned then
      gcs:send_text(MAV_SEVERITY.WARNING, string.format("WDG: %s %s not allowed, LAND", name, num_text(raw)))
      target_warned = true
   end
   return MODE_LAND
end

-- one attempt to leave GUIDED. Returns true when the vehicle changed mode.
local function act(now_ms, silence_ms)
   local low = battery_is_low(now_ms)
   local target
   if low then
      target = target_mode(WDG_LOWB_MODE, "WDG_LOWB_MODE")
   else
      target = target_mode(WDG_ACT_MODE, "WDG_ACT_MODE")
   end
   local reason
   if silence_ms == nil then
      reason = "WDG: no companion heartbeat"
   else
      reason = string.format("WDG: companion lost %.1f s", silence_ms / 1000.0)
   end
   if vehicle:set_mode(target) then
      if low then
         gcs:send_text(MAV_SEVERITY.CRITICAL, string.format("%s, low batt, %s", reason, mode_name(target)))
      else
         gcs:send_text(MAV_SEVERITY.WARNING, string.format("%s, GUIDED to %s", reason, mode_name(target)))
      end
      return true
   end
   -- the first choice was refused (for example LOITER without a position): land
   if target ~= MODE_LAND and vehicle:set_mode(MODE_LAND) then
      gcs:send_text(MAV_SEVERITY.CRITICAL, string.format("%s, %s refused, LAND", reason, mode_name(target)))
      return true
   end
   if not retry_reported then
      gcs:send_text(MAV_SEVERITY.CRITICAL, "WDG: mode change refused, retry every 1 s")
      retry_reported = true
   end
   next_retry_ms = now_ms + RETRY_MS
   return false
end

local function send_alive(now_ms)
   if last_alive_ms ~= nil and now_ms - last_alive_ms < 1000 then
      return
   end
   last_alive_ms = now_ms
   alive = alive + 1
   gcs:send_named_float("WDG_ALIVE", alive)
end

local function update()
   local now_ms = millis():toint()
   send_alive(now_ms)
   read_heartbeats()
   update_voltage_filter(now_ms)

   -- only an exact 0 disables: NaN or a fraction keeps the watchdog on
   if int_value(WDG_ENABLE:get()) == 0 then
      guided_since_ms = nil
      return
   end

   local timeout_ms = timeout_ms_value()
   local hb_fresh = last_hb_ms ~= nil and (now_ms - last_hb_ms) <= timeout_ms
   if lost_reported and hb_fresh and lost_since_ms ~= nil and last_hb_ms >= lost_since_ms then
      gcs:send_text(MAV_SEVERITY.INFO, "WDG: companion heartbeat back")
      lost_reported = false
      lost_since_ms = nil
   end

   if vehicle:get_mode() ~= MODE_GUIDED then
      -- a pilot or failsafe mode change ends the watch
      guided_since_ms = nil
      return
   end

   if guided_since_ms == nil then
      -- entered GUIDED: start a new watch. The companion gets one full
      -- timeout from this moment, unless it is already known to be lost.
      guided_since_ms = now_ms
      next_retry_ms = 0
      retry_reported = false
      target_warned = false
      gcs:send_text(MAV_SEVERITY.INFO, string.format("WDG: watching companion, timeout %d ms", timeout_ms))
   end

   -- only an exact 0 acts disarmed (bench test); NaN or a fraction is armed only
   if int_value(WDG_ARMED_ONLY:get()) ~= 0 and not arming:is_armed() then
      -- on the ground and disarmed: keep the watch window open
      guided_since_ms = now_ms
      return
   end

   if not lost_reported then
      local reference_ms = guided_since_ms
      if last_hb_ms ~= nil and last_hb_ms > reference_ms then
         reference_ms = last_hb_ms
      end
      if now_ms - reference_ms <= timeout_ms then
         return
      end
   end
   -- Lost: either the timeout ran out, or the watchdog acted before and no
   -- heartbeat came since. Then a GUIDED entry gets no new window, and GUIDED
   -- forced again between two updates does not hide behind the first trip.
   if now_ms < next_retry_ms then
      return
   end

   local silence_ms = nil
   if last_hb_ms ~= nil then
      silence_ms = now_ms - last_hb_ms
   end
   if not lost_reported then
      lost_reported = true
      lost_since_ms = now_ms
   end
   if act(now_ms, silence_ms) then
      -- left GUIDED. If GUIDED comes back before a heartbeat, act again
      next_retry_ms = 0
   end
end

local function protected_wrapper()
   local success, err = pcall(update)
   if not success then
      gcs:send_text(MAV_SEVERITY.ERROR, "WDG: internal error: " .. tostring(err))
      return protected_wrapper, 1000
   end
   return protected_wrapper, UPDATE_MS
end

mavlink:init(RX_QUEUE_LEN, 1)
mavlink:register_rx_msgid(HEARTBEAT_MSGID)

gcs:send_text(MAV_SEVERITY.INFO, string.format("WDG: companion watchdog ready sys %s comp %s",
                                               num_text(WDG_SYSID:get()), num_text(WDG_COMPID:get())))

return protected_wrapper, 1000
