--[[
  smart_battery_guard.lua

  Sag-aware and load-aware battery reserve warning for a 4S pack, with one
  curve for LiPo and one for Li-ion.

  What it does, 5 times per second:
    1. Removes the load sag from the measured voltage:
         resting voltage = measured voltage + current x pack resistance
    2. Converts the resting voltage per cell to a state of charge with the
       curve of the selected chemistry:
         - LiPo: flat plateau, sharp knee. On the plateau the voltage only
           gives an upper bound, so the consumed capacity does the work.
         - Li-ion: steep, near-linear curve. The voltage is used over the
           whole range.
    3. Takes the lower of the capacity-based and the voltage-based reserve.
    4. Tracks filtered power against a slow hover baseline. A sustained
       high load (headwind, heavy climb) raises the warning thresholds.
    5. Sends STATUSTEXT warnings, and can change mode at critical if
       SBG_ACTION is set.

  Samples that cannot be a pack voltage (NaN, infinity, 0 V, outside 5 to
  30 V) never reach the filters. A cell count that disagrees with
  MOT_BAT_VOLT_MAX, is not a whole number of 1 to 12, or gives a loaded cell
  voltage outside 2.5 to 4.35 V, is treated as critical. A parameter that is
  NaN or infinite falls back to its default (SBG_ACTION: LAND); whole-number
  parameters count only as exact whole numbers, as in the preflight tool. Once per second the script sends the counter
  SBG_ALIVE (NAMED_VALUE_FLOAT) so that a ground tool can see that it runs.

  It does not replace the BATT_LOW_* and BATT_CRT_* failsafes.

  Deploy: copy to /APM/scripts/ on the autopilot SD card. Needs SCR_ENABLE,1.
  ArduCopter 4.7.x. See scripts/README.md.
--]]

local MAV_SEVERITY = {EMERGENCY=0, ALERT=1, CRITICAL=2, ERROR=3, WARNING=4, NOTICE=5, INFO=6, DEBUG=7}

-- The parameter table key must be used by only one script on the autopilot.
local PARAM_TABLE_KEY = 151
local PARAM_TABLE_PREFIX = "SBG_"

local UPDATE_MS = 200
local DT = UPDATE_MS / 1000.0
local BATT_INSTANCE = 0

local CHEM_LIPO = 0
local CHEM_LIION = 1

local MODE_RTL = 6
local MODE_LAND = 9
local MODE_SMART_RTL = 21

local LEVEL_OK = 0
local LEVEL_WARN = 1
local LEVEL_CRIT = 2

-- time constants (s)
local TAU_REST = 2.0       -- resting voltage estimate
local TAU_POWER_FAST = 3.0 -- present load
local TAU_POWER_BASE = 60.0 -- hover baseline
local BASE_SETTLE_S = 10.0 -- flight time before the baseline is trusted
local DEBOUNCE_S = 2.0     -- a level must hold this long before it is reported
local SAG_HOLD_S = 3.0
local WIND_HOLD_S = 5.0
local FLOOR_LAND_HOLD_S = 5.0 -- loaded cell floor duration before stage-2 LAND
local ACTION_REARM_S = 30.0   -- grace period after leaving RTL/LAND before re-arming
local HYST_PCT = 3.0          -- reserve must recover this far to clear a level
local LOAD_FACTOR_MAX = 2.0
local RES_EST_MIN_OHM = 0.005 -- lower bound for autopilot resistance estimate (5 mOhm)
local RES_EST_MAX_OHM = 0.150 -- upper bound for autopilot resistance estimate (150 mOhm)
local SAG_CELL_MAX_V = 0.50   -- cap on sag compensation added to resting voltage per cell
local EPS = DT / 2            -- tolerance for timers that move in DT steps

-- plausibility limits for one battery sample
local VOLTS_MIN = 5.0         -- pack voltage, V
local VOLTS_MAX = 30.0
local AMPS_MAX = 500.0        -- current, A
local CELL_V_MIN = 2.5        -- loaded voltage per cell, V
local CELL_V_MAX = 4.35
local CELL_FULL_V = 4.2       -- full cell, to read the cell count from MOT_BAT_VOLT_MAX
local BAD_DATA_HOLD_S = 2.0   -- invalid samples for this long give a warning
local BLIND_REPEAT_MS = 5000  -- repeat of the "guard is blind" warnings while armed

--[[
  Resting (no load) voltage per cell against state of charge in percent.
  Typical curves. Replace a table with measured data of the pack if you
  have it. Rows go from full to empty.
--]]
local CURVE = {
   [CHEM_LIPO] = {
      {4.20, 100}, {4.15, 95}, {4.11, 90}, {4.08, 85}, {4.02, 80}, {3.98, 75},
      {3.95, 70}, {3.91, 65}, {3.87, 60}, {3.85, 55}, {3.84, 50}, {3.82, 45},
      {3.80, 40}, {3.79, 35}, {3.77, 30}, {3.75, 25}, {3.73, 20}, {3.71, 15},
      {3.69, 10}, {3.61, 5}, {3.27, 0},
   },
   [CHEM_LIION] = {
      {4.20, 100}, {4.10, 91}, {4.00, 80}, {3.90, 67}, {3.80, 55}, {3.70, 42},
      {3.60, 28}, {3.50, 15}, {3.40, 8}, {3.30, 4}, {3.20, 2}, {3.00, 0},
   },
}

--[[
  LiPo plateau: between these resting voltages the curve is too flat to
  read. Inside it the voltage gives only the upper bound PLATEAU_TOP_PCT.
--]]
local LIPO_PLATEAU_TOP_V = 3.87
local LIPO_PLATEAU_BOTTOM_V = 3.73
local LIPO_PLATEAU_TOP_PCT = 60

-- chemistry defaults, used when the matching parameter is 0
local DEFAULT_SAG_MV = {[CHEM_LIPO] = 300, [CHEM_LIION] = 500}
local DEFAULT_FLOOR_MV = {[CHEM_LIPO] = 3300, [CHEM_LIION] = 2900}
local CHEM_NAME = {[CHEM_LIPO] = "LiPo", [CHEM_LIION] = "Li-ion"}

local function bind_param(name)
   local p = Parameter()
   assert(p:init(name), string.format("SBG: could not find parameter %s", name))
   return p
end

local function bind_add_param(name, idx, default_value)
   assert(param:add_param(PARAM_TABLE_KEY, idx, name, default_value),
          string.format("SBG: could not add parameter %s", name))
   return bind_param(PARAM_TABLE_PREFIX .. name)
end

-- Optional firmware parameter: nil when the firmware does not have it.
local function soft_param(name)
   local p = Parameter()
   if p:init(name) then
      return p
   end
   return nil
end

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 16), "SBG: could not add parameter table")

--[[
  // @Param: SBG_ENABLE
  // @DisplayName: Smart battery guard enable
  // @Values: 0:Disabled,1:Enabled
--]]
local SBG_ENABLE = bind_add_param("ENABLE", 1, 1)

--[[
  // @Param: SBG_CHEM
  // @DisplayName: Battery chemistry
  // @Description: Selects the voltage curve and the chemistry defaults.
  // @Values: 0:LiPo,1:Li-ion
--]]
local SBG_CHEM = bind_add_param("CHEM", 2, 0)

--[[
  // @Param: SBG_CELLS
  // @DisplayName: Cells in series
  // @Range: 1 12
--]]
local SBG_CELLS = bind_add_param("CELLS", 3, 4)

--[[
  // @Param: SBG_RES_MOHM
  // @DisplayName: Pack resistance
  // @Description: Pack internal resistance with leads, used to remove the load sag. 0 uses the autopilot's own online estimate.
  // @Range: 0 500
  // @Units: mOhm
--]]
local SBG_RES_MOHM = bind_add_param("RES_MOHM", 4, 0)

--[[
  // @Param: SBG_WARN_PCT
  // @DisplayName: Reserve warning level
  // @Range: 5 60
  // @Units: %
--]]
local SBG_WARN_PCT = bind_add_param("WARN_PCT", 5, 20)

--[[
  // @Param: SBG_CRIT_PCT
  // @DisplayName: Reserve critical level
  // @Range: 2 40
  // @Units: %
--]]
local SBG_CRIT_PCT = bind_add_param("CRIT_PCT", 6, 10)

--[[
  // @Param: SBG_WIND_PCT
  // @DisplayName: High load level
  // @Description: Filtered power above this percentage of the hover baseline counts as a high load (wind). While it lasts, the warning and critical levels are multiplied by the load ratio, up to 2.0. 0 disables the load tracking.
  // @Range: 0 300
  // @Units: %
--]]
local SBG_WIND_PCT = bind_add_param("WIND_PCT", 7, 130)

--[[
  // @Param: SBG_SAG_MV
  // @DisplayName: Sag alert level per cell
  // @Description: Estimated load sag per cell above this value for 3 s gives a sag alert. 0 uses the chemistry default (LiPo 300, Li-ion 500).
  // @Range: 0 1000
  // @Units: mV
--]]
local SBG_SAG_MV = bind_add_param("SAG_MV", 8, 0)

--[[
  // @Param: SBG_FLOOR_MV
  // @DisplayName: Loaded cell voltage floor
  // @Description: Measured voltage per cell below this value is critical at any reserve. 0 uses the chemistry default (LiPo 3300, Li-ion 2900).
  // @Range: 0 4000
  // @Units: mV
--]]
local SBG_FLOOR_MV = bind_add_param("FLOOR_MV", 9, 0)

--[[
  // @Param: SBG_ACTION
  // @DisplayName: Action at critical
  // @Description: Mode change when the reserve is critical in flight. Re-arms 30 s after leaving RTL/LAND, and escalates to LAND once the loaded cell floor has held for 5 s in total (short bounces above the floor take time off, they do not restart the count). With GPS1_TYPE 0 (no GPS) option 1 lands.
  // @Values: 0:Warn only,1:RTL (LAND if RTL is refused or there is no GPS),2:LAND
--]]
local SBG_ACTION = bind_add_param("ACTION", 10, 0)

--[[
  // @Param: SBG_REPEAT_S
  // @DisplayName: Alert repeat interval
  // @Range: 5 300
  // @Units: s
--]]
local SBG_REPEAT_S = bind_add_param("REPEAT_S", 11, 30)

--[[
  // @Param: SBG_TELEM
  // @DisplayName: Send estimates as NAMED_VALUE_FLOAT
  // @Description: 1 sends SBG_PCT (reserve), SBG_VREST (resting V per cell) and SBG_LOAD (load in percent of hover) once per second.
  // @Values: 0:Off,1:On
--]]
local SBG_TELEM = bind_add_param("TELEM", 12, 1)

-- firmware parameters that the guard reads when they exist
local GPS1_TYPE = soft_param("GPS1_TYPE")
local MOT_BAT_VOLT_MAX = soft_param("MOT_BAT_VOLT_MAX")

-- state
local rest_cell_f = nil    -- filtered resting voltage per cell
local power_fast = nil
local power_base = nil
local flying_s = 0.0
local level = LEVEL_OK
local warn_s = 0.0         -- debounce: time at or above WARN (leaky, capped at DEBOUNCE_S)
local crit_s = 0.0         -- debounce: time at CRITICAL (leaky, capped at DEBOUNCE_S)
local last_level_msg_ms = 0
local sag_s = 0.0
local sag_active = false
local last_sag_msg_ms = 0
local wind_s = 0.0
local wind_active = false
local last_wind_msg_ms = 0
local action_done = false
local rearm_s = 0.0
local floor_s = 0.0           -- time under the loaded cell floor (leaky, capped at FLOOR_LAND_HOLD_S)
local floor_active = false    -- stage 2: set when floor_s is full, cleared when it has drained
local floor_land_done = false
local floor_rearm_s = 0.0
local res_clamp_warned = false
local sag_cap_warned = false
local last_telem_ms = 0
local last_chem = nil
local was_armed = false
local bad_s = 0.0             -- time with invalid battery samples
local last_blind_msg_ms = nil -- last "battery data invalid" or "monitor unhealthy" text
local last_config_msg_ms = nil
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

-- an exact, finite whole number as a Lua integer, else nil (1.9999999 is nil)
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

-- a parameter value, or the default when it is NaN or infinite
local function param_or(p, default)
   local value = p:get()
   if finite(value) then
      return value
   end
   return default
end

local function repeat_ms()
   local value = param_or(SBG_REPEAT_S, 30)
   if value <= 0 then
      value = 30
   end
   return value * 1000
end

-- one debounce timer step: up while active, down (not reset) while not
local function debounce(timer, active, limit)
   if active then
      return math.min(timer + DT, limit)
   end
   return math.max(timer - DT, 0.0)
end

local function chemistry()
   local chem = int_value(SBG_CHEM:get())
   if chem == nil or CURVE[chem] == nil then
      chem = CHEM_LIPO
   end
   return chem
end

-- cell count: an exact whole number of 1 to 12, else nil
local function cell_count()
   local cells = int_value(SBG_CELLS:get())
   if not in_range(cells, 1, 12) then
      return nil
   end
   return cells
end

-- piecewise linear state of charge (percent) from resting volts per cell
local function curve_pct(chem, volts)
   local table_ = CURVE[chem]
   if volts >= table_[1][1] then
      return table_[1][2]
   end
   for i = 2, #table_ do
      local v_hi, p_hi = table_[i - 1][1], table_[i - 1][2]
      local v_lo, p_lo = table_[i][1], table_[i][2]
      if volts >= v_lo then
         return p_lo + (volts - v_lo) / (v_hi - v_lo) * (p_hi - p_lo)
      end
   end
   return 0
end

--[[
  Upper bound on the state of charge that the resting voltage supports.
  Li-ion: the curve value. LiPo: the curve value above and below the
  plateau, and the fixed plateau top inside it.
--]]
local function voltage_bound_pct(chem, volts)
   if chem == CHEM_LIPO and volts < LIPO_PLATEAU_TOP_V and volts >= LIPO_PLATEAU_BOTTOM_V then
      return LIPO_PLATEAU_TOP_PCT
   end
   return curve_pct(chem, volts)
end

local function lowpass(previous, sample, tau)
   if previous == nil then
      return sample
   end
   return previous + (DT / (tau + DT)) * (sample - previous)
end

local function pack_resistance_ohm()
   local mohm = param_or(SBG_RES_MOHM, 0)
   if mohm > 0 then
      return mohm / 1000.0
   end
   local estimate = battery:get_resistance(BATT_INSTANCE)
   -- nil, zero, negative and NaN give no compensation
   if estimate == nil or not (estimate > 0) then
      return 0
   end
   if estimate < RES_EST_MIN_OHM or estimate > RES_EST_MAX_OHM then
      if not res_clamp_warned then
         gcs:send_text(MAV_SEVERITY.WARNING, "SBG: batt resistance clamped to 5-150 mOhm")
         res_clamp_warned = true
      end
      if estimate < RES_EST_MIN_OHM then
         return RES_EST_MIN_OHM
      end
      return RES_EST_MAX_OHM
   end
   return estimate
end

local function send_alive(now_ms)
   if last_alive_ms ~= nil and now_ms - last_alive_ms < 1000 then
      return
   end
   last_alive_ms = now_ms
   alive = alive + 1
   gcs:send_named_float("SBG_ALIVE", alive)
end

-- warnings for states in which the guard cannot judge the pack, while armed
local function blind_warning(now_ms, armed, text)
   if not armed then
      return
   end
   if last_blind_msg_ms == nil or now_ms - last_blind_msg_ms >= BLIND_REPEAT_MS then
      gcs:send_text(MAV_SEVERITY.CRITICAL, text)
      last_blind_msg_ms = now_ms
   end
end

local function send_telemetry(now_ms, reserve, rest_cell, load_pct)
   if int_value(SBG_TELEM:get()) == 0 or now_ms - last_telem_ms < 1000 then
      return
   end
   last_telem_ms = now_ms
   gcs:send_named_float("SBG_PCT", reserve)
   gcs:send_named_float("SBG_VREST", rest_cell)
   gcs:send_named_float("SBG_LOAD", load_pct)
end

local function report_level(now_ms, reserve, rest_cell, floor_hit, loaded_cell, config_bad)
   if level == LEVEL_CRIT then
      if config_bad then
         gcs:send_text(MAV_SEVERITY.CRITICAL, "SBG: battery config implausible, CRITICAL")
      elseif floor_hit then
         gcs:send_text(MAV_SEVERITY.CRITICAL, string.format("SBG: cell %.2f V under load, CRITICAL", loaded_cell))
      else
         gcs:send_text(MAV_SEVERITY.CRITICAL, string.format("SBG: reserve CRITICAL %.0f%%, rest %.2f V/cell", reserve, rest_cell))
      end
   elseif level == LEVEL_WARN then
      gcs:send_text(MAV_SEVERITY.WARNING, string.format("SBG: reserve warning %.0f%%, rest %.2f V/cell", reserve, rest_cell))
   end
   last_level_msg_ms = now_ms
end

-- no GPS configured (indoor profile): RTL has no position to return to
local function no_gps()
   return GPS1_TYPE ~= nil and GPS1_TYPE:get() == 0
end

local function escalate()
   local action = int_value(SBG_ACTION:get())
   if action == nil then
      action = 2 -- NaN, infinity or a fraction: LAND, the cautious choice
   end
   if action < 1 then
      return
   end
   if not arming:is_armed() or not vehicle:get_likely_flying() then
      return
   end
   local mode = vehicle:get_mode()

   -- Stage 2: sustained loaded cell floor commands LAND regardless of stage-1 latch
   if floor_active then
      if mode == MODE_LAND then
         floor_land_done = true
         floor_rearm_s = 0.0
         return
      end
      if floor_land_done then
         floor_rearm_s = floor_rearm_s + DT
         if floor_rearm_s < ACTION_REARM_S then
            return
         end
         floor_land_done = false
         floor_rearm_s = 0.0
      end
      if vehicle:set_mode(MODE_LAND) then
         gcs:send_text(MAV_SEVERITY.CRITICAL, "SBG: cell floor 5s, switching to LAND")
         floor_land_done = true
         action_done = true
         rearm_s = 0.0
         floor_rearm_s = 0.0
      end
      return
   end

   -- Stage 1: critical reserve commands RTL (or LAND), with grace-period re-arm.
   -- A vehicle already returning or landing is left alone.
   if mode == MODE_RTL or mode == MODE_LAND or mode == MODE_SMART_RTL then
      action_done = true
      rearm_s = 0.0
      return
   end
   if action_done then
      rearm_s = rearm_s + DT
      if rearm_s < ACTION_REARM_S then
         return
      end
      action_done = false
      rearm_s = 0.0
   end
   if action == 1 and not no_gps() and vehicle:set_mode(MODE_RTL) then
      gcs:send_text(MAV_SEVERITY.CRITICAL, "SBG: critical reserve, switching to RTL")
      action_done = true
      rearm_s = 0.0
   elseif vehicle:set_mode(MODE_LAND) then
      gcs:send_text(MAV_SEVERITY.CRITICAL, "SBG: critical reserve, switching to LAND")
      action_done = true
      rearm_s = 0.0
   end
end

local function update()
   local now_ms = millis():toint()
   send_alive(now_ms)
   -- only an exact 0 disables: NaN or a fraction keeps the guard on
   if int_value(SBG_ENABLE:get()) == 0 then
      return
   end
   local armed = arming:is_armed()
   if was_armed and not armed then
      -- the next flight starts from fresh filters
      rest_cell_f = nil
   end
   was_armed = armed
   if battery:num_instances() < 1 or not battery:healthy(BATT_INSTANCE) then
      blind_warning(now_ms, armed, "SBG: battery monitor unhealthy")
      return
   end

   local chem = chemistry()
   if chem ~= last_chem then
      last_chem = chem
      gcs:send_text(MAV_SEVERITY.INFO, string.format("SBG: battery guard ready, %s %sS", CHEM_NAME[chem], num_text(SBG_CELLS:get())))
   end
   local cells = cell_count()
   local cells_valid = cells ~= nil
   if not cells_valid then
      cells = 4 -- the frame's pack, for the arithmetic only: the level is CRITICAL below
   end
   local flying = armed and vehicle:get_likely_flying()

   -- 0. a sample that cannot be a pack voltage never reaches the filters
   local volts = battery:voltage(BATT_INSTANCE)
   if not in_range(volts, VOLTS_MIN, VOLTS_MAX) then
      bad_s = bad_s + DT
      if bad_s >= BAD_DATA_HOLD_S - EPS then
         blind_warning(now_ms, armed, "SBG: battery data invalid")
      end
      return
   end
   bad_s = 0.0
   if rest_cell_f ~= nil and rest_cell_f ~= rest_cell_f then
      rest_cell_f = nil
   end

   -- 1. sag compensation. A current that is not a number counts as 0 A
   -- (no compensation, the cautious side).
   local amps = battery:current_amps(BATT_INSTANCE)
   if not in_range(amps, 0.0, AMPS_MAX) then
      amps = 0
   end
   local resistance = pack_resistance_ohm()
   local sag_cell = amps * resistance / cells
   local sag_comp = sag_cell
   if sag_comp > SAG_CELL_MAX_V then
      sag_comp = SAG_CELL_MAX_V
      if not sag_cap_warned then
         gcs:send_text(MAV_SEVERITY.WARNING, "SBG: sag comp capped at 0.50 V/cell")
         sag_cap_warned = true
      end
   end
   local loaded_cell = volts / cells
   rest_cell_f = lowpass(rest_cell_f, loaded_cell + sag_comp, TAU_REST)

   -- cell count plausibility: a wrong SBG_CELLS makes every estimate wrong
   local config_text = nil
   local mot_max = MOT_BAT_VOLT_MAX and MOT_BAT_VOLT_MAX:get() or 0
   if not finite(mot_max) then
      mot_max = 0
   end
   if not cells_valid then
      config_text = "SBG: SBG_CELLS " .. num_text(SBG_CELLS:get()) .. " invalid"
   elseif mot_max > 0 and math.floor(mot_max / CELL_FULL_V + 0.5) ~= cells then
      config_text = string.format("SBG: SBG_CELLS %d, MOT_BAT_VOLT_MAX says %d", cells, math.floor(mot_max / CELL_FULL_V + 0.5))
   elseif not in_range(loaded_cell, CELL_V_MIN, CELL_V_MAX) then
      config_text = string.format("SBG: %.2f V/cell implausible, check SBG_CELLS", loaded_cell)
   end
   local config_bad = config_text ~= nil
   if config_bad then
      if last_config_msg_ms == nil or now_ms - last_config_msg_ms >= repeat_ms() then
         gcs:send_text(MAV_SEVERITY.CRITICAL, config_text)
         last_config_msg_ms = now_ms
      end
   else
      last_config_msg_ms = nil
   end

   -- 2 and 3. reserve: the lower of the capacity count and the voltage bound
   local reserve = voltage_bound_pct(chem, rest_cell_f)
   local counted = battery:capacity_remaining_pct(BATT_INSTANCE)
   if counted ~= nil and counted < reserve then
      reserve = counted
   end

   -- 4. load trend
   local load_ratio = 1.0
   local wind_pct = param_or(SBG_WIND_PCT, 130)
   if flying then
      flying_s = flying_s + DT
      local power = volts * amps
      power_fast = lowpass(power_fast, power, TAU_POWER_FAST)
      if power_base == nil then
         if flying_s >= BASE_SETTLE_S then
            power_base = power_fast
         end
      else
         load_ratio = power_fast / math.max(power_base, 1.0)
         local high = wind_pct > 0 and load_ratio * 100 >= wind_pct
         if high then
            wind_s = wind_s + DT
         else
            wind_s = 0.0
            -- the baseline follows the load only while the load is normal
            power_base = lowpass(power_base, power_fast, TAU_POWER_BASE)
         end
         if high and wind_s >= WIND_HOLD_S then
            if not wind_active or (now_ms - last_wind_msg_ms) >= repeat_ms() then
               gcs:send_text(MAV_SEVERITY.NOTICE, string.format("SBG: high load %.0f%% of hover, reserve x%.2f",
                                                                load_ratio * 100, math.min(load_ratio, LOAD_FACTOR_MAX)))
               last_wind_msg_ms = now_ms
            end
            wind_active = true
         elseif not high and wind_active then
            wind_active = false
            gcs:send_text(MAV_SEVERITY.INFO, "SBG: load back to normal")
         end
      end
   else
      flying_s = 0.0
      power_fast = nil
      power_base = nil
      wind_s = 0.0
      wind_active = false
      if not armed then
         action_done = false
         rearm_s = 0.0
         floor_s = 0.0
         floor_active = false
         floor_land_done = false
         floor_rearm_s = 0.0
         res_clamp_warned = false
         sag_cap_warned = false
      end
   end

   local factor = 1.0
   if wind_active then
      factor = math.min(math.max(load_ratio, 1.0), LOAD_FACTOR_MAX)
   end
   local warn_at = param_or(SBG_WARN_PCT, 20) * factor
   local crit_at = param_or(SBG_CRIT_PCT, 10) * factor

   -- loaded voltage floor
   local floor_mv = param_or(SBG_FLOOR_MV, 0)
   if floor_mv <= 0 then
      floor_mv = DEFAULT_FLOOR_MV[chem]
   end
   local floor_hit = loaded_cell * 1000 < floor_mv
   if not flying then
      floor_s = 0.0
   else
      -- leaky count: a short bounce above the floor takes time off, it does
      -- not start the count again, so noisy sag cannot hold off stage 2
      floor_s = debounce(floor_s, floor_hit, FLOOR_LAND_HOLD_S)
   end
   if flying and floor_s >= FLOOR_LAND_HOLD_S - EPS then
      floor_active = true
   elseif floor_s < EPS then
      floor_active = false
      floor_land_done = false
      floor_rearm_s = 0.0
   end

   -- 5. alert level with hysteresis, then one debounce timer per level
   local wanted = LEVEL_OK
   if reserve <= crit_at or floor_hit or config_bad then
      wanted = LEVEL_CRIT
   elseif reserve <= warn_at then
      wanted = LEVEL_WARN
   end
   if wanted < level then
      -- going down a level needs a clear margin
      local clear_at = (level == LEVEL_CRIT) and crit_at or warn_at
      if floor_hit or config_bad or reserve <= clear_at + HYST_PCT then
         wanted = level
      end
   end
   -- A CRITICAL sample also counts for WARN, so a pack that flaps between
   -- the two keeps the WARN timer running. The timers leak instead of
   -- resetting: one better sample does not start the count again.
   warn_s = debounce(warn_s, wanted >= LEVEL_WARN, DEBOUNCE_S)
   crit_s = debounce(crit_s, wanted >= LEVEL_CRIT, DEBOUNCE_S)
   local new_level = level
   if crit_s >= DEBOUNCE_S - EPS then
      new_level = LEVEL_CRIT
   elseif level == LEVEL_CRIT and crit_s < EPS then
      new_level = (warn_s < EPS) and LEVEL_OK or LEVEL_WARN
   elseif level == LEVEL_OK and warn_s >= DEBOUNCE_S - EPS then
      new_level = LEVEL_WARN
   elseif level == LEVEL_WARN and warn_s < EPS then
      new_level = LEVEL_OK
   end
   if new_level ~= level then
      local rising = new_level > level
      level = new_level
      if rising then
         report_level(now_ms, reserve, rest_cell_f, floor_hit, loaded_cell, config_bad)
      elseif level == LEVEL_OK then
         gcs:send_text(MAV_SEVERITY.INFO, string.format("SBG: reserve recovered %.0f%%", reserve))
      end
   elseif level > LEVEL_OK and (now_ms - last_level_msg_ms) >= repeat_ms() then
      report_level(now_ms, reserve, rest_cell_f, floor_hit, loaded_cell, config_bad)
   end
   if level == LEVEL_CRIT then
      escalate()
   else
      action_done = false
      rearm_s = 0.0
   end

   -- sag alert
   local sag_limit_mv = param_or(SBG_SAG_MV, 0)
   if sag_limit_mv <= 0 then
      sag_limit_mv = DEFAULT_SAG_MV[chem]
   end
   if armed and sag_cell * 1000 > sag_limit_mv then
      sag_s = sag_s + DT
      if sag_s >= SAG_HOLD_S and (not sag_active or (now_ms - last_sag_msg_ms) >= repeat_ms()) then
         gcs:send_text(MAV_SEVERITY.WARNING, string.format("SBG: sag %.2f V/cell at %.0f A, pack stressed", sag_cell, amps))
         sag_active = true
         last_sag_msg_ms = now_ms
      end
   else
      sag_s = 0.0
      sag_active = false
   end

   send_telemetry(now_ms, reserve, rest_cell_f, load_ratio * 100)
end

local function protected_wrapper()
   local success, err = pcall(update)
   if not success then
      gcs:send_text(MAV_SEVERITY.ERROR, "SBG: internal error: " .. tostring(err))
      return protected_wrapper, 1000
   end
   return protected_wrapper, UPDATE_MS
end

return protected_wrapper, 1000
