"""Runs an ArduPilot Lua script in a plain Lua 5.3 runtime with stand-ins for
the autopilot bindings (param, Parameter, gcs, vehicle, arming, battery,
mavlink, millis). The stand-ins follow the signatures in
libraries/AP_Scripting/docs/docs.lua of ArduPilot.

This tests the logic of the scripts in milliseconds. The live behaviour is
tested separately in SITL (tools/verify_sitl.py).
"""

from __future__ import annotations

import struct
from pathlib import Path

try:  # ArduPilot runs Lua 5.3
    import lupa.lua53 as lupa
except ImportError:  # pragma: no cover - older lupa builds have one runtime
    import lupa  # type: ignore[no-redef]

PRELUDE = r"""
SIM = {
   now_ms = 0, params = {}, tables = {}, texts = {}, named = {}, named_count = 0, named_counts = {},
   mode = 0, armed = false, flying = false,
   set_mode_calls = {}, refuse_modes = {}, rx = {}, registered = {},
   batt = {instances = 1, healthy = true, voltage = 16.6, current = 0.0, consumed = 0.0,
           capacity = 3300, failsafed = false, resistance = 0.02, remaining_pct = 100},
}

local function u32(value)
   return {toint = function() return value end, tofloat = function() return value end}
end

function millis() return u32(SIM.now_ms) end

param = {}
function param:add_table(key, prefix, count)
   SIM.tables[key] = {prefix = prefix, count = count}
   return true
end
function param:add_param(key, index, name, default)
   local entry = SIM.tables[key]
   if entry == nil or index < 1 or index > entry.count then return false end
   local full = entry.prefix .. name
   if #full > 16 then return false end
   if SIM.params[full] == nil then SIM.params[full] = default end
   return true
end

function Parameter()
   local p = {}
   function p:init(name)
      if SIM.params[name] == nil then return false end
      self.name = name
      return true
   end
   function p:get() return SIM.params[self.name] end
   function p:set(value) SIM.params[self.name] = value; return true end
   return p
end

gcs = {}
function gcs:send_text(severity, text)
   -- House rule of the scripts: one STATUSTEXT chunk (50 characters) for every
   -- operational message. Only the internal error report may be longer.
   if not string.find(text, "internal error", 1, true) then
      assert(#text <= 50, "STATUSTEXT longer than 50 characters: " .. text)
   end
   SIM.texts[#SIM.texts + 1] = {severity = severity, text = text, t = SIM.now_ms}
end
function gcs:send_named_float(name, value)
   assert(#name <= 10, "NAMED_VALUE_FLOAT name longer than 10 characters")
   SIM.named[name] = value
   SIM.named_count = SIM.named_count + 1
   SIM.named_counts[name] = (SIM.named_counts[name] or 0) + 1
end

vehicle = {}
function vehicle:get_mode() return SIM.mode end
function vehicle:set_mode(mode)
   SIM.set_mode_calls[#SIM.set_mode_calls + 1] = mode
   if SIM.refuse_modes[mode] then return false end
   SIM.mode = mode
   return true
end
function vehicle:get_likely_flying() return SIM.flying end

arming = {}
function arming:is_armed() return SIM.armed end

battery = {}
function battery:num_instances() return SIM.batt.instances end
function battery:healthy(instance) return SIM.batt.healthy end
function battery:voltage(instance) return SIM.batt.voltage end
function battery:current_amps(instance) return SIM.batt.current end
function battery:consumed_mah(instance) return SIM.batt.consumed end
function battery:pack_capacity_mah(instance) return SIM.batt.capacity end
function battery:has_failsafed() return SIM.batt.failsafed end
function battery:get_resistance(instance) return SIM.batt.resistance end
function battery:capacity_remaining_pct(instance) return SIM.batt.remaining_pct end

mavlink = {}
function mavlink:init(queue_len, num_rx_msgid) SIM.mavlink_init = {queue_len, num_rx_msgid} end
function mavlink:register_rx_msgid(msgid)
   SIM.registered[#SIM.registered + 1] = msgid
   return true
end
function mavlink:receive_chan()
   local item = table.remove(SIM.rx, 1)
   if item == nil then return nil end
   return item.bytes, item.chan, u32(item.t)
end

function sim_push_rx(bytes, chan, t)
   SIM.rx[#SIM.rx + 1] = {bytes = bytes, chan = chan, t = t}
end

function sim_load(text, name)
   local chunk, err = load(text, "@" .. name, "t")
   if chunk == nil then error(err) end
   SIM.fn, SIM.delay = chunk()
end

function sim_step()
   SIM.fn, SIM.delay = SIM.fn()
end
"""

HEARTBEAT_MSGID = 0


def packed_message_stock(sysid: int, compid: int, msgid: int = HEARTBEAT_MSGID) -> bytes:
    """mavlink_message_t of stock ArduPilot 4.7: 291 bytes, 1 byte system ID.
    checksum(2) magic len incompat compat seq sysid compid msgid(3) payload64[33] ck(2) signature(13)."""
    header = struct.pack("<HBBBBBBB", 0, 0xFD, 9, 0, 0, 0, sysid, compid) + msgid.to_bytes(3, "little")
    return header + bytes(33 * 8 + 2 + 13)


def packed_message_wide(sysid: int, compid: int, msgid: int = HEARTBEAT_MSGID, size: int = 298) -> bytes:
    """Layout of builds with a 32 bit system ID: system ID at offset 7 (4 bytes),
    component ID at offset 11, message ID at offset 12 (3 bytes)."""
    header = struct.pack("<HBBBBB", 0, 0xFD, 9, 0, 0, 0) + struct.pack("<IB", sysid, compid) + msgid.to_bytes(3, "little")
    return header + bytes(size - len(header))


class LuaSim:
    """One script instance with its own simulated autopilot."""

    def __init__(self, script: Path, params: dict[str, float] | None = None) -> None:
        self.lua = lupa.LuaRuntime(unpack_returned_tuples=True)
        self.lua.execute(PRELUDE)
        self.g = self.lua.globals()
        self.sim = self.g.SIM
        for name, value in (params or {}).items():
            self.sim.params[name] = value
        self.now_ms = 0
        self.g.sim_load(script.read_text(encoding="utf-8"), script.name)

    # -- time -----------------------------------------------------------------

    def step(self) -> None:
        """Wait for the delay that the script asked for, then call it."""
        self.now_ms += int(self.sim.delay)
        self.sim.now_ms = self.now_ms
        self.g.sim_step()

    def run(self, duration_ms: int) -> None:
        end = self.now_ms + duration_ms
        while self.now_ms + int(self.sim.delay) <= end:
            self.step()

    def run_until_text(self, needle: str, limit_ms: int) -> int:
        """Step until a STATUSTEXT with `needle` appears. Returns its time."""
        end = self.now_ms + limit_ms
        seen = len(self.texts())
        while self.now_ms < end:
            self.step()
            for time_ms, _severity, text in self.texts()[seen:]:
                if needle in text:
                    return time_ms
        raise AssertionError(f"no STATUSTEXT containing {needle!r} within {limit_ms} ms: {self.texts()}")

    # -- inputs ---------------------------------------------------------------

    def set_param(self, name: str, value: float) -> None:
        self.sim.params[name] = value

    def param(self, name: str):
        return self.sim.params[name]

    def push_message(self, data: bytes, chan: int = 2) -> None:
        self.g.sim_push_rx(data, chan, self.now_ms)

    # -- outputs --------------------------------------------------------------

    def texts(self) -> list[tuple[int, int, str]]:
        items = [self.sim.texts[index] for index in range(1, len(self.sim.texts) + 1)]
        return [(int(item.t), int(item.severity), item.text) for item in items]

    def text_strings(self) -> list[str]:
        return [text for _, _, text in self.texts()]

    def count_text(self, needle: str) -> int:
        return sum(1 for text in self.text_strings() if needle in text)

    def set_mode_calls(self) -> list[int]:
        calls = self.sim.set_mode_calls
        return [int(calls[index]) for index in range(1, len(calls) + 1)]

    def named(self, name: str):
        return self.sim.named[name]

    def named_count(self, name: str) -> int:
        return int(self.sim.named_counts[name] or 0)
