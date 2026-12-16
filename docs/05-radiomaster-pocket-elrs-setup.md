# 05. RadioMaster Pocket ELRS set-up

Scope: RadioMaster Pocket (ELRS 2.4 GHz, EdgeTX) with the RadioMaster RP1 V2
receiver on Pixhawk 6C TELEM3, CRSF protocol.

The switch names in this document (SA, SB, SC, SD, S1) are from the published
Pocket layout. Compare them with the labels on your transmitter before you
start. The bench check in section 7 proves the result on the vehicle.

## 1. Channel plan

| Channel | Function | ArduPilot parameter | Pocket control |
| --- | --- | --- | --- |
| CH1 | Roll | `RCMAP_ROLL,1` | Right stick, left / right |
| CH2 | Pitch | `RCMAP_PITCH,2` | Right stick, up / down |
| CH3 | Throttle | `RCMAP_THROTTLE,3` | Left stick, up / down |
| CH4 | Yaw | `RCMAP_YAW,4` | Left stick, left / right |
| CH5 | Arm / disarm | `RC5_OPTION,153` | SA (2 positions) |
| CH6 | Flight mode, 6 positions | `FLTMODE_CH,6` | SB (bank) and SC (mode) |
| CH7 | Motor Emergency Stop | `RC7_OPTION,31` | SD (2 positions) |
| CH8 | EKF source | `RC8_OPTION,90` | S1 (knob) |

ELRS sends CH5 as one bit. ELRS uses it as the arm channel. Keep the arm
switch on CH5.

## 2. Flight modes on CH6

| Position | PWM band (us) | Target (us) | Mode | Parameter | SB | SC |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | below 1231 | 1165 | STABILIZE | `FLTMODE1,0` | Up | Up |
| 2 | 1231 to 1360 | 1295 | ALT_HOLD | `FLTMODE2,2` | Up | Middle |
| 3 | 1361 to 1490 | 1425 | LOITER | `FLTMODE3,5` | Up | Down |
| 4 | 1491 to 1620 | 1555 | GUIDED | `FLTMODE4,4` | Middle or down | Up |
| 5 | 1621 to 1749 | 1685 | RTL outdoor, LAND indoor | `FLTMODE5,6` outdoor, `FLTMODE5,9` indoor | Middle or down | Middle |
| 6 | 1750 and above | 1815 | LAND | `FLTMODE6,9` | Middle or down | Down |

SB up is the manual bank: STABILIZE, ALT_HOLD, LOITER.
SB middle or down is the automatic bank: GUIDED, RTL, LAND.

Indoors (`env_indoor_cage.param`) position 5 is LAND as well. RTL needs a GPS
position, and it would climb to `RTL_ALT_M` under the net. The switch test of
`x500-preflight --env indoor` expects LAND on position 5.

## 3. EdgeTX model

Create a new model. Set the internal RF to ELRS (CRSF).

### Logical switches

| Switch | Function | V1 | V2 | Use |
| --- | --- | --- | --- | --- |
| L01 | AND | SB up | SC up | Mode position 1 |
| L02 | AND | SB up | SC middle | Mode position 2 |
| L03 | AND | SB up | SC down | Mode position 3 |
| L04 | AND | !SB up | SC up | Mode position 4 |
| L05 | AND | !SB up | SC middle | Mode position 5 |
| L06 | AND | !SB up | SC down | Mode position 6 |
| L07 | a > x | S1 | 20 | EKF source knob is above the centre |
| L08 | a < x | S1 | -20 | EKF source knob is below the centre |
| L09 | Sticky | L07 | L08 | EKF source: on = optical flow. Has hysteresis |

### Mixes

| Channel | Source | Weight | Switch | Multiplex | Result |
| --- | --- | --- | --- | --- | --- |
| CH1 | Ail | 100 | | Add | Roll |
| CH2 | Ele | 100 | | Add | Pitch |
| CH3 | Thr | 100 | | Add | Throttle |
| CH4 | Rud | 100 | | Add | Yaw |
| CH5 | SA | 100 | | Add | Up: 988 us (disarm). Down: 2012 us (arm) |
| CH6 | MAX | -65 | | Add | 1167 us, position 1 |
| CH6 | MAX | -40 | L02 | Replace | 1295 us, position 2 |
| CH6 | MAX | -15 | L03 | Replace | 1423 us, position 3 |
| CH6 | MAX | 11 | L04 | Replace | 1556 us, position 4 |
| CH6 | MAX | 36 | L05 | Replace | 1684 us, position 5 |
| CH6 | MAX | 62 | L06 | Replace | 1817 us, position 6 |
| CH7 | SD | 100 | | Add | Up: 988 us (run). Down: 2012 us (STOP) |
| CH8 | MAX | -100 | | Add | 988 us: EKF source set 1 (GPS) |
| CH8 | MAX | 0 | L09 | Replace | 1500 us: EKF source set 2 (optical flow) |

PWM = 1500 + weight x 5.12 us. Each CH6 value is 55 us or more from the edge
of its band. `tests/test_rc.py` checks this calculation.

Source set 3 has the same values as set 2. A CH8 value at the top also
selects optical flow.

If a switch moves in the wrong direction, invert that mix weight. Do not use
`RCx_REVERSED` for the switches.

## 4. ELRS settings (ExpressLRS Lua script on the transmitter)

| Setting | Value | Reason |
| --- | --- | --- |
| Packet rate | 150 Hz | Good range. Sufficient for this vehicle |
| Telemetry ratio | Std | Sends link statistics to the autopilot |
| Switch mode | Wide | CH6 to CH12 keep 64 or more steps. The six mode values stay apart |
| Model match | On, with the model ID of this model | A different model cannot control the vehicle |

Flash the transmitter module and the receiver with the same ELRS major
version and the same binding phrase.

## 5. Receiver wiring (RP1 V2 to TELEM3)

| RP1 V2 pad | TELEM3 pin (JST-GH 6-pin) |
| --- | --- |
| 5V | Pin 1 (VCC, 5 V) |
| TX | Pin 3 (RX, autopilot input) |
| RX | Pin 2 (TX, autopilot output) |
| GND | Pin 6 (GND) |

Pins 4 and 5 (CTS, RTS) stay open. TELEM3 is USART2. It has no flow control
on the Pixhawk 6C.

## 6. Autopilot parameters (in `x500_v2_base.param`)

| Parameter | Value | Function |
| --- | --- | --- |
| `SERIAL5_PROTOCOL` | 23 | RC input on TELEM3 |
| `RC_PROTOCOLS` | 512 | Bit 9: CRSF only |
| `RC_OPTIONS` | 8736 | Bit 5: throttle must be at zero to arm. Bit 9: no ELRS mode and rate messages. Bit 13: 420 kbaud for ELRS |
| `RSSI_TYPE` | 3 | Signal strength from the receiver protocol |
| `ARMING_RUDDER` | 0 | The rudder stick does not arm or disarm |
| `FS_THR_ENABLE` | 1 outdoor, 3 indoor | Radio failsafe: RTL outdoor, LAND indoor |

Failsafe: the RP1 V2 sends CRSF. When the radio link is lost, it stops the
channel frames. The autopilot then starts the radio failsafe. A setting in the
receiver is not necessary. A receiver with PWM outputs is different: set its
failsafe to "No Pulses".

## 7. Bench check

Propellers OFF.

1. Bind the receiver. Make sure that the receiver LED is solid.
2. Do the radio calibration in the ground station.
3. Run:

```
x500-preflight --connect <PORT> --battery zeee --env outdoor --interactive
```

4. Type `PROPS OFF` when the tool asks.
5. Move each switch when the tool tells you to.

The tool checks 13 positions:

| Step | Correct result |
| --- | --- |
| Arm switch to DISARM, emergency stop to RUN, EKF source to 1 | Each channel is in the low band |
| Flight mode positions 1 to 6 | CH6 is in the correct band. The autopilot shows the correct mode |
| EKF source to 2, then back to 1 | `Using EKF Source Set 2`, then `Using EKF Source Set 1` |
| Emergency stop to STOP | CH7 is in the high band |
| Arm switch to ARM with the emergency stop on | CH5 is in the high band. The vehicle does NOT arm |
| Transmitter off, then on | The autopilot sees the loss of the RC link, then the return |

The arm switch is tested only with the Motor Emergency Stop on. ArduPilot
refuses to arm in that condition (`Arm: Motors Emergency Stopped`). This was
confirmed in SITL (`verification/sitl_preflight.txt`).

A value less than 30 us from a band edge gives a warning. Adjust that mix
weight.

On the bench without a GPS position, LOITER, GUIDED and RTL can be refused.
The tool then shows a warning for those positions, not a failure. STABILIZE,
ALT_HOLD and LAND need no position: if the autopilot refuses one of them
(indoors, the LAND position while the vehicle stays in GUIDED), that is a
failure.

The arm step runs only after the emergency stop step passed, only while a
fresh RC frame still shows CH7 at STOP, only while the autopilot reads back
`RC5_OPTION,153` and `RC7_OPTION,31`, and only if no parameter changed since
the download and the vehicle never reported ARMED. Otherwise the tool
aborts the arm test: it does not ask you to move the arm switch, and the
report fails. The tool also needs at least two autopilot heartbeats after
the arm switch moved, none of them armed, and no "Arming motors" message
(a short arm between two heartbeats shows only there). Lost heartbeats are
a failure, not a pass.

The emergency stop goes back to RUN only when a fresh heartbeat shows the
vehicle disarmed and a fresh RC frame shows CH5 at DISARM. Otherwise the
tool tells you to leave CH7 at STOP, does not run the transmitter-off test,
and the report fails.

A flight mode counts only when an autopilot heartbeat that arrived after
the switch was held in the new position shows it. Indoors, positions 5 and
6 are both LAND: an older heartbeat from position 5 does not prove
position 6.

`PROPS OFF` must be typed at a terminal. With standard input from a pipe or
a file, the switch test is not run.

The transmitter-off test runs only on a vehicle that is proven disarmed
with CH5 at DISARM. It first reads what is still queued and ignores it,
then counts only messages that arrive after each prompt: the loss needs two
SYS_STATUS in a row without RC health. When the transmitter is back on, the
autopilot must also report RC_CHANNELS with 8 or more channels and a
receiver signal (RSSI 1 to 254: 0 is no signal and 255 means unknown).
MAVLink RC overrides on a channel count left over from the receiver fail
the RC link check and the transmitter-off test.

## 8. Arm sequence at the flight line

1. Motor Emergency Stop (SD): RUN.
2. Flight mode: STABILIZE (SB up, SC up).
3. Throttle stick: bottom.
4. Push the safety switch on the GPS.
5. Arm switch (SA): ARM.

To disarm: throttle to the bottom, then the arm switch to DISARM.

Next: [06. Parameter version map](06-param-version-map.md).
