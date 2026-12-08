# 01. Smoke stopper and power bring-up

Scope: first power on the Rev 1.1 carrier, the Raspberry Pi 5, the AI HAT+ and
the full vehicle. Do each stage in order. Stop at the first value that is
outside its limit.

Propellers stay OFF for every step in this document.

## 1. Limits that you must not exceed

| Item | Limit | Reason |
| --- | --- | --- |
| Voltage on carrier J1 | 18 V maximum. Use 16.0 V on the bench | D1 (SMBJ18A) conducts continuously above 20.0 to 22.1 V |
| Battery | 4S only (16.8 V full) | A 5S or 6S pack destroys D1 |
| Carrier fuse F1 | Littelfuse 5 A Slo-Blo | Protects the carrier, not the tap wire |
| Tap fuse | 7.5 A MINI blade, within 30 mm of the PDB pads | The 16 AWG tap has no other protection upstream of F1 |
| Pololu D24V50F5 load | 3 A continuous in still air until Stage 2 is measured | Estimated loss is 1.9 W at 3 A and 2.7 W at 4 A |
| Pololu D24V50F5 temperature | Stop above 85 C | |
| Header pin engagement (Pi to carrier) | 4 mm minimum | All Pi and HAT 5 V current goes through this joint |

## 2. Before you start

1. Make sure that the inline 7.5 A MINI blade fuse is in the red tap wire,
   30 mm or less from the PDB pads.
2. Make sure that wire 1 (+5 V) is removed from the Pixhawk end of the TELEM2
   cable.
3. Make sure that JP1 on the carrier is open.
4. Make sure that J5 has two shunts: 3-5 and 4-6.
5. Put a strain relief on both tap joints.

A reversed 6-pin GH cable connects Pixhawk TELEM2 5 V to carrier GND. Measure
every cable before it touches a powered port (section 4).

## 3. Phase A: meter checks with no power

Tool: multimeter. Nothing is powered. Do this after soldering and before you
connect a supply.

| # | Mode | Red probe | Black probe | Correct result | Stop if |
| --- | --- | --- | --- | --- | --- |
| A1 | Ohms | J1 pad 2 (+) | J1 pad 1 (-) | Climbs as C1 charges, then stays above 1 kOhm | Steady below 100 Ohm |
| A2 | Diode | J1 pad 1 (-) | J1 pad 2 (+) | 0.5 to 0.7 V (D1 forward) | Open: D1 is missing. Do A3 |
| A3 | Diode | J1 pad 2 (+) | J1 pad 1 (-) | Open after the capacitor charges | About 0.6 V: D1 is installed backwards |
| A4 | Ohms | J1 pad 2 | U1 pin 2 (VIN) | Below 0.5 Ohm (through F1) | Open: fuse or joint |
| A5 | Ohms | J2 pin 2 | J2 pin 6 | Climbs to several kOhm | Below 100 Ohm |
| A6 | Ohms | J2 pin 2 | J2 pin 4 | Below 0.5 Ohm | Open |
| A7 | Ohms | J1 pad 2 | J2 pin 2 | Not a short | Below 10 Ohm |
| A8 | Ohms | J3 pin 1 | J2 pin 2 | Open (JP1) | Any reading: JP1 is bridged |
| A9 | Ohms | J3 pin 1 | J3 pin 6 | Open | Any reading |
| A10 | Ohms | J3 pin 2 | J2 pin 10 | About 33 Ohm (R3) | Open or 0 |
| A11 | Ohms | J3 pin 3 | J2 pin 8 | About 33 Ohm (R2) | Open or 0 |
| A12 | Ohms | J3 pin 2 | J2 pin 8 | Open (no swap) | Any reading |
| A13 | Ohms | J3 pin 4 | J3 pin 6 | About 10 kOhm (R8) | Below 1 kOhm |
| A14 | Ohms | J5 pin 2 | J2 pin 7 | About 47 Ohm (R6) | Open |
| A15 | Ohms | J5 pin 1 | J2 pin 29 | About 47 Ohm (R7) | Open |
| A16 | Ohms | J4 pin 2 | J2 pin 2 | Below 1 Ohm | Open |
| A17 | Ohms | J4 pin 2 | J4 pin 1, then J4 pin 3 | Not a short on either pin | Below 100 Ohm: solder bridge |
| A18 | Ohms | J4 pin 4 | J5 pin 3 | Below 1 Ohm | Open |
| A19 | Ohms | J4 pin 3 | J5 pin 4 | Below 1 Ohm | Open |
| A20 | Ohms | J6 pin 1 | J6 pins 2, 3, 4 | Open to all | Any reading |
| A21 | Ohms | J6 pin 4 | J1 pad 1 | Below 1 Ohm | Open |
| A22 | Ohms | J7 pin 7 | J7 pin 8 | About 9 to 15 kOhm (R5 with R4) | Below 1 kOhm |
| A23 | Diode | J3 pins 2 to 5, J4 pins 3 and 4 | GND, both polarities | Open both ways | About 0.6 V: wrong or rotated ESD part |

## 4. Cable checks, loose on the bench

| Cable | Correct result |
| --- | --- |
| Power tap | The `+` mark of the XT30 goes to the red wire, below 1 Ohm. Open to the black wire |
| GH 6-pin (TELEM2) | Pin n goes to pin n. Then remove wire 1 at the Pixhawk end |
| SH 4-pin (MTF-01P) | Pin n goes to pin n |
| J6 lead (GPS2) | Position 2 to GPS2 pin 2, position 3 to pin 3, position 4 to pin 6. Position 1 is empty |

## 5. Phase B: power-up in stages with a current limit

Supply rule for every stage:

1. Set the voltage and the current limit with the output off and nothing
   connected.
2. Read the display.
3. Connect the load.
4. Switch the output on.

### Stage 0: carrier only. 16.0 V, 0.3 A limit

| Check | Correct result | Stop if |
| --- | --- | --- |
| Supply at switch-on | Short current-limit blip, then constant voltage | Stays in current limit. 0.7 to 1.0 V shows reverse polarity or a backwards D1 |
| Supply current | 0.00 to 0.02 A | Steady above 0.05 A |
| J2 pin 2 to pin 6 | 4.80 to 5.20 V | Outside this range |
| D2 | On | Off with 5 V present: LED is reversed |
| J7 pin 7 | 3.0 V (2.88 to 3.12 V) | Outside this range |
| J3 pin 1 to GND | 0 V | Any voltage: JP1 is bridged |
| J4 pin 2 to pin 1 | 5.0 V | No voltage |
| TP1 | About 16 V. Use the meter only | |
| Ripple, meter on AC mV at J2 pin 2 | A few mV | Tens of mV, or a DC value that moves |
| After 5 minutes | U1 and D1 are at room temperature | D1 is warm: the supply voltage is too high |

### Stage 1: carrier on the Pi 5, no AI HAT+. 16.0 V, 1.5 A limit

Do not connect anything to the USB-C port of the Pi.

1. Install the Active Cooler and the SD card. Then install the carrier.
2. Switch the power on. The correct current during boot is 0.2 to 0.45 A.
3. If the supply goes into current limit and the Pi restarts, set the limit
   to 2.0 A. Then try again.
4. Run `vcgencmd get_throttled`. The correct result is `throttled=0x0`.
5. Run `vcgencmd pmic_read_adc EXT5V_V`. The value must be within 0.1 V of
   the meter value at J2 pin 2.
6. Measure 5 V on the Pi underside at the joints of header pins 2 and 4.

### Stage 2: full stack with the AI HAT+. 16.0 V, 3.0 A limit, then 5.0 A

Do this stage only with 4 mm or more of header pin engagement.

1. Boot at the 3.0 A limit. The correct idle current is 0.3 to 0.6 A.
2. Run `lspci`. Make sure that the Hailo device is in the list.
3. Run `hailortcli fw-control identify`. Make sure that it shows the Hailo-8.
4. Set the limit to 5.0 A. Run the benchmark for 5 minutes with the camera on.
5. Measure during the run:

| Measurement | Pass | Stop |
| --- | --- | --- |
| mV DC, carrier J2 pin 2 joint to Pi pin 2 joint | 60 mV or less | More than 120 mV |
| mV DC, carrier J2 pin 6 joint to Pi pin 6 joint | 30 mV or less | More than 60 mV |
| `EXT5V_V` | 4.85 V or more | Less than 4.75 V |
| `get_throttled` | `0x0` | Any other value |
| Supply current | 0.75 to 1.1 A | Steady above 1.6 A |
| U1 temperature | Below 85 C | Too hot to touch for 1 second |
| C4, header pins 2 and 4 | Warm at most | Hot |

6. If U1 is hot, write down the supply current. That value is your 5 V limit.

## 6. First battery connection with a smoke stopper

A smoke stopper is a current limiter (a lamp or a resettable fuse) between the
battery and the vehicle. It limits the current if there is a short circuit.

Do this only after Stages 0 to 2 are complete on the same harness.

1. Make sure that the propellers are OFF.
2. Connect the smoke stopper to the battery.
3. Connect the vehicle to the smoke stopper. Push the XT60 fully home in one
   movement.
4. Look at the smoke stopper:
   - Lamp dark or dim, or no trip: continue.
   - Lamp bright, or the device trips: disconnect immediately. Find the short.
5. Make sure that the Pixhawk and the carrier D2 LED come on.
6. Disconnect the battery. Remove the smoke stopper.
7. Connect the battery directly. Push the XT60 fully home in one movement.

Do not switch only the negative lead.

If you do not have a smoke stopper, connect a battery only after all stages
above are complete. On a bench supply (16.0 V, 3.0 A), do low throttle work
only. A supply cannot absorb the ESC braking current.

## 7. Ground offset check

1. Put the Pi under load (camera and inference on).
2. Measure mV DC from carrier J7 pin 9 to the USB shell of the Pixhawk.
3. Pass: 20 mV or less.
4. More than 20 mV: the tap ground is weak. Repair the tap joints before
   flight.

## 8. After five minutes on the battery

1. Touch U1, F1, the XT30 and the tap joints. None of them can be hot.
2. Weigh the vehicle. The expected weight is 1.9 to 2.0 kg.

## 9. After a reverse polarity event

1. Replace F1 and D1.
2. Do Phase A again.

Next: [02. Motor order and calibration](02-motor-order-and-calibration.md).
