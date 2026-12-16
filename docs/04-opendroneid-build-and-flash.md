# 04. OpenDroneID build and flash

Scope: ArduCopter firmware with OpenDroneID for the Pixhawk 6C, and the
Holybro Remote ID module (SKU 21514) on CAN1.

## 1. Why a special firmware is necessary

The standard `Pixhawk6C` firmware has no OpenDroneID support. The `DID_*`
parameters do not exist in it, and the Remote ID module gets no position
data. Evidence: `libraries/AP_HAL_ChibiOS/hwdef/Pixhawk6C/hwdef.dat` does not
set `AP_OPENDRONEID_ENABLED`.

Check on the vehicle: after you load `params/opendroneid_template.param`
twice with a reboot, `DID_ENABLE` must exist. `x500-preflight --opendroneid`
shows this message if it does not:

```
DID_* missing: this firmware has no OpenDroneID support (docs/04)
```

## 2. Option A: custom build server

1. Open the ArduPilot custom firmware build server
   (`https://custom.ardupilot.org`).
2. Select the vehicle `Copter`, the branch of the 4.7 release and the board
   `Pixhawk6C`.
3. In the feature category "Ident", select `OpenDroneID`.
4. Keep these features selected (names from `Tools/scripts/build_options.py`):
   `SCRIPTING`, `DroneCAN`, `RANGEFINDER_MAVLINK`, `OPTICALFLOW_MAV`,
   `FENCE`, `RC_CRSF`.
5. Build. Download `arducopter.apj`.

## 3. Option B: local build

On Linux or WSL, in an ArduPilot source tree of the 4.7 release:

```
git submodule update --init --recursive
./waf configure --board Pixhawk6C --enable-opendroneid
./waf copter
```

The firmware file is `build/Pixhawk6C/bin/arducopter.apj`.

## 4. Flash

1. Make sure that the propellers are OFF. Disconnect the battery.
2. Connect the Pixhawk 6C with USB.
3. In the ground station, select "Load custom firmware". Select
   `arducopter.apj`.
4. Wait for the reboot.
5. Read the firmware version. It must be ArduCopter 4.7.x.
6. Load the parameter files (docs/02 section 2), with
   `opendroneid_template.param` as the last file. Load twice, with a reboot
   after each load.

## 5. Parameters in `opendroneid_template.param`

| Parameter | Value | Function |
| --- | --- | --- |
| `CAN_P1_DRIVER` | 1 | CAN1 uses driver 1 |
| `CAN_D1_PROTOCOL` | 1 | Driver 1 is DroneCAN |
| `DID_ENABLE` | 1 | OpenDroneID on |
| `DID_CANDRIVER` | 1 | Send Remote ID data on DroneCAN driver 1 |
| `DID_MAVPORT` | -1 | No MAVLink serial port for Remote ID |
| `DID_OPTIONS` | 1 | Arming waits until the module is ready. An outdoor flight sign-off expects 1 |

`DID_OPTIONS` bit 0 is `EnforcePreArmChecks`. With `DID_OPTIONS,1` the
vehicle arms only when the module is ready: UAS ID set, GPS fix, operator
location received. Props-off bench work needs no arming, so the template
value is 1 from the first load.

Outdoor sign-off, with your port in place of `COM7:57600` and `auline` in
place of `zeee` for the Li-ion pack:

```
x500-preflight --connect COM7:57600 --battery zeee --env outdoor --opendroneid --interactive
```

An outdoor run without `--opendroneid` is never a flight sign-off: the report
lists `outdoor run without --opendroneid`. With `--opendroneid` the tool
expects `DID_OPTIONS,1` on the vehicle, and its pre-arm check passes only
when the module is ready, so keep the ground station connected and sending
the operator location during the run.

Indoor cage: the module has no GPS fix indoors, so the vehicle does not arm
with `DID_OPTIONS,1`. For cage flights only, set `DID_OPTIONS,0` and run
the indoor check without `--opendroneid`:

```
x500-preflight --connect COM7:57600 --battery zeee --env indoor --interactive
```

Before the next outdoor flight, load `opendroneid_template.param` again:
an outdoor run with `--opendroneid` fails the parameter check while
`DID_OPTIONS` is 0.

## 6. Module set-up

The identity data is not an autopilot parameter. It stays out of this
repository.

| Item | Where you set it | Value |
| --- | --- | --- |
| UAS ID (serial number) | Remote ID module | `<YOUR_UAS_SERIAL>` |
| Operator ID | Ground station, Remote ID page | `<YOUR_OPERATOR_ID>` |
| Registration number | Label on the airframe | `<YOUR_FAA_REGISTRATION_NUMBER>` |

1. Connect the module to CAN1 with the 4-pin GH cable.
2. Power the vehicle. In the ground station, open the DroneCAN device list.
   Make sure that the module is in the list.
3. Open the parameters of the module. Set the UAS type and the UAS ID type.
   Make sure that the UAS ID is the serial number on the module label.
4. Open the Remote ID page of the ground station. Enter the operator ID.
5. Go outdoors. Wait for the GPS fix.
6. Make sure that the Remote ID status is "ready" (arm status OK).
7. Use a Remote ID receiver app on a phone. Make sure that it shows the
   vehicle.
8. Make sure that `DID_OPTIONS` is 1, the value of the template.

The parameter names in the module depend on its firmware version. Read them
on the module. They were not checked for this repository.

## 7. Before the first flight outside

1. Make sure that the module is on the FAA list of accepted declarations of
   compliance.
2. Add the serial number of the module to the registration of the aircraft.
3. Put the registration number on the outside of the airframe.

These three steps are a legal obligation of the operator. This document
does not replace the regulations.

## 8. SITL result

The SITL build has the `DID_*` and `CAN_*` parameters. All 6 lines of
`opendroneid_template.param` loaded and read back correctly in all 4
combinations that include it (`verification/sitl_params.txt`). A Remote ID
module was not simulated.

Next: [05. RadioMaster Pocket ELRS set-up](05-radiomaster-pocket-elrs-setup.md).
