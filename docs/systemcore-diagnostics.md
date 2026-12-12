# Systemcore diagnostics server (NetworkTables port 6810)

The Systemcore OS runs its own NetworkTables 4 server on **port 6810**, separate from robot code's server (5810). It runs whether robot code is running or not, so it shows the robot's state and health even when robot code is stopped, crashed or being deployed. AdvantageScope calls it "Systemcore Diagnostics". WPILib's HAL connects to it as the client "RobotProgram".

Read-only tools can subscribe to it like any NT4 server. HOTWire reads the robot state, battery, disk and health from it (`hotwire/systemserver.py`).

This list was captured in November 2026 (Systemcore OS `limelightosr-2027.0.0-alpha17`, WPILib 2027 alpha-8), with robot code running, disabled, in Utility mode: about 470 topics. Topic names and layouts can change with OS updates, so list them again after updating, with HOTWire's tool:

```
cd C:\HOT67\HOTWire
.venv\Scripts\python tools\nt_topics.py --port 6810
```

## The useful topics

### `/sys/`: Systemcore health

| Topic | Type | Value seen | Meaning |
|---|---|---|---|
| `/sys/battery` | double | 11.545 | Battery voltage at the Systemcore's power input (same as `RobotController.getBatteryVoltage()`) |
| `/sys/brownout` | int | 0 | Brownout |
| `/sys/cpu` | double | 15.5 | CPU use, % |
| `/sys/temp` | double | 38.05 | Systemcore temperature, °C |
| `/sys/ram`, `ramAvail`, `ramtotal` | int | 670 MB, 3.57 GB, 4.24 GB | Memory, bytes |
| `/sys/ramutil` | double | 15.8 | Memory use, % |
| `/sys/storage`, `storageavail`, `storagetotal` | int | 2.28 GB, 4.65 GB, 7.33 GB | Disk used / free / total, bytes (logs live here) |
| `/sys/storageutil` | double | 31.2 | Disk use, % |
| `/sys/emmc/status` | string | "good" | eMMC (built-in storage) health |
| `/sys/emmc/lifetime_a`, `lifetime_b`, `pre_eol` | int | 1, 1, 1 | eMMC wear estimates |
| `/sys/faults/canbus_down`, `canbus_unavail` | int | 0 | CAN bus faults now |
| `/sys/faultcounts/canbus_down`, `canbus_unavail` | int | 0 | CAN bus fault counts |
| `/sys/faults/data` | struct:IOFaults | | brownout, io, rsl, usb, display, imu, ... |
| `/sys/faults/emmcstate` | int | 0 | |
| `/sys/iofreq`, `iorxfreq` | int | 995, 497 | IO loop rates (Hz) |
| `/sys/osver`, `oshash`, `osslot` | string | "limelightosr-2027.0.0-alpha17", ..., "A" | OS version, build hash, A/B slot |
| `/sys/team`, `teamnum` | string, int | "67", 67 | Team number |
| `/sys/dsip` | int | 3232253393 | Driver Station IP as a number (192.168.68.209) |
| `/sys/current3v3`, `dsub`, `hsub`, `wifi/display` | | 0, 0, 0, "" | |

### `/Netcomm/`: robot state and the Driver Station link

| Topic | Type | Meaning |
|---|---|---|
| `/Netcomm/Control/ControlData` | proto:mrc.proto.ProtobufControlData | Robot state from the DS: `ControlWord` (field 5, uint32), match time, joysticks, current opmode hash, game data |
| `/Netcomm/Control/MatchInfo` | proto:mrc.proto.ProtobufMatchInfo | Event name, match number and type (empty without the FMS) |
| `/Netcomm/Control/JoystickDescriptors` | proto | Connected controllers ("Xbox One Controller") |
| `/Netcomm/Control/HasSetWallClock` | boolean | The DS has set the Systemcore's clock (it has no clock battery) |
| `/Netcomm/Control/ServerReady`, `WatchdogActive` | boolean | |
| `/Netcomm/Control/RobotPidAllowed`, `RobotPidRequested` | int | |
| `/Netcomm/Status/HasUserCode`, `HasUserCodeReady` | boolean | Robot code is running / ready |
| `/Netcomm/Status/CurrentOpModeTrace` | int | |
| `/Netcomm/OpModeOptions` | proto:ProtobufAvailableOpModes | The opmodes robot code offers (what the DS lists) |
| `/Netcomm/Console/ConsoleLine` | string | The last console line |
| `/Netcomm/Console/ErrorInfo` | proto:ProtobufErrorInfo | The last error or warning (for example, the loop overrun breakdown `robotPeriodic(): 0.287927s`) |
| `/Netcomm/Console/ProgramCrashInfo` | proto | Crash details |
| `/Netcomm/Display/AnsiText` | string | The Systemcore's display text |
| `/Netcomm/Debug/PacketTimeOffset` | int | |
| `/Netcomm/Outputs/JoystickOutput/0`–`5` | proto | Controller rumble and LEDs |
| `/Netcomm/Reporting/Usage/...` | string | What robot code uses: framework (OpModeRobot), language, WPILib version, opmodes, Epilogue, CTRE Swerve, ... |
| `/Netcomm/Reporting/Versions/<bus>/<id>/<device>` | string | Every CTRE device found, by CAN bus and ID |

**`ControlWord` bits** (field 5 of `ControlData`). These were checked against the Driver Station's own logs, except bit 4:

| Bit | Meaning |
|---|---|
| 0 | enabled |
| 1–2 | mode: 1 autonomous, 2 teleop, 3 utility |
| 3 | e-stop (`0x802c` was seen after e-stops) |
| 4 | FMS attached: **not seen with a real FMS yet** (same order as robot code's `ControlWord` struct) |
| 5 | Driver Station attached |
| 15 | always set (`0x8000`) |

Seen values: `0x8024` teleop disabled, `0x8025` teleop enabled, `0x8022` / `0x8023` auto, `0x8026` / `0x8027` utility. The protobuf schema is published at `/.schema/proto:MrcComm.proto`, and every Driver Station log has a copy.

### `/Netcomm/Alerts/`: every alert, on or off (about 200 topics)

Each alert has two topics: `/Netcomm/Alerts/<group>/<level>/<name>/active` (int: a timestamp while the alert is on, **0 when off**) and `.../text` (string). Level 0 = error, 1 = warning. Groups seen:

- **Robot code's `Alert`s**: `Alerts/0/Intake/Pivot config`, `Alerts/0/Intake/Roller config` (off), and `Alerts/1/opmode-loop-overrun` (on: "Loop time of "0.02"s overrun").
- **DataLogManager**: `lowSpace` (off), `internalStorage` (on: "Logging to SystemCore internal storage. Attach a USB...").
- **Phoenix 6**, for every device (Talon FX, CANcoder, Pigeon 2): `Apply Configs Error`, `Refresh Configs Error`, `FirmVersCheck`, `Apply Configs Warning`, `Refresh Configs Warning` and `Freq Configs` ("Do not apply or refresh configs periodically"); `IsNetworkUp` for each CANivore and `can_s0`; `Signal Logger Stopped`, `Failed Start` and `Low Storage`. None were on.
- **CTRE**: robot code's `Kraken.ALERTS` (CTRE's `AlertableCollection`): every motor, CANcoder and the Pigeon, with its active and sticky faults, `IsConnected` and `HasReset` (for example `CTRE/0/Talon FX 9 ("RF") Fault_RotorFault1`). See `docs/logging.md`.
- **Telemetry**: `warning0_0`, `warning0_1` (on: the `Robot/scheduler` protobuf bug, see the 2027_Biocore notes).

### `/diagnostics/`: network and CAN interfaces

| Topic | Type | Meaning |
|---|---|---|
| `/diagnostics/networkInterfaces` | string[] | lo, eth0, can0, can1, can_s0–s4, can_d0–d19, usb0, usb1, wlan0, docker0 |
| `/diagnostics/<interface>` | double[] | Counters per interface (bytes / packets / errors ...; layout not worked out yet) |
| `/diagnostics/canbusutil` | double[] | CAN bus use, % per bus (10.4 % on bus 0) |
| `/diagnostics/canbusfps` | double[] | CAN frames per second per bus (736) |
| `/diagnostics/canbuserr`, `canbushealth` | double[] | CAN errors and health per bus |
| `/diagnostics/canbusinfo` | struct:CanBusInfoEntry[] | nominal and data bit rates, sample points per bus |

### Other

- `/imu/data` (struct:IMUData: accel[3], gyro[3], quat[4], pitchFlat, ...), `/imu/reset_ack`, `/imu/yaw_zero_ack`: the Systemcore's built-in IMU.
- `/io/0`–`5/dataget` (struct:IOGet: val, rate, period): the Systemcore's IO ports.
- `/mc/...` (motor controller board: banks, encoders, odometry, ports, firmware, OTA) and `/pd/0`–`1/...` (power distribution frames): no values, since none were attached.
- `/.schema/...`: `proto:MrcComm.proto` and the structs `CanBusInfoEntry`, `IMUData`, `IOFaults`, `IOGet`.
