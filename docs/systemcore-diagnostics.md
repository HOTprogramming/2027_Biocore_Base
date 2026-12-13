# The Systemcore's own NetworkTables (port 6810)

The Systemcore runs its own NetworkTables server on **port 6810**, separate from robot code's (5810). It runs even when robot code is stopped, crashed or being deployed, so it's the place to check the robot's health. AdvantageScope calls it "Systemcore Diagnostics"; HOTWire reads it for battery, disk and robot state.

It has about 470 topics, and names can change with OS updates. To list them yourself:

```
cd C:\HOT67\HOTWire
.venv\Scripts\python tools\nt_topics.py --port 6810
```

## The useful ones

**Health (`/sys/...`)**

| Topic | Meaning |
|---|---|
| `/sys/battery` | battery volts |
| `/sys/cpu`, `/sys/temp` | CPU use (%) and temperature (°C) |
| `/sys/ramutil`, `/sys/storageutil` | memory and disk use (%); logs fill the disk |
| `/sys/emmc/status` | built-in storage health ("good") |
| `/sys/faults/canbus_down` | CAN bus fault |
| `/sys/osver` | Systemcore OS version |

**Alerts (`/Netcomm/Alerts/<group>/<level>/<name>/...`)**

Every alert, on or off. `active` is 0 when off; `text` is the message. Level 0 is an error, 1 a warning. Our motor faults are under `CTRE/` (see [logging](logging.md)); robot code's own `Alert`s and CTRE's config errors are here too.

**Robot state (`/Netcomm/...`)**

| Topic | Meaning |
|---|---|
| `/Netcomm/Status/HasUserCode` | robot code is running |
| `/Netcomm/Console/ConsoleLine`, `ErrorInfo` | the last console line, and the last error (loop overruns show here) |
| `/Netcomm/Reporting/Versions/<bus>/<id>/...` | every CTRE device found, by bus and ID: handy for checking wiring |

**CAN (`/diagnostics/...`)**

| Topic | Meaning |
|---|---|
| `/diagnostics/canbusutil` | use of the Systemcore's own CAN ports (%, one per port) |
| `/diagnostics/canbusfps`, `canbuserr` | frames per second and errors per port |

The CANivores' use is in our own log instead (`HOT/CAN/<bus>`), because CTRE's reading for the Systemcore's port is wrong.
