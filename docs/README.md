# How the robot code works

Short guides to the parts of this project, for students and mentors. Start with the top-level [README](../README.md) for where things are.

| Guide | What it covers |
|---|---|
| [Subsystems and motors](subsystems.md) | Building a subsystem from components: one motor, several motors, followers, CANcoders, and wiring it into the robot |
| [The robot manager and robot states](robot-manager.md) | How buttons and autos ask for states, how the manager picks one and runs subsystem commands, adding a state |
| [Systemcore diagnostics server](systemcore-diagnostics.md) | The Systemcore's own NetworkTables server (port 6810): robot state, battery, disk, CPU, alerts and CAN load, even without robot code. Full topic list from the robot |
| [Logging and telemetry](logging.md) | What gets logged and where, adding values (`@Logged`, `Telemetry.log`, `Logging.live`), dashboards, getting and reading the logs, known problems |

More to come: opmodes, vision, the field and alliance.

When the code changes, update the guide in the same commit.
