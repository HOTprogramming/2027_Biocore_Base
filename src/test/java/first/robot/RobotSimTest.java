package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.RobotManager.State;
import first.robot.util.Field;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.GamepadSim;

/**
 * Runs the whole robot program in simulation, headless (CTRE's swerve simulation, simulated
 * motors), driven by a simulated driver station and gamepad, through each opmode.
 */
class RobotSimTest {
  final NetworkTable live = NetworkTableInstance.getDefault().getTable("HOT");
  Robot robot;
  GamepadSim driver;

  void hold(double seconds) throws InterruptedException {
    long end = System.nanoTime() + (long) (seconds * 1e9);
    while (System.nanoTime() < end) {
      DriverStationSim.notifyNewData();
      Thread.sleep(20);
    }
  }

  /** Picks an opmode by name on the simulated driver station. */
  void select(String name) throws InterruptedException {
    DriverStationSim.setEnabled(false);
    hold(0.3);
    for (OpModeOption option : DriverStationSim.getOpModeOptions()) {
      if (option.name.equals(name)) {
        DriverStationSim.setRobotMode(option.getMode());
        DriverStationSim.setOpMode(option.id);
        hold(0.3);
        return;
      }
    }
    throw new AssertionError("no opmode named " + name);
  }

  void enable() throws InterruptedException {
    DriverStationSim.setEnabled(true);
    hold(0.5);
  }

  void press(Gamepad.Button button) throws InterruptedException {
    driver.setButton(button, true);
    driver.notifyNewData();
    hold(0.1);
    driver.setButton(button, false);
    driver.notifyNewData();
    hold(0.1);
  }

  Translation2d position() {
    return robot.drivetrain.pose().getTranslation();
  }

  /**
   * How far the robot has moved from {@code start} in the direction {@code heading}. Measured this
   * way (not as x), the checks work with either field origin (see {@link Field#ORIGIN}).
   */
  double movedAlong(Translation2d start, Rotation2d heading) {
    return position().minus(start).dot(new Translation2d(1, heading));
  }

  String pitStep() {
    return live.getEntry("Pit/Step").getString("");
  }

  String pitState() {
    return live.getEntry("Pit/State").getString("");
  }

  /** The pit test's dead-man: both driver triggers. */
  void holdTriggers(boolean held) throws InterruptedException {
    driver.setLeftTriggerAxis(held ? 1.0 : 0.0);
    driver.setRightTriggerAxis(held ? 1.0 : 0.0);
    driver.notifyNewData();
    hold(0.2);
  }

  /** Waits up to {@code seconds} for {@code done}; true if it happened. */
  boolean waitFor(java.util.function.BooleanSupplier done, double seconds)
      throws InterruptedException {
    long end = System.nanoTime() + (long) (seconds * 1e9);
    while (System.nanoTime() < end) {
      if (done.getAsBoolean()) {
        return true;
      }
      hold(0.1);
    }
    return done.getAsBoolean();
  }

  @Test
  void theWholeRobot() throws InterruptedException {
    assertTrue(HAL.initialize());
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    robot = new Robot();
    Thread robotThread = new Thread(robot::startCompetition, "robot-main");
    robotThread.setDaemon(true);
    robotThread.start();
    driver = new GamepadSim(0);
    DriverStationSim.setDsAttached(true);
    hold(1.0);

    try {
      assertEquals(State.DISABLED, robot.manager.state(), "disabled at power-on");

      // ---- Teleop: the left stick drives the robot forward.
      select("Teleop");
      enable();
      assertEquals(State.IDLE, robot.manager.state());

      // Every motor's faults are on dashboards all the time (HOTWire reads HOT/Motors/...).
      assertTrue(
          live.getEntry("Motors/Intake/Pivot/Connected").getBoolean(false), "pivot connected");
      String[] pivotFaults =
          live.getEntry("Motors/Intake/Pivot/Faults").getStringArray(new String[] {"?"});
      assertEquals(0, pivotFaults.length, "pivot faults: " + String.join(", ", pivotFaults));
      for (String m :
          new String[] {"Intake/Roller2", "Shooter/Flywheel", "Drive/FrontLeft/Steer"}) {
        assertTrue(live.containsKey("Motors/" + m + "/Faults"), m + " faults published");
      }
      assertTrue(live.containsKey("Motors/Drive/BackRight/CANcoder/Faults"), "CANcoders too");
      // Field-relative: "forward" is away from our alliance wall.
      Translation2d start = position();
      driver.setLeftY(-1.0);
      driver.notifyNewData();
      hold(1.5);
      double moved = movedAlong(start, Field.driverForward());
      assertTrue(moved > 0.5, "should drive away from our wall, moved " + moved + " m");
      driver.setLeftY(0);
      driver.notifyNewData();

      // Hold the shooter trigger: the flywheel spins up to speed. Let go: it stops.
      driver.setRightTriggerAxis(1.0);
      driver.notifyNewData();
      hold(2.0);
      assertTrue(robot.shooter.atSpeed(), "flywheel at speed: " + robot.shooter.flywheelSpeed());
      driver.setRightTriggerAxis(0);
      driver.notifyNewData();
      hold(0.5);
      assertFalse(robot.shooter.atSpeed(), "flywheel stopping");

      // Hold the intake trigger: the robot manager intakes, the pivot deploys, then the rollers.
      driver.setLeftTriggerAxis(1.0);
      driver.notifyNewData();
      hold(1.5);
      assertEquals(State.INTAKING, robot.manager.state());
      assertEquals("INTAKING", live.getEntry("RobotManager/State").getString(""));
      assertTrue(robot.intake.isDeployed(), "pivot deployed");
      assertTrue(robot.intake.rollerSpeed() > 10, "rollers spinning in");

      // Let go: back to idle, the rollers stop and the pivot comes in.
      driver.setLeftTriggerAxis(0);
      driver.notifyNewData();
      hold(1.5);
      assertEquals(State.IDLE, robot.manager.state());
      assertTrue(robot.intake.rollerSpeed() < 10, "rollers stopping");
      assertTrue(robot.intake.isStowed(), "pivot stowed");

      // Hold outtake while intaking: outtake wins.
      driver.setLeftTriggerAxis(1.0);
      driver.setButton(Gamepad.Button.LEFT_BUMPER, true);
      driver.notifyNewData();
      hold(0.5);
      assertEquals(State.OUTTAKING, robot.manager.state());
      assertFalse(live.containsKey("Pit/Intake/RollerVelocity"), "readings live only in pit test");

      // Disable while outtaking, then enable: everything starts again from IDLE.
      DriverStationSim.setEnabled(false);
      hold(0.5);
      assertEquals(State.DISABLED, robot.manager.state());
      driver.setLeftTriggerAxis(0);
      driver.setButton(Gamepad.Button.LEFT_BUMPER, false);
      driver.notifyNewData();
      enable();
      assertEquals(State.IDLE, robot.manager.state());

      // ---- Auto: drives forward with the intake running, then stops.
      select("Drive and Intake");
      // Robot-relative: "forward" is the way the robot faces.
      start = position();
      Rotation2d facing = robot.drivetrain.pose().getRotation();
      enable();
      hold(0.7);
      assertEquals(State.INTAKING, robot.manager.state());
      hold(2.0);
      assertEquals(State.IDLE, robot.manager.state());
      moved = movedAlong(start, facing);
      assertTrue(moved > 1.0, "auto should drive the way the robot faces, moved " + moved + " m");

      // Disable in the middle of the auto's intaking, then run the auto again: it intakes again
      // (the state machine is the same object, so this catches transitions that remember too much).
      select("Drive and Intake");
      enable();
      assertEquals(State.INTAKING, robot.manager.state());
      DriverStationSim.setEnabled(false);
      hold(0.5);
      assertEquals(State.DISABLED, robot.manager.state());
      enable();
      assertEquals(State.INTAKING, robot.manager.state(), "intakes again after a disable");
      hold(2.0);
      assertEquals(State.IDLE, robot.manager.state());

      // ---- Pit test: nothing runs until both triggers are held; then every step runs by itself.
      select("Pit Test");
      enable();
      assertEquals("idle", pitState());
      assertEquals("", pitStep());
      String[] steps = live.getEntry("Pit/Steps").getStringArray(new String[0]);
      assertEquals(6, steps.length);
      assertEquals("1/6 Intake stow", steps[0]);
      assertEquals(6, live.getEntry("Pit/StepCount").getInteger(0));
      holdTriggers(true);
      assertEquals("running", pitState());
      assertEquals("1/6 Intake stow", pitStep());
      assertTrue(live.getEntry("Pit/Held").getBoolean(false), "dead-man held");
      // Step 1 runs at least 2 s, then step 2 starts by itself.
      assertTrue(waitFor(() -> pitStep().startsWith("2/6 Intake deploy"), 5.0), pitStep());
      assertEquals(2, live.getEntry("Pit/StepIndex").getInteger(0));
      // Pit test only: readings on dashboards too.
      hold(1.5);
      assertTrue(live.getEntry("Pit/Intake/RollerVelocity").getDouble(0) > 10, "live roller");
      assertTrue(live.containsKey("Pit/Drive/TotalAmps"), "live drive amps");
      // Let go: the step stops and the test pauses; hold again: that step starts over.
      holdTriggers(false);
      assertEquals("paused", pitState());
      assertTrue(pitStep().startsWith("2/6"), pitStep());
      assertFalse(live.getEntry("Pit/Held").getBoolean(true), "dead-man let go");
      holdTriggers(true);
      assertEquals("running", pitState());
      assertTrue(pitStep().startsWith("2/6"), "the same step again: " + pitStep());
      // Keep holding: the rest of the steps run, then the test is finished.
      assertTrue(waitFor(() -> pitState().equals("finished"), 25.0), pitState() + " " + pitStep());
      assertTrue(pitStep().startsWith("6/6 Turn"), pitStep());
      holdTriggers(false);
      DriverStationSim.setEnabled(false);
      hold(0.5);
      assertEquals("finished", pitState(), "a finished run stays finished when disabled");

      // Disable partway: the run is aborted, and that stays on dashboards for HOTWire.
      select("Pit Test");
      enable();
      assertEquals("idle", pitState());
      holdTriggers(true);
      assertEquals("running", pitState());
      DriverStationSim.setEnabled(false);
      hold(0.5);
      holdTriggers(false);
      assertEquals("aborted", pitState());
    } finally {
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.endCompetition();
      robotThread.join(2000);
    }
  }
}
