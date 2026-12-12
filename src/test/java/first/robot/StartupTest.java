package first.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.GamepadSim;

/**
 * Starts the robot in simulation and runs every opmode for a few seconds, with the sticks moved and
 * both triggers held. It only checks that nothing crashes, so it doesn't need changing when the
 * robot changes. Test what the robot does on the robot.
 */
class StartupTest {
  static void hold(double seconds) throws InterruptedException {
    long end = System.nanoTime() + (long) (seconds * 1e9);
    while (System.nanoTime() < end) {
      DriverStationSim.notifyNewData();
      Thread.sleep(20);
    }
  }

  @Test
  void everyOpmodeRunsWithoutCrashing() throws InterruptedException {
    assertTrue(HAL.initialize());
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    Robot robot = new Robot();
    Thread robotThread = new Thread(robot::startCompetition, "robot-main");
    robotThread.setDaemon(true);
    robotThread.start();
    GamepadSim driver = new GamepadSim(0);
    DriverStationSim.setDsAttached(true);
    hold(1.0);
    assertTrue(robotThread.isAlive(), "robot code crashed at startup");

    try {
      var opmodes = DriverStationSim.getOpModeOptions();
      assertFalse(opmodes.length == 0, "no opmodes found");
      for (OpModeOption opmode : opmodes) {
        DriverStationSim.setEnabled(false);
        hold(0.3);
        DriverStationSim.setRobotMode(opmode.getMode());
        DriverStationSim.setOpMode(opmode.id);
        hold(0.3);
        DriverStationSim.setEnabled(true);
        driver.setLeftY(-0.5);
        driver.setRightX(0.3);
        driver.setLeftTriggerAxis(1.0);
        driver.setRightTriggerAxis(1.0);
        driver.notifyNewData();
        hold(3.0);
        driver.setLeftY(0);
        driver.setRightX(0);
        driver.setLeftTriggerAxis(0);
        driver.setRightTriggerAxis(0);
        driver.notifyNewData();
        hold(0.5);
        assertTrue(robotThread.isAlive(), "robot code crashed in " + opmode.name);
      }
    } finally {
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.endCompetition();
    }
  }
}
