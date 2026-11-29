package first.lib.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/** Leader and follower motors in components (simulated motors). */
class FollowerTest {
  @BeforeAll
  static void enable() {
    assertTrue(HAL.initialize());
    // Simulated TalonFXs only drive while the robot is enabled.
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterAll
  static void disable() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  static Kraken motor(int id, String bus) {
    return new Kraken("Test/Follow" + id, id, bus, rollerConfig(), new SimMotor(0.001, 1.0));
  }

  static TalonFXConfiguration rollerConfig() {
    var config = new TalonFXConfiguration();
    config.Slot0.kV = 0.12;
    config.Slot0.kP = 0.1;
    return config;
  }

  /** Runs the component's loop for {@code seconds}, asking for {@code rps} every loop. */
  static void run(VelocityComponent c, double rps, double seconds) throws InterruptedException {
    long end = System.nanoTime() + (long) (seconds * 1e9);
    while (System.nanoTime() < end) {
      DriverStationSim.notifyNewData();
      c.update();
      c.setTarget(rps);
      Thread.sleep(20);
    }
  }

  @Test
  void aFollowerOnAnotherBusIsRefused() {
    Kraken leader = motor(30, "rio");
    Kraken other = motor(31, "other");
    var e =
        assertThrows(
            IllegalArgumentException.class,
            () ->
                new VelocityComponent(leader, Kraken.VelocityControl.VELOCITY_VOLTAGE, 50, 2)
                    .follower(other, MotorAlignmentValue.Aligned));
    assertTrue(e.getMessage().contains("leader's bus"), e.getMessage());
  }

  @Test
  void stoppingNeverTakesAFollowerOffItsLeader() {
    Kraken leader = motor(32, "rio");
    Kraken follower = motor(33, "rio");
    var arm =
        new PositionComponent(leader, Kraken.PositionControl.MOTION_MAGIC_VOLTAGE, 0, 1, 0.01, true)
            .follower(follower, MotorAlignmentValue.Aligned);
    arm.setTarget(0.5);
    arm.stop();
    arm.setTarget(5); // refused
    arm.update();
    assertEquals("Follower", follower.talon.getAppliedControl().getName());
    assertEquals("NeutralOut", leader.talon.getAppliedControl().getName());
  }

  @Test
  void anOpposedFollowerSpinsTheOtherWay() throws InterruptedException {
    Kraken leader = motor(34, "rio");
    Kraken follower = motor(35, "rio");
    var roller =
        new VelocityComponent(leader, Kraken.VelocityControl.VELOCITY_VOLTAGE, 80, 2)
            .follower(follower, MotorAlignmentValue.Opposed);
    run(roller, 20, 1.5);
    assertTrue(leader.velocity > 10, "leader spins up: " + leader.velocity);
    // Opposed: the follower is driven the other way (its motor voltage has the other sign)...
    double leaderVolts = leader.talon.getSimState().getMotorVoltage();
    double followerVolts = follower.talon.getSimState().getMotorVoltage();
    assertTrue(leaderVolts * followerVolts < 0, leaderVolts + " V vs " + followerVolts + " V");
    // ...but its invert flips too, so its sensor reads the same speed as the leader.
    assertEquals(leader.velocity, follower.velocity, 3, "follower reads the leader's speed");

    roller.stop();
    run(roller, 0, 1.0);
    assertFalse(
        Math.abs(follower.velocity) > 2, "follower stops with its leader: " + follower.velocity);
  }

  @Test
  void independentMotorsEachRunTheSpeed() throws InterruptedException {
    Kraken a = motor(36, "rio");
    Kraken b = motor(37, "rio");
    var roller = new VelocityComponent(a, Kraken.VelocityControl.VELOCITY_VOLTAGE, 80, 2, b);
    run(roller, 20, 1.5);
    assertEquals(20, a.velocity, 3);
    assertEquals(20, b.velocity, 3);
    assertEquals("VelocityVoltage", b.talon.getAppliedControl().getName());
    // currents add up over every motor
    assertEquals(a.statorAmps + b.statorAmps, roller.statorAmps(), 1e-9);
    assertEquals(a.supplyAmps + b.supplyAmps, roller.supplyAmps(), 1e-9);
  }
}
