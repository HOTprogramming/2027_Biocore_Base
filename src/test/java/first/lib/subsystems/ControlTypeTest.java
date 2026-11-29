package first.lib.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/** Every way of sending a speed or a position reaches its target (simulated motors). */
class ControlTypeTest {
  @BeforeAll
  static void enable() {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterAll
  static void disable() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  static boolean torque(String control) {
    return control.endsWith("TORQUE_CURRENT");
  }

  static Kraken motor(int id, TalonFXConfiguration config) {
    config.TorqueCurrent.PeakForwardTorqueCurrent = 40;
    config.TorqueCurrent.PeakReverseTorqueCurrent = -40;
    return new Kraken("Test/Control" + id, id, "rio", config, new SimMotor(0.001, 1.0));
  }

  /** Runs the component's loop for {@code seconds}, asking for {@code target} every loop. */
  static void run(Component c, double target, double seconds) throws InterruptedException {
    long end = System.nanoTime() + (long) (seconds * 1e9);
    while (System.nanoTime() < end) {
      DriverStationSim.notifyNewData();
      c.update();
      c.setTarget(target);
      Thread.sleep(20);
    }
  }

  @ParameterizedTest
  @EnumSource(Kraken.VelocityControl.class)
  void everyVelocityControl(Kraken.VelocityControl control) throws InterruptedException {
    var config = new TalonFXConfiguration();
    if (torque(control.name())) {
      config.Slot0.kP = 5.0; // amps per rps of error
    } else {
      config.Slot0.kP = 0.1; // volts per rps of error
      config.Slot0.kV = 0.12; // volts per rps
    }
    config.MotionMagic.MotionMagicAcceleration = 20; // rps per second (Motion Magic velocity)
    Kraken m = motor(44 + control.ordinal(), config);
    var roller = new VelocityComponent(m, control, 80, 2);

    run(roller, 20, 0.3);
    if (control.name().startsWith("MOTION_MAGIC")) {
      // Ramps at 20 rps per second: about 6 rps after 0.3 s, not 20.
      assertTrue(m.velocity < 12, control + " ramps up: " + m.velocity);
    }
    run(roller, 20, 1.5);
    assertEquals(20, m.velocity, 3, control + " reaches the speed");
    assertTrue(roller.atTarget(), control + " at speed");
  }

  @ParameterizedTest
  @EnumSource(Kraken.PositionControl.class)
  void everyPositionControl(Kraken.PositionControl control) throws InterruptedException {
    var config = new TalonFXConfiguration();
    if (torque(control.name())) {
      config.Slot0.kP = 20; // amps per rotation of error
      config.Slot0.kD = 2; // amps per rps
    } else {
      config.Slot0.kP = 10; // volts per rotation of error
      config.Slot0.kD = 0.5; // volts per rps
      config.Slot0.kV = 0.12; // volts per rps (Motion Magic feedforward)
    }
    config.MotionMagic.MotionMagicCruiseVelocity = 4; // rps
    config.MotionMagic.MotionMagicAcceleration = 20; // rps per second
    config.MotionMagic.MotionMagicExpo_kV = 0.12; // volts per rps
    config.MotionMagic.MotionMagicExpo_kA = 0.05; // volts per rps per second
    Kraken m = motor(51 + control.ordinal(), config);
    var arm = new PositionComponent(m, control, -1, 1, 0.05, true);
    run(arm, 0.5, 2.0);
    assertEquals(0.5, m.position, 0.05, control + " reaches the target");
    assertTrue(arm.atTarget(), control + " at target");
  }
}
