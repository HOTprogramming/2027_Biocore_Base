package first.lib.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/** Components refuse targets that could break something. */
class ComponentLimitsTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  static Kraken motor(int id) {
    return new Kraken("Test/Kraken" + id, id, "rio", new TalonFXConfiguration(), null);
  }

  static PositionComponent arm(int id, boolean calibrated) {
    return new PositionComponent(
        motor(id), Kraken.PositionControl.MOTION_MAGIC_VOLTAGE, 0.0, 1.0, 0.01, calibrated);
  }

  @Test
  void positionsWithinTheSafeRangeAreAccepted() {
    PositionComponent arm = arm(1, true);
    arm.setTarget(0.5);
    assertEquals(0.5, arm.getTarget());
    assertTrue(arm.isActive());
    assertEquals("", arm.refused());
  }

  @Test
  void outOfRangePositionsAreRefused_andTheLastGoodTargetStays() {
    PositionComponent arm = arm(2, true);
    arm.setTarget(0.5);
    arm.setTarget(1.5);
    assertEquals(0.5, arm.getTarget(), "keeps holding the last good target");
    assertTrue(arm.isActive());
    assertTrue(arm.refused().contains("outside"), arm.refused());
    arm.setTarget(Double.NaN);
    assertEquals(0.5, arm.getTarget());
    assertEquals("target is not a number", arm.refused());
    arm.setTarget(0.25);
    assertEquals("", arm.refused(), "a good target clears the refusal");
  }

  @Test
  void anUncalibratedComponentRefusesEveryMove() {
    PositionComponent arm = arm(3, false);
    arm.setTarget(0.5);
    assertEquals(0.0, arm.getTarget());
    assertFalse(arm.isActive(), "goes limp");
    assertEquals("not calibrated", arm.refused());
  }

  @Test
  void speedsAboveTheMaximumAreRefused() {
    VelocityComponent roller =
        new VelocityComponent(motor(4), Kraken.VelocityControl.VELOCITY_VOLTAGE, 50, 2);
    roller.setTarget(40);
    assertEquals(40, roller.getTarget());
    roller.setTarget(-60);
    assertEquals(40, roller.getTarget(), "keeps the last good speed");
    assertTrue(roller.refused().contains("above the maximum"), roller.refused());
    roller.setTarget(0);
    assertFalse(roller.isActive(), "0 stops the roller");
  }
}
