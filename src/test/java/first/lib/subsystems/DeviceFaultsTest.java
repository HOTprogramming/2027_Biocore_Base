package first.lib.subsystems;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/** Motor faults: found by name, shown as a driver station alert (CTRE faults can't be faked). */
class DeviceFaultsTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void everyCtreFaultIsWatched_byItsName() {
    DeviceFaults f = new DeviceFaults("Test/Faults57", new TalonFX(57, new CANBus("rio")));
    List<String> names = List.of(f.faultNames());
    assertTrue(names.contains("RotorFault1"), names.toString());
    assertTrue(names.contains("Hardware") && names.contains("Undervoltage"), names.toString());
    // a current limit or soft limit working isn't a fault (the pivot holds against its hard stop)
    assertFalse(
        names.contains("StatorCurrLimit") || names.contains("ForwardSoftLimit"), names.toString());
    DeviceFaults c = new DeviceFaults("Test/Faults58", new CANcoder(58, new CANBus("rio")));
    assertTrue(List.of(c.faultNames()).contains("BadMagnet"), List.of(c.faultNames()).toString());
  }

  @Test
  void anActiveFaultOrALostDeviceRaisesTheAlert() {
    DeviceFaults f = new DeviceFaults("Shooter/Test59", new TalonFX(59, new CANBus("rio")));
    f.publish(new String[0], new String[] {"Undervoltage"}, true);
    assertFalse(f.alert.get(), "a sticky fault alone isn't an alert");
    assertEquals(0, f.faults().length);

    f.publish(new String[] {"RotorFault1"}, new String[0], true);
    assertTrue(f.alert.get());
    assertEquals("Shooter/Test59: RotorFault1", f.alert.getText());
    assertArrayEquals(new String[] {"RotorFault1"}, f.faults());

    f.publish(new String[0], new String[0], false);
    assertTrue(f.alert.get());
    assertEquals("Shooter/Test59: not connected (CAN)", f.alert.getText());
    assertFalse(f.isConnected());

    f.publish(new String[0], new String[0], true);
    assertFalse(f.alert.get(), "cleared when the fault is gone");
    assertTrue(f.isConnected());
  }
}
