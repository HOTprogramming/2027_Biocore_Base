package first.lib.subsystems;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;

/**
 * A simple physics model for one Kraken X60, used only in simulation. Each loop it takes the
 * voltage the TalonFX is applying, moves the model, and feeds position and velocity back to the
 * simulated TalonFX (and CANcoder, if any).
 */
public final class SimMotor {
  private final double inertia;
  private final double gearRatio;
  private DCMotorSim model;
  private TalonFXSimState talonSim;
  private CANcoderSimState cancoderSim;

  /**
   * @param inertia moment of inertia at the mechanism, kg m^2 (small values move quickly)
   * @param gearRatio rotor rotations per mechanism rotation
   */
  public SimMotor(double inertia, double gearRatio) {
    this.inertia = inertia;
    this.gearRatio = gearRatio;
  }

  /** A model when running in simulation; null on the robot. */
  public static SimMotor ifSimulation(double inertia, double gearRatio) {
    return Utils.isSimulation() ? new SimMotor(inertia, gearRatio) : null;
  }

  void attach(TalonFX talon, CANcoder cancoder) {
    DCMotor gearbox = DCMotor.getKrakenX60Foc(1);
    model =
        new DCMotorSim(
            Models.singleJointedArmFromPhysicalConstants(gearbox, inertia, gearRatio), gearbox);
    talonSim = talon.getSimState();
    cancoderSim = cancoder == null ? null : cancoder.getSimState();
  }

  void step(double dt) {
    talonSim.setSupplyVoltage(12.0);
    model.setInputVoltage(talonSim.getMotorVoltage());
    model.update(dt);
    double mechRot = Units.radiansToRotations(model.getAngularPosition());
    double mechRps = Units.radiansToRotations(model.getAngularVelocity());
    talonSim.setRawRotorPosition(mechRot * gearRatio);
    talonSim.setRotorVelocity(mechRps * gearRatio);
    if (cancoderSim != null) {
      cancoderSim.setRawPosition(mechRot);
      cancoderSim.setVelocity(mechRps);
    }
  }
}
