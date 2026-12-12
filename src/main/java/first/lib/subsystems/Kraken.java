package first.lib.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import java.util.function.Supplier;
import org.wpilib.epilogue.Logged;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.util.Alert;

/**
 * One Kraken (TalonFX), optionally with a CANcoder. Components use it; nothing else should.
 *
 * <ul>
 *   <li>Applies its configuration, retrying up to {@link #CONFIG_ATTEMPTS} times, and remembers
 *       whether it worked ({@link #isConfigured()}). A failed configuration also raises a driver
 *       station alert.
 *   <li>{@link #refresh()} reads the motor once per loop; then {@link #position}, {@link #velocity}
 *       and the currents give one consistent set of readings for the whole loop.
 *   <li>Only the signals we use are sent, at {@link #SIGNAL_HZ}.
 *   <li>Commands are sent only when they change, which keeps CAN traffic down. Phoenix still
 *       repeats the last request on its own as a keepalive.
 *   <li>In simulation, an optional {@link SimMotor} moves the motor.
 *   <li>Its faults (and its CANcoder's) are on dashboards all the time, with a driver station alert
 *       for an active fault ({@link DeviceFaults}, under {@code HOT/Motors/<name>/}).
 * </ul>
 */
@Logged(strategy = Logged.Strategy.OPT_IN)
public final class Kraken {
  /** How many times to try applying a configuration before giving up. */
  public static final int CONFIG_ATTEMPTS = 5;

  /** How often the motor sends the readings we use (Hz): once per 20 ms robot loop. */
  public static final double SIGNAL_HZ = 50;

  public final String name;
  public final TalonFX talon;
  public final CANcoder cancoder;
  private final SimMotor sim;

  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final StatusSignal<Current> statorSignal;
  private final StatusSignal<Current> supplySignal;

  /**
   * How a speed is sent. {@code VELOCITY_*} asks for the new speed at once; {@code
   * MOTION_MAGIC_VELOCITY_*} ramps to it at the MotionMagicAcceleration in the configuration
   * (gentler spin-up). The gains in the motor's configuration must match: volts for {@code
   * *_VOLTAGE}, amps for {@code *_TORQUE_CURRENT} (needs Phoenix Pro; capped by the TorqueCurrent
   * peaks).
   */
  public enum VelocityControl {
    /** VelocityVoltage. Gains in volts (kV about 0.12 for a Kraken X60). */
    VELOCITY_VOLTAGE,
    /** VelocityTorqueCurrentFOC. Gains in amps. */
    VELOCITY_TORQUE_CURRENT,
    /** MotionMagicVelocityVoltage. Gains in volts. */
    MOTION_MAGIC_VELOCITY_VOLTAGE,
    /** MotionMagicVelocityTorqueCurrentFOC. Gains in amps. */
    MOTION_MAGIC_VELOCITY_TORQUE_CURRENT
  }

  /**
   * How a position is sent. {@code POSITION_*} goes straight to the target as fast as the gains
   * push it; {@code MOTION_MAGIC_*} follows a profile from the MotionMagic configuration (cruise
   * velocity and acceleration; Expo uses its kV and kA instead). {@code *_VOLTAGE} gains are in
   * volts, {@code *_TORQUE_CURRENT} gains in amps (needs Phoenix Pro; capped by the TorqueCurrent
   * peaks).
   */
  public enum PositionControl {
    POSITION_VOLTAGE,
    POSITION_TORQUE_CURRENT,
    MOTION_MAGIC_VOLTAGE,
    MOTION_MAGIC_TORQUE_CURRENT,
    MOTION_MAGIC_EXPO_VOLTAGE,
    MOTION_MAGIC_EXPO_TORQUE_CURRENT
  }

  private final VelocityVoltage velocityVoltage = new VelocityVoltage(0);
  private final VelocityTorqueCurrentFOC velocityTorque = new VelocityTorqueCurrentFOC(0);
  private final MotionMagicVelocityVoltage motionMagicVelocityVoltage =
      new MotionMagicVelocityVoltage(0);
  private final MotionMagicVelocityTorqueCurrentFOC motionMagicVelocityTorque =
      new MotionMagicVelocityTorqueCurrentFOC(0);
  private final PositionVoltage positionVoltage = new PositionVoltage(0);
  private final PositionTorqueCurrentFOC positionTorque = new PositionTorqueCurrentFOC(0);
  private final MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0);
  private final MotionMagicTorqueCurrentFOC motionMagicTorque = new MotionMagicTorqueCurrentFOC(0);
  private final MotionMagicExpoVoltage motionMagicExpoVoltage = new MotionMagicExpoVoltage(0);
  private final MotionMagicExpoTorqueCurrentFOC motionMagicExpoTorque =
      new MotionMagicExpoTorqueCurrentFOC(0);
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final Alert configAlert;
  private final DeviceFaults faults;
  private final DeviceFaults cancoderFaults;

  /** Readings from the latest {@link #refresh()}, in mechanism units (after the sensor ratio). */
  @Logged public double position;

  @Logged public double velocity;
  @Logged public double statorAmps;
  @Logged public double supplyAmps;

  /**
   * False if any configuration failed to apply, so current limits, gains and limits are unknown.
   */
  @Logged private boolean configured = true;

  /** The result of the last read: OK, or why the readings may be old (CAN trouble). */
  @Logged private String readStatus = StatusCode.OK.getName();

  // The last command sent, for send-on-change.
  private String lastKind = "";
  private double lastValue = Double.NaN;
  private int lastSlot = -1;
  private boolean failing;
  private double lastRefresh = Double.NaN;

  /** A motor without a CANcoder. {@code sim} may be null (it is, except in simulation). */
  public Kraken(String name, int id, String bus, TalonFXConfiguration config, SimMotor sim) {
    this(name, id, bus, config, -1, null, sim);
  }

  /** A motor with a CANcoder on the same bus. */
  public Kraken(
      String name,
      int id,
      String bus,
      TalonFXConfiguration config,
      int cancoderId,
      CANcoderConfiguration cancoderConfig,
      SimMotor sim) {
    this.name = name;
    configAlert = new Alert(name + " config", name + ": configuration failed", Alert.Level.HIGH);
    CANBus canBus = new CANBus(bus);
    talon = new TalonFX(id, canBus);
    checkConfig(tryUntilOk(() -> talon.getConfigurator().apply(config)), "config");
    if (cancoderId >= 0) {
      cancoder = new CANcoder(cancoderId, canBus);
      checkConfig(
          tryUntilOk(() -> cancoder.getConfigurator().apply(cancoderConfig)), "CANcoder config");
    } else {
      cancoder = null;
    }
    faults = new DeviceFaults(name, talon);
    cancoderFaults = cancoder != null ? new DeviceFaults(name + "/CANcoder", cancoder) : null;
    this.sim = sim;
    if (sim != null) {
      sim.attach(talon, cancoder);
    }
    positionSignal = talon.getPosition();
    velocitySignal = talon.getVelocity();
    statorSignal = talon.getStatorCurrent();
    supplySignal = talon.getSupplyCurrent();
    BaseStatusSignal.setUpdateFrequencyForAll(
        SIGNAL_HZ, positionSignal, velocitySignal, statorSignal, supplySignal);

    // Start neutral (off). This also makes CTRE set up its control code now, at startup: the first
    // command ever sent to any motor takes about 0.3 s on the Systemcore, which made the first loop
    // after enabling overrun when it happened then.
    neutral();
  }

  /** Reads the motor once for this loop (in simulation, moves the model first). */
  public void refresh() {
    double now = Timer.getTimestamp();
    double dt = Double.isNaN(lastRefresh) ? 0 : now - lastRefresh;
    lastRefresh = now;
    if (sim != null && dt > 0) {
      sim.step(dt);
    }
    StatusCode code =
        BaseStatusSignal.refreshAll(positionSignal, velocitySignal, statorSignal, supplySignal);
    readStatus = code.getName();
    position = positionSignal.getValueAsDouble();
    velocity = velocitySignal.getValueAsDouble();
    statorAmps = statorSignal.getValueAsDouble();
    supplyAmps = supplySignal.getValueAsDouble();
    faults.update();
    if (cancoderFaults != null) {
      cancoderFaults.update();
    }
  }

  /**
   * The motor's active faults at the last read (CTRE's names, e.g. "RotorFault1"; empty = none).
   */
  public String[] faults() {
    return faults.faults();
  }

  /** True if every configuration applied. If not, current limits, gains and limits are unknown. */
  public boolean isConfigured() {
    return configured;
  }

  /** The result of the last read: "OK", or why the readings may be old. */
  public String readStatus() {
    return readStatus;
  }

  /** Closed-loop speed (mechanism rotations per second) with the gains in {@code slot}. */
  public void velocity(double rps, int slot, VelocityControl control) {
    command(
        control.name(),
        rps,
        slot,
        () ->
            switch (control) {
              case VELOCITY_VOLTAGE -> velocityVoltage.withVelocity(rps).withSlot(slot);
              case VELOCITY_TORQUE_CURRENT -> velocityTorque.withVelocity(rps).withSlot(slot);
              case MOTION_MAGIC_VELOCITY_VOLTAGE ->
                  motionMagicVelocityVoltage.withVelocity(rps).withSlot(slot);
              case MOTION_MAGIC_VELOCITY_TORQUE_CURRENT ->
                  motionMagicVelocityTorque.withVelocity(rps).withSlot(slot);
            });
  }

  /** Closed-loop position (mechanism rotations) with the gains in {@code slot}. */
  public void position(double rotations, int slot, PositionControl control) {
    command(
        control.name(),
        rotations,
        slot,
        () ->
            switch (control) {
              case POSITION_VOLTAGE -> positionVoltage.withPosition(rotations).withSlot(slot);
              case POSITION_TORQUE_CURRENT -> positionTorque.withPosition(rotations).withSlot(slot);
              case MOTION_MAGIC_VOLTAGE ->
                  motionMagicVoltage.withPosition(rotations).withSlot(slot);
              case MOTION_MAGIC_TORQUE_CURRENT ->
                  motionMagicTorque.withPosition(rotations).withSlot(slot);
              case MOTION_MAGIC_EXPO_VOLTAGE ->
                  motionMagicExpoVoltage.withPosition(rotations).withSlot(slot);
              case MOTION_MAGIC_EXPO_TORQUE_CURRENT ->
                  motionMagicExpoTorque.withPosition(rotations).withSlot(slot);
            });
  }

  /** Open-loop voltage. */
  public void voltage(double volts) {
    command("voltage", volts, 0, () -> voltageRequest.withOutput(volts));
  }

  /**
   * Copies {@code leader}'s output, inside the motor controller. {@code OPPOSED} spins the other
   * way (for motors mirrored on the mechanism). Any other command replaces this, so a follower must
   * never be sent anything else; components handle that.
   */
  void follow(Kraken leader, MotorAlignmentValue alignment) {
    command(
        "follow",
        leader.talon.getDeviceID(),
        alignment.value,
        () -> new Follower(leader.talon.getDeviceID(), alignment));
  }

  /**
   * Logs this motor's readings under {@code Motors/<name>/...} (log file only). For motors that
   * aren't a component's leader; Epilogue logs the leader with its component.
   */
  void logReadings() {
    Telemetry.log("Motors/" + name + "/Position", position);
    Telemetry.log("Motors/" + name + "/Velocity", velocity);
    Telemetry.log("Motors/" + name + "/StatorAmps", statorAmps);
    Telemetry.log("Motors/" + name + "/SupplyAmps", supplyAmps);
    Telemetry.log("Motors/" + name + "/Status", readStatus);
    Telemetry.log("Motors/" + name + "/Configured", configured);
  }

  /** No output: the motor brakes or coasts, as configured. */
  public void neutral() {
    command("neutral", 0, 0, () -> neutralRequest);
  }

  /** Applies a new configuration (for example, other current limits). Slow: call rarely. */
  public void applyConfig(TalonFXConfiguration config) {
    configured = true;
    checkConfig(tryUntilOk(() -> talon.getConfigurator().apply(config)), "config");
    lastKind = ""; // resend the next command
  }

  private void checkConfig(StatusCode code, String what) {
    if (!code.isOK()) {
      configured = false;
      System.err.println("[" + name + "] " + what + " failed: " + code);
    }
    configAlert.set(!configured);
  }

  /** Runs a configuration call until it succeeds, up to {@link #CONFIG_ATTEMPTS} times. */
  private static StatusCode tryUntilOk(Supplier<StatusCode> apply) {
    StatusCode code = StatusCode.OK;
    for (int i = 0; i < CONFIG_ATTEMPTS; i++) {
      code = apply.get();
      if (code.isOK()) {
        break;
      }
    }
    return code;
  }

  /** Sends a command unless it is the same as the last one sent successfully. */
  private void command(String kind, double value, int slot, Supplier<ControlRequest> request) {
    if (kind.equals(lastKind) && value == lastValue && slot == lastSlot) {
      return;
    }
    StatusCode code = talon.setControl(request.get());
    if (code.isOK()) {
      if (failing) {
        failing = false;
        System.err.println("[" + name + "] commands are being accepted again");
      }
      lastKind = kind;
      lastValue = value;
      lastSlot = slot;
    } else {
      lastKind = ""; // not remembered, so it is retried next loop
      if (!failing) { // report when failures start, not every loop
        failing = true;
        System.err.println("[" + name + "] command " + kind + " failed: " + code);
      }
    }
  }
}
