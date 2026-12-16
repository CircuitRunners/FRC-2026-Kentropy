package frc.lib.io.motor;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import java.util.function.UnaryOperator;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.BaseUnits;
import org.wpilib.units.TimeUnit;
import org.wpilib.units.measure.*;

/**
 * Hardware abstraction for a motor mechanism. State and desired outputs belong to the subsystem.
 */
public interface MotorIO {

  /** Updates the main and follower MotorIO inputs with values from the motors. */
  public default void updateInputs(MotorIOInputs inputs, MotorIOInputs[] followerInputs) {}

  /**
   * Set's the mechanism's current location as a given position.
   *
   * @param mechanismPosition the mechanism's position to set location as.
   */
  public default void setCurrentPosition(Angle mechanismPosition) {}

  /** Set's the mechanism's current location as zero. */
  public default void zeroSensors() {}

  /**
   * Sets the motor to brake or coast.
   *
   * @param wantsBrake Whether to brake or coast. True is brake, false is coast.
   */
  public default void setNeutralBrake(boolean wantsBrake) {}

  public default TalonFXConfiguration getMotorIOConfig() {
    return new TalonFXConfiguration();
  }

  /** Gets whether or not the config is applied successfully to the motor */
  public default boolean getConfigFailed() {
    return false;
  }

  /** Returns the number of configuration applications that failed after all retries. */
  public default int getConfigFailCounter() {
    return 0;
  }

  /**
   * Sets whether to enable or disable soft limits.
   *
   * @param enable Whether to enable or disable soft limits. True is enable, false is disable.
   */
  public default void useSoftLimits(boolean enable) {}

  /** Sets the motor to be idle. Should not be called directly, only applied through Setpoints. */
  public default void setNeutralSetpoint() {}

  /**
   * Sets the motor to be coasting. Should not be called directly, only applied through Setpoints.
   */
  public default void setCoastSetpoint() {}

  /**
   * Sets the motor to run at at given voltage. Should not be called directly, only applied through
   * Setpoints.
   *
   * @param voltage Voltage to run at.
   */
  public default void setVoltageSetpoint(Voltage voltage) {}

  /**
   * Sets the motor to use motion magic control to go to a given position. Should not be called
   * directly, only applied through Setpoints.
   *
   * @param mechanismPosition Mechanism position to go to.
   * @param slot The PID slot to assign
   */
  public default void setMotionMagicSetpoint(Angle mechanismPosition, int slot) {}

  /**
   * Sets the motor to use motion magic control to go to a given position. Should not be called
   * directly, only applied through Setpoints.
   *
   * @param mechanismPosition Mechanism position to go to.
   */
  public default void setMotionMagicSetpoint(Angle mechanismPosition) {}

  /**
   * Sets the motor to go to a given velocity. Should not be called directly, only applied through
   * Setpoints.
   *
   * @param mechanismVelocity Mechanism velocity to go to.
   * @param slot The PID slot to assign
   */
  public default void setVelocitySetpoint(AngularVelocity mechanismVelocity, int slot) {}

  /**
   * Sets the motor to go to a given velocity. Should not be called directly, only applied through
   * Setpoints. DEFAULTS TO SLOT 1
   *
   * @param mechanismVelocity Mechanism velocity to go to.
   */
  public default void setVelocitySetpoint(AngularVelocity mechanismVelocity) {}

  /**
   * Sets the motor to use Motion Magic Velocity control. The acceleration is part of the control
   * request, so it may change between setpoints.
   *
   * @param mechanismVelocity Mechanism velocity to target.
   * @param mechanismAcceleration Maximum profile acceleration.
   */
  public default void setMotionMagicVelocitySetpoint(
      AngularVelocity mechanismVelocity, AngularAcceleration mechanismAcceleration) {}

  /**
   * Sets the motor to run at a percentage of it's max voltage. Should not be called directly, only
   * applied through Setpoints.
   *
   * @param percent Percentage of max voltage to run at.
   */
  public default void setDutyCycleSetpoint(Dimensionless percent) {}

  /**
   * Sets the motor to use PID control to go to a given position. Should not be called directly,
   * only applied through Setpoints.
   *
   * @param mechanismPosition Mechanism position to go to.
   * @param slot The PID slot to assign
   */
  public default void setPositionSetpoint(Angle mechanismPosition, int slot) {}

  /**
   * Sets the motor to use PID control to go to a given position. Should not be called directly,
   * only applied through Setpoints.
   *
   * @param mechanismPosition Mechanism position to go to.
   */
  public default void setPositionSetpoint(Angle mechanismPosition) {}

  public default void setMainConfig(TalonFXConfiguration configuration) {}

  public default void changeMainConfig(UnaryOperator<TalonFXConfiguration> configChanger) {}

  public default void changeFollowerConfig(UnaryOperator<TalonFXConfiguration> configChanger) {}

  /** Returns the number of follower motors configured for this IO. */
  public default int getFollowerCount() {
    return 0;
  }

  /** Unit used to display position setpoints. */
  public default AngleUnit getAngleUnit() {
    return Radians;
  }

  /** Unit used to display velocity setpoints. */
  public default TimeUnit getTimeUnit() {
    return Seconds;
  }

  /**
   * Class to store readings from a motor. Readings should be stored relative to the mechanism the
   * motor is controlling.
   */
  @AutoLog
  public static class MotorIOInputs {
    /** True when the device responded during this loop's status refresh. */
    public boolean connected = false;

    public Angle position = BaseUnits.AngleUnit.of(0.0);
    public AngularVelocity velocity = BaseUnits.AngleUnit.of(0.0).per(BaseUnits.TimeUnit);
    public Current statorCurrent = BaseUnits.CurrentUnit.of(0.0);
    public Current supplyCurrent = BaseUnits.CurrentUnit.of(0.0);
    public Voltage motorVoltage = BaseUnits.VoltageUnit.of(0.0);
    public Voltage pidVoltage = BaseUnits.VoltageUnit.of(0.0);
    public Temperature motorTemperature = BaseUnits.TemperatureUnit.of(0.0);
    public AngularAcceleration acceleration =
        BaseUnits.AngleUnit.of(0.0).per(BaseUnits.TimeUnit).per(BaseUnits.TimeUnit);
  }

  /** Enum to represent different control modes for a MotorIO. */
  public enum Mode {
    IDLE,
    VOLTAGE,
    MOTIONMAGIC,
    MOTIONMAGIC_VELOCITY,
    VELOCITY,
    DUTY_CYCLE,
    POSITIONPID;

    /**
     * Gets whether the control mode is based on position. Motion Magic and Position PID control
     * count as position.
     *
     * @return True if in position control, false if not.
     */
    public boolean isPositionControl() {
      return switch (this) {
        case MOTIONMAGIC, POSITIONPID -> true;
        default -> false;
      };
    }

    /**
     * Gets whether the control mode is based on velocity.
     *
     * @return True if in velocity control, false if not.
     */
    public boolean isVelocityControl() {
      return switch (this) {
        case VELOCITY, MOTIONMAGIC_VELOCITY -> true;
        default -> false;
      };
    }

    /**
     * Gets whether the control mode is neutral. Only Idle counts as neutral
     *
     * @return True if in velocity control, false if not.
     */
    public boolean isNeutralControl() {
      return switch (this) {
        case IDLE -> true;
        default -> false;
      };
    }

    /**
     * Gets whether the control mode is based on voltage. Voltage and Duty Cycle control count as
     * voltage.
     *
     * @return True if in voltage control, false if not.
     */
    public boolean isVoltageControl() {
      return switch (this) {
        case VOLTAGE, DUTY_CYCLE -> true;
        default -> false;
      };
    }
  }

  /** Setpoint for a MotorIO. */
  public static class Setpoint {

    public static final Setpoint COAST =
        new Setpoint(
            io -> {
              io.setCoastSetpoint();
              return io;
            },
            Mode.IDLE,
            0.0);

    public static final Setpoint NEUTRAL =
        new Setpoint(
            io -> {
              io.setNeutralSetpoint();
              return io;
            },
            Mode.IDLE,
            0);

    private final UnaryOperator<MotorIO> applier;
    public final Mode mode;
    public final double baseUnits;

    /**
     * Creates a setpoint with a given applier, control mode, and base units equivalent.
     *
     * @param applier What to apply to MotorIO when the setpoint is set.
     * @param mode Control mode to register for this setpoint.
     * @param baseUnits Setpoint's target in it's base form of units as a double.
     */
    private Setpoint(UnaryOperator<MotorIO> applier, Mode mode, double baseUnits) {
      this.applier = applier;
      this.mode = mode;
      this.baseUnits = baseUnits;
    }

    /**
     * Creates a setpoint with a completely custom applier, control mode, and base units.
     *
     * @param applier What to apply to MotorIO when the setpoint is set.
     * @param mode Control mode to register for this setpoint.
     * @param baseUnits Setpoint's target in it's base form of units as a double.
     */
    public static Setpoint withCustomSetpoint(
        UnaryOperator<MotorIO> applier, Mode mode, double baseUnits) {
      return new Setpoint(applier, mode, baseUnits);
    }

    /**
     * Creates a setpoint to use motion magic control to go to a position.
     *
     * @param motionMagicSetpoint Posiiton to go to in mechanism units.
     * @return A new Setpoint.
     */
    public static Setpoint withMotionMagicSetpoint(Angle motionMagicSetpoint) {
      UnaryOperator<MotorIO> applier =
          (MotorIO io) -> {
            io.setMotionMagicSetpoint(motionMagicSetpoint);
            return io;
          };
      return new Setpoint(applier, Mode.MOTIONMAGIC, motionMagicSetpoint.baseUnitMagnitude());
    }

    /**
     * Creates a setpoint to use PID control to go to a position.
     *
     * @param positionSetpoint Posiiton to go to in mechanism units.
     * @return A new Setpoint.
     */
    public static Setpoint withPositionSetpoint(Angle positionSetpoint) {
      UnaryOperator<MotorIO> applier =
          (MotorIO io) -> {
            io.setPositionSetpoint(positionSetpoint);
            return io;
          };
      return new Setpoint(applier, Mode.POSITIONPID, positionSetpoint.baseUnitMagnitude());
    }

    /**
     * Creates a setpoint to go to a velocity.
     *
     * @param velocitySetpoint Velocity to go to in mechanism units.
     * @return A new Setpoint.
     */
    public static Setpoint withVelocitySetpoint(AngularVelocity velocitySetpoint) {
      UnaryOperator<MotorIO> applier =
          (MotorIO io) -> {
            io.setVelocitySetpoint(velocitySetpoint);
            return io;
          };
      return new Setpoint(applier, Mode.VELOCITY, velocitySetpoint.baseUnitMagnitude());
    }

    /**
     * Creates a setpoint that uses Motion Magic Velocity control. Its acceleration is supplied per
     * request rather than by reapplying motor configuration.
     *
     * @param velocitySetpoint Velocity to target in mechanism units.
     * @param acceleration Maximum profile acceleration in mechanism units.
     * @return A new Setpoint.
     */
    public static Setpoint withMotionMagicVelocitySetpoint(
        AngularVelocity velocitySetpoint, AngularAcceleration acceleration) {
      UnaryOperator<MotorIO> applier =
          (MotorIO io) -> {
            io.setMotionMagicVelocitySetpoint(velocitySetpoint, acceleration);
            return io;
          };
      return new Setpoint(applier, Mode.MOTIONMAGIC_VELOCITY, velocitySetpoint.baseUnitMagnitude());
    }

    /**
     * Creates a setpoint to run at a voltage.
     *
     * @param voltage Voltage to run at.
     * @return A new Setpoint.
     */
    public static Setpoint withVoltageSetpoint(Voltage voltage) {
      UnaryOperator<MotorIO> applier =
          (MotorIO io) -> {
            io.setVoltageSetpoint(voltage);
            return io;
          };
      return new Setpoint(applier, Mode.VOLTAGE, voltage.baseUnitMagnitude());
    }

    /**
     * Creates a setpoint to use motion magic control to go to a position.
     *
     * @param motionMagicSetpoint Posiiton to go to in mechanism units.
     * @return A new Setpoint.
     */
    public static Setpoint withMotionMagicSetpoint(Angle motionMagicSetpoint, int slot) {
      UnaryOperator<MotorIO> applier =
          (MotorIO io) -> {
            io.setMotionMagicSetpoint(motionMagicSetpoint, slot);
            return io;
          };
      return new Setpoint(applier, Mode.MOTIONMAGIC, motionMagicSetpoint.baseUnitMagnitude());
    }

    /**
     * Creates a setpoint to use PID control to go to a position.
     *
     * @param positionSetpoint Posiiton to go to in mechanism units.
     * @return A new Setpoint.
     */
    public static Setpoint withPositionSetpoint(Angle positionSetpoint, int slot) {
      UnaryOperator<MotorIO> applier =
          (MotorIO io) -> {
            io.setPositionSetpoint(positionSetpoint, slot);
            return io;
          };
      return new Setpoint(applier, Mode.POSITIONPID, positionSetpoint.baseUnitMagnitude());
    }

    /**
     * Creates a setpoint to go to a velocity.
     *
     * @param velocitySetpoint Velocity to go to in mechanism units.
     * @return A new Setpoint.
     */
    public static Setpoint withVelocitySetpoint(AngularVelocity velocitySetpoint, int slot) {
      UnaryOperator<MotorIO> applier =
          (MotorIO io) -> {
            io.setVelocitySetpoint(velocitySetpoint, slot);
            return io;
          };
      return new Setpoint(applier, Mode.VELOCITY, velocitySetpoint.baseUnitMagnitude());
    }

    /**
     * Creates a setpoint to run at a percent of maximum voltage.
     *
     * @param percent Percent to run at.
     * @return A new Setpoint.
     */
    public static Setpoint withDutyCycleSetpoint(Dimensionless percent) {
      UnaryOperator<MotorIO> applier =
          (MotorIO io) -> {
            io.setDutyCycleSetpoint(percent);
            return io;
          };
      return new Setpoint(applier, Mode.DUTY_CYCLE, percent.baseUnitMagnitude());
    }

    /**
     * Creates a setpoint to idle.
     *
     * @return A new Setpoint.
     */
    public static Setpoint withNeutralSetpoint() {
      return NEUTRAL;
    }

    /**
     * Creates a setpoint to coast.
     *
     * @return A new Setpoint.
     */
    public static Setpoint withCoastSetpoint() {
      return COAST;
    }

    public void apply(MotorIO io) {
      applier.apply(io);
    }
  }
}
