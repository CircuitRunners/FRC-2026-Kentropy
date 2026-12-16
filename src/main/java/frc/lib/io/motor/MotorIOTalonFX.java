package frc.lib.io.motor;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import java.util.function.UnaryOperator;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.TimeUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Voltage;

/** Class used to control a main TalonFX and any number of followers for a real mechanism. */
public class MotorIOTalonFX implements MotorIO {
  protected final TalonFX main;
  protected final TalonFX[] followers;
  protected TalonFXConfiguration config;
  protected TalonFXConfiguration followerConfig;
  private final AngleUnit unitType;
  private final TimeUnit timeUnit;
  private final ControlRequestGetter requestGetter;
  private volatile boolean configFailed = false;
  private int configFailCounter = 0;

  public void applyConfig(TalonFX fx, TalonFXConfiguration config) {
    StatusCode result = StatusCode.TxTimeout;
    for (int i = 0; i < 5; i++) {
      result = fx.getConfigurator().apply(config);
      if (result.isOK()) {
        break;
      }
      configFailCounter++;
    }
    configFailed = configFailed | result.isError();
  }

  @Override
  public void updateInputs(MotorIOInputs inputs, MotorIOInputs[] followerInputs) {
    updateMotorInputs(inputs, main);

    for (int i = 0; i < followers.length; i++) {
      updateMotorInputs(followerInputs[i], followers[i]);
    }
  }

  /**
   * Updates one Inputs from readings of a TalonFX motor
   *
   * @param inputsToUpdate Inputs to update from reading.
   * @param motor Motor to read from.
   */
  protected void updateMotorInputs(MotorIOInputs inputs, TalonFX motor) {
    inputs.connected =
        BaseStatusSignal.refreshAll(
                motor.getPosition(),
                motor.getVelocity(),
                motor.getStatorCurrent(),
                motor.getSupplyCurrent(),
                motor.getMotorVoltage(),
                motor.getClosedLoopOutput(),
                motor.getDeviceTemp(),
                motor.getAcceleration())
            .isOK();
    inputs.position = motor.getPosition().getValue();
    inputs.velocity = motor.getVelocity().getValue();
    inputs.statorCurrent = motor.getStatorCurrent().getValue();
    inputs.supplyCurrent = motor.getSupplyCurrent().getValue();
    inputs.motorVoltage = motor.getMotorVoltage().getValue();
    inputs.pidVoltage = Volts.of(motor.getClosedLoopOutput().getValue());
    inputs.motorTemperature = motor.getDeviceTemp().getValue();
    inputs.acceleration = motor.getAcceleration().getValue();
  }

  private void setControl(ControlRequest request) {
    main.setControl(request);
  }

  @Override
  public void setNeutralSetpoint() {
    setControl(new NeutralOut());
  }

  @Override
  public void setCoastSetpoint() {
    setControl(new CoastOut());
  }

  @Override
  public void setVoltageSetpoint(Voltage voltage) {
    setControl(requestGetter.getVoltageRequest(voltage));
  }

  @Override
  public void setDutyCycleSetpoint(Dimensionless percent) {
    setControl(requestGetter.getDutyCycleRequest(percent));
  }

  @Override
  public void setMotionMagicSetpoint(Angle mechanismPosition) {
    setMotionMagicSetpoint(mechanismPosition, 0);
  }

  @Override
  public void setMotionMagicSetpoint(Angle mechanismPosition, int slot) {
    setControl(requestGetter.getMotionMagicRequest(mechanismPosition, slot));
  }

  @Override
  public void setVelocitySetpoint(AngularVelocity mechanismVelocity) {
    setVelocitySetpoint(mechanismVelocity, 1);
  }

  @Override
  public void setVelocitySetpoint(AngularVelocity mechanismVelocity, int slot) {
    setControl(requestGetter.getVelocityRequest(mechanismVelocity, slot));
  }

  @Override
  public void setMotionMagicVelocitySetpoint(
      AngularVelocity mechanismVelocity, AngularAcceleration mechanismAcceleration) {
    setControl(
        requestGetter.getMotionMagicVelocityRequest(mechanismVelocity, mechanismAcceleration));
  }

  @Override
  public void setPositionSetpoint(Angle mechanismPosition) {
    setPositionSetpoint(mechanismPosition, 2);
  }

  @Override
  public void setPositionSetpoint(Angle mechanismPosition, int slot) {
    setControl(requestGetter.getPositionRequest(mechanismPosition, slot));
  }

  @Override
  public void setCurrentPosition(Angle mechanismPosition) {
    main.setPosition(mechanismPosition);
  }

  @Override
  public void zeroSensors() {
    setCurrentPosition(Rotations.of(0.0));
  }

  @Override
  public void setNeutralBrake(boolean wantsBrake) {
    NeutralModeValue neutralMode = wantsBrake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    config.MotorOutput.NeutralMode = neutralMode;
    setNeutralMode(main, neutralMode);
    for (TalonFX follower : followers) setNeutralMode(follower, neutralMode);
  }

  private void setNeutralMode(TalonFX fx, NeutralModeValue neutralMode) {
    fx.configNeutralMode(neutralMode);
  }

  @Override
  public void useSoftLimits(boolean enable) {
    UnaryOperator<TalonFXConfiguration> configChanger =
        (config) -> {
          config.SoftwareLimitSwitch.ForwardSoftLimitEnable = enable;
          config.SoftwareLimitSwitch.ReverseSoftLimitEnable = enable;
          return config;
        };

    changeMainConfig(configChanger);
  }

  @Override
  public TalonFXConfiguration getMotorIOConfig() {
    return config;
  }

  /**
   * Applies a TalonFXConfiguration to the main motor.
   *
   * @param configuration Configuration to apply.
   */
  public void setMainConfig(TalonFXConfiguration configuration) {
    config = configuration;
    applyConfig(main, config);
  }

  /**
   * Changes the currently applied main TalonFXConfiguration and applies the new configuration to
   * the main motor.
   *
   * @param configChanger Mutating operation to apply on the current configuration.
   */
  public void changeMainConfig(UnaryOperator<TalonFXConfiguration> configChanger) {
    setMainConfig(configChanger.apply(config));
  }

  /**
   * Applies a TalonFXConfiguration to all follower motors.
   *
   * @param configuration Configuration to apply.
   */
  public void setFollowerConfig(TalonFXConfiguration configuration) {
    followerConfig = configuration;
    for (TalonFX talon : followers) {
      applyConfig(talon, followerConfig);
    }
  }

  /**
   * Changes the currently applied follower TalonFXConfiguration and applies the new configuration
   * to all follower motors.
   *
   * @param configChanger Mutating operation to apply on the current configuration.
   */
  public void changeFollowerConfig(UnaryOperator<TalonFXConfiguration> configChanger) {
    setFollowerConfig(configChanger.apply(followerConfig));
  }

  /**
   * Creates a MotorIOTalonFX from a provided configuration.
   *
   * @param config Configuration to create MotorIOTalonFX from.
   */
  public MotorIOTalonFX(MotorIOTalonFXConfig config) {
    validateFollowerConfig(config);
    unitType = config.unit;
    timeUnit = config.time;
    requestGetter = config.requestGetter;
    main = new TalonFX(config.mainID, config.mainBus);
    setMainConfig(config.mainConfig);

    followers = new TalonFX[config.followerIDs.length];
    for (int i = 0; i < config.followerIDs.length; i++) {
      followers[i] = new TalonFX(config.followerIDs[i], config.followerBuses[i]);
      followers[i].setControl(new Follower(config.mainID, config.followerAlignment[i]));
    }

    setFollowerConfig(config.followerConfig);
  }

  private static void validateFollowerConfig(MotorIOTalonFXConfig config) {
    if (config.followerIDs.length != config.followerBuses.length
        || config.followerIDs.length != config.followerAlignment.length) {
      throw new IllegalArgumentException(
          "Follower IDs, buses, and alignments must have the same number of entries.");
    }
  }

  @Override
  public int getFollowerCount() {
    return followers.length;
  }

  @Override
  public AngleUnit getAngleUnit() {
    return unitType;
  }

  @Override
  public TimeUnit getTimeUnit() {
    return timeUnit;
  }

  /**
   * Configuration for a MotorIOTalonFX. Motion magic control is on slot 0, velocity on slot 1, and
   * position PID on slot 2.
   */
  public static class MotorIOTalonFXConfig {
    public AngleUnit unit = Rotations;
    public TimeUnit time = Seconds;
    public int mainID = -1;
    public CANBus mainBus = new CANBus("ASSIGN_BUS");
    public TalonFXConfiguration mainConfig = new TalonFXConfiguration();
    public int[] followerIDs = new int[0];
    public CANBus[] followerBuses = new CANBus[0];
    public TalonFXConfiguration followerConfig = new TalonFXConfiguration();

    public MotorAlignmentValue followerAlignment[] = new MotorAlignmentValue[0];
    public ControlRequestGetter requestGetter = new ControlRequestGetter();
  }

  public static class ControlRequestGetter {
    public ControlRequest getVoltageRequest(Voltage voltage) {
      return new VoltageOut(voltage.in(Volts)).withEnableFOC(true);
    }

    public ControlRequest getDutyCycleRequest(Dimensionless percent) {
      return new DutyCycleOut(percent.in(Percent));
    }

    public ControlRequest getMotionMagicRequest(Angle mechanismPosition, int slot) {
      return new MotionMagicExpoVoltage(mechanismPosition)
          .withSlot(slot)
          .withEnableFOC(true)
          .withUpdateFreqHz(Hertz.of(1000));
    }

    public ControlRequest getVelocityRequest(AngularVelocity mechanismVelocity, int slot) {
      return new VelocityTorqueCurrentFOC(mechanismVelocity)
          .withUpdateFreqHz(Hertz.of(1000.0))
          .withSlot(slot);
    }

    public ControlRequest getMotionMagicVelocityRequest(
        AngularVelocity mechanismVelocity, AngularAcceleration mechanismAcceleration) {
      return new MotionMagicVelocityTorqueCurrentFOC(mechanismVelocity)
          .withAcceleration(mechanismAcceleration)
          .withSlot(1);
    }

    public ControlRequest getPositionRequest(Angle mechanismPosition, int slot) {
      return new MotionMagicTorqueCurrentFOC(mechanismPosition).withSlot(slot);
    }
  }

  @Override
  public boolean getConfigFailed() {
    return configFailed;
  }

  @Override
  public int getConfigFailCounter() {
    return configFailCounter;
  }

  public TalonFX getMain() {
    return main;
  }
}
