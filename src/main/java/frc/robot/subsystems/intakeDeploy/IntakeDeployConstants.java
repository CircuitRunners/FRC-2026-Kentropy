package frc.robot.subsystems.intakeDeploy;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import frc.lib.bases.ServoMotorSubsystem.ServoHomingConfig;
import frc.lib.io.motor.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.sim.PivotSim.PivotSimConstants;
import frc.robot.Ports;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

public class IntakeDeployConstants {
  public static final double GEARING = (5.0 * 3.0) * (36.0 / 24.0) * (36.0 / 12.0);

  public static final Angle DEPLOY_POSITION = Degrees.of(0);
  public static final Angle STOW_POSITION = Degrees.of(130);

  public static final Distance ARM_LENGTH = Inches.of(14.0);
  public static final AngularVelocity DEFAULT_CRUISE_VELOCITY = RotationsPerSecond.of(1.0);
  public static final AngularAcceleration DEFAULT_ACCELERATION =
      RotationsPerSecondPerSecond.of(15.0);

  public static final Angle EPSILON_THRESHOLD = Degrees.of(8.0);

  public static TalonFXConfiguration getFXConfig() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Slot0.kP = 120.0;
    config.Slot0.kI = 0.0;
    config.Slot0.kD = 0.0;
    config.Slot0.kS = 0.0;
    config.Slot0.kG = 0.5;

    config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
    config.Slot0.GravityArmPositionOffset = 0.000;
    config.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

    config.MotionMagic.MotionMagicCruiseVelocity = 1.0;
    config.MotionMagic.MotionMagicAcceleration = 15.0;

    config.Voltage.PeakForwardVoltage = 12;
    config.Voltage.PeakReverseVoltage = -12;

    config.CurrentLimits.StatorCurrentLimitEnable = false;
    config.CurrentLimits.StatorCurrentLimit = 75.0;

    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 30;

    config.Feedback.SensorToMechanismRatio = GEARING;

    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = STOW_POSITION.in(Rotations);

    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = DEPLOY_POSITION.in(Rotations);

    return config;
  }

  public static MotorIOTalonFXConfig getIOConfig() {
    MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
    config.mainConfig = getFXConfig();
    config.mainID = Ports.INTAKE_DEPLOY.id;
    config.mainBus = Ports.INTAKE_DEPLOY.bus;
    config.time = Seconds;
    config.unit = Degrees;
    return config;
  }

  public static PivotSimConstants getSimConstants() {
    PivotSimConstants simConstants = new PivotSimConstants();
    simConstants.gearing = GEARING;
    simConstants.armLength = ARM_LENGTH;
    simConstants.momentOfInertia = KilogramSquareMeters.of(0.6046665376);
    simConstants.motor = DCMotor.getKrakenX60Foc(1);
    simConstants.mechanismMaxHardStop = STOW_POSITION;
    simConstants.mechanismMinHardStop = DEPLOY_POSITION;
    simConstants.simGravity = false;
    simConstants.mechanismStartPos = STOW_POSITION;

    return simConstants;
  }

  public static ServoHomingConfig getServoHomingConfig() {
    ServoHomingConfig config = new ServoHomingConfig();
    config.kHomePosition = DEPLOY_POSITION;
    config.kHomingTimeout = Seconds.of(0.2);
    config.kHomingVoltage = Volts.of(-1);
    config.kSetHomedVelocity = DegreesPerSecond.of(1.0);

    return config;
  }
}
