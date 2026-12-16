package frc.robot.subsystems.hood;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import frc.lib.bases.ServoMotorSubsystem.ServoHomingConfig;
import frc.lib.io.motor.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.sim.PivotSim.PivotSimConstants;
import frc.robot.Ports;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

public class HoodConstants {
  public static final double GEARING = (36.0 / 12.0) * (160.0 / 10.0);

  public static final Angle MAX_ANGLE = Degrees.of(38);
  public static final Angle MIN_ANGLE = Degrees.of(9.0);

  public static final Angle EPSILON_THRESHOLD = Degrees.of(1.0);

  public static final Voltage SIM_STATIC_FRICTION_VOLTAGE = Volts.of(0.0);
  public static final Voltage SIM_KINETIC_FRICTION_VOLTAGE = Volts.of(0.0);
  public static final AngularVelocity SIM_STICTION_VELOCITY = DegreesPerSecond.of(2.0);
  public static final double SIM_VISCOUS_FRICTION_VOLTS_PER_RAD_PER_SEC = 0.38;

  public static TalonFXConfiguration getFXConfig() {
    TalonFXConfiguration config = new TalonFXConfiguration();

    config.Slot2.kP = 1700.0;
    config.Slot2.kD = 71.0;
    config.Slot2.kG = 5.75;
    config.Slot2.kS = 1.625;

    config.Slot2.GravityType = GravityTypeValue.Elevator_Static;
    config.Slot2.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;

    config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
    config.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

    config.MotionMagic.MotionMagicCruiseVelocity = 0.5;
    config.MotionMagic.MotionMagicAcceleration = 15.0;

    config.Voltage.PeakForwardVoltage = 12.0;
    config.Voltage.PeakReverseVoltage = -12.0;

    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 20.0;

    config.Feedback.SensorToMechanismRatio = GEARING;

    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_ANGLE.in(Rotations);

    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_ANGLE.in(Rotations);

    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    return config;
  }

  public static MotorIOTalonFXConfig getIOConfig() {
    MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
    config.mainConfig = getFXConfig();
    config.mainID = Ports.HOOD.id;
    config.mainBus = Ports.HOOD.bus;
    config.time = Seconds;
    config.unit = Rotations;
    return config;
  }

  public static PivotSimConstants getSimConstants() {
    PivotSimConstants constants = new PivotSimConstants();
    constants.motor = DCMotor.getKrakenX44(1);
    constants.armLength = Meters.of(0.259);
    constants.gearing = GEARING;
    constants.momentOfInertia = KilogramSquareMeters.of(0.0614835912);
    constants.simGravity = false;
    constants.mechanismStartPos = MIN_ANGLE;
    constants.mechanismMaxHardStop = MAX_ANGLE;
    constants.mechanismMinHardStop = MIN_ANGLE;
    return constants;
  }

  public static ServoHomingConfig getServoHomingConfig() {
    ServoHomingConfig config = new ServoHomingConfig();
    config.kHomePosition = MIN_ANGLE;
    config.kHomingTimeout = Seconds.of(0.5);
    config.kHomingVoltage = Volts.of(-1.5);
    config.kSetHomedVelocity = DegreesPerSecond.of(5.0);

    return config;
  }
}
