package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.lib.io.motor.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.sim.RollerSim.RollerSimConstants;
import frc.robot.Ports;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;

public class ShooterConstants {
  public static final double SHOOTER_VOLTAGE = 4.67; // Usually 4.67
  public static final double GEARING = 30.0 / 20.0;
  public static final Transform2d ROBOT_TO_SHOOTER =
      new Transform2d(Inches.of(8.029), Inches.of(0), Rotation2d.ZERO);

  public static final AngularVelocity IDLE_SPINUP = RPM.of(1500);

  public static final AngularVelocity EPSILON_THRESHOLD = RPM.of(25.0);
  public static final Time VELOCITY_THRESHOLD_DEBOUNCE_TIME = Seconds.of(0.0);

  public static TalonFXConfiguration getFXConfig() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Slot1.kP = 11.0;
    config.Slot1.kS = 2.8;
    config.Slot1.kV = 0.19;

    config.Slot2.kP = 0.35;
    config.Slot2.kV = 0.124;

    config.CurrentLimits.StatorCurrentLimitEnable = false;
    config.CurrentLimits.StatorCurrentLimit = 120.0;

    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 35.0;

    config.TorqueCurrent.PeakForwardTorqueCurrent = 800;
    config.TorqueCurrent.PeakReverseTorqueCurrent = -800;
    config.TorqueCurrent.TorqueNeutralDeadband = 0;

    config.Feedback.SensorToMechanismRatio = GEARING;
    config.Feedback.VelocityFilterTimeConstant = 0.01;

    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    return config;
  }

  public static MotorIOTalonFXConfig getIOConfig() {
    MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
    config.mainConfig = getFXConfig();
    config.time = Minutes;
    config.unit = Rotations;
    config.mainID = Ports.SHOOTER_1.id;
    config.mainBus = Ports.SHOOTER_1.bus;
    config.followerConfig = getFXConfig();
    config.followerIDs = new int[] {Ports.SHOOTER_2.id, Ports.SHOOTER_3.id, Ports.SHOOTER_4.id};
    config.followerAlignment =
        new MotorAlignmentValue[] {
          MotorAlignmentValue.Aligned, MotorAlignmentValue.Opposed, MotorAlignmentValue.Opposed
        };
    config.followerBuses =
        new CANBus[] {Ports.SHOOTER_2.bus, Ports.SHOOTER_3.bus, Ports.SHOOTER_4.bus};
    return config;
  }

  public static RollerSimConstants getSimConstants() {
    RollerSimConstants simConstants = new RollerSimConstants();

    simConstants.motor = DCMotor.getKrakenX60Foc(4);
    simConstants.gearing = GEARING;
    simConstants.momentOfInertia = 0.010081;

    return simConstants;
  }
}
