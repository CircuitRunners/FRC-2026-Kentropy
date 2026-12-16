package frc.robot.subsystems.intakeRollers;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.lib.io.motor.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.sim.RollerSim.RollerSimConstants;
import frc.robot.Ports;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Voltage;

public class IntakeRollersConstants {
  private static final double GEARING = (28.0 / 18.0);

  public static final Voltage INTAKE_VOLTAGE = Volts.of(10.0);
  public static final Voltage EXHAUST_VOLTAGE = Volts.of(-8.0);

  public static final Voltage SLOWTAKE_VOLTAGE = Volts.of(0.5);

  public static TalonFXConfiguration getFXConfig() {
    TalonFXConfiguration config = new TalonFXConfiguration();

    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = 120;

    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 80.0;
    config.CurrentLimits.SupplyCurrentLowerLimit = 50.0;
    config.CurrentLimits.SupplyCurrentLowerTime = 0.3;

    config.Voltage.PeakForwardVoltage = 12.0;
    config.Voltage.PeakReverseVoltage = -12.0;

    config.Feedback.SensorToMechanismRatio = GEARING;

    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    return config;
  }

  public static MotorIOTalonFXConfig getIOConfig() {
    MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
    config.mainConfig = getFXConfig();
    config.time = Minute;
    config.unit = Rotations;
    config.mainID = Ports.INTAKE_ROLLERS_1.id;
    config.mainBus = Ports.INTAKE_ROLLERS_1.bus;
    config.followerConfig = getFXConfig();
    config.followerIDs = new int[] {Ports.INTAKE_ROLLERS_2.id};
    config.followerAlignment = new MotorAlignmentValue[] {MotorAlignmentValue.Opposed};
    config.followerBuses = new CANBus[] {Ports.INTAKE_ROLLERS_2.bus};
    return config;
  }

  public static RollerSimConstants getSimConstants() {
    RollerSimConstants simConstants = new RollerSimConstants();

    simConstants.motor = DCMotor.getKrakenX60(2);
    simConstants.gearing = GEARING;
    simConstants.momentOfInertia = 0.000000001;

    return simConstants;
  }
}
