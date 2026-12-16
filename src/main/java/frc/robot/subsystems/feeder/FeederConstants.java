package frc.robot.subsystems.feeder;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import frc.lib.io.motor.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.sim.RollerSim.RollerSimConstants;
import frc.robot.Ports;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Voltage;

public class FeederConstants {
  private static final double GEARING = (18.0 / 18.0);

  public static final Voltage FEED_FORWARD_VOLTAGE = Volts.of(8.0);
  public static final Voltage FEED_BACKWARD_VOLTAGE = Volts.of(-4.0);
  public static final Voltage STUFF_VOLTAGE = Volts.of(0.84);

  public static TalonFXConfiguration getFXConfig() {
    TalonFXConfiguration config = new TalonFXConfiguration();

    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = 120;

    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 40.0;

    config.Voltage.PeakForwardVoltage = 12.0;
    config.Voltage.PeakReverseVoltage = -12.0;

    config.Feedback.SensorToMechanismRatio = GEARING;

    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    return config;
  }

  public static MotorIOTalonFXConfig getIOConfig() {
    MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
    config.mainConfig = getFXConfig();
    config.time = Minute;
    config.unit = Rotations;
    config.mainID = Ports.FEEDER_1.id;
    config.mainBus = Ports.FEEDER_1.bus;
    config.followerConfig = getFXConfig();
    config.followerIDs = new int[] {Ports.FEEDER_2.id, Ports.FEEDER_3.id, Ports.FEEDER_4.id};
    config.followerAlignment =
        new MotorAlignmentValue[] {
          MotorAlignmentValue.Aligned, MotorAlignmentValue.Opposed, MotorAlignmentValue.Opposed
        };
    config.followerBuses =
        new CANBus[] {Ports.FEEDER_2.bus, Ports.FEEDER_3.bus, Ports.FEEDER_4.bus};
    return config;
  }

  public static RollerSimConstants getSimConstants() {
    RollerSimConstants simConstants = new RollerSimConstants();

    simConstants.motor = DCMotor.getKrakenX60(4);
    simConstants.gearing = GEARING;
    simConstants.momentOfInertia = 0.000000001;

    return simConstants;
  }
}
