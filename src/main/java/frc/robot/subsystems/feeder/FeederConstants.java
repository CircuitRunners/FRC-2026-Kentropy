package frc.robot.subsystems.feeder;

import static edu.wpi.first.units.Units.Minute;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.io.MotorIOTalonFXSim;
import frc.lib.sim.RollerSim;
import frc.lib.sim.RollerSim.RollerSimConstants;
import frc.robot.Ports;
import frc.robot.Robot;

public class FeederConstants {
    private static final double kGearing = (18.0 / 18.0);

    public static final Voltage kFeedForwardVoltage = Volts.of(4);
    public static final Voltage kFeedBackwardVoltage = Volts.of(-4.0);
    public static final Voltage kStuffVoltage = Volts.of(3);

    public static TalonFXConfiguration getFXConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();
		config.Slot0.kP = 7.0;
		config.Slot0.kI = 0.0;
		config.Slot0.kD = 0.0;
		config.Slot0.kS = 5.7;
		config.Slot0.kV = 0.09;
		config.Slot0.kA = 0.0;


        config.CurrentLimits.StatorCurrentLimitEnable = false;//Robot.isReal();
        config.CurrentLimits.StatorCurrentLimit = 150;

        config.CurrentLimits.SupplyCurrentLimitEnable = true;
		config.CurrentLimits.SupplyCurrentLimit = 80.0;
		config.CurrentLimits.SupplyCurrentLowerLimit = 60.0;
		config.CurrentLimits.SupplyCurrentLowerTime = 0.3;

		config.Voltage.PeakForwardVoltage = 12.0;
		config.Voltage.PeakReverseVoltage = -12.0;

		config.Feedback.SensorToMechanismRatio = kGearing;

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
		config.followerMotorAlignment = new MotorAlignmentValue[] {MotorAlignmentValue.Aligned, MotorAlignmentValue.Opposed, MotorAlignmentValue.Opposed};
		config.followerBuses = new CANBus[] {Ports.FEEDER_2.bus, Ports.FEEDER_3.bus, Ports.FEEDER_4.bus};
        return config;
    }

    public static MotorIOTalonFX getMotorIO() {
		if (Robot.isReal()) {
			return new MotorIOTalonFX(getIOConfig());
		} else {
			return new MotorIOTalonFXSim(getIOConfig(), new RollerSim(getSimConstants()));
		}
	}

    public static RollerSimConstants getSimConstants() {
		RollerSimConstants simConstants = new RollerSimConstants();

		simConstants.motor = DCMotor.getKrakenX60(4);
		simConstants.gearing = kGearing;
		simConstants.momentOfInertia = 0.000000001;

		return simConstants;
	}
}