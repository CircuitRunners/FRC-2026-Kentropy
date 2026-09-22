package frc.robot.subsystems.intakeRollers;

import static edu.wpi.first.units.Units.Minute;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Voltage;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.io.MotorIOTalonFXSim;
import frc.lib.sim.YamsMechanism;
import frc.robot.Ports;
import frc.robot.Robot;

public class IntakeRollerConstants {
    private static final double kGearing = (28.0 / 18.0);

    public static final Voltage kIntakeVoltage = Volts.of(10.0);
    public static final Voltage kExhaustVoltage = Volts.of(-8.0);

    public static final Voltage kSlowtakeVoltage = Volts.of(0.5);

    public static TalonFXConfiguration getFXConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();

        config.CurrentLimits.StatorCurrentLimitEnable = Robot.isReal();
        config.CurrentLimits.StatorCurrentLimit = 120;

        config.CurrentLimits.SupplyCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.SupplyCurrentLimit = 80.0;
		config.CurrentLimits.SupplyCurrentLowerLimit = 50.0;
		config.CurrentLimits.SupplyCurrentLowerTime = 0.3;

		config.Voltage.PeakForwardVoltage = 12.0;
		config.Voltage.PeakReverseVoltage = -12.0;

		config.Feedback.SensorToMechanismRatio = kGearing;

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
        config.followerMotorAlignment = new MotorAlignmentValue[] {MotorAlignmentValue.Opposed};
        config.followerBuses = new CANBus[] {Ports.INTAKE_ROLLERS_2.bus};
        return config;
    }

    public static MotorIOTalonFX getMotorIO() {
		if (Robot.isReal()) {
			return new MotorIOTalonFX(getIOConfig());
		} else {
			return new MotorIOTalonFXSim(getIOConfig(), getSimConstants());
		}
	}

    public static YamsMechanism.Spec getSimConstants() {
		YamsMechanism.Spec simConstants = new YamsMechanism.Spec();
		simConstants.model = YamsMechanism.Model.FLYWHEEL;
		simConstants.motor = DCMotor.getKrakenX60(2);
		simConstants.gearing = kGearing;
		// 1e-9 kg m^2 overflows a 20 ms DCMotorSim step.
		simConstants.momentOfInertia = Units.KilogramSquareMeters.of(0.001);
		return simConstants;
	}

}
