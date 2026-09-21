package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.io.MotorIOTalonFXSim;
import frc.lib.sim.RollerSim;
import frc.lib.sim.RollerSim.RollerSimConstants;
import frc.robot.Ports;
import frc.robot.Robot;

public class ShooterConstants {
	public static final double shooterVoltageSetpoint = 4.67;  //Usually 4.67
    public static final double kGearing = 30.0 / 20.0;
    public static Transform2d robotToShooter = new Transform2d(Units.Inches.of(8.029), Units.Inches.of(0), Rotation2d.kZero);

	public static final AngularVelocity kIdleSpinup = Units.RPM.of(1400);

    public static final AngularVelocity kEpsilonThreshold = Units.RPM.of(25.0);
	public static final Time VELOCITY_THRESHOLD_DEBOUNCE_TIME = Units.Seconds.of(0.0);

    public static TalonFXConfiguration getFXConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Slot1.kP = 15.0; //15.0;
        config.Slot1.kS = 3.95; //4.8;
        config.Slot1.kV = 0.1; //0.095;

		config.Slot2.kP = 0.35;
		config.Slot2.kV = 0.124;

        config.CurrentLimits.StatorCurrentLimitEnable = false; //Robot.isReal();
        config.CurrentLimits.StatorCurrentLimit = 120.0;

		config.CurrentLimits.SupplyCurrentLimitEnable = true; //Robot.isReal();	
		config.CurrentLimits.SupplyCurrentLimit = 70.0;
		config.CurrentLimits.SupplyCurrentLowerLimit = 60.0;
		config.CurrentLimits.SupplyCurrentLowerTime = 0.3;

        config.TorqueCurrent.PeakForwardTorqueCurrent = 800;
        config.TorqueCurrent.PeakReverseTorqueCurrent = -20;
        config.TorqueCurrent.TorqueNeutralDeadband = 0;

        config.Feedback.SensorToMechanismRatio = kGearing;
		config.Feedback.VelocityFilterTimeConstant = 0.005;

		config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

		config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

		return config;
    }

    public static MotorIOTalonFXConfig getIOConfig() {
		MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
		config.mainConfig = getFXConfig();
		config.time = Units.Minutes;
		config.unit = Units.Rotations;
		config.mainID = Ports.SHOOTER_1.id;
		config.mainBus = Ports.SHOOTER_1.bus;
		config.followerConfig = getFXConfig();
		config.followerIDs = new int[] {Ports.SHOOTER_2.id, Ports.SHOOTER_3.id, Ports.SHOOTER_4.id};
		config.followerMotorAlignment = new MotorAlignmentValue[] {MotorAlignmentValue.Aligned, MotorAlignmentValue.Opposed, MotorAlignmentValue.Opposed};
		config.followerBuses = new CANBus[] {Ports.SHOOTER_2.bus, Ports.SHOOTER_3.bus, Ports.SHOOTER_4.bus};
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

		simConstants.motor = DCMotor.getKrakenX60Foc(4);
		simConstants.gearing = kGearing;
		// Large enough that a 5 ms sim step stays finite. 1e-9 kg m^2 overflows velocity.
		simConstants.momentOfInertia = 0.004;

		return simConstants;
	}
}
