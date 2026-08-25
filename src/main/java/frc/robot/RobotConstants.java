package frc.robot;

import com.ctre.phoenix6.CANBus;

import choreo.auto.AutoFactory;


public class RobotConstants {

	static {
		RobotConstants.isRedAlliance = false;
	}

    public static final double kBrownoutVoltage = 5.8;

	public static boolean isRedAlliance;
	public static AutoFactory mAutoFactory;
	public static CANBus superstructureBus = new CANBus("Superstructure");
}
