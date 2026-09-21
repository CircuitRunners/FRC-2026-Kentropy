package frc.robot;

import com.ctre.phoenix6.CANBus;

import choreo.auto.AutoFactory;
import edu.wpi.first.wpilibj.RobotBase;


public class RobotConstants {

	public static enum Mode {
		/** On the roboRIO. Match logs go to a USB stick and are not mirrored over NT. */
		REAL,
		/** Physics simulation on a desktop. */
		SIM,
		/** Replay a WPILOG in simulation. Hardware reads are replaced by the log. */
		REPLAY
	}

	/**
	 * Real robots always run {@link Mode#REAL}. Desktop runs default to {@link Mode#SIM}.
	 * Replay starts when AdvantageScope sets {@code AKIT_LOG_PATH}, or when the desktop
	 * JVM is launched with {@code -Drobot.mode=REPLAY} / {@code ROBOT_MODE=REPLAY}.
	 */
	public static final Mode currentMode = selectMode();

	static {
		RobotConstants.isRedAlliance = false;
	}

	public static boolean isReplay() {
		return currentMode == Mode.REPLAY;
	}

	private static Mode selectMode() {
		if (RobotBase.isReal()) {
			return Mode.REAL;
		}

		String requested = System.getProperty("robot.mode");
		if (requested == null || requested.isBlank()) {
			requested = System.getenv("ROBOT_MODE");
		}
		if (requested != null) {
			if (requested.equalsIgnoreCase("REPLAY")) {
				return Mode.REPLAY;
			}
			if (requested.equalsIgnoreCase("SIM")) {
				return Mode.SIM;
			}
		}

		String replayLog = System.getenv("AKIT_LOG_PATH");
		if (replayLog != null && !replayLog.isBlank()) {
			return Mode.REPLAY;
		}
		return Mode.SIM;
	}

    public static final double kBrownoutVoltage = 5.8;

	public static boolean isRedAlliance;
	public static AutoFactory mAutoFactory;
	public static CANBus superstructureBus = new CANBus("Superstructure");
}
