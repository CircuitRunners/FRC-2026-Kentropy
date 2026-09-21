package frc.lib.logging;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.BuildConstants;
import frc.robot.RobotConstants;
import java.nio.file.Files;
import java.nio.file.Path;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.littletonrobotics.junction.wpilog.WPILOGWriter.AdvantageScopeOpenBehavior;

/**
 * Starts AdvantageKit before any hardware or joystick objects are created.
 *
 * <p>On the real robot the log is written only to a USB stick at {@code /U/logs}. The full log is
 * not published over NetworkTables, because that copy is the expensive part of AdvantageKit (extra
 * main-thread encoding plus field-radio bandwidth on top of the existing dashboard). Enable the
 * network mirror for pit work with {@code -Drobot.akit.nt=true}. If no USB stick is mounted, file
 * logging is skipped instead of falling back to the roboRIO's internal disk.
 */
public final class AdvantageKitSetup {
	private AdvantageKitSetup() {}

	public static void start(LoggedRobot robot) {
		Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
		Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
		Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
		Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
		Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
		switch (BuildConstants.DIRTY) {
			case 0 -> Logger.recordMetadata("GitDirty", "All changes committed");
			case 1 -> Logger.recordMetadata("GitDirty", "Uncommitted changes");
			default -> Logger.recordMetadata("GitDirty", "Unknown");
		}
		Logger.recordMetadata("RobotMode", RobotConstants.currentMode.name());

		switch (RobotConstants.currentMode) {
			case REAL -> configureReal();
			case SIM -> configureSim();
			case REPLAY -> configureReplay(robot);
		}

		Logger.start();
	}

	private static void configureReal() {
		if (Files.isDirectory(Path.of("/U"))) {
			Logger.addDataReceiver(new WPILOGWriter());
		} else {
			DriverStation.reportWarning(
					"AdvantageKit: USB stick not mounted at /U, match file log disabled.", false);
		}

		if (publishToNetworkTables()) {
			Logger.addDataReceiver(new NT4Publisher());
		}
	}

	private static void configureSim() {
		Logger.addDataReceiver(new NT4Publisher());
		Logger.addDataReceiver(new WPILOGWriter(AdvantageScopeOpenBehavior.NEVER));
	}

	private static void configureReplay(LoggedRobot robot) {
		robot.setUseTiming(false);
		String logPath = LogFileUtil.findReplayLog();
		Logger.setReplaySource(new WPILOGReader(logPath));
		Logger.addDataReceiver(
				new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"), AdvantageScopeOpenBehavior.AUTO));
	}

	/** Live NT mirror of the AdvantageKit table. Off on the robot unless explicitly requested. */
	private static boolean publishToNetworkTables() {
		if (!RobotBase.isReal()) {
			return true;
		}
		return Boolean.parseBoolean(System.getProperty("robot.akit.nt", "false"));
	}
}
