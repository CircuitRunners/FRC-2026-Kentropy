// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.Optional;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.logging.AdvantageKitSetup;
import frc.lib.sim.YamsSimulation;
import frc.lib.logging.LogUtil.GcStatsCollector;
import frc.lib.logging.LoggedTracer;
import frc.lib.util.Stopwatch;
import frc.robot.auto.AutoModeSelector;
import frc.robot.energy.BatteryLogger;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class Robot extends LoggedRobot {
    private final RobotContainer mRobotContainer;
    private Command mAutonomousCommand;
    public static final Stopwatch autoTimer = new Stopwatch();
    private boolean autoDelayTimerRunning = false;
    private boolean autoDelayTimerPublished = false;

    public static final BatteryLogger batteryLogger = new BatteryLogger();
    private final BatteryIOInputs batteryInputs = new BatteryIOInputs();
    private final GcStatsCollector m_gcStatsCollector = new GcStatsCollector();
// private AutoModeSelector mAutoModeSelector;
    private AutoModeSelector mAutoModeSelector;
    // private static String mPreviousAutoName;


    private long disabledLoopCount = 0;
    public Robot() {
        // Logger must be running before joysticks and subsystems so replay can patch inputs.
        AdvantageKitSetup.start(this);

        mRobotContainer = new RobotContainer();
        mAutoModeSelector = new AutoModeSelector(mRobotContainer.drive, mRobotContainer.superstructure, RobotConstants.mAutoFactory);
        
        DriverStation.silenceJoystickConnectionWarning(true);
        // Phoenix auto-logging records every status signal into a second log. AdvantageKit already
        // stores the measurements control code reads. Leave explicit SysId writes in place; they
        // no-op until SignalLogger.start() is called.
        SignalLogger.enableAutoLogging(false);
    }

    @Override
    public void robotPeriodic() {
        try {
			updatePowerInputs();
			Threads.setCurrentThreadPriority(true, 20);

			double commandSchedulerStart = Timer.getTimestamp();
            LoggedTracer.reset();
            //Shooting.mInstance.periodic();
			SmartDashboard.putNumber("Current Timestamp Seconds", Timer.getFPGATimestamp());
			CommandScheduler.getInstance().run();
			double commandSchedulerEnd = Timer.getTimestamp();
			LoggedTracer.record("Commands");
			m_gcStatsCollector.update();
			SmartDashboard.putNumber(
					"Logged Robot/Loop Cycle Time Milliseconds",
					(commandSchedulerEnd - commandSchedulerStart) * 1000.0);
			Threads.setCurrentThreadPriority(false, 0);
		} catch (Exception e) {
			SmartDashboard.putString("Error/Last Loop Error/Last Error Message", e.getMessage());
			SmartDashboard.putNumber("Error/Last Loop Error/Last Error Timestamp", Timer.getFPGATimestamp());
		}

        batteryLogger.periodic();

        // Update RobotContainer dashboard outputs
        mRobotContainer.updateDashboardOutputs();

        // // Clear shooting parameters
        var shotCalculator = mRobotContainer.getShotCalculator();
        shotCalculator.clearShootingParameters();
    } 
    
    @Override
    public void robotInit() {
        YamsSimulation.start();
        RobotController.setBrownoutVoltage(Units.Volts.of(RobotConstants.kBrownoutVoltage));
        SmartDashboard.putData("Auto Chooser", mAutoModeSelector.getAutoChooser()); 
        // CenterPreload.publishManifest();
    }

    private void updatePowerInputs() {
        if (!RobotConstants.isReplay()) {
            batteryInputs.batteryVoltage = RobotController.getBatteryVoltage();
            batteryInputs.rioCurrent = RobotController.getInputCurrent();
        }
        Logger.processInputs("Power", batteryInputs);
        batteryLogger.setBatteryVoltage(batteryInputs.batteryVoltage);
        batteryLogger.setRioCurrent(batteryInputs.rioCurrent);
    }


    @Override
    public void disabledInit() {
        disabledLoopCount = 0;
    }

    @Override
    public void disabledPeriodic() {
        disabledLoopCount++;

        if (DriverStation.getAlliance().isPresent()) {
			RobotConstants.isRedAlliance = DriverStation.getAlliance().equals(Optional.of(Alliance.Red));
		} else {
			RobotConstants.isRedAlliance =
					DriverStationSim.getAllianceStationId().equals(AllianceStationID.Red1)
							|| DriverStationSim.getAllianceStationId().equals(AllianceStationID.Red2)
							|| DriverStationSim.getAllianceStationId().equals(AllianceStationID.Red3);
		}

        if (disabledLoopCount % 50 == 0) {
        mRobotContainer.zeroIntakeDisabled();
        }
    }

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        autoTimer.resetAndStart();
        autoDelayTimerRunning = true;
        autoDelayTimerPublished = false;
        mAutonomousCommand = mAutoModeSelector.getSelectedCommand();
        if (mAutonomousCommand != null) {
			CommandScheduler.getInstance().schedule(mAutonomousCommand);
		}
    }

    @Override
    public void autonomousPeriodic() {
    if (autoDelayTimerRunning
        && !autoDelayTimerPublished
        && moduleTargetsHaveVelocity(mRobotContainer.drive.getState().ModuleStates)) {
      SmartDashboard.putNumber("Auto Delay Time", autoTimer.getTimeAsDouble());
      autoTimer.reset();
      autoDelayTimerRunning = false;
      autoDelayTimerPublished = true;
    }
    }

    @Override
    public void autonomousExit() {
        autoDelayTimerRunning = false;
        mRobotContainer.setDriveDefault();
    // Regenerates the command in Disabled mode so a fresh instance is ready before enable
    // if (mAutoModeSelector.instance != null) {
    //     mAutoModeSelector.updateAutoCommand();
    // }
    }

    @Override
    public void teleopInit() {
        if (mAutonomousCommand != null) {
            mAutonomousCommand.cancel();
        }
        mRobotContainer.setDriveDefault();
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {
        YamsSimulation.simulationPeriodic();
    }

    private static boolean moduleTargetsHaveVelocity(SwerveModuleState[] moduleStates) {
    for (SwerveModuleState moduleState : moduleStates) {
      if (Math.abs(moduleState.speedMetersPerSecond) > 0.0) {
        return true;
      }
    }

    return false;
    }

    public static class BatteryIOInputs implements LoggableInputs {
        public double batteryVoltage = 12.6;
        public double rioCurrent = 0.0;

        @Override
        public void toLog(LogTable table) {
            table.put("BatteryVoltage", batteryVoltage);
            table.put("RioCurrent", rioCurrent);
        }

        @Override
        public void fromLog(LogTable table) {
            batteryVoltage = table.get("BatteryVoltage", batteryVoltage);
            rioCurrent = table.get("RioCurrent", rioCurrent);
        }
    }
}
