// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static frc.robot.subsystems.vision.VisionConstants.leftCameraName;
import static frc.robot.subsystems.vision.VisionConstants.robotToLeftCamera;
import static org.wpilib.units.Units.*;

import first.robot.BuildConstants;
import frc.lib.command.ContinuousConditionalCommand;
import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.Setpoint;
import frc.lib.io.motor.MotorIOTalonFX;
import frc.lib.io.motor.MotorIOTalonFXSim;
import frc.lib.sim.PivotSim;
import frc.lib.sim.RollerSim;
import frc.robot.commands.DriveCommands;
// import frc.robot.auto.AutoModeSelector;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederConstants;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodConstants;
import frc.robot.subsystems.hood.HoodSim;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.intakeDeploy.IntakeDeployConstants;
import frc.robot.subsystems.intakeRollers.IntakeRollers;
import frc.robot.subsystems.intakeRollers.IntakeRollersConstants;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import java.util.Optional;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.measure.AngularAcceleration;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends LoggedRobot {
  private Command autonomousCommand;

  // Subsystems
  private final Drive drive;
  private final Vision vision;
  private final Feeder feeder;
  private final Hood hood;
  private final IntakeDeploy intakeDeploy;
  private final IntakeRollers intakeRollers;
  private final Shooter shooter;
  private final Superstructure superstructure;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);

  private boolean disableAutoSpinup = false;

  // Motion Magic Velocity acceleration limits for the default shooter command.
  // The fast value is intentionally high enough that available torque/current is
  // the practical limit once the shooter has already spun up.
  private static final AngularAcceleration SHOOTER_SLOW_ACCELERATION =
      RotationsPerSecondPerSecond.of(20.0); // 2400 RPM/s
  private static final AngularAcceleration SHOOTER_FAST_ACCELERATION =
      RotationsPerSecondPerSecond.of(9999.0); // Should have no limit on shooter accel
  private static final double SHOOTER_FAST_ACCELERATION_THRESHOLD_RPM = 750.0;

  // Dashboard inputs
  // private final LoggedNetworkChooser<Command> autoChooser;

  // private AutoModeSelector mAutoModeSelector;

  public Robot() {
    // Record metadata
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
          case 0 -> "All changes committed";
          case 1 -> "Uncommitted changes";
          default -> "Unknown";
        });

    // Set up data receivers & replay source
    switch (RobotConstants.currentMode) {
      case REAL:
        // Running on a real robot, log to a USB stick ("/U/logs")
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case SIM:
        // Running a physics simulator, log to NT
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        // Replaying a log, set up replay source
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    // Start AdvantageKit logger
    Logger.start();

    switch (RobotConstants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVision(leftCameraName, robotToLeftCamera));
        feeder = new Feeder(new MotorIOTalonFX(FeederConstants.getIOConfig()));
        hood = new Hood(new MotorIOTalonFX(HoodConstants.getIOConfig()));
        intakeDeploy = new IntakeDeploy(new MotorIOTalonFX(IntakeDeployConstants.getIOConfig()));
        intakeRollers = new IntakeRollers(new MotorIOTalonFX(IntakeRollersConstants.getIOConfig()));
        shooter = new Shooter(new MotorIOTalonFX(ShooterConstants.getIOConfig()));
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVisionSim(leftCameraName, robotToLeftCamera, drive::getPose));
        feeder =
            new Feeder(
                new MotorIOTalonFXSim(
                    FeederConstants.getIOConfig(),
                    new RollerSim(FeederConstants.getSimConstants())));
        hood =
            new Hood(
                new MotorIOTalonFXSim(
                    HoodConstants.getIOConfig(),
                    new HoodSim(
                        HoodConstants.getSimConstants(),
                        HoodConstants.SIM_STATIC_FRICTION_VOLTAGE,
                        HoodConstants.SIM_KINETIC_FRICTION_VOLTAGE,
                        HoodConstants.SIM_STICTION_VELOCITY,
                        HoodConstants.SIM_VISCOUS_FRICTION_VOLTS_PER_RAD_PER_SEC)));
        intakeDeploy =
            new IntakeDeploy(
                new MotorIOTalonFXSim(
                    IntakeDeployConstants.getIOConfig(),
                    new PivotSim(IntakeDeployConstants.getSimConstants())));
        intakeRollers =
            new IntakeRollers(
                new MotorIOTalonFXSim(
                    IntakeRollersConstants.getIOConfig(),
                    new RollerSim(IntakeRollersConstants.getSimConstants())));
        shooter =
            new Shooter(
                new MotorIOTalonFXSim(
                    ShooterConstants.getIOConfig(),
                    new RollerSim(ShooterConstants.getSimConstants())));
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        vision = new Vision(drive::addVisionMeasurement, new VisionIO() {});
        feeder = new Feeder(new MotorIO() {});
        hood = new Hood(new MotorIO() {});
        intakeDeploy = new IntakeDeploy(new MotorIO() {});
        intakeRollers = new IntakeRollers(new MotorIO() {});
        shooter = new Shooter(new MotorIO() {});
        break;
    }
    superstructure = new Superstructure(drive, feeder, hood, intakeDeploy, intakeRollers, shooter);
    // TODO: Set up auto
    // autoModeSelector = new AutoModeSelector(drive, RobotConstants.mAutoFactory);

    // // Set up auto routines
    // autoChooser = new LoggedNetworkChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // // Set up SysId routines
    // autoChooser.add(
    //     "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    // autoChooser.add(
    //     "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    // autoChooser.add(
    //     "Drive SysId (Quasistatic Forward)",
    //     drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    // autoChooser.add(
    //     "Drive SysId (Quasistatic Reverse)",
    //     drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    // autoChooser.add(
    //     "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    // autoChooser.add(
    //     "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    // Configure the button bindings
    configureButtonBindings();

    superstructure.setDefaultCommand(superstructure.getStateMachine());
    feeder.setDefaultCommand(superstructure.stuff());
    shooter.setDefaultCommand(
        new ContinuousConditionalCommand(
            shooter.setpointCommand(Shooter.IDLE),
            shooter.followSetpointCommand(null),
            () -> disableAutoSpinup));
  }

  private Setpoint getDefaultShooterSetpoint() {
    // var parameters = ShotCalculator.getInstance(drive).getParameters();
    // var shift = HubShiftUtil.getShiftedShiftInfo();
    // boolean wantsHubSpeed = !parameters.passing()
    //     && (shift.active() || shift.remainingTime() < 5.0 || superstructure.ignoreHubState);
    // AngularAcceleration acceleration = kShooterFastAcceleration;

    // var requestedVelocity = wantsHubSpeed
    //     ? superstructure.shooterVelocitySetpoint
    //     : ShotCalculator.passingIdleVelocity;
    double currentRpm = shooter.getVelocity().in(RPM);
    // if (!(wantsHubSpeed && currentRpm > kShooterFastAccelerationThresholdRpm &&
    // requestedVelocity.in(RPM) > currentRpm)) {
    //     acceleration = kShooterSlowAcceleration;
    // }
    // else {
    //     acceleration = kShooterFastAcceleration;
    // }

    if (shooter.nearSetpointVelocity(Shooter.SPINUP)
        || (currentRpm < ShooterConstants.IDLE_SPINUP.in(RPM)
            && currentRpm > SHOOTER_FAST_ACCELERATION_THRESHOLD_RPM)) {
      return Shooter.SPINUP;
    } else if (currentRpm < SHOOTER_FAST_ACCELERATION_THRESHOLD_RPM) {
      return Setpoint.withMotionMagicVelocitySetpoint(RPM.of(1500), SHOOTER_SLOW_ACCELERATION);
    } else {
      return Setpoint.withCoastSetpoint();
    }
  }

  /** This function is called periodically during all modes. */
  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {}

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {
    if (MatchState.getAlliance().isPresent()) {
      RobotConstants.isRedAlliance = MatchState.getAlliance().equals(Optional.of(Alliance.RED));
    } else {
      RobotConstants.isRedAlliance =
          DriverStationSim.getAllianceStationId().equals(AllianceStationID.RED_1)
              || DriverStationSim.getAllianceStationId().equals(AllianceStationID.RED_2)
              || DriverStationSim.getAllianceStationId().equals(AllianceStationID.RED_3);
    }
  }

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousInit() {
    // autonomousCommand = autoModeSelector.getSelectedCommand();

    // // schedule the autonomous command (example)
    // if (autonomousCommand != null) {
    //   Scheduler.getDefault().schedule(autonomousCommand);
    // }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {}

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (autonomousCommand != null) {
      Scheduler.getDefault().cancel(autonomousCommand);
    }
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {}

  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Lock to 0° when A button is held
    controller
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> Rotation2d.ZERO));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(drive.stopWithXCommand());

    // Reset gyro to 0° when B button is pressed
    controller.menu().onTrue(drive.seedFieldCentric());
  }
}
