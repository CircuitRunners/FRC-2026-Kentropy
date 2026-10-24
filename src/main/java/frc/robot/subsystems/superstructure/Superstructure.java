package frc.robot.subsystems.superstructure;

import java.util.Dictionary;
import java.util.Set;
import java.util.function.DoubleSupplier;

import frc.lib.io.trigger.CANRangeSensorIO;
import frc.lib.util.FieldLayout;
import frc.lib.util.TunableNumber;
import frc.robot.subsystems.superstructure.SuperstructureConstants.CANRanges.BallTunnel;
import frc.robot.subsystems.superstructure.SuperstructureConstants.CANRanges.Hopper;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.io.MotorIO.Setpoint;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.RobotContainer;
import frc.robot.controlboard.ControlBoardConstants;
import frc.robot.shooting.ShotCalculator;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodConstants;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.intakeDeploy.IntakeDeployConstants;
import frc.robot.subsystems.intakeRollers.IntakeRollers;
import frc.robot.subsystems.shooter.Shooter;
import frc.lib.drive.PIDToPoseCommand;

public class Superstructure extends SubsystemBase {
    private final Drive drive;
    private final IntakeRollers intakeRollers;
    private final IntakeDeploy intakeDeploy;
    private final Shooter shooter;
    private final Feeder feeder;
    private final Hood hood;
    
    public Superstructure(Drive drive, IntakeRollers intakeRollers, IntakeDeploy intakeDeploy, Shooter shooter, Feeder feeder, Hood hood) {
        this.drive = drive;
        this.intakeRollers = intakeRollers;
        this.intakeDeploy = intakeDeploy;
        this.shooter = shooter;
        this.feeder = feeder;
        this.hood = hood;
    }

    private boolean isPathFollowing = false;
    private boolean superstructureDone = false;
    private boolean driveReady = false;
    private boolean intakeDeployed = false;
    private boolean intakeBraked = false;
    private boolean intakeJammed = false;
    public boolean shootOnTheMove = true; 
    public boolean headingLockToggle = true;
    public boolean nearTrench = false;
    public boolean ignoreHubState = false;
    private boolean shouldUnjam = false;

    public double maintainHeadingEpsilon = 0.25;

    public State state = State.STOW;

    public Setpoint hoodSetpoint = Hood.ZERO;
    public Setpoint shooterSetpoint = Shooter.STOP;
    public AngularVelocity shooterVelocitySetpoint = Units.RPM.of(0.0);
    public Rotation2d headingSetpoint = new Rotation2d();

    public AngularVelocity shooterIncrement = Units.RPM.of(25.0);

    public TunableNumber shooterRPM = new TunableNumber("Shooter RPM", 200.0, true);
    public TunableNumber hoodAngle = new TunableNumber("Hood Angle", 9.0, true);

    private final Debouncer intakeMovingDebouncer =
      new Debouncer(0.75, Debouncer.DebounceType.kRising);



    @Override
    public void periodic() {
      updateShooterSetpoint();
      updateHoodSetpoint();
      updateHeadingSetpoint();
      SuperstructureConstants.CANRanges.update();
    }

    public void updateShooterSetpoint() {
      // shooterSetpoint = Setpoint.withVelocitySetpoint(Units.RPM.of(new TunableNumber("Shooter Vel", 1600.0, true).get()));
        shooterVelocitySetpoint = Units.RPM.of(
            ShotCalculator.getInstance(drive)
                .getParameters()
                .flywheelSpeed()).plus(shooterIncrement);
        shooterSetpoint = Setpoint.withVelocitySetpoint(shooterVelocitySetpoint);
    }

    public void updateHoodSetpoint() {
    // hoodSetpoint = Setpoint.withPositionSetpoint(Units.Degrees.of(new TunableNumber("Hood Angle", 9.0, true).get()));
        hoodSetpoint = 
            Setpoint.withPositionSetpoint(
              Units.Degrees.of(
              ShotCalculator.getInstance(drive)
              .getParameters()
              .hoodAngle()));
    }

    public void updateHeadingSetpoint() {
      boolean passing = !FieldLayout.distanceFromAllianceWall(Units.Meters.of(drive.getPose().getX()), RobotConstants.isRedAlliance).lte(FieldLayout.kAllianceZoneX.minus(Units.Inches.of(14)));
      if (!passing) {
        headingSetpoint = shootOnTheMove ? ShotCalculator.getInstance(drive).getParameters().heading() : ShotCalculator.getStationaryAimedPose(drive.getPose().getTranslation()).getRotation();
      }
      else {
        headingSetpoint = ShotCalculator.getInstance(drive).getParameters().heading();
      }
    }

    /**
     * stops intake rollers and feeder
     */
    public Command idleRollers() {
      return Commands.parallel(
                      intakeRollers.setpointCommand(IntakeRollers.IDLE),
                      feeder.setpointCommand(Feeder.IDLE)
              .withName("Idle Rollers")
      );
    }

    public Command zero() {
      return Commands.runOnce(() -> {
            intakeDeploy.setCurrentPosition(IntakeDeployConstants.kStowPosition);
            hood.setCurrentPosition(HoodConstants.kMinAngle);
          })
      .withName("Zero");
    }

    public Command intake() {
      return Commands.parallel(
        intakeRollers.setpointCommand(IntakeRollers.INTAKE),
        Commands.either(setStateCommand(State.SHOOTINTAKE), setStateCommand(State.INTAKING), () -> state == State.SHOOTING),
        Commands.waitUntil(() -> false)).withName("Intaking")
        .finallyDo(() -> {
        intakeRollers.applySetpoint(IntakeRollers.IDLE);
        setState((state == State.SHOOTINTAKE) ? State.SHOOTING : State.DEPLOYED);});
    }

    public Command deployIntake() {
      return Commands.sequence(
        intakeDeploy.setpointCommandWithWait(IntakeDeploy.DEPLOY),
        setIntakeStatus(true),
        setStateCommand(State.DEPLOYED))
        .withName("Deploy");
    }

    public Command stowIntake() {
      return Commands.sequence(
        intakeDeploy.setpointCommand(IntakeDeploy.STOW),
        setIntakeStatus(false),
        setStateCommand(State.STOW))
        .withName("Stow");
    }

    public Command runIntakeIfDeployed() {
      return Commands.either(
        intake(),
        Commands.sequence(
          deployIntake(),
          intake()
        ),
        () -> intakeDeployed);
    }

    public Command exhaust() {
      return Commands.parallel(
            intakeDeploy.setpointCommand(IntakeDeploy.DEPLOY),
            intakeRollers.setpointCommand(IntakeRollers.EXHAUST),
            feeder.setpointCommand(Feeder.FEED_BACKWARDS),
            setStateCommand(State.EXHAUST),
            Commands.waitUntil(() -> false))
            .finallyDo(() -> {
                intakeRollers.applySetpoint(IntakeRollers.IDLE);
                feeder.applySetpoint(Feeder.IDLE);
            })
            .withName("Exhaust");
    }

    public Command unjam() {
      return Commands.sequence(
        Commands.parallel(
        feeder.setpointCommand(Feeder.FEED_BACKWARDS),
        shooter.setpointCommand(Setpoint.withVelocitySetpoint(Units.RPM.of(-500)))),
        Commands.waitSeconds(0.2),
        Commands.parallel(
        feeder.setpointCommand(Feeder.IDLE),
        shooter.setpointCommand(Shooter.IDLE))
      );
    }

    public Command shootWhenReady() {
      return Commands.sequence(
          Commands.runOnce(() -> maintainHeadingEpsilon = 0.00),
          Commands.parallel(
              shooter.followSetpointCommand(() -> shooterSetpoint),
              hood.followSetpointCommand(() -> hoodSetpoint),
              Commands.sequence(
              setStateCommand((state == State.INTAKING)
                          ? State.SHOOTINTAKE
                          : State.SHOOTING),
              waitUntilSafeToShoot(),
              Commands.parallel(
                feeder.setpointCommand(Feeder.FEED_FORWARD),
                Commands.waitUntil(() -> false)))
      )).finallyDo(() -> {
          feeder.setNeutralBrake(false);
          feeder.applySetpoint(Feeder.IDLE);
          shooter.applySetpoint(shooterSetpoint);
          hood.applySetpoint(Hood.ZERO);
          maintainHeadingEpsilon = 0.25;
          setState((state == State.SHOOTINTAKE) ? State.INTAKING : State.DEPLOYED);
      });
    }

    public Command presetShootWhenReady() {
      return Commands.sequence(
          Commands.runOnce(() -> maintainHeadingEpsilon = 0.00),
          Commands.parallel(
              shooter.followSetpointCommand(() -> 
                Setpoint.withVelocitySetpoint(
                Units.RPM.of(
                getShooterRPM()))),
              hood.followSetpointCommand(() -> 
                Setpoint.withPositionSetpoint(
                Units.Degrees.of(
                getHoodAngle()))),
              Commands.sequence(
              setStateCommand((state == State.INTAKING)
                          ? State.SHOOTINTAKE
                          : State.SHOOTING),
              waitUntilSafeToShoot(),
              Commands.parallel(
                feeder.setpointCommand(Feeder.FEED_FORWARD),
                Commands.waitUntil(() -> false)))
      )).finallyDo(() -> {
          feeder.setNeutralBrake(false);
          feeder.applySetpoint(Feeder.IDLE);
          shooter.applySetpoint(shooterSetpoint);
          hood.applySetpoint(Hood.ZERO);
          maintainHeadingEpsilon = 0.25;
          setState((state == State.SHOOTINTAKE) ? State.INTAKING : State.DEPLOYED);
      });
    }

    private double getShooterRPM() {
      double rpm = shooterRPM.get();
      rpm = Math.min(rpm, 1700.0);
      return rpm;
    }

    private double getHoodAngle() {
      double angle = hoodAngle.get();
      angle = MathUtil.clamp(angle, 9.0, 38.0);
      return angle;
    }

    public Command shootWhenReadySqueeze() {
      return Commands.parallel(
        shootWhenReady(),
        Commands.sequence(
          waitUntilSafeToShoot(),
          squeeze()
        ));
    }

    public Command presetShootWhenReadySqueeze() {
      return Commands.parallel(
        presetShootWhenReady(),
        Commands.sequence(
          waitUntilSafeToShoot(),
          squeeze()
        ));
    }

    public Command squeeze() {
      return Commands.sequence(
        Commands.parallel(
          Commands.sequence(
            intakeDeploy.setpointCommandWithWait(IntakeDeploy.STOW).onlyWhile(() -> intakeMovingDebouncer.calculate(intakeDeploy.isMoving(Units.DegreesPerSecond.of(1)))).handleInterrupt(() -> intakeJammed = true),
            Commands.sequence(
              intakeDeploy.offsetSetpointCommandWithWait(Units.Degrees.of(-30.0)).finallyDo(() -> intakeJammed = false),
              intakeDeploy.setpointCommandWithWait(IntakeDeploy.STOW)).onlyIf(() -> intakeJammed)),
        intakeRollers.setpointCommand(IntakeRollers.SLOWTAKE)),
        Commands.waitUntil(() -> false))
        .withName("Squeeze")
        .finallyDo(() -> {
          intakeDeploy.applySetpoint(IntakeDeploy.DEPLOY);
          intakeRollers.applySetpoint(IntakeRollers.IDLE);
          intakeJammed = false;}
        );
    }

    public Command waitUntilSafeToShoot() {
      return Commands.waitUntil(() -> (shooter.spunUp() || Robot.isSimulation())
      && hood.nearPositionSetpoint()
      && (!headingLockToggle || atShotGoal() || RobotState.isAutonomous()));
    }

    public boolean atShotGoal() {
      var passing = ShotCalculator.getInstance(drive).getParameters().passing();
      return DriverStation.isEnabled()
          && drive.getRotation().getMeasure().isNear(
            headingSetpoint.getMeasure(), 
            passing ? DriveConstants.driveYawPassToleranceDeg : DriveConstants.driveYawLaunchToleranceDeg);
    }

    public Command turnToHubAuto() {
      return Commands.defer(() ->
      new PIDToPoseCommand(drive, this, new Pose2d(drive.getPose().getTranslation(), ShotCalculator.getStationaryAimedPose(drive.getPose().getTranslation()).getRotation()), Units.Inches.of(6.0), Units.Degrees.of(5)), Set.of(drive));
    }

    public DoubleSupplier getShootingTimeoutSeconds() {
        return () -> RobotContainer.autoShootAllFuelTime.getSelected();
    }

    public Command timeoutShootWhenReady() {
    return Commands.defer(() ->
        shootWhenReadySqueeze()
            .raceWith(
                Commands.waitSeconds(getShootingTimeoutSeconds().getAsDouble())
            ),
			Set.of(this)
    	);
	}

    public Command autoShootCommand() {
      return Commands.defer(() ->
        Commands.sequence(
          drive.stopDrivetrain(),
          turnToHubAuto().withTimeout(1.0),
          timeoutShootWhenReady()
        ), Set.of(drive)
      );
    }


    public void brakeIntakeRollers(boolean wantsBrake) {
      if (intakeBraked != wantsBrake) {
        intakeBraked = !intakeBraked;
        intakeRollers.setNeutralBrake(wantsBrake);
      } else {return;}
    }

    public Command stuff() {
      return Commands.repeatingSequence(
          Commands.waitUntil(() -> stuffReady()),
          feeder.followSetpointCommand(() -> Feeder.STUFF)
              .until(() -> stuffDone()),
          feeder.setpointCommand(Feeder.IDLE)
      .finallyDo(() -> {
        feeder.applySetpoint(Feeder.IDLE);
      })).withName("Stuff");
}

    public boolean shouldHeadingLock() {
      return false;//(headingLockToggle && (ControlBoardConstants.mDriverController.rightTrigger(0.1).getAsBoolean() || ControlBoardConstants.mDriverController.b().getAsBoolean()));
    }

    public Command setIntakeStatus(boolean status) {
      return Commands.runOnce(() -> intakeDeployed = status);
    }

    public void setPathFollowing(boolean isFollowing) {
		  isPathFollowing = isFollowing;
	  }

    public void setSuperstructureDone(boolean valToSet) {
		  superstructureDone = valToSet;
	  }

    public void setDriveReady(boolean valToSet) {
		  driveReady = valToSet;
	  }

    public boolean getSuperstructureDone() {
      return superstructureDone;
    }

    public boolean stuffReady() {
		  return SuperstructureConstants.CANRanges.Hopper.CAN.getDebounced() 
      && !(state == State.SHOOTING)
      && !(state == State.SHOOTINTAKE)
      && !stuffDone();
	  }

	  public boolean stuffDone() {
		  return SuperstructureConstants.CANRanges.BallTunnel.CAN.getDebounced();
	  }

    public boolean hopperFull() {
      return SuperstructureConstants.CANRanges.Hopper.CAN.getDebounced() && stuffDone();
    }

    public boolean hopperMax() {
      return hopperFull() && SuperstructureConstants.CANRanges.Hopper.CAN.getDebounceTime().gt(Units.Seconds.of(3));
    }

    private void setState(State nextState) {
      state = nextState;
    }

    private Command setStateCommand(State nextState) {
      return Commands.runOnce(() -> setState(nextState));
    }

    public static enum State {
      STOW,
      SHOOTING,
      INTAKING,
      EXHAUST,
      DEPLOYED,
      SHOOTINTAKE,
    }


    public static String stateToString(State state) {
      switch (state) {
        case STOW:
          return "STOW";
        case SHOOTING:
          return "SHOOTING";
        case INTAKING:
          return "INTAKING";
        case EXHAUST:
          return "EXHAUST";
        case DEPLOYED:
          return "DEPLOYED";
        case SHOOTINTAKE:
          return "SHOOTINTAKE";
        default:
          return "UNKNOWN";
      }
    }


    public void changeIncrement(double delta){
      RobotContainer.totalIncrement += delta;
      shooterIncrement = shooterIncrement.plus(Units.RPM.of(delta));    }
}
