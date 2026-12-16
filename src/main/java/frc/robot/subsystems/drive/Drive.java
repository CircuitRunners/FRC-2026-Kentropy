// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import choreo.trajectory.SwerveSample;
import frc.robot.RobotConstants;
import frc.robot.RobotConstants.Mode;
import frc.robot.generated.TunerConstants;
import java.util.Arrays;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.command3.sysid.SysIdRoutine.SysIdMechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleAcceleration;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.UsageReporting;

public class Drive implements Mechanism {
  // TunerConstants doesn't include these constants, so they are declared locally
  static final double ODOMETRY_FREQUENCY = TunerConstants.kCANBus.isNetworkFD() ? 250.0 : 100.0;
  public static final double DRIVE_BASE_RADIUS =
      Math.max(
          Math.max(
              Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
              Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
          Math.max(
              Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
              Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  // PathPlanner config constants
  private static final double ROBOT_MASS_KG = 74.088;
  private static final double ROBOT_MOI = 6.883;
  private static final double WHEEL_COF = 1.2;

  // Wheel skid detection settings
  private static final double SKID_TOLERANCE_METERS = 0.005;
  private static final double SKID_TOLERANCE_FACTOR = 0.15;
  private static final double SKID_TIME_TOLERANCE_SECONDS = 0.05;

  private static final double GLOBAL_SKID_ACCELERATION_TOLERANCE = 2.0;
  private static final double GLOBAL_SKID_MIN_WHEEL_ACCELERATION = 1.0;

  private boolean[] nonSkiddingModules = {true, true, true, true};

  private double globalSkidStartTimestamp = Double.NaN;
  private boolean allModulesSkidding = false;

  // Timestamp when each module was first detected as skidding.
  // NaN means the module is not currently being evaluated as skidding.
  private final double[] skidStartTimestamps = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

  // Module positions after correcting for detected wheel skidding.
  // These are separate from the raw encoder positions because the
  // corrected positions are what the pose estimator receives.
  private SwerveModulePosition[] correctedModulePositions = {
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition()
  };

  public static final Translation2d[] moduleTranslations =
      new Translation2d[] {
        new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
        new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
        new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
        new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
      };

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert("Disconnected gyro", "using kinematics as fallback.", Alert.Level.HIGH);

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(moduleTranslations);
  private Rotation2d rawGyroRotation = Rotation2d.ZERO;
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, Pose2d.ZERO);

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    UsageReporting.reportUsage("RobotDrive", 18, "Swerve (AdvantageKit)");

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    getRegisteredScheduler().addPeriodic(() -> periodic());

    // TODO: Configure AutoBuilder for Choreo (not available for commandsv3 mechanism)
    //     RobotConstants.autoFactory = new AutoFactory(
    //     this::getPose,
    //   this::setPose,
    // this::followChoreoTrajectory,
    // true,
    // this);

    // PathPlannerLogging.setLogActivePathCallback(
    //     (activePath) -> {
    //       Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new Pose2d[0]));
    //     });
    // PathPlannerLogging.setLogTargetPoseCallback(
    //     (targetPose) -> {
    //       Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
    //     });

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                SysIdRoutine.Config.DEFAULT_RAMP_RATE,
                SysIdRoutine.Config.DEFAULT_STEP_VOLTAGE,
                SysIdRoutine.Config.DEFAULT_TIMEOUT,
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdMechanism((voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  public void periodic() {
    odometryLock.lock(); // Prevents odometry updates while reading data
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // Stop moving when disabled
    if (RobotState.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // Log empty setpoint states when disabled
    if (RobotState.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
    }

    // Update odometry
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distance - lastModulePositions[moduleIndex].distance,
                modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      Rotation2d previousGyroRotation = rawGyroRotation;

      // Update gyro angle
      if (gyroInputs.connected) {
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the kinematics and module deltas
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Calculate the change in heading during this sample.
      double gyroDelta = rawGyroRotation.minus(previousGyroRotation).getRadians();

      // Detect slipping modules and reconstruct their expected movement.
      SwerveModulePosition[] filteredModulePositions =
          filterSkiddingModules(moduleDeltas, gyroDelta, sampleTimestamps[i]);

      // Apply update
      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, filteredModulePositions);
    }

    updateGlobalSkidDetection(Timer.getMonotonicTimestamp());

    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && RobotConstants.currentMode != Mode.SIM);
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisVelocities velocities) {
    // Calculate module setpoints
    ChassisVelocities discreteSpeeds = velocities.discretize(0.02);
    SwerveModuleVelocity[] setpointStates = kinematics.toSwerveModuleVelocities(discreteSpeeds);
    setpointStates =
        SwerveDriveKinematics.desaturateWheelVelocities(
            setpointStates, TunerConstants.kSpeedAt12Volts);

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  public Command runCharacterizationCommand(double output) {
    return runRepeatedly(() -> runCharacterization(output))
        .named("Run Drive Characterization at " + output + "output");
  }

  public void followChoreoTrajectory(SwerveSample sample) {
    runVelocity(DriveConstants.getPIDToPoseVelocities(this, sample.getPose()));
  }

  /** Stops the drive. */
  private void stop() {
    runVelocity(new ChassisVelocities());
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  private void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = moduleTranslations[i].getAngle().get();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  public Command stopWithXCommand() {
    return run(coro -> stopWithX()).named("Stop With X");
  }

  public Command seedFieldCentric() {
    return run(coro -> setPose(new Pose2d(getPose().getTranslation(), Rotation2d.ZERO)))
        .named("Reset Heading");
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return runCharacterizationCommand(0.0)
        .withTimeout(Seconds.of(1.0))
        .andThen(sysId.quasistatic(direction))
        .named("Sys ID Quasistatic");
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return runCharacterizationCommand(0.0)
        .withTimeout(Seconds.of(1.0))
        .andThen(sysId.dynamic(direction))
        .named("Sys ID Dynamid");
  }

  /**
   * Returns the module accelerations (turn angles and drive accelerations) for all of the modules
   */
  private SwerveModuleAcceleration[] getModuleAccelerations() {
    SwerveModuleAcceleration[] accelerations = new SwerveModuleAcceleration[4];
    for (int i = 0; i < 4; i++) {
      accelerations[i] = modules[i].getModuleAcceleration();
    }
    return accelerations;
  }

  /** Returns the module velocities (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      velocities[i] = modules[i].getModuleVelocity();
    }
    return velocities;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      positions[i] = modules[i].getModulePosition();
    }
    return positions;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisVelocities getChassisVelocities() {
    return kinematics.toChassisVelocities(getModuleVelocities());
  }

  public ChassisAccelerations getChassisAccelerations() {
    return kinematics.toChassisAccelerations(getModuleAccelerations());
  }

  public ChassisVelocities getFieldRelativeChassisVelocities() {
    return getChassisVelocities().toFieldRelative(getRotation());
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Resets the current odometry pose. */
  public void setPose(Pose2d pose) {
    SwerveModulePosition[] modulePositions = getModulePositions();

    lastModulePositions = modulePositions;

    Arrays.fill(skidStartTimestamps, Double.NaN);
    globalSkidStartTimestamp = Double.NaN;
    allModulesSkidding = false;
    Arrays.fill(nonSkiddingModules, true);

    correctedModulePositions = new SwerveModulePosition[4];

    for (int i = 0; i < 4; i++) {
      correctedModulePositions[i] =
          new SwerveModulePosition(modulePositions[i].distance, modulePositions[i].angle);
    }

    poseEstimator.resetPosition(rawGyroRotation, correctedModulePositions, pose);
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear speed in meters per sec. */
  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
  }

  private boolean[] getNonSkiddingModules(
      SwerveModulePosition[] moduleDeltas, Translation2d[] moduleLocations, double gyroDelta) {
    Translation2d[] chassisDeltas = new Translation2d[4];
    double[] displacementMagnitudes = new double[4];

    // Estimate the robot's translational movement independently
    // from each wheel, removing the movement caused by rotation.
    for (int i = 0; i < 4; i++) {
      double distance = moduleDeltas[i].distance;
      Rotation2d angle = moduleDeltas[i].angle;

      double wheelX = distance * angle.getCos();
      double wheelY = distance * angle.getSin();

      Translation2d moduleLocation = moduleLocations[i];

      // A rotating robot causes each wheel to move differently
      // depending on its distance and direction from the center.
      // Remove that rotational movement to estimate chassis translation.
      chassisDeltas[i] =
          new Translation2d(
              wheelX + gyroDelta * moduleLocation.getY(),
              wheelY - gyroDelta * moduleLocation.getX());

      displacementMagnitudes[i] = chassisDeltas[i].getNorm();
    }

    // Use the median displacement to scale the tolerance.
    // This prevents one slipping wheel from greatly increasing it.
    double[] sortedMagnitudes = displacementMagnitudes.clone();
    Arrays.sort(sortedMagnitudes);

    double medianDisplacement = (sortedMagnitudes[1] + sortedMagnitudes[2]) / 2.0;

    double tolerance = SKID_TOLERANCE_METERS + SKID_TOLERANCE_FACTOR * medianDisplacement;

    int largestGroupSize = 0;
    int largestGroupMask = 0;
    boolean ambiguous = false;

    // There are only 15 possible nonempty groups of four modules.
    // Find the largest group in which every pair of modules agrees.
    for (int mask = 1; mask < 16; mask++) {
      int groupSize = Integer.bitCount(mask);

      if (groupSize < largestGroupSize) {
        continue;
      }

      boolean groupAgrees = true;

      for (int i = 0; i < 4 && groupAgrees; i++) {
        if ((mask & (1 << i)) == 0) {
          continue;
        }

        for (int j = i + 1; j < 4; j++) {
          if ((mask & (1 << j)) == 0) {
            continue;
          }

          // Every pair in the group must be within tolerance.
          if (chassisDeltas[i].getDistance(chassisDeltas[j]) > tolerance) {
            groupAgrees = false;
            break;
          }
        }
      }

      if (!groupAgrees) {
        continue;
      }

      if (groupSize > largestGroupSize) {
        largestGroupSize = groupSize;
        largestGroupMask = mask;
        ambiguous = false;
      } else if (groupSize == largestGroupSize && mask != largestGroupMask) {
        // Two different groups of the same size agree internally.
        // We cannot reliably determine which group is correct.
        ambiguous = true;
      }
    }

    // If there is no clear majority, do not guess which wheels are slipping.
    if (largestGroupSize < 2 || ambiguous) {
      return new boolean[] {true, true, true, true};
    }

    boolean[] nonSkiddingModules = new boolean[4];

    for (int i = 0; i < 4; i++) {
      nonSkiddingModules[i] = (largestGroupMask & (1 << i)) != 0;
    }

    return nonSkiddingModules;
  }

  private SwerveModulePosition[] filterSkiddingModules(
      SwerveModulePosition[] moduleDeltas, double gyroDelta, double timestamp) {
    if (allModulesSkidding) {
      Arrays.fill(nonSkiddingModules, false);
      Arrays.fill(skidStartTimestamps, Double.NaN);

      SwerveModulePosition[] filteredPositions = new SwerveModulePosition[4];

      for (int i = 0; i < 4; i++) {
        correctedModulePositions[i] =
            new SwerveModulePosition(correctedModulePositions[i].distance, moduleDeltas[i].angle);

        filteredPositions[i] = correctedModulePositions[i];
      }

      Logger.recordOutput("Odometry/NonSkiddingModules", nonSkiddingModules);

      return filteredPositions;
    }

    Translation2d[] moduleLocations = moduleTranslations;

    // Detect which modules are currently classified as non-skidding.
    nonSkiddingModules = getNonSkiddingModules(moduleDeltas, moduleLocations, gyroDelta);

    // Apply an independent time tolerance to each module.

    for (int i = 0; i < 4; i++) {
      if (nonSkiddingModules[i]) {
        // The module is no longer detected as skidding.
        // Reset its timer and immediately include its encoder measurement.
        skidStartTimestamps[i] = Double.NaN;
      } else {
        // Start the timer when the module is first detected as skidding.
        if (Double.isNaN(skidStartTimestamps[i])) {
          skidStartTimestamps[i] = timestamp;
        }

        // Only exclude the module after it has continuously
        // been detected as skidding for the required duration.
        nonSkiddingModules[i] = timestamp - skidStartTimestamps[i] < SKID_TIME_TOLERANCE_SECONDS;
      }
    }

    Translation2d chassisDelta = new Translation2d();

    int acceptedModules = 0;

    // Average the estimated chassis movement from the wheels
    // that were determined not to be slipping.
    for (int i = 0; i < 4; i++) {
      if (!nonSkiddingModules[i]) {
        continue;
      }

      double distance = moduleDeltas[i].distance;
      Rotation2d angle = moduleDeltas[i].angle;

      chassisDelta =
          chassisDelta.plus(
              new Translation2d(
                  distance * angle.getCos() + gyroDelta * moduleLocations[i].getY(),
                  distance * angle.getSin() - gyroDelta * moduleLocations[i].getX()));

      acceptedModules++;
    }

    if (acceptedModules == 0) {
      SwerveModulePosition[] filteredPositions = new SwerveModulePosition[4];

      for (int i = 0; i < 4; i++) {
        correctedModulePositions[i] =
            new SwerveModulePosition(correctedModulePositions[i].distance, moduleDeltas[i].angle);

        filteredPositions[i] = correctedModulePositions[i];
      }

      Logger.recordOutput("Odometry/NonSkiddingModules", nonSkiddingModules);

      return filteredPositions;
    }

    chassisDelta = chassisDelta.div(acceptedModules);

    SwerveModulePosition[] filteredPositions = new SwerveModulePosition[4];

    for (int i = 0; i < 4; i++) {
      double distance;

      if (nonSkiddingModules[i]) {
        // Keep the actual encoder measurement for a wheel
        // that agrees with the other non-skidding wheels.
        distance = moduleDeltas[i].distance;
      } else {
        // Reconstruct the expected wheel movement using the
        // chassis translation and the robot's rotational movement.
        Translation2d expectedWheelDelta =
            chassisDelta.plus(
                new Translation2d(
                    -gyroDelta * moduleLocations[i].getY(), gyroDelta * moduleLocations[i].getX()));

        // Project the expected movement onto the wheel's direction.
        // This gives the distance that the wheel should have traveled.
        Rotation2d angle = moduleDeltas[i].angle;

        distance =
            expectedWheelDelta.getX() * angle.getCos() + expectedWheelDelta.getY() * angle.getSin();
      }

      // Accumulate corrected movement instead of using the raw
      // encoder distance. The pose estimator will use these positions.
      correctedModulePositions[i] =
          new SwerveModulePosition(
              correctedModulePositions[i].distance + distance, moduleDeltas[i].angle);

      filteredPositions[i] = correctedModulePositions[i];
    }

    Logger.recordOutput("Odometry/NonSkiddingModules", nonSkiddingModules);

    return filteredPositions;
  }

  private void updateGlobalSkidDetection(double timestamp) {
    if (!gyroInputs.connected) {
      globalSkidStartTimestamp = Double.NaN;
      allModulesSkidding = false;
      return;
    }

    ChassisAccelerations wheelAcceleration = getChassisAccelerations();

    double wheelAx = wheelAcceleration.ax;
    double wheelAy = wheelAcceleration.ay;

    double gyroAx = gyroInputs.xAcceleration.in(MetersPerSecondPerSecond);
    double gyroAy = gyroInputs.yAcceleration.in(MetersPerSecondPerSecond);

    double wheelAccelerationMagnitude = Math.hypot(wheelAx, wheelAy);

    double accelerationDifference = Math.hypot(wheelAx - gyroAx, wheelAy - gyroAy);

    boolean detectedSkidding =
        wheelAccelerationMagnitude > GLOBAL_SKID_MIN_WHEEL_ACCELERATION
            && accelerationDifference > GLOBAL_SKID_ACCELERATION_TOLERANCE;

    if (detectedSkidding) {
      if (Double.isNaN(globalSkidStartTimestamp)) {
        globalSkidStartTimestamp = timestamp;
      }

      allModulesSkidding = timestamp - globalSkidStartTimestamp >= SKID_TIME_TOLERANCE_SECONDS;
    } else {
      globalSkidStartTimestamp = Double.NaN;
      allModulesSkidding = false;
    }

    Logger.recordOutput("Odometry/GlobalSkid/WheelAccelerationX", wheelAx);
    Logger.recordOutput("Odometry/GlobalSkid/WheelAccelerationY", wheelAy);
    Logger.recordOutput("Odometry/GlobalSkid/GyroAccelerationX", gyroAx);
    Logger.recordOutput("Odometry/GlobalSkid/GyroAccelerationY", gyroAy);
    Logger.recordOutput("Odometry/GlobalSkid/AccelerationDifference", accelerationDifference);
    Logger.recordOutput("Odometry/GlobalSkid/Detected", detectedSkidding);
    Logger.recordOutput("Odometry/GlobalSkid/Active", allModulesSkidding);
  }
}
