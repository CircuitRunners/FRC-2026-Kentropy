// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleAcceleration;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.util.Alert;

public class Module {
  private final ModuleIO io;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final int index;
  private final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      constants;

  private final Alert driveDisconnectedAlert;
  private final Alert turnDisconnectedAlert;
  private final Alert turnEncoderDisconnectedAlert;
  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

  public Module(
      ModuleIO io,
      int index,
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    this.io = io;
    this.index = index;
    this.constants = constants;
    driveDisconnectedAlert =
        new Alert(
            "Drive/Module " + Integer.toString(index) + "/Drive",
            "Disconnected drive motor on module " + Integer.toString(index) + ".",
            Alert.Level.HIGH);
    turnDisconnectedAlert =
        new Alert(
            "Drive/Module " + Integer.toString(index) + "/Turn",
            "Disconnected turn motor on module " + Integer.toString(index) + ".",
            Alert.Level.HIGH);
    turnEncoderDisconnectedAlert =
        new Alert(
            "Drive/Module " + Integer.toString(index) + "/Encoder",
            "Disconnected turn encoder on module " + Integer.toString(index) + ".",
            Alert.Level.HIGH);
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/Module" + Integer.toString(index), inputs);

    // Calculate positions for odometry
    int sampleCount = inputs.odometryTimestamps.length; // All signals are sampled together
    odometryPositions = new SwerveModulePosition[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      Distance positionMeters =
          Meters.of(inputs.odometryDrivePositions[i].in(Radians) * constants.WheelRadius);
      Rotation2d angle = inputs.odometryTurnPositions[i];
      odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
    }

    // Update alerts
    driveDisconnectedAlert.set(!inputs.driveConnected);
    turnDisconnectedAlert.set(!inputs.turnConnected);
    turnEncoderDisconnectedAlert.set(!inputs.turnEncoderConnected);
  }

  /** Runs the module with the specified setpoint state. Mutates the state to optimize it. */
  public void runSetpoint(SwerveModuleVelocity state) {
    // Optimize velocity setpoint
    state = state.optimize(getAngle());
    state = state.cosineScale(inputs.turnPosition);

    // Apply setpoints
    io.setDriveVelocity(state.velocity / constants.WheelRadius);
    io.setTurnPosition(state.angle);
  }

  /** Runs the module with the specified output while controlling to zero degrees. */
  public void runCharacterization(double output) {
    io.setDriveOpenLoop(output);
    io.setTurnPosition(Rotation2d.ZERO);
  }

  /** Disables all outputs to motors. */
  public void stop() {
    io.setDriveOpenLoop(0.0);
    io.setTurnOpenLoop(0.0);
  }

  /** Returns the current turn angle of the module. */
  public Rotation2d getAngle() {
    return inputs.turnPosition;
  }

  /** Returns the current drive position of the module in meters. */
  public Distance getDrivePosition() {
    return Meters.of(inputs.drivePosition.in(Radians) * constants.WheelRadius);
  }

  /** Returns the current drive velocity of the module in meters per second. */
  public LinearVelocity getDriveVelocity() {
    return MetersPerSecond.of(inputs.driveVelocity.in(RadiansPerSecond) * constants.WheelRadius);
  }

  public LinearAcceleration getDriveAcceleration() {
    return MetersPerSecondPerSecond.of(
        inputs.driveAcceleration.in(RadiansPerSecondPerSecond) * constants.WheelRadius);
  }

  /** Returns the module position (turn angle and drive position). */
  public SwerveModulePosition getModulePosition() {
    return new SwerveModulePosition(getDrivePosition(), getAngle());
  }

  /** Returns the module velocity (turn angle and drive velocity). */
  public SwerveModuleVelocity getModuleVelocity() {
    return new SwerveModuleVelocity(getDriveVelocity(), getAngle());
  }

  public SwerveModuleAcceleration getModuleAcceleration() {
    return new SwerveModuleAcceleration(getDriveAcceleration(), getAngle());
  }

  /** Returns the module positions received this cycle. */
  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  /** Returns the timestamps of the samples received this cycle. */
  public double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }

  /** Returns the module position in radians. */
  public double getWheelRadiusCharacterizationPosition() {
    return inputs.drivePosition.in(Radians);
  }

  /** Returns the module velocity in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    return inputs.driveVelocity.in(RotationsPerSecond);
  }
}
