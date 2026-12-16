// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.BaseUnits;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public interface ModuleIO {
  @AutoLog
  public static class ModuleIOInputs {
    public boolean driveConnected = false;
    public Angle drivePosition = BaseUnits.AngleUnit.of(0.0);
    public AngularVelocity driveVelocity = BaseUnits.AngleUnit.of(0.0).per(BaseUnits.TimeUnit);
    public AngularAcceleration driveAcceleration =
        BaseUnits.AngleUnit.of(0.0).per(BaseUnits.TimeUnit).per(BaseUnits.TimeUnit);
    public Voltage driveAppliedVolts = BaseUnits.VoltageUnit.of(0.0);
    public Current driveCurrent = BaseUnits.CurrentUnit.of(0.0);

    public boolean turnConnected = false;
    public boolean turnEncoderConnected = false;
    public Rotation2d turnAbsolutePosition = Rotation2d.ZERO;
    public Rotation2d turnPosition = Rotation2d.ZERO;
    public AngularVelocity turnVelocity = BaseUnits.AngleUnit.of(0.0).per(BaseUnits.TimeUnit);
    public Voltage turnAppliedVolts = BaseUnits.VoltageUnit.of(0.0);
    public Current turnCurrent = BaseUnits.CurrentUnit.of(0.0);

    public double[] odometryTimestamps = new double[] {};
    public Angle[] odometryDrivePositions = new Angle[] {};
    public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(ModuleIOInputs inputs) {}

  /** Run the drive motor at the specified open loop value. */
  public default void setDriveOpenLoop(double output) {}

  /** Run the turn motor at the specified open loop value. */
  public default void setTurnOpenLoop(double output) {}

  /** Run the drive motor at the specified velocity. */
  public default void setDriveVelocity(double velocityRadPerSec) {}

  /** Run the turn motor to the specified rotation. */
  public default void setTurnPosition(Rotation2d rotation) {}
}
