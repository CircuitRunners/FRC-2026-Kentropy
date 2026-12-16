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
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;

public interface GyroIO {
  @AutoLog
  public static class GyroIOInputs {
    public boolean connected = false;
    public Rotation2d yawPosition = Rotation2d.ZERO;
    public AngularVelocity yawVelocity = BaseUnits.AngleUnit.of(0.0).per(BaseUnits.TimeUnit);
    public double[] odometryYawTimestamps = new double[] {};
    public Rotation2d[] odometryYawPositions = new Rotation2d[] {};
    public LinearAcceleration xAcceleration =
        BaseUnits.DistanceUnit.of(0.0).per(BaseUnits.TimeUnit).per(BaseUnits.TimeUnit);
    public LinearAcceleration yAcceleration =
        BaseUnits.DistanceUnit.of(0.0).per(BaseUnits.TimeUnit).per(BaseUnits.TimeUnit);
    public LinearAcceleration zAcceleration =
        BaseUnits.DistanceUnit.of(0.0).per(BaseUnits.TimeUnit).per(BaseUnits.TimeUnit);
  }

  public default void updateInputs(GyroIOInputs inputs) {}
}
