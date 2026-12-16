// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import frc.robot.generated.TunerConstants;
import java.util.Queue;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;

/** IO implementation for Pigeon 2. */
public class GyroIOPigeon2 implements GyroIO {
  private final Pigeon2 pigeon =
      new Pigeon2(TunerConstants.DrivetrainConstants.Pigeon2Id, TunerConstants.kCANBus);
  private final StatusSignal<Angle> yaw = pigeon.getYaw();
  private final Queue<Double> yawPositionQueue;
  private final Queue<Double> yawTimestampQueue;
  private final StatusSignal<AngularVelocity> yawVelocity = pigeon.getAngularVelocityZWorld();
  private final StatusSignal<LinearAcceleration> xAcceleration = pigeon.getAccelerationX();
  private final StatusSignal<LinearAcceleration> yAcceleration = pigeon.getAccelerationY();
  private final StatusSignal<LinearAcceleration> zAcceleration = pigeon.getAccelerationZ();
  private final StatusSignal<Double> xGravity = pigeon.getGravityVectorX();
  private final StatusSignal<Double> yGravity = pigeon.getGravityVectorY();
  private final StatusSignal<Double> zGravity = pigeon.getGravityVectorZ();

  public GyroIOPigeon2() {
    if (TunerConstants.DrivetrainConstants.Pigeon2Configs != null) {
      pigeon.getConfigurator().apply(TunerConstants.DrivetrainConstants.Pigeon2Configs);
    } else {
      pigeon
          .getConfigurator()
          .apply(new Pigeon2Configuration()); // This will overwrite the auto calibration I think
    }

    pigeon.getConfigurator().setYaw(0.0);
    yaw.setUpdateFrequency(Drive.ODOMETRY_FREQUENCY);
    yawVelocity.setUpdateFrequency(50.0);
    pigeon.optimizeBusUtilization();
    yawTimestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
    yawPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(yaw.clone());
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected =
        BaseStatusSignal.refreshAll(
                yaw,
                yawVelocity,
                xAcceleration,
                yAcceleration,
                zAcceleration,
                xGravity,
                yGravity,
                zGravity)
            .equals(StatusCode.OK);
    inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
    inputs.yawVelocity = yawVelocity.getValue();
    inputs.xAcceleration = xAcceleration.getValue().minus(Units.Gs.of(xGravity.getValueAsDouble()));
    inputs.yAcceleration = yAcceleration.getValue().minus(Units.Gs.of(yGravity.getValueAsDouble()));
    inputs.zAcceleration = zAcceleration.getValue().minus(Units.Gs.of(zGravity.getValueAsDouble()));

    inputs.odometryYawTimestamps =
        yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryYawPositions =
        yawPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromDegrees(value))
            .toArray(Rotation2d[]::new);
    yawTimestampQueue.clear();
    yawPositionQueue.clear();
  }
}
