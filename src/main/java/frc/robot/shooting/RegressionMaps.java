package frc.robot.shooting;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

public class RegressionMaps {
  public static InterpolatingDoubleTreeMap kHoodAutoAimMap = new InterpolatingDoubleTreeMap();

  static {
    for (double[] pair : HubRegression.kHoodManualAngle) {
      kHoodAutoAimMap.put(pair[0], pair[1]);
    }
  }

  public static InterpolatingDoubleTreeMap kFlywheelAutoAimMap = new InterpolatingDoubleTreeMap();

  static {
    for (double[] pair : HubRegression.kFlywheelManualRPM) {
      kFlywheelAutoAimMap.put(pair[0], pair[1]);
    }
  }

  public static InterpolatingDoubleTreeMap kTimeOfFlightMap = new InterpolatingDoubleTreeMap();

  static {
    for (double[] pair : HubRegression.kTimeOfFlightMap) {
      kTimeOfFlightMap.put(pair[0], pair[1]);
    }
  }

  public static InterpolatingDoubleTreeMap kPassingHoodAutoAimMap =
      new InterpolatingDoubleTreeMap();

  static {
    for (double[] pair : PassingRegression.kPassingHoodManualAngle) {
      kPassingHoodAutoAimMap.put(pair[0], pair[1]);
    }
  }

  public static InterpolatingDoubleTreeMap kPassingFlywheelAutoAimMap =
      new InterpolatingDoubleTreeMap();

  static {
    for (double[] pair : PassingRegression.kPassingFlywheelManualRPM) {
      kPassingFlywheelAutoAimMap.put(pair[0], pair[1]);
    }
  }

  public static InterpolatingDoubleTreeMap kPassingTimeOfFlightMap =
      new InterpolatingDoubleTreeMap();

  static {
    for (double[] pair : PassingRegression.kPassingTimeOfFlightMap) {
      kPassingTimeOfFlightMap.put(pair[0], pair[1]);
    }
  }
}
