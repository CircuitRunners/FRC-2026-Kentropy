// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import frc.lib.util.FieldLayout;

import java.util.ArrayList;
import java.util.List;

public class VisionConstants {

  public static AprilTagFieldLayout aprilTagLayout =
      FieldLayout.kAprilTagMap;

  public static String leftCameraName = "Left_Thrifty";
  public static String rightCameraName = "Right_Thrifty";

  public static Transform3d robotToRight = 
      new Transform3d(
          Units.inchesToMeters(13.320), 
          Units.inchesToMeters(-9.538), 
          Units.inchesToMeters(15.163),
          new Rotation3d(0, Math.toRadians(-27.0), Math.toRadians(0)));
          
  public static Transform3d robotToLeft = 
      new Transform3d(
          Units.inchesToMeters(13.320), 
          Units.inchesToMeters(9.538), 
          Units.inchesToMeters(15.163),
          new Rotation3d(0, Math.toRadians(-27.0), Math.toRadians(0)));



  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.75;
  public static double maxSingleTagDistanceMeters = 3.8;

  public static double linearStdDevBaseline = 0.02;
  public static double angularStdDevBaseline = 0.06;

  public static boolean useVisionRotation = true;
  public static boolean useVisionRotationSingleTag = false;

  public static double[] cameraStdDevFactors =
      new double[] {
        1.0,
        1.0
      };

  public static final List<Integer> singleTagIdsToReject =
      new ArrayList<>() {
        {
          // add(1);
        }
      };
}