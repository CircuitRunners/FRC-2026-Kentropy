package frc.robot.shooting;

public class HubRegression {
        public static double[][] kHoodManualAngle = {
                        // @x --> distance from target (in meters)
                        // @y --> hood angle (in degrees)
                        { 1.3, 9.0},
                        { 2.0, 9.0 },
                        { 3.0, 13.0},
                        { 3.5, 15.0},
                        { 4.0, 18.0 },
                        { 4.5, 20.0 },
                        { 4.9, 25.0 },
        };

        public static double[][] kFlywheelManualRPM = {
                        // @x --> distance from target (in meters)
                        // @y --> shooter velocity (in rpm)
                        { 1.7, 1425},
                        { 2.0, 1500},
                        { 3.0, 1700},
                        { 3.5, 1800},
                        { 4.0, 1875},
                        { 4.5, 1950},
                        { 4.9, 1975},
        };

        public static double[][] kTimeOfFlightMap = {
                        // @x --> distance from target (in meters)
                        // @y --> time of flight (in seconds)
                        { 1.61, 0.95 },
                        { 1.88, 1.14 },
                        { 3.15, 1.16 },
                        { 4.55, 1.17 },
                        { 5.68, 1.21 }
        };
}