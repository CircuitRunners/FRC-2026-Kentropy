package frc.robot.shooting;

public class HubRegression {
        public static double[][] kHoodManualAngle = {
                        // @x --> distance from target (in meters)
                        // @y --> hood angle (in degrees)
                        { 1.3, 9.0}, // hub
                        { 2.0, 9.0 }, // corner hub
                        { 3.0, 17.0},
                        { 4.0, 23.0 },
                        { 5.0, 28.0 }, // tower
        };

        public static double[][] kFlywheelManualRPM = {
                        // @x --> distance from target (in meters)
                        // @y --> shooter velocity (in rpm)
                        { 1.3, 2100},
                        { 2.0, 2250},
                        { 3.0, 2400},
                        { 4.0, 2600},
                        { 5.0, 2900},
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