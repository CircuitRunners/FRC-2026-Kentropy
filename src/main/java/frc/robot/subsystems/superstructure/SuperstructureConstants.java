package frc.robot.subsystems.superstructure;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.FovParamsConfigs;
import com.ctre.phoenix6.configs.ProximityParamsConfigs;
import com.ctre.phoenix6.configs.ToFParamsConfigs;
import com.ctre.phoenix6.signals.UpdateModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import frc.lib.io.trigger.CANRangeSensorIO;
import frc.lib.io.trigger.CANRangeSensorIO.CANRangeTriggerIOConfig;
import frc.lib.io.trigger.ReplayCANRangeSensorIO;
import frc.lib.io.trigger.SensorIO;
import frc.lib.io.trigger.SimulatedSensorIO;
import frc.robot.Ports;
import frc.robot.Robot;
import frc.robot.RobotConstants;

public class SuperstructureConstants {

	public static Distance getAutoAlignScoringDistanceEpsilon() {
		return Inches.of(0);
	}
	
	public static Angle getAutoAlignScoringAngleEpsilon() {
		return Degrees.of(0);
	}

	public static Time getAutoAlignScoringDelay() {
		return Seconds.of(0);
	}

    class CANRanges {
		private static final double MIN_SIGNAL_THRESHOLD = 2500;

		public static final CANrangeConfiguration createBaseConfig() {
			return new CANrangeConfiguration()
					.withProximityParams(new ProximityParamsConfigs()
							.withMinSignalStrengthForValidMeasurement(MIN_SIGNAL_THRESHOLD)
							.withProximityHysteresis(0.01)
							.withProximityThreshold(0.57))
					.withToFParams(new ToFParamsConfigs()
							.withUpdateFrequency(50)
							.withUpdateMode(UpdateModeValue.ShortRangeUserFreq));
		}

		class Hopper {
			private static final Distance MAX_DISTANCE = Meters.of(0.3);
			private static final Time DEBOUNCE_TIME = Seconds.of(0.75);

			private static CANrangeConfiguration getConfig() {
				return createBaseConfig()
						.withFovParams(new FovParamsConfigs()
								.withFOVCenterX(Degrees.of(0))
								.withFOVCenterY(Degrees.of(0))
								.withFOVRangeX(Degrees.of(27))
								.withFOVRangeY(Degrees.of(6.75)));
			}

			private static final CANRangeTriggerIOConfig CONFIG = new CANRangeSensorIO.CANRangeTriggerIOConfig(
					Ports.HOPPER_CANRANGE.id,
					Ports.HOPPER_CANRANGE.bus,
					5,
					getConfig(),
					MIN_SIGNAL_THRESHOLD,
					MAX_DISTANCE,
					"Hopper CAN");

			public static final SensorIO getCANRange() {
				if (RobotConstants.isReplay()) {
					return new ReplayCANRangeSensorIO(CONFIG, DEBOUNCE_TIME);
				}
				if (Robot.isReal()) {
					try {
						return new CANRangeSensorIO(CONFIG, DEBOUNCE_TIME);
					} catch (Exception e) {
						return new SimulatedSensorIO(() -> false, DEBOUNCE_TIME);
					}
				} else {
					return new SimulatedSensorIO(() -> false, DEBOUNCE_TIME);
				}
			}

			public static final SensorIO CAN = getCANRange();
		}

		class BallTunnel {
			private static final double MIN_SIGNAL_THRESHOLD = 2500;
			private static final Distance MAX_DISTANCE = Meters.of(0.6);
			private static final Time DEBOUNCE_TIME = Seconds.of(0.06);

			private static CANrangeConfiguration getConfig() {
				return createBaseConfig()
						.withFovParams(new FovParamsConfigs()
								.withFOVCenterX(Degrees.of(0))
								.withFOVCenterY(Degrees.of(0))
								.withFOVRangeX(Degrees.of(10.0))
								.withFOVRangeY(Degrees.of(6.75)));
			}

			private static final CANRangeTriggerIOConfig CONFIG = new CANRangeSensorIO.CANRangeTriggerIOConfig(
					Ports.TUNNEL_CANRANGE.id,
					Ports.TUNNEL_CANRANGE.bus,
					5,
					getConfig(),
					MIN_SIGNAL_THRESHOLD,
					MAX_DISTANCE,
					"Ball Tunnel CAN");

			public static final SensorIO getCANRange() {
				if (RobotConstants.isReplay()) {
					return new ReplayCANRangeSensorIO(CONFIG, DEBOUNCE_TIME);
				}
				if (Robot.isReal()) {
					try {
						return new CANRangeSensorIO(CONFIG, DEBOUNCE_TIME);
					} catch (Exception e) {
						return new SimulatedSensorIO(() -> false, DEBOUNCE_TIME);
					}
				} else {
					return new SimulatedSensorIO(() -> false, DEBOUNCE_TIME);
				}
			}

			public static final SensorIO CAN = getCANRange();
		}

		public static void update() {
			SuperstructureConstants.CANRanges.Hopper.CAN.update();
			SuperstructureConstants.CANRanges.BallTunnel.CAN.update();
		}
	}
}
