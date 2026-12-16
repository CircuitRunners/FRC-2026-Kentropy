package frc.robot;

import com.ctre.phoenix6.CANBus;

/**
 * Holds ports IDs and canbuses for superstructure (subsystems that are not drivetrain) dont use
 * ports 0-7, those are for drivebase motors
 */
public enum Ports {
  INTAKE_DEPLOY(8, RobotConstants.superstructureBus),
  INTAKE_ROLLERS_1(9, RobotConstants.superstructureBus),
  INTAKE_ROLLERS_2(10, RobotConstants.superstructureBus),
  FEEDER_1(11, RobotConstants.superstructureBus),
  FEEDER_2(12, RobotConstants.superstructureBus),
  FEEDER_3(13, RobotConstants.superstructureBus),
  FEEDER_4(14, RobotConstants.superstructureBus),
  SHOOTER_1(15, RobotConstants.superstructureBus),
  SHOOTER_2(16, RobotConstants.superstructureBus),
  SHOOTER_3(17, RobotConstants.superstructureBus),
  SHOOTER_4(18, RobotConstants.superstructureBus),
  HOOD(19, RobotConstants.superstructureBus),

  HOPPER_CANRANGE(0, RobotConstants.superstructureBus),
  TUNNEL_CANRANGE(1, RobotConstants.superstructureBus),

  CANDLE(0, RobotConstants.superstructureBus);

  public final int id;
  public final CANBus bus;

  private Ports(int id, CANBus bus) {
    this.id = id;
    this.bus = bus;
  }
}
