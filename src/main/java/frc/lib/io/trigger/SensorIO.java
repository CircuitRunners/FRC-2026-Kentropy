package frc.lib.io.trigger;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.BaseUnits;
import org.wpilib.units.measure.Distance;

public interface SensorIO {
  @AutoLog
  public static class SensorIOInputs {
    public boolean connected = false;
    public boolean triggered = false;
    public Distance distance = BaseUnits.DistanceUnit.of(0.0);
    public double signalStrength = 0.0;
  }

  public default void updateInputs(SensorIOInputs inputs) {}
}
