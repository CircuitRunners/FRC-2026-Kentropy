package frc.lib.util;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.system.Timer;
import org.wpilib.units.measure.Time;

public class Stopwatch {

  private double startTime = Double.POSITIVE_INFINITY;

  public void start() {
    startTime = Timer.getMonotonicTimestamp();
  }

  public void startIfNotRunning() {
    if (Double.isInfinite(startTime)) {
      start();
    }
  }

  public Time getTime() {
    if (Double.isInfinite(startTime)) {
      return Seconds.of(0.0);
    }
    return Seconds.of(Timer.getMonotonicTimestamp() - startTime);
  }

  public double getTimeAsDouble() {
    if (Double.isInfinite(startTime)) {
      return 0.0;
    }
    return Timer.getMonotonicTimestamp() - startTime;
  }

  public void reset() {
    startTime = Double.POSITIVE_INFINITY;
  }

  public void resetAndStart() {
    startTime = Double.POSITIVE_INFINITY;
    start();
  }
}
