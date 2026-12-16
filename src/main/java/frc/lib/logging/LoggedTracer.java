// Copyright (c) 2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.lib.logging;

import static org.wpilib.units.Units.*;

import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

/** Utility class for logging code execution times. */
public class LoggedTracer {
  private LoggedTracer() {}

  private static double startTime = -1.0;

  /** Reset the clock. */
  public static void reset() {
    startTime = Timer.getMonotonicTimestamp();
  }

  /** Save the time elapsed since the last reset or record. */
  public static void record(String epochName) {
    double now = Timer.getMonotonicTimestamp();
    // Logger.recordOutput("LoggedTracer/" + epochName + "MS", (now - startTime) * 1000.0);
    Telemetry.log(
        "Logged Tracer/" + epochName + " Milliseconds",
        Seconds.of(now - startTime).in(Milliseconds));
    startTime = now;
  }
}
