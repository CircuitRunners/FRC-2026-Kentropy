package frc.lib.io.lights;

import frc.lib.util.lights.LEDClosedInterval;
import frc.lib.util.lights.RGBColor;

/** Output-only abstraction for an LED controller. LEDs have no inputs to replay or process. */
public interface LightsIO {
  /** Returns the LED range owned by this controller. */
  LEDClosedInterval getSegment();

  /** Applies a color to an LED range. */
  default void setLED(RGBColor color, LEDClosedInterval interval) {}
}
