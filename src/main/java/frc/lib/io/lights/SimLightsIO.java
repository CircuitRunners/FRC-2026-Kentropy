package frc.lib.io.lights;

import frc.lib.util.lights.LEDClosedInterval;
import frc.lib.util.lights.RGBColor;

public class SimLightsIO implements LightsIO {
  private final LEDClosedInterval segment;

  public SimLightsIO(LEDClosedInterval segment) {
    this.segment = segment;
  }

  @Override
  public void setLED(RGBColor color, LEDClosedInterval interval) {}

  @Override
  public LEDClosedInterval getSegment() {
    return segment;
  }
}
