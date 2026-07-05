package frc.robot.dashboard;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.robot.subsystems.vision.VisionConstants;
import org.junit.jupiter.api.Test;

class DriverViewPublisherTest {
  @Test
  void cv1DriverViewUsesVisionConstantsStreamUrl() {
    assertEquals(VisionConstants.CV1_FRONT_STREAM_URL, DriverViewPublisher.CV1_STREAM_URL);
  }
}
