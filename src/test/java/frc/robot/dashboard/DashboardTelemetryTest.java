package frc.robot.dashboard;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.networktables.ConnectionInfo;
import frc.robot.subsystems.vision.VisionConstants;
import org.junit.jupiter.api.Test;

class DashboardTelemetryTest {
  @Test
  void coprocessorNtConnectionMatchesStaticIp() {
    ConnectionInfo[] connections = {
      new ConnectionInfo("Elastic", "10.99.99.5", 5810, 0, 4),
      new ConnectionInfo("PhotonVision", "10.99.99.102", 5810, 0, 4)
    };

    var match =
        DashboardTelemetry.findCoprocessorConnection(
            VisionConstants.COPROCESSOR_CONFIGS[1], connections);

    assertTrue(match.isPresent());
    assertEquals("10.99.99.102", match.get().remote_ip);
  }

  @Test
  void coprocessorNtConnectionMatchesHostnameInRemoteId() {
    ConnectionInfo[] connections = {
      new ConnectionInfo("PhotonVision@LunarExploration-CV2", "10.99.99.45", 5810, 0, 4)
    };

    var match =
        DashboardTelemetry.findCoprocessorConnection(
            VisionConstants.COPROCESSOR_CONFIGS[1], connections);

    assertTrue(match.isPresent());
    assertEquals("PhotonVision@LunarExploration-CV2", match.get().remote_id);
  }

  @Test
  void coprocessorNtConnectionRejectsWrongDevice() {
    ConnectionInfo[] connections = {
      new ConnectionInfo("PhotonVision@OtherDevice", "10.99.99.150", 5810, 0, 4)
    };

    var match =
        DashboardTelemetry.findCoprocessorConnection(
            VisionConstants.COPROCESSOR_CONFIGS[1], connections);

    assertFalse(match.isPresent());
  }
}
