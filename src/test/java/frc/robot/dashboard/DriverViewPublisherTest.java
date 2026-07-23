package frc.robot.dashboard;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.junit.jupiter.api.Test;

class DriverViewPublisherTest {
  @Test
  void rioUsbDriverViewUsesDriverStationNetworkDiscovery() {
    assertEquals(1189, DriverViewPublisher.RIO_USB_STREAM_PORT);
    assertEquals(320, DriverViewPublisher.RIO_USB_WIDTH);
    assertEquals(240, DriverViewPublisher.RIO_USB_HEIGHT);
    assertEquals(
        "/CameraPublisher/roboRIO USB Driver View",
        DriverViewPublisher.RIO_USB_ELASTIC_TOPIC);
    assertEquals(
        "Driver Station auto-discovery: /CameraPublisher/roboRIO USB Driver View",
        DriverViewPublisher.RIO_USB_STREAM_DISCOVERY);
    assertFalse(DriverViewPublisher.RIO_USB_STREAM_DISCOVERY.contains("10.99.99"));
  }

  @Test
  void cv1DriverViewPublishesPhotonVisionMjpegStream() {
    assertEquals("http://10.99.99.101:1182/stream.mjpg", DriverViewPublisher.CV1_STREAM_URL);
    assertEquals(
        "/CameraPublisher/PhotonVision-CV1-DriverView-Elastic",
        DriverViewPublisher.CV1_ELASTIC_TOPIC);
  }
}
