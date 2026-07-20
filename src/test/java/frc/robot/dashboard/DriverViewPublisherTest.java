package frc.robot.dashboard;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class DriverViewPublisherTest {
  @Test
  void rioUsbDriverViewUsesFixedRioStreamPort() {
    assertEquals(1189, DriverViewPublisher.RIO_USB_STREAM_PORT);
    assertEquals(320, DriverViewPublisher.RIO_USB_WIDTH);
    assertEquals(240, DriverViewPublisher.RIO_USB_HEIGHT);
    assertEquals("http://10.99.99.2:1189/stream.mjpg", DriverViewPublisher.RIO_USB_STREAM_URL);
    assertEquals("/CameraPublisher/RioUSB-DriverView-Elastic", DriverViewPublisher.RIO_USB_ELASTIC_TOPIC);
  }

  @Test
  void cv1DriverViewPublishesPhotonVisionMjpegStream() {
    assertEquals("http://10.99.99.101:1182/stream.mjpg", DriverViewPublisher.CV1_STREAM_URL);
    assertEquals(
        "/CameraPublisher/PhotonVision-CV1-DriverView-Elastic",
        DriverViewPublisher.CV1_ELASTIC_TOPIC);
  }
}
