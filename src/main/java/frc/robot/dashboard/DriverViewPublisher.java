package frc.robot.dashboard;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.MjpegServer;
import edu.wpi.first.cscore.UsbCamera;
import edu.wpi.first.cscore.UsbCameraInfo;
import edu.wpi.first.cscore.VideoSource.ConnectionStrategy;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringArrayPublisher;
import edu.wpi.first.util.PixelFormat;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.vision.VisionConstants;

public final class DriverViewPublisher {
  public static final String RIO_USB_NAME = "roboRIO USB Driver View";
  public static final String RIO_USB_ELASTIC_NAME = "RioUSB-DriverView-Elastic";
  public static final String RIO_USB_ELASTIC_TOPIC = "/CameraPublisher/" + RIO_USB_ELASTIC_NAME;
  public static final String CV1_ELASTIC_NAME = "PhotonVision-CV1-DriverView-Elastic";
  public static final String CV1_ELASTIC_TOPIC = "/CameraPublisher/" + CV1_ELASTIC_NAME;
  public static final String CV1_STREAM_URL = VisionConstants.CV1_FRONT_STREAM_URL;
  public static final int RIO_USB_DEVICE = 0;
  public static final int RIO_USB_STREAM_PORT = 1189;
  public static final int RIO_USB_WIDTH = 320;
  public static final int RIO_USB_HEIGHT = 240;
  public static final int RIO_USB_FPS = 30;
  public static final String RIO_USB_STREAM_URL =
      "http://10.99.99.2:" + RIO_USB_STREAM_PORT + "/stream.mjpg";

  private static UsbCamera rioUsbCamera;
  private static MjpegServer rioUsbServer;
  private static StringArrayPublisher rioUsbElasticStreams;
  private static StringArrayPublisher cv1ElasticStreams;
  private static boolean initialized;
  private static boolean startupOk;
  private static String startupStatus = "Not initialized";

  private DriverViewPublisher() {}

  public static void initialize() {
    if (initialized) {
      return;
    }

    publishStaticDashboardValues();
    publishUsbCameraInventory();
    rioUsbElasticStreams = publishMjpegStream(RIO_USB_ELASTIC_NAME, RIO_USB_STREAM_URL);
    cv1ElasticStreams = publishMjpegStream(CV1_ELASTIC_NAME, CV1_STREAM_URL);

    try {
      rioUsbCamera = new UsbCamera(RIO_USB_NAME, RIO_USB_DEVICE);
      rioUsbCamera.setConnectionStrategy(ConnectionStrategy.kKeepOpen);
      boolean modeAccepted =
          rioUsbCamera.setVideoMode(PixelFormat.kMJPEG, RIO_USB_WIDTH, RIO_USB_HEIGHT, RIO_USB_FPS);
      if (!modeAccepted) {
        rioUsbCamera.setResolution(RIO_USB_WIDTH, RIO_USB_HEIGHT);
        rioUsbCamera.setFPS(RIO_USB_FPS);
      }

      CameraServer.addCamera(rioUsbCamera);
      rioUsbServer = CameraServer.addServer(RIO_USB_ELASTIC_NAME, RIO_USB_STREAM_PORT);
      rioUsbServer.setSource(rioUsbCamera);
      rioUsbServer.setFPS(RIO_USB_FPS);
      rioUsbServer.setResolution(RIO_USB_WIDTH, RIO_USB_HEIGHT);
      rioUsbServer.setCompression(-1);
      rioUsbServer.setDefaultCompression(60);

      SmartDashboard.putBoolean("DriverView/RioUsb/MjpegModeAccepted", modeAccepted);
      startupOk = true;
      startupStatus = "Streaming " + RIO_USB_WIDTH + "x" + RIO_USB_HEIGHT + "@" + RIO_USB_FPS;
    } catch (RuntimeException ex) {
      startupOk = false;
      startupStatus = "Failed to start USB camera: " + ex.getMessage();
    }

    updateDashboard();
    initialized = true;
  }

  public static void updateDashboard() {
    boolean connected = startupOk && rioUsbCamera != null && rioUsbCamera.isConnected();
    SmartDashboard.putBoolean("DriverView/RioUsb/Started", startupOk);
    SmartDashboard.putBoolean("DriverView/RioUsb/Connected", connected);
    SmartDashboard.putString("DriverView/RioUsb/Status", startupStatus);
    SmartDashboard.putBoolean("Elastic/Vision/RioUsbDriverViewReady", connected);
  }

  public static boolean isRioUsbDriverViewReady() {
    return startupOk && rioUsbCamera != null && rioUsbCamera.isConnected();
  }

  private static void publishStaticDashboardValues() {
    SmartDashboard.putString("DriverView/RioUsb/Name", RIO_USB_NAME);
    SmartDashboard.putString("DriverView/RioUsb/StreamUrl", RIO_USB_STREAM_URL);
    SmartDashboard.putString("DriverView/RioUsb/ElasticTopic", RIO_USB_ELASTIC_TOPIC);
    SmartDashboard.putString("DriverView/CV1/StreamUrl", CV1_STREAM_URL);
    SmartDashboard.putString("DriverView/CV1/ElasticTopic", CV1_ELASTIC_TOPIC);
    SmartDashboard.putNumber("DriverView/RioUsb/Device", RIO_USB_DEVICE);
    SmartDashboard.putNumber("DriverView/RioUsb/Port", RIO_USB_STREAM_PORT);
    SmartDashboard.putString(
        "DriverView/RioUsb/RequestedMode",
        RIO_USB_WIDTH + "x" + RIO_USB_HEIGHT + "@" + RIO_USB_FPS + " MJPEG");
  }

  private static void publishUsbCameraInventory() {
    try {
      UsbCameraInfo[] cameras = UsbCamera.enumerateUsbCameras();
      SmartDashboard.putNumber("DriverView/RioUsb/EnumeratedCameraCount", cameras.length);
      SmartDashboard.putString("DriverView/RioUsb/InventoryStatus", "OK");
      for (int i = 0; i < cameras.length; i++) {
        UsbCameraInfo camera = cameras[i];
        SmartDashboard.putString(
            "DriverView/RioUsb/Camera" + i,
            "dev="
                + camera.dev
                + " path="
                + camera.path
                + " name="
                + camera.name
                + " vid="
                + camera.vendorId
                + " pid="
                + camera.productId);
      }
    } catch (RuntimeException ex) {
      SmartDashboard.putNumber("DriverView/RioUsb/EnumeratedCameraCount", -1);
      SmartDashboard.putString("DriverView/RioUsb/InventoryStatus", ex.getMessage());
    }
  }

  private static StringArrayPublisher publishMjpegStream(
      String cameraPublisherName, String streamUrl) {
    StringArrayPublisher publisher =
        NetworkTableInstance.getDefault()
            .getTable("CameraPublisher")
            .getSubTable(cameraPublisherName)
            .getStringArrayTopic("streams")
            .publish();
    publisher.set(new String[] {"mjpg:" + streamUrl});
    return publisher;
  }
}
