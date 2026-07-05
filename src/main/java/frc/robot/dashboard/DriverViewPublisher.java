package frc.robot.dashboard;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.HttpCamera;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringArrayPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.vision.VisionConstants;

public final class DriverViewPublisher {
  public static final String CV1_NAME = "PhotonVision-CV1 Driver View";
  public static final String CV1_ELASTIC_NAME = "PhotonVision-CV1-Elastic";
  public static final String CV1_ELASTIC_TOPIC = "/CameraPublisher/" + CV1_ELASTIC_NAME;
  public static final String CV1_STREAM_URL = VisionConstants.CV1_FRONT_STREAM_URL;
  private static StringArrayPublisher cv1DriverViewStreams;
  private static StringArrayPublisher cv1ElasticStreams;
  private static boolean initialized;

  private DriverViewPublisher() {}

  public static void initialize() {
    if (initialized) {
      return;
    }

    HttpCamera cv1DriverView = new HttpCamera(CV1_NAME, CV1_STREAM_URL);
    CameraServer.addCamera(cv1DriverView);
    cv1DriverViewStreams = publishMjpegStream(CV1_NAME);
    cv1ElasticStreams = publishMjpegStream(CV1_ELASTIC_NAME);
    SmartDashboard.putString("DriverView/CV1/Name", CV1_NAME);
    SmartDashboard.putString("DriverView/CV1/StreamUrl", CV1_STREAM_URL);
    SmartDashboard.putString("DriverView/CV1/ElasticTopic", CV1_ELASTIC_TOPIC);
    initialized = true;
  }

  private static StringArrayPublisher publishMjpegStream(String cameraPublisherName) {
    StringArrayPublisher publisher =
        NetworkTableInstance.getDefault()
            .getTable("CameraPublisher")
            .getSubTable(cameraPublisherName)
            .getStringArrayTopic("streams")
            .publish();
    publisher.set(new String[] {"mjpg:" + CV1_STREAM_URL});
    return publisher;
  }
}
