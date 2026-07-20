package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public final class VisionConstants {
  public static final FieldLayoutKind DEFAULT_FIELD_LAYOUT = FieldLayoutKind.REBUILT_ANDYMARK;

  public static final String CV1_LABEL = "CV1";
  public static final String CV2_LABEL = "CV2";
  public static final String CV1_HOSTNAME = "LunarExploration-CV1";
  public static final String CV2_HOSTNAME = "LunarExploration-CV2";
  public static final String CV1_IP_ADDRESS = "10.99.99.101";
  public static final String CV2_IP_ADDRESS = "10.99.99.102";
  public static final String CV1_FRONT_NAME = "cv1-front";
  public static final String CV1_REAR_NAME = "cv1-rear";
  public static final String CV2_FRONT_DOWN_NAME = "cv2-front-down";
  public static final String CV2_REAR_DOWN_NAME = "cv2-rear-down";
  public static final String CV1_WEB_URL = photonVisionUrl(CV1_IP_ADDRESS);
  public static final String CV2_WEB_URL = photonVisionUrl(CV2_IP_ADDRESS);
  public static final String CV1_FRONT_STREAM_URL = processedStreamUrl(CV1_IP_ADDRESS, 1182);
  public static final String CV1_REAR_STREAM_URL = processedStreamUrl(CV1_IP_ADDRESS, 1184);
  public static final String CV2_FRONT_DOWN_STREAM_URL = processedStreamUrl(CV2_IP_ADDRESS, 1182);
  public static final String CV2_REAR_DOWN_STREAM_URL = processedStreamUrl(CV2_IP_ADDRESS, 1184);

  public static final VisionCoprocessorConfig[] COPROCESSOR_CONFIGS = {
    new VisionCoprocessorConfig(CV1_LABEL, CV1_HOSTNAME, CV1_IP_ADDRESS, CV1_WEB_URL),
    new VisionCoprocessorConfig(CV2_LABEL, CV2_HOSTNAME, CV2_IP_ADDRESS, CV2_WEB_URL)
  };

  public static final double STALE_RESULT_SECONDS = 0.250;
  public static final double FIELD_MARGIN_METERS = 0.25;
  public static final double MAX_ABS_ROBOT_Z_METERS = 0.25;
  public static final double MAX_SINGLE_TAG_AMBIGUITY = 0.25;
  public static final double MAX_SINGLE_TAG_DISTANCE_METERS = 4.0;
  public static final double MAX_MULTI_TAG_DISTANCE_METERS = 6.0;
  public static final double MIN_SEED_TAGS = 2;
  public static final double MAX_SEED_AGE_SECONDS = 0.300;
  public static final double SEED_HISTORY_SECONDS = 0.750;
  public static final int MIN_SEED_SAMPLES = 5;
  public static final double MAX_SEED_TRANSLATION_SPREAD_METERS = 0.20;
  public static final double MAX_SEED_HEADING_SPREAD_DEGREES = 8.0;

  public static final double MIN_XY_STD_DEV = 0.03;
  public static final double MAX_XY_STD_DEV = 1.50;
  public static final double MIN_THETA_STD_DEV = 0.05;
  public static final double MAX_THETA_STD_DEV = 2.00;
  public static final double SINGLE_TAG_THETA_STD_DEV = 999_999.0;

  private static final double CAMERA_X_METERS = Units.inchesToMeters(15.0);
  private static final double CAMERA_Z_METERS = Units.inchesToMeters(24.0);
  private static final double DEFAULT_STD_DEV_SCALE = 1.0;

  public static final CameraConfig[] CAMERA_CONFIGS = {
    new CameraConfig(
        CV1_FRONT_NAME,
        VisionCameraRole.CV1_FRONT,
        robotToCamera(+CAMERA_X_METERS, 0.0, CAMERA_Z_METERS, -45.0, 0.0),
        CV1_FRONT_STREAM_URL,
        true,
        false,
        DEFAULT_STD_DEV_SCALE),
    new CameraConfig(
        CV1_REAR_NAME,
        VisionCameraRole.CV1_REAR,
        robotToCamera(-CAMERA_X_METERS, 0.0, CAMERA_Z_METERS, -45.0, 180.0),
        CV1_REAR_STREAM_URL,
        false,
        false,
        DEFAULT_STD_DEV_SCALE),
    new CameraConfig(
        CV2_FRONT_DOWN_NAME,
        VisionCameraRole.CV2_FRONT_DOWN,
        robotToCamera(+CAMERA_X_METERS, 0.0, CAMERA_Z_METERS, +30.0, 0.0),
        CV2_FRONT_DOWN_STREAM_URL,
        false,
        false,
        DEFAULT_STD_DEV_SCALE),
    new CameraConfig(
        CV2_REAR_DOWN_NAME,
        VisionCameraRole.CV2_REAR_DOWN,
        robotToCamera(-CAMERA_X_METERS, 0.0, CAMERA_Z_METERS, +30.0, 180.0),
        CV2_REAR_DOWN_STREAM_URL,
        false,
        false,
        DEFAULT_STD_DEV_SCALE)
  };

  private VisionConstants() {}

  public static AprilTagFieldLayout loadDefaultFieldLayout() {
    return DEFAULT_FIELD_LAYOUT.loadFieldLayout();
  }

  private static Transform3d robotToCamera(
      double xMeters, double yMeters, double zMeters, double pitchDegrees, double yawDegrees) {
    return new Transform3d(
        new Translation3d(xMeters, yMeters, zMeters),
        new Rotation3d(
            0.0, Units.degreesToRadians(pitchDegrees), Units.degreesToRadians(yawDegrees)));
  }

  private static String processedStreamUrl(String ipAddress, int outputPort) {
    return "http://" + ipAddress + ":" + outputPort + "/stream.mjpg";
  }

  private static String photonVisionUrl(String ipAddress) {
    return "http://" + ipAddress + ":5800/";
  }
}
