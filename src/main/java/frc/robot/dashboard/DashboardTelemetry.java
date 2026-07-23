package frc.robot.dashboard;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.ConnectionInfo;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.constants.OperatorConstants;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionCoprocessorConfig;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Optional;

public final class DashboardTelemetry {
  private static final String PID_TUNER_URL = "http://10.99.99.2:5800/";
  private static final int TEAM_NUMBER = 9999;
  private static final String ELASTIC_VISION_PREFIX = "Elastic/Vision/";

  private final Field2d field = new Field2d();

  public DashboardTelemetry() {
    SmartDashboard.putData("Elastic/Field", field);
    SmartDashboard.putNumber("Elastic/Robot/Team", TEAM_NUMBER);
    SmartDashboard.putString("Elastic/Links/PidTuner", PID_TUNER_URL);
    SmartDashboard.putString(
        "Elastic/Links/RioUsbDriverView", DriverViewPublisher.RIO_USB_STREAM_DISCOVERY);
    SmartDashboard.putString("Elastic/Links/CV1DriverView", DriverViewPublisher.CV1_STREAM_URL);
    SmartDashboard.putString("Elastic/Links/CV1PhotonVision", VisionConstants.CV1_WEB_URL);
    SmartDashboard.putString("Elastic/Links/CV2PhotonVision", VisionConstants.CV2_WEB_URL);
    SmartDashboard.putBoolean("Elastic/Vision/RioUsbDriverViewReady", false);
    SmartDashboard.putBoolean("Elastic/Robot/RobotCode", true);
    SmartDashboard.putString(
        "Elastic/USB/DriverPort", "USB " + OperatorConstants.DRIVER_CONTROLLER_PORT);
    SmartDashboard.putString(
        "Elastic/USB/OperatorPort", "USB " + OperatorConstants.OPERATOR_CONTROLLER_PORT);
    publishVisionCoprocessorStaticMetadata();
  }

  public void update(
      Pose2d pose,
      ChassisSpeeds speeds,
      boolean globalEnabled,
      boolean operatorAimActive,
      boolean operatorShootRequested,
      String driveControlOwner) {
    field.setRobotPose(pose);

    boolean dsAttached = DriverStation.isDSAttached();
    boolean driverControllerReady =
        DriverStation.isJoystickConnected(OperatorConstants.DRIVER_CONTROLLER_PORT);
    boolean operatorControllerReady =
        DriverStation.isJoystickConnected(OperatorConstants.OPERATOR_CONTROLLER_PORT);
    boolean joysticksReady = driverControllerReady && operatorControllerReady;
    double batteryVoltage = RobotController.getBatteryVoltage();
    double displayedBatteryVoltage = Math.round(batteryVoltage * 100.0) / 100.0;

    SmartDashboard.putString("Elastic/Robot/Mode", driverStationMode());
    SmartDashboard.putBoolean("Elastic/Robot/Enabled", DriverStation.isEnabled());
    SmartDashboard.putBoolean("Elastic/Robot/Communications", dsAttached);
    SmartDashboard.putBoolean("Elastic/Robot/DSAttached", dsAttached);
    SmartDashboard.putBoolean("Elastic/Robot/FMSAttached", DriverStation.isFMSAttached());
    SmartDashboard.putBoolean("Elastic/Robot/RobotCode", true);
    SmartDashboard.putBoolean("Elastic/Robot/Joysticks", joysticksReady);
    SmartDashboard.putString(
        "Elastic/Robot/Alliance",
        DriverStation.getAlliance().map(Enum::name).orElse("Unknown"));
    SmartDashboard.putNumber("Elastic/Robot/MatchTime", DriverStation.getMatchTime());
    SmartDashboard.putNumber("Elastic/Robot/BatteryVolts", displayedBatteryVoltage);
    SmartDashboard.putString(
        "Elastic/Robot/BatteryVoltsText",
        String.format(Locale.US, "%.2f", displayedBatteryVoltage));

    SmartDashboard.putBoolean("Elastic/Drive/RightTriggerEnable", globalEnabled);
    SmartDashboard.putBoolean("Elastic/Drive/GlobalEnable", globalEnabled);
    SmartDashboard.putBoolean("Elastic/Drive/OperatorAimActive", operatorAimActive);
    SmartDashboard.putBoolean("Elastic/Fuel/OperatorShootRequested", operatorShootRequested);
    SmartDashboard.putString("Elastic/Drive/ControlOwner", driveControlOwner);
    SmartDashboard.putNumber(
        "Elastic/Drive/SpeedMps",
        Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond));
    SmartDashboard.putNumber("Elastic/Drive/OmegaRadPerSec", speeds.omegaRadiansPerSecond);
    SmartDashboard.putNumber("Elastic/Pose/XMeters", pose.getX());
    SmartDashboard.putNumber("Elastic/Pose/YMeters", pose.getY());
    SmartDashboard.putNumber("Elastic/Pose/HeadingDeg", pose.getRotation().getDegrees());

    publishJoystickSummary(driverControllerReady, operatorControllerReady);
    DriverViewPublisher.updateDashboard();
    publishVisionCoprocessorNtStatus(NetworkTableInstance.getDefault().getConnections());
    publishAlerts(
        dsAttached,
        driverControllerReady,
        operatorControllerReady,
        globalEnabled,
        batteryVoltage);
  }

  private static String driverStationMode() {
    if (DriverStation.isDisabled()) {
      return "Disabled";
    }
    if (DriverStation.isAutonomous()) {
      return "Auto";
    }
    if (DriverStation.isTeleop()) {
      return "Teleop";
    }
    if (DriverStation.isTest()) {
      return "Test";
    }
    return "Unknown";
  }

  private static void publishJoystickSummary(
      boolean driverControllerReady, boolean operatorControllerReady) {
    int highestControllerPort =
        Math.max(
            OperatorConstants.DRIVER_CONTROLLER_PORT,
            OperatorConstants.OPERATOR_CONTROLLER_PORT);
    for (int port = 0; port <= highestControllerPort; port++) {
      SmartDashboard.putString("Elastic/USB/" + port, usbSummary(port));
    }
    SmartDashboard.putString(
        "Elastic/USB/DriverController", usbSummary(OperatorConstants.DRIVER_CONTROLLER_PORT));
    SmartDashboard.putBoolean("Elastic/USB/DriverControllerReady", driverControllerReady);
    SmartDashboard.putString(
        "Elastic/USB/OperatorController", usbSummary(OperatorConstants.OPERATOR_CONTROLLER_PORT));
    SmartDashboard.putBoolean("Elastic/USB/OperatorControllerReady", operatorControllerReady);
  }

  private static String usbSummary(int port) {
    if (!DriverStation.isJoystickConnected(port)) {
      return port + ": --";
    }
    String name = DriverStation.getJoystickName(port);
    if (name == null || name.isBlank()) {
      name = "Controller";
    }
    return port + ": " + name;
  }

  private static void publishVisionCoprocessorStaticMetadata() {
    for (VisionCoprocessorConfig config : VisionConstants.COPROCESSOR_CONFIGS) {
      String prefix = coprocessorDashboardPrefix(config);
      SmartDashboard.putString(prefix + "/Hostname", config.hostname());
      SmartDashboard.putString(prefix + "/IpAddress", config.ipAddress());
      SmartDashboard.putString(prefix + "/WebUrl", config.webUrl());
      SmartDashboard.putBoolean(prefix + "/NT4Connected", false);
      SmartDashboard.putString(prefix + "/NT4RemoteId", "");
      SmartDashboard.putString(prefix + "/NT4RemoteIp", "");
      SmartDashboard.putNumber(prefix + "/NT4RemotePort", -1);
      SmartDashboard.putString(prefix + "/NT4Protocol", "");
    }
    SmartDashboard.putBoolean(ELASTIC_VISION_PREFIX + "AllCoprocessorsNT4Connected", false);
  }

  private static void publishVisionCoprocessorNtStatus(ConnectionInfo[] connections) {
    boolean allConnected = true;

    for (VisionCoprocessorConfig config : VisionConstants.COPROCESSOR_CONFIGS) {
      Optional<ConnectionInfo> connection = findCoprocessorConnection(config, connections);
      boolean connected = connection.isPresent();
      allConnected &= connected;

      String prefix = coprocessorDashboardPrefix(config);
      SmartDashboard.putBoolean(prefix + "/NT4Connected", connected);
      SmartDashboard.putString(prefix + "/NT4RemoteId", connection.map(info -> info.remote_id).orElse(""));
      SmartDashboard.putString(prefix + "/NT4RemoteIp", connection.map(info -> info.remote_ip).orElse(""));
      SmartDashboard.putNumber(
          prefix + "/NT4RemotePort", connection.map(info -> info.remote_port).orElse(-1));
      SmartDashboard.putString(
          prefix + "/NT4Protocol",
          connection.map(info -> Integer.toString(info.protocol_version)).orElse(""));
    }

    SmartDashboard.putBoolean(ELASTIC_VISION_PREFIX + "AllCoprocessorsNT4Connected", allConnected);
  }

  static Optional<ConnectionInfo> findCoprocessorConnection(
      VisionCoprocessorConfig config, ConnectionInfo[] connections) {
    for (ConnectionInfo connection : connections) {
      if (isCoprocessorConnection(config, connection)) {
        return Optional.of(connection);
      }
    }
    return Optional.empty();
  }

  static boolean isCoprocessorConnection(
      VisionCoprocessorConfig config, ConnectionInfo connection) {
    String remoteIp = normalize(connection.remote_ip);
    String remoteId = normalize(connection.remote_id).toLowerCase(Locale.US);
    String hostname = config.hostname().toLowerCase(Locale.US);

    return remoteIp.equals(config.ipAddress())
        || remoteIp.endsWith(":" + config.ipAddress())
        || remoteId.contains(hostname);
  }

  private static String coprocessorDashboardPrefix(VisionCoprocessorConfig config) {
    return ELASTIC_VISION_PREFIX + config.label();
  }

  private static String normalize(String value) {
    return value == null ? "" : value.trim();
  }

  private static void publishAlerts(
      boolean dsAttached,
      boolean driverControllerReady,
      boolean operatorControllerReady,
      boolean globalEnabled,
      double batteryVoltage) {
    List<String> errors = new ArrayList<>();
    List<String> warnings = new ArrayList<>();
    List<String> infos = new ArrayList<>();

    if (!dsAttached) {
      errors.add("Driver Station is not attached");
    }
    if (!driverControllerReady) {
      errors.add(
          "Driver controller missing on USB order "
              + OperatorConstants.DRIVER_CONTROLLER_PORT);
    }
    if (!operatorControllerReady) {
      errors.add(
          "Operator controller missing on USB order "
              + OperatorConstants.OPERATOR_CONTROLLER_PORT);
    }
    if (batteryVoltage > 0.1 && batteryVoltage < 10.5) {
      warnings.add("Battery voltage is below 10.5V");
    }
    if (!globalEnabled && DriverStation.isTeleopEnabled()) {
      warnings.add("Global enable is not held: driver right trigger below threshold");
    }
    if (!DriverStation.isFMSAttached()) {
      infos.add("FMS not attached");
    }
    if (!DriverViewPublisher.isRioUsbDriverViewReady()) {
      warnings.add("roboRIO USB driver view is not connected");
    }
    infos.add("roboRIO USB Driver View: " + DriverViewPublisher.RIO_USB_STREAM_DISCOVERY);
    infos.add("CV1 PhotonVision: " + VisionConstants.CV1_WEB_URL);
    infos.add("CV2 PhotonVision: " + VisionConstants.CV2_WEB_URL);
    infos.add("PID tuner: " + PID_TUNER_URL);

    SmartDashboard.putStringArray("Elastic/Alerts/errors", errors.toArray(String[]::new));
    SmartDashboard.putStringArray("Elastic/Alerts/warnings", warnings.toArray(String[]::new));
    SmartDashboard.putStringArray("Elastic/Alerts/infos", infos.toArray(String[]::new));
  }
}
