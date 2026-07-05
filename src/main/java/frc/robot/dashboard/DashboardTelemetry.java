package frc.robot.dashboard;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public final class DashboardTelemetry {
  private static final String PID_TUNER_URL = "http://10.99.99.2:5800/";
  private static final int TEAM_NUMBER = 9999;
  private static final int DRIVER_CONTROLLER_PORT = 2;

  private final Field2d field = new Field2d();

  public DashboardTelemetry() {
    SmartDashboard.putData("Elastic/Field", field);
    SmartDashboard.putNumber("Elastic/Robot/Team", TEAM_NUMBER);
    SmartDashboard.putString("Elastic/Links/PidTuner", PID_TUNER_URL);
    SmartDashboard.putString("Elastic/Links/CV1DriverView", DriverViewPublisher.CV1_STREAM_URL);
    SmartDashboard.putBoolean("Elastic/Vision/CV1DriverViewReady", true);
    SmartDashboard.putBoolean("Elastic/Robot/RobotCode", true);
    SmartDashboard.putString("Elastic/USB/DriverPort", "USB 2");
  }

  public void update(Pose2d pose, ChassisSpeeds speeds, boolean rightTriggerEnabled) {
    field.setRobotPose(pose);

    boolean dsAttached = DriverStation.isDSAttached();
    boolean joystickReady = DriverStation.isJoystickConnected(DRIVER_CONTROLLER_PORT);
    double batteryVoltage = RobotController.getBatteryVoltage();
    double displayedBatteryVoltage = Math.round(batteryVoltage * 100.0) / 100.0;

    SmartDashboard.putString("Elastic/Robot/Mode", driverStationMode());
    SmartDashboard.putBoolean("Elastic/Robot/Enabled", DriverStation.isEnabled());
    SmartDashboard.putBoolean("Elastic/Robot/Communications", dsAttached);
    SmartDashboard.putBoolean("Elastic/Robot/DSAttached", dsAttached);
    SmartDashboard.putBoolean("Elastic/Robot/FMSAttached", DriverStation.isFMSAttached());
    SmartDashboard.putBoolean("Elastic/Robot/RobotCode", true);
    SmartDashboard.putBoolean("Elastic/Robot/Joysticks", joystickReady);
    SmartDashboard.putString(
        "Elastic/Robot/Alliance",
        DriverStation.getAlliance().map(Enum::name).orElse("Unknown"));
    SmartDashboard.putNumber("Elastic/Robot/MatchTime", DriverStation.getMatchTime());
    SmartDashboard.putNumber("Elastic/Robot/BatteryVolts", displayedBatteryVoltage);
    SmartDashboard.putString(
        "Elastic/Robot/BatteryVoltsText",
        String.format(Locale.US, "%.2f", displayedBatteryVoltage));

    SmartDashboard.putBoolean("Elastic/Drive/RightTriggerEnable", rightTriggerEnabled);
    SmartDashboard.putNumber(
        "Elastic/Drive/SpeedMps",
        Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond));
    SmartDashboard.putNumber("Elastic/Drive/OmegaRadPerSec", speeds.omegaRadiansPerSecond);
    SmartDashboard.putNumber("Elastic/Pose/XMeters", pose.getX());
    SmartDashboard.putNumber("Elastic/Pose/YMeters", pose.getY());
    SmartDashboard.putNumber("Elastic/Pose/HeadingDeg", pose.getRotation().getDegrees());

    publishJoystickSummary(joystickReady);
    publishAlerts(dsAttached, joystickReady, rightTriggerEnabled, batteryVoltage);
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

  private static void publishJoystickSummary(boolean driverJoystickReady) {
    for (int port = 0; port <= DRIVER_CONTROLLER_PORT; port++) {
      SmartDashboard.putString("Elastic/USB/" + port, usbSummary(port));
    }
    SmartDashboard.putString("Elastic/USB/DriverController", usbSummary(DRIVER_CONTROLLER_PORT));
    SmartDashboard.putBoolean("Elastic/USB/DriverControllerReady", driverJoystickReady);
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

  private static void publishAlerts(
      boolean dsAttached, boolean joystickReady, boolean rightTriggerEnabled, double batteryVoltage) {
    List<String> errors = new ArrayList<>();
    List<String> warnings = new ArrayList<>();
    List<String> infos = new ArrayList<>();

    if (!dsAttached) {
      errors.add("Driver Station is not attached");
    }
    if (!joystickReady) {
      errors.add("Driver controller missing on USB order 2");
    }
    if (batteryVoltage > 0.1 && batteryVoltage < 10.5) {
      warnings.add("Battery voltage is below 10.5V");
    }
    if (!rightTriggerEnabled && DriverStation.isTeleopEnabled()) {
      warnings.add("Drive deadman is not held: right trigger below threshold");
    }
    if (!DriverStation.isFMSAttached()) {
      infos.add("FMS not attached");
    }
    infos.add("CV1 Driver View: " + DriverViewPublisher.CV1_STREAM_URL);
    infos.add("PID tuner: " + PID_TUNER_URL);

    SmartDashboard.putStringArray("Elastic/Alerts/errors", errors.toArray(String[]::new));
    SmartDashboard.putStringArray("Elastic/Alerts/warnings", warnings.toArray(String[]::new));
    SmartDashboard.putStringArray("Elastic/Alerts/infos", infos.toArray(String[]::new));
  }
}
