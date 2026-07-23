package frc.robot.autonomous;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import java.util.List;
import java.util.Optional;

/** Configures PathPlanner and exposes every deployed PathPlanner auto to the dashboard chooser. */
public final class PathPlannerAutos {
  private static final String STATUS_KEY = "Auto/PathPlannerStatus";
  private static final String SPIN_ACTIVE_KEY = "Auto/SpinActive";
  private static final String SPIN_PERCENT_KEY = "Auto/SpinPercent";
  private static final String SPIN_RATE_KEY = "Auto/SpinRateDegPerSec";
  private static final String SPIN_DIRECTION_KEY = "Auto/SpinDirection";
  private static final String START_CLOCKWISE_SPIN_COMMAND = "Start Clockwise Auto Spin";
  private static final String START_COUNTERCLOCKWISE_SPIN_COMMAND =
      "Start Counterclockwise Auto Spin";
  private static final String LEFT_START_AUTO_NAME = "LeftGo";
  private static final String RIGHT_START_AUTO_NAME = "RightGo";
  private static final int SHUTTLE_WAYPOINT_INDEX = 7;
  private static final double AUTO_SPIN_PERCENT = 0.60;
  private static final double AUTO_SPIN_RATE_RADIANS_PER_SECOND =
      TunerConstants.kMaxAngularRateRadiansPerSecond * AUTO_SPIN_PERCENT;
  private static final PIDConstants TRANSLATION_PID = new PIDConstants(5.0, 0.0, 0.0);
  private static final PIDConstants ROTATION_PID = new PIDConstants(5.0, 0.0, 0.0);
  private static boolean autoSpinActive;
  private static double signedAutoSpinRateRadiansPerSecond;

  public record AutoSelection(
      String name, Command command, Optional<Pose2d> blueStartingPose) {}

  private PathPlannerAutos() {}

  public static void configureAndAddAutos(
      SendableChooser<AutoSelection> chooser, CommandSwerveDrivetrain drivetrain) {
    try {
      registerNamedCommands();
      RobotConfig robotConfig = RobotConfig.fromGUISettings();
      DriveFeedforwards zeroSpinFeedforwards = DriveFeedforwards.zeros(robotConfig.numModules);
      AutoBuilder.configure(
          drivetrain::getPose,
          drivetrain::resetPose,
          drivetrain::getRobotSpeeds,
          (speeds, feedforwards) ->
              drivetrain.driveRobotRelative(
                  speeds,
                  selectAutoFeedforwards(
                      autoSpinActive, feedforwards, zeroSpinFeedforwards)),
          new PPHolonomicDriveController(TRANSLATION_PID, ROTATION_PID),
          robotConfig,
          PathPlannerAutos::shouldFlipPath,
          drivetrain);

      var autoNames =
          AutoBuilder.getAllAutoNames().stream()
              .filter(PathPlannerAutos::isCompetitionAutoName)
              .sorted()
              .toList();
      for (String autoName : autoNames) {
        PathPlannerAuto pathPlannerAuto = new PathPlannerAuto(autoName);
        Command auto =
            buildAutoCommand(autoName, pathPlannerAuto)
                .beforeStarting(PathPlannerAutos::stopAutoSpin)
                .finallyDo(
                    interrupted -> {
                      stopAutoSpin();
                      drivetrain.setIdleControl();
                    });
        AutoSelection selection =
            new AutoSelection(
                autoName, auto, Optional.ofNullable(pathPlannerAuto.getStartingPose()));
        chooser.addOption(autoDisplayName(autoName), selection);
      }
      SmartDashboard.putString(
          STATUS_KEY, "Ready (" + autoNames.size() + " PathPlanner auto(s))");
    } catch (Exception exception) {
      String message = "PathPlanner Auto loading failed: " + exception.getMessage();
      SmartDashboard.putString(STATUS_KEY, message);
      DriverStation.reportError(message, exception.getStackTrace());
    }
  }

  public static AutoSelection doNothingSelection() {
    return new AutoSelection("Do Nothing", Commands.none(), Optional.empty());
  }

  static String autoDisplayName(String autoName) {
    return switch (autoName) {
      case LEFT_START_AUTO_NAME -> "Left Go";
      case RIGHT_START_AUTO_NAME -> "Right Go";
      default -> autoName;
    };
  }

  static boolean isCompetitionAutoName(String autoName) {
    return LEFT_START_AUTO_NAME.equals(autoName) || RIGHT_START_AUTO_NAME.equals(autoName);
  }

  private static void registerNamedCommands() {
    NamedCommands.registerCommand(
        START_CLOCKWISE_SPIN_COMMAND,
        Commands.runOnce(() -> startAutoSpin(-1.0))
            .withName(START_CLOCKWISE_SPIN_COMMAND));
    NamedCommands.registerCommand(
        START_COUNTERCLOCKWISE_SPIN_COMMAND,
        Commands.runOnce(() -> startAutoSpin(1.0))
            .withName(START_COUNTERCLOCKWISE_SPIN_COMMAND));
    stopAutoSpin();
  }

  private static void startAutoSpin(double direction) {
    signedAutoSpinRateRadiansPerSecond =
        Math.copySign(AUTO_SPIN_RATE_RADIANS_PER_SECOND, direction);
    autoSpinActive = true;
    PPHolonomicDriveController.overrideRotationFeedback(
        () -> signedAutoSpinRateRadiansPerSecond);
    SmartDashboard.putBoolean(SPIN_ACTIVE_KEY, true);
    SmartDashboard.putNumber(SPIN_PERCENT_KEY, AUTO_SPIN_PERCENT);
    SmartDashboard.putNumber(SPIN_RATE_KEY, Math.toDegrees(signedAutoSpinRateRadiansPerSecond));
    SmartDashboard.putString(
        SPIN_DIRECTION_KEY, direction < 0.0 ? "CLOCKWISE" : "COUNTERCLOCKWISE");
  }

  private static void stopAutoSpin() {
    PPHolonomicDriveController.clearRotationFeedbackOverride();
    autoSpinActive = false;
    signedAutoSpinRateRadiansPerSecond = 0.0;
    SmartDashboard.putBoolean(SPIN_ACTIVE_KEY, false);
    SmartDashboard.putString(SPIN_DIRECTION_KEY, "STOPPED");
  }

  private static Command buildAutoCommand(String autoName, PathPlannerAuto pathPlannerAuto)
      throws Exception {
    if (!LEFT_START_AUTO_NAME.equals(autoName) && !RIGHT_START_AUTO_NAME.equals(autoName)) {
      return pathPlannerAuto;
    }

    List<PathPlannerPath> shuttlePaths = createShuttlePaths(PathPlannerPath.fromPathFile(autoName));
    return Commands.sequence(
            pathPlannerAuto,
            Commands.repeatingSequence(
                AutoBuilder.followPath(shuttlePaths.get(0)),
                AutoBuilder.followPath(shuttlePaths.get(1))))
        .withName(autoDisplayName(autoName) + " with waypoint 7 shuttle");
  }

  /** Builds endpoint-to-waypoint-7 and waypoint-7-to-endpoint legs for the left auto. */
  static List<PathPlannerPath> createShuttlePaths(PathPlannerPath sourcePath) {
    List<Waypoint> sourceWaypoints = sourcePath.getWaypoints();
    if (sourceWaypoints.size() <= SHUTTLE_WAYPOINT_INDEX + 1) {
      throw new IllegalArgumentException(
          "Shuttle auto requires waypoint 7 followed by a distinct endpoint");
    }

    Translation2d waypoint7 = sourceWaypoints.get(SHUTTLE_WAYPOINT_INDEX).anchor();
    Translation2d endpoint = sourceWaypoints.get(sourceWaypoints.size() - 1).anchor();
    Rotation2d robotRotation = sourcePath.getGoalEndState().rotation();

    PathPlannerPath endpointToWaypoint7 =
        createStraightShuttleLeg(
            "Left shuttle endpoint to waypoint 7",
            endpoint,
            waypoint7,
            robotRotation,
            sourcePath);
    PathPlannerPath waypoint7ToEndpoint =
        createStraightShuttleLeg(
            "Left shuttle waypoint 7 to endpoint",
            waypoint7,
            endpoint,
            robotRotation,
            sourcePath);
    return List.of(endpointToWaypoint7, waypoint7ToEndpoint);
  }

  private static PathPlannerPath createStraightShuttleLeg(
      String name,
      Translation2d start,
      Translation2d end,
      Rotation2d robotRotation,
      PathPlannerPath sourcePath) {
    Rotation2d travelHeading = end.minus(start).getAngle();
    PathPlannerPath path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(
                new Pose2d(start, travelHeading), new Pose2d(end, travelHeading)),
            sourcePath.getGlobalConstraints(),
            new IdealStartingState(0.0, robotRotation),
            new GoalEndState(0.0, robotRotation));
    path.name = name;
    return path;
  }

  static double autoSpinRateRadiansPerSecond() {
    return AUTO_SPIN_RATE_RADIANS_PER_SECOND;
  }

  /**
   * Drops PathPlanner's wheel-force feedforward once the robot deliberately leaves the planned
   * heading. Chassis-speed feedback remains active and is transformed using the measured heading.
   */
  static DriveFeedforwards selectAutoFeedforwards(
      boolean spinActive,
      DriveFeedforwards plannedFeedforwards,
      DriveFeedforwards zeroSpinFeedforwards) {
    return spinActive ? zeroSpinFeedforwards : plannedFeedforwards;
  }

  static boolean shouldFlipPath() {
    return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
        == DriverStation.Alliance.Red;
  }
}
