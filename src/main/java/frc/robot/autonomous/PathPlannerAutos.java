package frc.robot.autonomous;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import java.util.Optional;

/** Configures PathPlanner and exposes every deployed PathPlanner auto to the dashboard chooser. */
public final class PathPlannerAutos {
  private static final String STATUS_KEY = "Auto/PathPlannerStatus";
  private static final String SPIN_ACTIVE_KEY = "Auto/ClockwiseSpinActive";
  private static final String START_CLOCKWISE_SPIN_COMMAND = "Start Clockwise Auto Spin";
  // At the 3.7 m/s blocking speed this leaves about 5% module-speed headroom.
  private static final double CLOCKWISE_SPIN_RATE_RADIANS_PER_SECOND = Math.toRadians(220.0);
  private static final double CLOCKWISE_SPIN_ACCEL_RADIANS_PER_SECOND_SQUARED =
      Math.toRadians(450.0);
  private static final PIDConstants TRANSLATION_PID = new PIDConstants(5.0, 0.0, 0.0);
  private static final PIDConstants ROTATION_PID = new PIDConstants(5.0, 0.0, 0.0);
  private static final SlewRateLimiter clockwiseSpinLimiter =
      new SlewRateLimiter(CLOCKWISE_SPIN_ACCEL_RADIANS_PER_SECOND_SQUARED);
  private static boolean clockwiseSpinActive;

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
                      clockwiseSpinActive, feedforwards, zeroSpinFeedforwards)),
          new PPHolonomicDriveController(TRANSLATION_PID, ROTATION_PID),
          robotConfig,
          PathPlannerAutos::shouldFlipPath,
          drivetrain);

      var autoNames = AutoBuilder.getAllAutoNames().stream().sorted().toList();
      for (String autoName : autoNames) {
        PathPlannerAuto pathPlannerAuto = new PathPlannerAuto(autoName);
        Command auto =
            pathPlannerAuto
                .beforeStarting(PathPlannerAutos::stopClockwiseSpin)
                .finallyDo(interrupted -> stopClockwiseSpin());
        chooser.addOption(
            autoName,
            new AutoSelection(
                autoName, auto, Optional.ofNullable(pathPlannerAuto.getStartingPose())));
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

  private static void registerNamedCommands() {
    NamedCommands.registerCommand(
        START_CLOCKWISE_SPIN_COMMAND,
        Commands.runOnce(PathPlannerAutos::startClockwiseSpin)
            .withName(START_CLOCKWISE_SPIN_COMMAND));
    stopClockwiseSpin();
  }

  private static void startClockwiseSpin() {
    clockwiseSpinLimiter.reset(0.0);
    clockwiseSpinActive = true;
    PPHolonomicDriveController.overrideRotationFeedback(
        () -> clockwiseSpinLimiter.calculate(-CLOCKWISE_SPIN_RATE_RADIANS_PER_SECOND));
    SmartDashboard.putBoolean(SPIN_ACTIVE_KEY, true);
  }

  private static void stopClockwiseSpin() {
    PPHolonomicDriveController.clearRotationFeedbackOverride();
    clockwiseSpinLimiter.reset(0.0);
    clockwiseSpinActive = false;
    SmartDashboard.putBoolean(SPIN_ACTIVE_KEY, false);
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
