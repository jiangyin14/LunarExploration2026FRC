package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.FaceTargetCommand;
import frc.robot.constants.FuelMechanismConstants;
import frc.robot.constants.OperatorConstants;
import frc.robot.dashboard.DashboardTelemetry;
import frc.robot.dashboard.DriverViewPublisher;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.subsystems.fuel.FuelIntakeSubsystem;
import frc.robot.subsystems.fuel.IntakeDeploySubsystem;
import frc.robot.subsystems.fuel.PwmShooterAngleIO;
import frc.robot.subsystems.fuel.ShooterAngleSubsystem;
import frc.robot.subsystems.fuel.ShooterFeedSubsystem;
import frc.robot.subsystems.fuel.TalonFxFeedIO;
import frc.robot.subsystems.fuel.TalonFxIntakeDeployIO;
import frc.robot.subsystems.fuel.TalonFxIntakeIO;
import frc.robot.subsystems.fuel.TalonFxShooterIO;
import frc.robot.subsystems.vision.FieldTargets;
import frc.robot.subsystems.vision.VisionMeasurement;
import frc.robot.subsystems.vision.VisionSubsystem;
import frc.robot.tuning.SwervePidTuningService;
import java.util.Comparator;

public class RobotContainer {
  private final CommandXboxController driverController =
      new CommandXboxController(OperatorConstants.DRIVER_CONTROLLER_PORT);
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  private final FuelIntakeSubsystem fuelIntake =
      new FuelIntakeSubsystem(new TalonFxIntakeIO(), this::isDriverSafetyTriggerHeld);
  private final IntakeDeploySubsystem intakeDeploy =
      new IntakeDeploySubsystem(new TalonFxIntakeDeployIO());
  private final ShooterFeedSubsystem shooterFeed =
      new ShooterFeedSubsystem(
          new TalonFxShooterIO(), new TalonFxFeedIO(), this::isDriverSafetyTriggerHeld);
  private final ShooterAngleSubsystem shooterAngle =
      new ShooterAngleSubsystem(new PwmShooterAngleIO());
  private final DashboardTelemetry dashboardTelemetry = new DashboardTelemetry();
  private final SwervePidTuningService pidTuningService =
      new SwervePidTuningService(
          TunerConstants.createInitialPidGains(), drivetrain::getPidTuningTelemetry);
  private final VisionSubsystem vision =
      OperatorConstants.USE_VISION_SUBSYSTEM
          ? new VisionSubsystem(drivetrain::getRobotSpeeds, drivetrain::getPose)
          : null;

  public RobotContainer() {
    DriverViewPublisher.initialize();
    pidTuningService.start();
    configureAutonomousChooser();
    configureDashboardCommands();
    configureDefaultCommands();
    configureBindings();
  }

  private void configureAutonomousChooser() {
    autoChooser.setDefaultOption("Do Nothing", Commands.none());
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  private void configureDashboardCommands() {
    SmartDashboard.putData(
        "Fuel/ShooterAngle/SetCurrentAsMinimum",
        Commands.runOnce(shooterAngle::captureCurrentPositionAsMinimum, shooterAngle)
            .ignoringDisable(true)
            .withName("Set Current As Shooter Angle Minimum"));
    SmartDashboard.putData(
        "Fuel/ShooterAngle/SetCurrentAsMaximum",
        Commands.runOnce(shooterAngle::captureCurrentPositionAsMaximum, shooterAngle)
            .ignoringDisable(true)
            .withName("Set Current As Shooter Angle Maximum (98 Percent)"));
  }

  private void configureDefaultCommands() {
    drivetrain.setDefaultCommand(
        drivetrain.safeStartupFieldCentricDriveCommand(
            () -> scaledAxis(-driverController.getLeftY(), TunerConstants.kMaxSpeedMetersPerSecond),
            () -> scaledAxis(-driverController.getLeftX(), TunerConstants.kMaxSpeedMetersPerSecond),
            () ->
                scaledAxis(
                    -driverController.getRightX(),
                    TunerConstants.kMaxAngularRateRadiansPerSecond),
            this::isDriverDriveEnabled));
  }

  private void configureBindings() {
    Trigger teleopEnabled = new Trigger(DriverStation::isTeleopEnabled);
    Trigger shooterSafetyEnabled = teleopEnabled.and(this::isDriverSafetyTriggerHeld);
    Trigger menuReleased = driverController.start().negate();
    Trigger fuelEjectButton = shooterSafetyEnabled.and(driverController.start());
    Trigger shootButton =
        shooterSafetyEnabled.and(menuReleased).and(driverController.y());
    Trigger manualFeedButton =
        shooterSafetyEnabled
            .and(menuReleased)
            .and(driverController.a())
            .and(driverController.y().negate());
    Trigger verticalFeedPulseButton =
        shooterSafetyEnabled
            .and(menuReleased)
            .and(driverController.leftBumper())
            .and(driverController.y().negate())
            .and(driverController.a().negate());
    Trigger horizontalJamClearButton =
        teleopEnabled
            .and(menuReleased)
            .and(this::isGyroPrecisionSpinEnabled)
            .and(driverController.y().negate())
            .and(driverController.a().negate())
            .and(driverController.leftBumper().negate());

    teleopEnabled.and(driverController.rightStick()).whileTrue(drivetrain.brakeCommand());
    teleopEnabled
        .and(this::isDriverDriveEnabled)
        .and(driverController.b())
        .whileTrue(
            drivetrain.safeStartupFieldHeadingHoldCommand(
                () ->
                    scaledAxis(
                        -driverController.getLeftY(), TunerConstants.kMaxSpeedMetersPerSecond),
                () ->
                    scaledAxis(
                        -driverController.getLeftX(), TunerConstants.kMaxSpeedMetersPerSecond),
                this::isDriverDriveEnabled));

    shooterSafetyEnabled
        .and(menuReleased)
        .and(driverController.x())
        .onTrue(Commands.runOnce(fuelIntake::toggleIntake, fuelIntake));

    fuelEjectButton.whileTrue(
        Commands.startEnd(
                () -> {
                  fuelIntake.beginEjecting();
                  shooterFeed.beginHorizontalEjecting();
                },
                () -> {
                  fuelIntake.endEjecting();
                  shooterFeed.endHorizontalEjecting();
                },
                fuelIntake,
                shooterFeed)
            .withName("Eject Fuel Through Intake"));

    shootButton.whileTrue(
        Commands.startEnd(shooterFeed::beginShooting, shooterFeed::endShooting, shooterFeed));
    manualFeedButton.whileTrue(
        Commands.startEnd(
            shooterFeed::beginManualFeed, shooterFeed::endManualFeed, shooterFeed));
    verticalFeedPulseButton.onTrue(
        Commands.startEnd(
                shooterFeed::beginVerticalFeedPulse,
                shooterFeed::endVerticalFeedPulse,
                shooterFeed)
            .withTimeout(FuelMechanismConstants.FEEDER_V_PULSE_SECONDS));
    horizontalJamClearButton.whileTrue(
        Commands.startEnd(
            shooterFeed::beginHorizontalJamClear,
            shooterFeed::endHorizontalJamClear,
            shooterFeed));

    teleopEnabled
        .and(driverController.povUp())
        .whileTrue(
            Commands.startEnd(
                shooterAngle::beginLoweringAngle, shooterAngle::stop, shooterAngle));
    teleopEnabled
        .and(driverController.povDown())
        .whileTrue(
            Commands.startEnd(
                shooterAngle::beginRaisingAngle, shooterAngle::stop, shooterAngle));
    teleopEnabled
        .and(driverController.povLeft())
        .whileTrue(
            Commands.startEnd(
                intakeDeploy::beginDeploying, intakeDeploy::stop, intakeDeploy));
    teleopEnabled
        .and(driverController.povRight())
        .whileTrue(
            Commands.startEnd(
                intakeDeploy::beginRetracting, intakeDeploy::stop, intakeDeploy));

    shooterSafetyEnabled.onFalse(
        Commands.runOnce(
            () -> {
              fuelIntake.stopAndReset();
              shooterFeed.emergencyStop();
            },
            fuelIntake,
            shooterFeed));

    if (OperatorConstants.USE_GYRO_ASSISTED_DRIVE) {
      teleopEnabled
          .and(driverController.rightBumper())
          .whileTrue(
              new FaceTargetCommand(
                  drivetrain,
                  FieldTargets.HUB,
                  () ->
                      scaledAxis(
                          -driverController.getLeftY(), TunerConstants.kMaxSpeedMetersPerSecond),
                  () ->
                      scaledAxis(
                          -driverController.getLeftX(), TunerConstants.kMaxSpeedMetersPerSecond)));

      teleopEnabled
          .and(driverController.leftStick())
          .whileTrue(
              new FaceTargetCommand(
                  drivetrain,
                  FieldTargets.TOWER,
                  () ->
                      scaledAxis(
                          -driverController.getLeftY(), TunerConstants.kMaxSpeedMetersPerSecond),
                  () ->
                      scaledAxis(
                          -driverController.getLeftX(), TunerConstants.kMaxSpeedMetersPerSecond)));
    }
  }

  public void updateVisionFusion() {
    if (vision == null) {
      return;
    }

    vision.getAcceptedMeasurements().stream()
        .filter(RobotContainer::shouldFuseVisionMeasurement)
        .sorted(Comparator.comparingDouble(VisionMeasurement::timestampSeconds))
        .forEach(
            measurement ->
                drivetrain.addVisionMeasurement(
                    measurement.pose(), measurement.timestampSeconds(), measurement.stdDevs()));
  }

  public void updatePidTuningServiceStatus() {
    pidTuningService.updateSafetySnapshot(isDriverDriveEnabled());
  }

  public void updateDashboardTelemetry() {
    dashboardTelemetry.update(drivetrain.getPose(), drivetrain.getRobotSpeeds(), isDriverDriveEnabled());
  }

  public Command getAutonomousCommand() {
    Command selected = autoChooser.getSelected();
    return selected != null ? selected : Commands.none();
  }

  public Command getTestModeCommand() {
    return drivetrain.pidTuningOrSingleMotorTestCommand(
        this::isDriverDriveEnabled,
        this::isGyroPrecisionSpinEnabled,
        this::driverControllerPov,
        pidTuningService);
  }

  public void stopFuelMechanisms() {
    fuelIntake.stopAndReset();
    shooterFeed.stopAndReset();
    shooterAngle.stop();
    intakeDeploy.stop();
  }

  private boolean isDriverDriveEnabled() {
    return !OperatorConstants.REQUIRE_DRIVER_ENABLE_TRIGGER_FOR_DRIVE
        || isDriverSafetyTriggerHeld();
  }

  private boolean isDriverSafetyTriggerHeld() {
    return driverController.getRightTriggerAxis()
        >= OperatorConstants.DRIVER_ENABLE_TRIGGER_THRESHOLD;
  }

  private boolean isGyroPrecisionSpinEnabled() {
    return driverController.getLeftTriggerAxis()
        >= OperatorConstants.DRIVER_ENABLE_TRIGGER_THRESHOLD;
  }

  private int driverControllerPov() {
    return driverController.getHID().getPOV();
  }

  private static double scaledAxis(double value, double scale) {
    double deadbanded = MathUtil.applyDeadband(value, OperatorConstants.JOYSTICK_DEADBAND);
    return deadbanded * deadbanded * Math.copySign(scale, deadbanded);
  }

  static boolean shouldFuseVisionMeasurement(VisionMeasurement measurement) {
    return OperatorConstants.USE_VISION_POSE_FUSION && measurement.fusionEnabled();
  }
}
