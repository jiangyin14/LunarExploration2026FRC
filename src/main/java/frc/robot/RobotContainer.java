package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.autonomous.PathPlannerAutos;
import frc.robot.constants.FuelMechanismConstants;
import frc.robot.constants.OperatorConstants;
import frc.robot.dashboard.DashboardTelemetry;
import frc.robot.dashboard.DriverViewPublisher;
import frc.robot.generated.TunerConstants;
import frc.robot.localization.StartPoseCalibration;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.subsystems.fuel.FuelIntakeSubsystem;
import frc.robot.subsystems.fuel.IntakeIO;
import frc.robot.subsystems.fuel.IntakeDeploySubsystem;
import frc.robot.subsystems.fuel.PwmShooterAngleIO;
import frc.robot.subsystems.fuel.ShooterAngleSubsystem;
import frc.robot.subsystems.fuel.ShooterFeedSubsystem;
import frc.robot.subsystems.fuel.TalonFxFeedIO;
import frc.robot.subsystems.fuel.TalonFxIntakeDeployIO;
import frc.robot.subsystems.fuel.TalonFxIntakeIO;
import frc.robot.subsystems.fuel.TalonFxShooterIO;
import frc.robot.subsystems.vision.VisionMeasurement;
import frc.robot.subsystems.vision.VisionSeedEstimate;
import frc.robot.subsystems.vision.VisionSubsystem;
import frc.robot.tuning.SwervePidTuningService;
import java.util.Comparator;
import java.util.Optional;

public class RobotContainer {
  enum DriveControlMode {
    DISABLED,
    BRAKE,
    OPERATOR_AIM,
    DRIVER_HEADING_HOLD,
    DRIVER
  }

  private final CommandXboxController driverController =
      new CommandXboxController(OperatorConstants.DRIVER_CONTROLLER_PORT);
  private final CommandXboxController operatorController =
      new CommandXboxController(OperatorConstants.OPERATOR_CONTROLLER_PORT);
  private final SendableChooser<PathPlannerAutos.AutoSelection> autoChooser =
      new SendableChooser<>();

  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  private final FuelIntakeSubsystem fuelIntake =
      new FuelIntakeSubsystem(createIntakeRollerIO(), this::isDriverGlobalEnableHeld);
  private final IntakeDeploySubsystem intakeDeploy =
      new IntakeDeploySubsystem(new TalonFxIntakeDeployIO(), this::isDriverGlobalEnableHeld);
  private final ShooterFeedSubsystem shooterFeed =
      new ShooterFeedSubsystem(
          new TalonFxShooterIO(), new TalonFxFeedIO(), this::isDriverGlobalEnableHeld);
  private final ShooterAngleSubsystem shooterAngle =
      new ShooterAngleSubsystem(new PwmShooterAngleIO(), this::isDriverGlobalEnableHeld);
  private final DashboardTelemetry dashboardTelemetry = new DashboardTelemetry();
  private final SwervePidTuningService pidTuningService =
      new SwervePidTuningService(
          TunerConstants.createInitialPidGains(), drivetrain::getPidTuningTelemetry);
  private final VisionSubsystem vision =
      OperatorConstants.USE_VISION_SUBSYSTEM
          ? new VisionSubsystem(drivetrain::getRobotSpeeds, drivetrain::getPose)
          : null;
  private final StartPoseCalibration startPoseCalibration =
      new StartPoseCalibration(
          drivetrain::getPose,
          drivetrain::getRobotSpeeds,
          pose -> {
            drivetrain.setIdleControl();
            drivetrain.resetPose(pose);
          },
          this::getVisionSeedEstimate,
          this::getSelectedAutoStartPose,
          this::getSelectedAutoName);

  public RobotContainer() {
    DriverViewPublisher.initialize();
    pidTuningService.start();
    configureAutonomousChooser();
    configureDashboardCommands();
    configureDefaultCommands();
    configureBindings();
  }

  private void configureAutonomousChooser() {
    autoChooser.setDefaultOption("Do Nothing", PathPlannerAutos.doNothingSelection());
    PathPlannerAutos.configureAndAddAutos(autoChooser, drivetrain);
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  private void configureDashboardCommands() {
    SmartDashboard.putData(
        "Elastic/StartPose/ApplyBest",
        Commands.runOnce(startPoseCalibration::applyBestFromDashboard, drivetrain)
            .ignoringDisable(true)
            .withName("Apply Best Start Pose"));
    SmartDashboard.putData(
        "Elastic/StartPose/ApplyVision",
        Commands.runOnce(startPoseCalibration::applyVisionFromDashboard, drivetrain)
            .ignoringDisable(true)
            .withName("Apply Vision Start Pose"));
    SmartDashboard.putData(
        "Elastic/StartPose/ApplyAutoFms",
        Commands.runOnce(startPoseCalibration::applyAutoFmsFromDashboard, drivetrain)
            .ignoringDisable(true)
            .withName("Apply Auto FMS Start Pose"));
    SmartDashboard.putData(
        "Elastic/StartPose/Clear",
        Commands.runOnce(startPoseCalibration::clearFromDashboard)
            .ignoringDisable(true)
            .withName("Clear Start Pose Calibration"));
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
            () -> scaleAxis(-driverController.getLeftY(), TunerConstants.kMaxSpeedMetersPerSecond),
            () -> scaleAxis(-driverController.getLeftX(), TunerConstants.kMaxSpeedMetersPerSecond),
            () ->
                scaleAxis(
                    -driverController.getRightX(),
                    TunerConstants.kMaxAngularRateRadiansPerSecond),
            this::isDriverDriveEnabled));
  }

  private void configureBindings() {
    Trigger teleopEnabled = new Trigger(DriverStation::isTeleopEnabled);
    Trigger globalEnabled = teleopEnabled.and(this::isDriverGlobalEnableHeld);
    Trigger brakeMode =
        new Trigger(() -> currentDriveControlMode() == DriveControlMode.BRAKE);
    Trigger operatorAimMode =
        new Trigger(() -> currentDriveControlMode() == DriveControlMode.OPERATOR_AIM);
    Trigger driverHeadingHoldMode =
        new Trigger(() -> currentDriveControlMode() == DriveControlMode.DRIVER_HEADING_HOLD);
    Trigger fuelEjectButton = globalEnabled.and(driverController.start());
    Trigger shootButton =
        new Trigger(
            () ->
                DriverStation.isTeleopEnabled()
                    && shouldRunShooter(
                        isDriverGlobalEnableHeld(),
                        driverController.getHID().getStartButton(),
                        isOperatorShootRequested()));

    brakeMode.whileTrue(drivetrain.brakeCommand());
    operatorAimMode.whileTrue(
        drivetrain.safeStartupFieldCentricDriveCommand(
            () -> scaleAxis(-driverController.getLeftY(), TunerConstants.kMaxSpeedMetersPerSecond),
            () -> scaleAxis(-driverController.getLeftX(), TunerConstants.kMaxSpeedMetersPerSecond),
            () ->
                scaleAxis(
                    -operatorController.getRightX(),
                    OperatorConstants.OPERATOR_AIM_MAX_ANGULAR_RATE_RADIANS_PER_SECOND),
            this::isDriverDriveEnabled));
    driverHeadingHoldMode
        .whileTrue(
            drivetrain.safeStartupFieldHeadingHoldCommand(
                () ->
                    scaleAxis(
                        -driverController.getLeftY(), TunerConstants.kMaxSpeedMetersPerSecond),
                () ->
                    scaleAxis(
                        -driverController.getLeftX(), TunerConstants.kMaxSpeedMetersPerSecond),
                this::isDriverDriveEnabled));

    globalEnabled
        .and(fuelEjectButton.negate())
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

    globalEnabled
        .and(operatorController.povUp())
        .whileTrue(
            Commands.startEnd(
                shooterAngle::beginLoweringAngle, shooterAngle::stop, shooterAngle));
    globalEnabled
        .and(operatorController.povDown())
        .whileTrue(
            Commands.startEnd(
                shooterAngle::beginRaisingAngle, shooterAngle::stop, shooterAngle));
    globalEnabled
        .and(driverController.povLeft())
        .whileTrue(
            Commands.startEnd(
                intakeDeploy::beginDeploying, intakeDeploy::stop, intakeDeploy));
    globalEnabled
        .and(driverController.povRight())
        .whileTrue(
            Commands.startEnd(
                intakeDeploy::beginRetracting, intakeDeploy::stop, intakeDeploy));

    globalEnabled.onFalse(
        Commands.runOnce(
            this::stopTeleopOutputs,
            drivetrain,
            fuelIntake,
            shooterFeed,
            shooterAngle,
            intakeDeploy));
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

  public void updateStartPoseCalibration() {
    startPoseCalibration.update();
  }

  public void updateDashboardTelemetry() {
    DriveControlMode driveControlMode = currentDriveControlMode();
    dashboardTelemetry.update(
        drivetrain.getPose(),
        drivetrain.getRobotSpeeds(),
        isDriverGlobalEnableHeld(),
        driveControlMode == DriveControlMode.OPERATOR_AIM,
        isDriverGlobalEnableHeld() && isOperatorShootRequested(),
        driveControlMode.name());
  }

  public Command getAutonomousCommand() {
    PathPlannerAutos.AutoSelection selected = autoChooser.getSelected();
    SmartDashboard.putString(
        "Auto/ActiveProgram", selected == null ? "Do Nothing" : selected.name());
    return selected == null ? Commands.none() : selected.command();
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

  private void stopTeleopOutputs() {
    drivetrain.setIdleControl();
    stopFuelMechanisms();
  }

  private boolean isDriverDriveEnabled() {
    return isDriverGlobalEnableHeld();
  }

  private boolean isDriverGlobalEnableHeld() {
    return driverController.getRightTriggerAxis()
        >= OperatorConstants.DRIVER_ENABLE_TRIGGER_THRESHOLD;
  }

  private boolean isOperatorAimRequested() {
    return operatorController.getLeftTriggerAxis()
        >= OperatorConstants.OPERATOR_AIM_TRIGGER_THRESHOLD;
  }

  private boolean isOperatorShootRequested() {
    return operatorController.getRightTriggerAxis()
        >= OperatorConstants.OPERATOR_SHOOT_TRIGGER_THRESHOLD;
  }

  private boolean isGyroPrecisionSpinEnabled() {
    return driverController.getLeftTriggerAxis()
        >= OperatorConstants.DRIVER_ENABLE_TRIGGER_THRESHOLD;
  }

  private int driverControllerPov() {
    return driverController.getHID().getPOV();
  }

  private DriveControlMode currentDriveControlMode() {
    return resolveDriveControlMode(
        DriverStation.isTeleopEnabled() && isDriverDriveEnabled(),
        driverController.getHID().getRightStickButton(),
        isOperatorAimRequested(),
        driverController.getHID().getBButton());
  }

  static DriveControlMode resolveDriveControlMode(
      boolean globalEnabled,
      boolean brakeRequested,
      boolean operatorAimRequested,
      boolean driverHeadingHoldRequested) {
    if (!globalEnabled) {
      return DriveControlMode.DISABLED;
    }
    if (brakeRequested) {
      return DriveControlMode.BRAKE;
    }
    if (operatorAimRequested) {
      return DriveControlMode.OPERATOR_AIM;
    }
    if (driverHeadingHoldRequested) {
      return DriveControlMode.DRIVER_HEADING_HOLD;
    }
    return DriveControlMode.DRIVER;
  }

  static boolean shouldRunShooter(
      boolean globalEnabled, boolean fuelEjectRequested, boolean operatorShootRequested) {
    return globalEnabled && !fuelEjectRequested && operatorShootRequested;
  }

  static double scaleAxis(double value, double scale) {
    double deadbanded = MathUtil.applyDeadband(value, OperatorConstants.JOYSTICK_DEADBAND);
    return deadbanded * deadbanded * Math.copySign(scale, deadbanded);
  }

  static boolean shouldFuseVisionMeasurement(VisionMeasurement measurement) {
    return OperatorConstants.USE_VISION_POSE_FUSION && measurement.fusionEnabled();
  }

  private Optional<VisionSeedEstimate> getVisionSeedEstimate() {
    return vision == null ? Optional.empty() : vision.getStableSeedEstimate();
  }

  private static IntakeIO createIntakeRollerIO() {
    if (FuelMechanismConstants.INTAKE_ROLLER_CAN_ENABLED) {
      return new TalonFxIntakeIO();
    }
    return new IntakeIO.Disconnected("DISABLED - burned motor removed from CAN");
  }

  private Optional<StartPoseCalibration.AutoStartPose> getSelectedAutoStartPose() {
    PathPlannerAutos.AutoSelection selected = autoChooser.getSelected();
    if (selected == null) {
      return Optional.empty();
    }
    return selected
        .blueStartingPose()
        .map(pose -> new StartPoseCalibration.AutoStartPose(selected.name(), pose));
  }

  private String getSelectedAutoName() {
    PathPlannerAutos.AutoSelection selected = autoChooser.getSelected();
    return selected == null ? "Do Nothing" : selected.name();
  }
}
