package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.SwerveRequest.TargetDirectionPerspectiveValue;
import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.units.measure.Angle;
import frc.robot.constants.OperatorConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;
import frc.robot.tuning.PidGains;
import frc.robot.tuning.PidTuningTelemetry;
import frc.robot.tuning.SwervePidTuningService;
import frc.robot.tuning.TuningMotorTarget;
import frc.robot.tuning.TuningOutputMode;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;

public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {
  private static final double SIM_LOOP_PERIOD_SECONDS = 0.005;
  private static final String SINGLE_MOTOR_CHOOSER_KEY = "Drive/SingleMotor/Selected";
  private static final String SINGLE_MOTOR_ENABLE_KEY = "Drive/SingleMotor/Enable";
  private static final String SINGLE_MOTOR_VOLTS_KEY = "Drive/SingleMotor/Volts";
  private static final String SINGLE_MOTOR_ACTIVE_KEY = "Drive/SingleMotor/Active";
  private static final String SINGLE_MOTOR_APPLIED_VOLTS_KEY = "Drive/SingleMotor/AppliedVolts";
  private static final String SINGLE_MOTOR_MAX_VOLTS_KEY = "Drive/SingleMotor/MaxAbsVolts";
  private static final String TELEOP_DRIVE_MODE_KEY = "Drive/Teleop/DriveMode";
  private static final String STARTUP_FORWARD_CAPTURED_KEY =
      "Drive/Teleop/StartupForwardCaptured";
  private static final String PIGEON_HEALTHY_KEY = "Drive/Teleop/PigeonHealthy";
  private static final String PIGEON_RAW_YAW_DEG_KEY = "Drive/Teleop/PigeonRawYawDeg";
  private static final String STARTUP_FORWARD_FIELD_DEG_KEY =
      "Drive/Teleop/StartupForwardFieldDeg";
  private static final String STARTUP_RELATIVE_HEADING_DEG_KEY =
      "Drive/Teleop/StartupRelativeHeadingDeg";
  private static final String GYRO_FAULT_LATCHED_KEY = "Drive/Teleop/GyroFaultLatched";
  private static final String HEADING_HOLD_ACTIVE_KEY = "Drive/Teleop/HeadingHoldActive";
  private static final String HEADING_HOLD_TARGET_DEG_KEY =
      "Drive/Teleop/HeadingHoldTargetDeg";
  private static final String HEADING_HOLD_ERROR_DEG_KEY =
      "Drive/Teleop/HeadingHoldErrorDeg";
  private static final String GYRO_SPIN_ACTIVE_KEY = "Drive/Test/GyroSpinActive";
  private static final String GYRO_SPIN_RATE_DEG_PER_SEC_KEY = "Drive/Test/GyroSpinRateDegPerSec";
  private static final String GYRO_SPIN_TARGET_DEG_KEY = "Drive/Test/GyroSpinTargetDeg";
  private static final String GYRO_SPIN_CURRENT_DEG_KEY = "Drive/Test/GyroSpinCurrentDeg";
  private static final String GYRO_SPIN_ERROR_DEG_KEY = "Drive/Test/GyroSpinErrorDeg";
  private static final String GYRO_SPIN_APPLIED_OMEGA_KEY = "Drive/Test/GyroSpinAppliedOmegaRadPerSec";
  private static final String GYRO_SPIN_CENTER_NAME_KEY = "Drive/Test/GyroSpinCenterName";
  private static final String GYRO_SPIN_CENTER_X_KEY = "Drive/Test/GyroSpinCenterXOffsetMeters";
  private static final String GYRO_SPIN_CENTER_Y_KEY = "Drive/Test/GyroSpinCenterYOffsetMeters";
  private static final String GYRO_PIGEON_X_OFFSET_KEY = "Drive/Test/GyroPigeonXOffsetMeters";
  private static final String GYRO_PIGEON_Y_OFFSET_KEY = "Drive/Test/GyroPigeonYOffsetMeters";
  private static final String PRO_PREFIX = "Drive/Pro/";
  private static final Translation2d ROBOT_CENTER = new Translation2d();
  private static final double PIGEON_SIGNAL_TIMEOUT_SECONDS = 0.100;
  private static final DriveRequestType TELEOP_DRIVE_REQUEST_TYPE = DriveRequestType.Velocity;
  private static final SteerRequestType TELEOP_STEER_REQUEST_TYPE = SteerRequestType.MotionMagicExpo;

  private final SwerveRequest.FieldCentric fieldCentricRequest =
      new SwerveRequest.FieldCentric()
          .withDriveRequestType(TELEOP_DRIVE_REQUEST_TYPE)
          .withSteerRequestType(TELEOP_STEER_REQUEST_TYPE)
          .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective);
  private final SwerveRequest.RobotCentric robotCentricRequest =
      new SwerveRequest.RobotCentric()
          .withDriveRequestType(TELEOP_DRIVE_REQUEST_TYPE)
          .withSteerRequestType(TELEOP_STEER_REQUEST_TYPE);
  private final SwerveRequest.ApplyRobotSpeeds autoRobotSpeedsRequest =
      new SwerveRequest.ApplyRobotSpeeds()
          .withDriveRequestType(DriveRequestType.Velocity)
          .withSteerRequestType(SteerRequestType.MotionMagicExpo)
          .withDesaturateWheelSpeeds(true);
  private final SwerveRequest.FieldCentricFacingAngle headingHoldRequest =
      createHeadingHoldRequest();
  private final SwerveRequest.RobotCentric gyroPrecisionSpinRequest =
      new SwerveRequest.RobotCentric()
          .withDriveRequestType(TELEOP_DRIVE_REQUEST_TYPE)
          .withSteerRequestType(TELEOP_STEER_REQUEST_TYPE)
          .withCenterOfRotation(ROBOT_CENTER)
          .withDesaturateWheelSpeeds(true);
  private final SwerveRequest.SwerveDriveBrake brakeRequest = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();
  private final SendableChooser<SingleMotorTarget> singleMotorChooser = new SendableChooser<>();
  private final PositionVoltage tuningPositionRequest =
      new PositionVoltage(0.0).withEnableFOC(false).withSlot(0).withUpdateFreqHz(0);
  private final VelocityVoltage tuningVelocityRequest =
      new VelocityVoltage(0.0).withEnableFOC(false).withSlot(0).withUpdateFreqHz(0);
  private final Map<TuningMotorTarget, PidGains> baselinePidGains =
      TunerConstants.createInitialPidGains();
  private final EnumMap<TuningMotorTarget, Long> lastAppliedTuningGainsVersions =
      new EnumMap<>(TuningMotorTarget.class);
  private final double[] tuningSteerHoldPositionsRotations = new double[4];
  private final SlewRateLimiter teleopXLimiter =
      new SlewRateLimiter(
          TunerConstants.kMaxSpeedMetersPerSecond / OperatorConstants.DRIVE_RAMP_TIME_SECONDS);
  private final SlewRateLimiter teleopYLimiter =
      new SlewRateLimiter(
          TunerConstants.kMaxSpeedMetersPerSecond / OperatorConstants.DRIVE_RAMP_TIME_SECONDS);
  private final SlewRateLimiter teleopOmegaLimiter =
      new SlewRateLimiter(
          TunerConstants.kMaxAngularRateRadiansPerSecond
              / OperatorConstants.ROTATION_RAMP_TIME_SECONDS);
  private final StartupFieldControlState startupFieldControlState =
      new StartupFieldControlState(PIGEON_SIGNAL_TIMEOUT_SECONDS);
  private final StatusSignal<Angle> pigeonYawSignal;
  private final List<StatusSignal<Boolean>> proLicenseSignals = new ArrayList<>();
  private final List<StatusSignal<Boolean>> unlicensedFeatureFaultSignals = new ArrayList<>();
  private final List<StatusSignal<Boolean>> fusedEncoderFallbackFaultSignals = new ArrayList<>();
  private final PIDController gyroSpinHeadingController =
      new PIDController(
          OperatorConstants.TEST_GYRO_SPIN_HEADING_KP,
          0.0,
          OperatorConstants.TEST_GYRO_SPIN_HEADING_KD);

  private Notifier simNotifier;
  private double lastSimTimeSeconds;
  private double pigeonRawYawDegrees;
  private boolean headingHoldActive;
  private boolean headingHoldTargetCaptured;
  private Rotation2d headingHoldTarget = Rotation2d.kZero;
  private boolean webPidTuningActive;
  private boolean gyroPrecisionSpinActive;
  private double gyroSpinStartTimeSeconds;
  private Rotation2d gyroSpinStartHeading = Rotation2d.kZero;

  public CommandSwerveDrivetrain(
      SwerveDrivetrainConstants drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
    super(drivetrainConstants, modules);
    pigeonYawSignal = getPigeon2().getYaw(false).clone();
    gyroSpinHeadingController.enableContinuousInput(-Math.PI, Math.PI);
    gyroSpinHeadingController.setTolerance(Math.toRadians(1.0));
    configurePhoenixProTelemetry();
    configureSingleMotorDashboard();
    if (Utils.isSimulation()) {
      startSimThread();
    }
  }

  public Command fieldCentricDriveCommand(
      DoubleSupplier velocityXSupplier,
      DoubleSupplier velocityYSupplier,
      DoubleSupplier rotationalRateSupplier) {
    return run(
            () ->
                driveFieldRelative(
                    velocityXSupplier.getAsDouble(),
                    velocityYSupplier.getAsDouble(),
                    rotationalRateSupplier.getAsDouble()))
        .withName("Field Centric Drive");
  }

  public Command robotCentricDriveCommand(
      DoubleSupplier velocityXSupplier,
      DoubleSupplier velocityYSupplier,
      DoubleSupplier rotationalRateSupplier) {
    return run(
            () ->
                driveRobotRelative(
                    new ChassisSpeeds(
                        velocityXSupplier.getAsDouble(),
                        velocityYSupplier.getAsDouble(),
                        rotationalRateSupplier.getAsDouble())))
        .withName("Robot Centric Drive");
  }

  public Command safeFieldCentricDriveCommand(
      DoubleSupplier velocityXSupplier,
      DoubleSupplier velocityYSupplier,
      DoubleSupplier rotationalRateSupplier,
      BooleanSupplier driveEnabledSupplier) {
    return run(
            () -> {
              if (driveEnabledSupplier.getAsBoolean()) {
                driveFieldRelative(
                    velocityXSupplier.getAsDouble(),
                    velocityYSupplier.getAsDouble(),
                    rotationalRateSupplier.getAsDouble());
              } else {
                setIdleControl();
              }
            })
        .withName("Safe Field Centric Drive");
  }

  public Command safeStartupFieldCentricDriveCommand(
      DoubleSupplier velocityXSupplier,
      DoubleSupplier velocityYSupplier,
      DoubleSupplier rotationalRateSupplier,
      BooleanSupplier driveEnabledSupplier) {
    return run(
            () -> {
              boolean safetyTriggerHeld = driveEnabledSupplier.getAsBoolean();
              if (startupFieldControlState.allowDrive(safetyTriggerHeld)) {
                driveFieldRelative(
                    teleopXLimiter.calculate(velocityXSupplier.getAsDouble()),
                    teleopYLimiter.calculate(velocityYSupplier.getAsDouble()),
                    teleopOmegaLimiter.calculate(rotationalRateSupplier.getAsDouble()));
              } else {
                resetTeleopLimiters();
                setIdleControl();
              }
            })
        .withName("Safe Startup-Relative Field Centric Drive");
  }

  public Command safeStartupFieldHeadingHoldCommand(
      DoubleSupplier velocityXSupplier,
      DoubleSupplier velocityYSupplier,
      BooleanSupplier driveEnabledSupplier) {
    return new FunctionalCommand(
            this::beginHeadingHold,
            () ->
                runHeadingHold(
                    velocityXSupplier.getAsDouble(),
                    velocityYSupplier.getAsDouble(),
                    driveEnabledSupplier.getAsBoolean()),
            interrupted -> endHeadingHold(),
            () -> false,
            this)
        .withName("Safe Startup-Relative Heading Hold");
  }

  static SwerveRequest.FieldCentricFacingAngle createHeadingHoldRequest() {
    return new SwerveRequest.FieldCentricFacingAngle()
        .withDriveRequestType(TELEOP_DRIVE_REQUEST_TYPE)
        .withSteerRequestType(TELEOP_STEER_REQUEST_TYPE)
        .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)
        .withTargetDirectionPerspective(TargetDirectionPerspectiveValue.BlueAlliance)
        .withHeadingPID(
            OperatorConstants.HEADING_HOLD_KP,
            OperatorConstants.HEADING_HOLD_KI,
            OperatorConstants.HEADING_HOLD_KD)
        .withMaxAbsRotationalRate(TunerConstants.kMaxAngularRateRadiansPerSecond);
  }

  public Command safeRobotCentricDriveCommand(
      DoubleSupplier velocityXSupplier,
      DoubleSupplier velocityYSupplier,
      DoubleSupplier rotationalRateSupplier,
      BooleanSupplier driveEnabledSupplier) {
    return run(
            () -> {
              if (driveEnabledSupplier.getAsBoolean()) {
                driveRobotRelative(
                    new ChassisSpeeds(
                        teleopXLimiter.calculate(velocityXSupplier.getAsDouble()),
                        teleopYLimiter.calculate(velocityYSupplier.getAsDouble()),
                        teleopOmegaLimiter.calculate(rotationalRateSupplier.getAsDouble())));
              } else {
                resetTeleopLimiters();
                setIdleControl();
              }
            })
        .withName("Safe Robot Centric Power Limited Drive");
  }

  public Command singleMotorTestCommand(BooleanSupplier driveEnabledSupplier) {
    return runEnd(
            () -> runSingleMotorTest(driveEnabledSupplier.getAsBoolean()),
            this::stopSingleMotorTest)
        .withName("Single Motor Test");
  }

  public Command pidTuningOrSingleMotorTestCommand(
      BooleanSupplier driveEnabledSupplier,
      BooleanSupplier gyroSpinEnabledSupplier,
      IntSupplier gyroSpinPovSupplier,
      SwervePidTuningService pidTuningService) {
    return runEnd(
            () ->
                runTestModeControls(
                    driveEnabledSupplier.getAsBoolean(),
                    gyroSpinEnabledSupplier.getAsBoolean(),
                    gyroSpinPovSupplier.getAsInt(),
                    pidTuningService),
            () -> stopPidTuningOrSingleMotorTest(pidTuningService))
        .withName("PID Tuning Or Single Motor Test");
  }

  public void setIdleControl() {
    setControl(idleRequest);
  }

  private void resetTeleopLimiters() {
    teleopXLimiter.reset(0.0);
    teleopYLimiter.reset(0.0);
    teleopOmegaLimiter.reset(0.0);
  }

  public void driveFieldRelative(
      double velocityXMetersPerSecond,
      double velocityYMetersPerSecond,
      double rotationalRateRadiansPerSecond) {
    setControl(
        fieldCentricRequest
            .withVelocityX(velocityXMetersPerSecond)
            .withVelocityY(velocityYMetersPerSecond)
            .withRotationalRate(rotationalRateRadiansPerSecond));
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    setControl(
        robotCentricRequest
            .withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond));
  }

  /** Applies PathPlanner chassis speeds and per-module force feedforwards. */
  public void driveRobotRelative(ChassisSpeeds speeds, DriveFeedforwards feedforwards) {
    setControl(
        autoRobotSpeedsRequest
            .withSpeeds(speeds)
            .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
            .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons()));
  }

  public Command brakeCommand() {
    return run(
            () -> {
              resetTeleopLimiters();
              setControl(brakeRequest);
            })
        .withName("Brake");
  }

  public void zeroHeading() {
    resetPose(new Pose2d(getPose().getTranslation(), Rotation2d.kZero));
  }

  public Pose2d getPose() {
    return getState().Pose;
  }

  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  public ChassisSpeeds getRobotSpeeds() {
    return getState().Speeds;
  }

  private void configureSingleMotorDashboard() {
    singleMotorChooser.setDefaultOption(
        SingleMotorTarget.LF_TURN.label(), SingleMotorTarget.LF_TURN);
    for (SingleMotorTarget target : SingleMotorTarget.values()) {
      if (target != SingleMotorTarget.LF_TURN) {
        singleMotorChooser.addOption(target.label(), target);
      }
    }

    SmartDashboard.putData(SINGLE_MOTOR_CHOOSER_KEY, singleMotorChooser);
    SmartDashboard.putBoolean(SINGLE_MOTOR_ENABLE_KEY, false);
    SmartDashboard.putNumber(
        SINGLE_MOTOR_VOLTS_KEY, OperatorConstants.SINGLE_MOTOR_TEST_DEFAULT_VOLTS);
    SmartDashboard.putNumber(
        SINGLE_MOTOR_MAX_VOLTS_KEY, OperatorConstants.SINGLE_MOTOR_TEST_MAX_ABS_VOLTS);
    SmartDashboard.putString(SINGLE_MOTOR_ACTIVE_KEY, "Disabled");
    SmartDashboard.putNumber(SINGLE_MOTOR_APPLIED_VOLTS_KEY, 0.0);
    SmartDashboard.putString(
        TELEOP_DRIVE_MODE_KEY,
        "Startup-relative field-centric drive with 1.0s/0.8s slew limit");
    SmartDashboard.putBoolean(STARTUP_FORWARD_CAPTURED_KEY, false);
    SmartDashboard.putBoolean(PIGEON_HEALTHY_KEY, false);
    SmartDashboard.putNumber(PIGEON_RAW_YAW_DEG_KEY, 0.0);
    SmartDashboard.putNumber(STARTUP_FORWARD_FIELD_DEG_KEY, 0.0);
    SmartDashboard.putNumber(STARTUP_RELATIVE_HEADING_DEG_KEY, 0.0);
    SmartDashboard.putBoolean(GYRO_FAULT_LATCHED_KEY, false);
    SmartDashboard.putBoolean(HEADING_HOLD_ACTIVE_KEY, false);
    SmartDashboard.putNumber(HEADING_HOLD_TARGET_DEG_KEY, 0.0);
    SmartDashboard.putNumber(HEADING_HOLD_ERROR_DEG_KEY, 0.0);
    SmartDashboard.putBoolean(GYRO_SPIN_ACTIVE_KEY, false);
    SmartDashboard.putNumber(
        GYRO_SPIN_RATE_DEG_PER_SEC_KEY,
        Math.toDegrees(OperatorConstants.TEST_GYRO_SPIN_RATE_RADIANS_PER_SECOND));
    SmartDashboard.putNumber(GYRO_SPIN_TARGET_DEG_KEY, 0.0);
    SmartDashboard.putNumber(GYRO_SPIN_CURRENT_DEG_KEY, 0.0);
    SmartDashboard.putNumber(GYRO_SPIN_ERROR_DEG_KEY, 0.0);
    SmartDashboard.putNumber(GYRO_SPIN_APPLIED_OMEGA_KEY, 0.0);
    SmartDashboard.putString(GYRO_SPIN_CENTER_NAME_KEY, "Robot Center");
    SmartDashboard.putNumber(GYRO_SPIN_CENTER_X_KEY, ROBOT_CENTER.getX());
    SmartDashboard.putNumber(GYRO_SPIN_CENTER_Y_KEY, ROBOT_CENTER.getY());
    SmartDashboard.putNumber(
        GYRO_PIGEON_X_OFFSET_KEY, GyroMotionCompensation.PIGEON_X_OFFSET_METERS);
    SmartDashboard.putNumber(
        GYRO_PIGEON_Y_OFFSET_KEY, GyroMotionCompensation.PIGEON_Y_OFFSET_METERS);
  }

  private void runSingleMotorTest(boolean deadmanEnabled) {
    setIdleControl();

    SingleMotorTarget selected = singleMotorChooser.getSelected();
    if (selected == null) {
      selected = SingleMotorTarget.LF_TURN;
    }

    boolean dashboardEnabled = SmartDashboard.getBoolean(SINGLE_MOTOR_ENABLE_KEY, false);
    double maxAbsVolts =
        Math.abs(
            SmartDashboard.getNumber(
                SINGLE_MOTOR_MAX_VOLTS_KEY, OperatorConstants.SINGLE_MOTOR_TEST_MAX_ABS_VOLTS));
    maxAbsVolts =
        Math.min(maxAbsVolts, OperatorConstants.SINGLE_MOTOR_TEST_MAX_ABS_VOLTS);
    double requestedVolts =
        SmartDashboard.getNumber(
            SINGLE_MOTOR_VOLTS_KEY, OperatorConstants.SINGLE_MOTOR_TEST_DEFAULT_VOLTS);
    double appliedVolts =
        dashboardEnabled && deadmanEnabled
            ? MathUtil.clamp(requestedVolts, -maxAbsVolts, maxAbsVolts)
            : 0.0;

    for (int moduleIndex = 0; moduleIndex < getModules().length; moduleIndex++) {
      double driveVolts =
          selected.moduleIndex == moduleIndex && selected.driveMotor ? appliedVolts : 0.0;
      double steerVolts =
          selected.moduleIndex == moduleIndex && !selected.driveMotor ? appliedVolts : 0.0;
      getModule(moduleIndex).getDriveMotor().setControl(voltageRequest(driveVolts));
      getModule(moduleIndex).getSteerMotor().setControl(voltageRequest(steerVolts));
    }

    SmartDashboard.putString(
        SINGLE_MOTOR_ACTIVE_KEY,
        appliedVolts == 0.0 ? "Disabled" : selected.label());
    SmartDashboard.putNumber(SINGLE_MOTOR_APPLIED_VOLTS_KEY, appliedVolts);
  }

  private void runTestModeControls(
      boolean deadmanEnabled,
      boolean gyroSpinEnabled,
      int gyroSpinPovDegrees,
      SwervePidTuningService pidTuningService) {
    pidTuningService.updateSafetySnapshot(deadmanEnabled);
    if (gyroSpinEnabled) {
      runGyroPrecisionSpinTest(pidTuningService, gyroSpinPovDegrees);
      return;
    }

    stopGyroPrecisionSpinTest();
    runPidTuningOrSingleMotorTest(deadmanEnabled, pidTuningService);
  }

  private void runPidTuningOrSingleMotorTest(
      boolean deadmanEnabled, SwervePidTuningService pidTuningService) {
    pidTuningService.updateSafetySnapshot(deadmanEnabled);
    if (pidTuningService.isOutputRequested()) {
      runWebPidTuning(deadmanEnabled, pidTuningService);
      return;
    }

    if (webPidTuningActive) {
      stopAllModuleMotors();
      restoreBaselinePidGains();
      pidTuningService.markControlApplied(false, "PID tuner output is idle");
    }
    runSingleMotorTest(deadmanEnabled);
  }

  private void runGyroPrecisionSpinTest(
      SwervePidTuningService pidTuningService, int gyroSpinPovDegrees) {
    if (!DriverStation.isTest()) {
      stopGyroPrecisionSpinTest();
      return;
    }

    if (pidTuningService.isOutputRequested()) {
      pidTuningService.stopOutput("Gyro precision spin test active");
    }
    if (webPidTuningActive) {
      stopAllModuleMotors();
      restoreBaselinePidGains();
      pidTuningService.markControlApplied(false, "Gyro precision spin test active");
    }

    double nowSeconds = Timer.getFPGATimestamp();
    Rotation2d currentHeading = getPigeon2().getRotation2d();
    if (!gyroPrecisionSpinActive) {
      gyroSpinStartTimeSeconds = nowSeconds;
      gyroSpinStartHeading = currentHeading;
      gyroSpinHeadingController.reset();
      gyroPrecisionSpinActive = true;
    }

    double requestedRateDegPerSecond =
        SmartDashboard.getNumber(
            GYRO_SPIN_RATE_DEG_PER_SEC_KEY,
            Math.toDegrees(OperatorConstants.TEST_GYRO_SPIN_RATE_RADIANS_PER_SECOND));
    double requestedRateRadiansPerSecond =
        MathUtil.clamp(
            Math.toRadians(requestedRateDegPerSecond),
            -OperatorConstants.TEST_DRIVE_MAX_ANGULAR_RATE_RADIANS_PER_SECOND,
            OperatorConstants.TEST_DRIVE_MAX_ANGULAR_RATE_RADIANS_PER_SECOND);
    double targetHeadingRadians =
        MathUtil.angleModulus(
            gyroSpinStartHeading.getRadians()
                + requestedRateRadiansPerSecond * (nowSeconds - gyroSpinStartTimeSeconds));
    double correctionRadiansPerSecond =
        MathUtil.clamp(
            gyroSpinHeadingController.calculate(currentHeading.getRadians(), targetHeadingRadians),
            -OperatorConstants.TEST_GYRO_SPIN_MAX_CORRECTION_RADIANS_PER_SECOND,
            OperatorConstants.TEST_GYRO_SPIN_MAX_CORRECTION_RADIANS_PER_SECOND);
    double appliedOmegaRadiansPerSecond =
        MathUtil.clamp(
            requestedRateRadiansPerSecond + correctionRadiansPerSecond,
            -OperatorConstants.TEST_DRIVE_MAX_ANGULAR_RATE_RADIANS_PER_SECOND,
            OperatorConstants.TEST_DRIVE_MAX_ANGULAR_RATE_RADIANS_PER_SECOND);
    GyroSpinCenter spinCenter =
        selectGyroSpinCenterForPov(gyroSpinPovDegrees, getModuleLocations());

    setControl(
        gyroPrecisionSpinRequest
            .withVelocityX(0.0)
            .withVelocityY(0.0)
            .withRotationalRate(appliedOmegaRadiansPerSecond)
            .withCenterOfRotation(spinCenter.translation()));

    double currentHeadingRadians = MathUtil.angleModulus(currentHeading.getRadians());
    SmartDashboard.putBoolean(GYRO_SPIN_ACTIVE_KEY, true);
    SmartDashboard.putNumber(GYRO_SPIN_TARGET_DEG_KEY, Math.toDegrees(targetHeadingRadians));
    SmartDashboard.putNumber(GYRO_SPIN_CURRENT_DEG_KEY, Math.toDegrees(currentHeadingRadians));
    SmartDashboard.putNumber(
        GYRO_SPIN_ERROR_DEG_KEY,
        Math.toDegrees(MathUtil.angleModulus(targetHeadingRadians - currentHeadingRadians)));
    SmartDashboard.putNumber(GYRO_SPIN_APPLIED_OMEGA_KEY, appliedOmegaRadiansPerSecond);
    SmartDashboard.putString(GYRO_SPIN_CENTER_NAME_KEY, spinCenter.name());
    SmartDashboard.putNumber(GYRO_SPIN_CENTER_X_KEY, spinCenter.translation().getX());
    SmartDashboard.putNumber(GYRO_SPIN_CENTER_Y_KEY, spinCenter.translation().getY());
  }

  private void stopGyroPrecisionSpinTest() {
    if (gyroPrecisionSpinActive) {
      setIdleControl();
      gyroSpinHeadingController.reset();
    }
    gyroPrecisionSpinActive = false;
    SmartDashboard.putBoolean(GYRO_SPIN_ACTIVE_KEY, false);
    SmartDashboard.putNumber(GYRO_SPIN_APPLIED_OMEGA_KEY, 0.0);
  }

  static GyroSpinCenter selectGyroSpinCenterForPov(
      int povDegrees, Translation2d[] moduleLocations) {
    return switch (povDegrees) {
      case 0 -> moduleSpinCenter("RF", moduleLocations, 1);
      case 90 -> moduleSpinCenter("RB", moduleLocations, 3);
      case 180 -> moduleSpinCenter("LB", moduleLocations, 2);
      case 270 -> moduleSpinCenter("LF", moduleLocations, 0);
      default -> new GyroSpinCenter("Robot Center", ROBOT_CENTER);
    };
  }

  private static GyroSpinCenter moduleSpinCenter(
      String centerName, Translation2d[] moduleLocations, int moduleIndex) {
    if (moduleLocations == null
        || moduleLocations.length <= moduleIndex
        || moduleLocations[moduleIndex] == null) {
      return new GyroSpinCenter("Robot Center", ROBOT_CENTER);
    }
    return new GyroSpinCenter(centerName, moduleLocations[moduleIndex]);
  }

  record GyroSpinCenter(String name, Translation2d translation) {}

  private void runWebPidTuning(boolean deadmanEnabled, SwervePidTuningService pidTuningService) {
    setIdleControl();
    TuningMotorTarget target = pidTuningService.selectedTarget();
    TuningOutputMode outputMode = pidTuningService.outputMode();

    if (!DriverStation.isTest()) {
      stopAllModuleMotors();
      restoreBaselinePidGains();
      pidTuningService.markControlApplied(false, "PID tuner blocked outside Test mode");
      return;
    }

    if (!deadmanEnabled) {
      stopAllModuleMotors();
      pidTuningService.markControlApplied(false, "Hold right trigger to apply PID tuner output");
      return;
    }

    double nowSeconds = Timer.getFPGATimestamp();
    if (pidTuningService.isCapturePending()) {
      if (target.isTurnMotor() && outputMode == TuningOutputMode.SINGLE_MOTOR) {
        pidTuningService.captureTurnCenter(readPositionRotations(motorFor(target)), nowSeconds);
      } else {
        captureTuningSteerHoldPositions();
        pidTuningService.markSetpointCaptured(nowSeconds);
      }
    }

    switch (outputMode) {
      case SINGLE_MOTOR -> runSingleWebPidTuning(target, pidTuningService, nowSeconds);
      case ALL_FB_VELOCITY -> runAllDriveVelocityTuning(pidTuningService, nowSeconds);
      case FB_CHARACTERIZATION -> runDriveFeedforwardCharacterization(pidTuningService, nowSeconds);
    }

    webPidTuningActive = true;
    pidTuningService.markControlApplied(
        true, "Applying " + outputMode.label() + " output for " + target.label());
  }

  private void runSingleWebPidTuning(
      TuningMotorTarget target, SwervePidTuningService pidTuningService, double nowSeconds) {
    TalonFX selectedMotor = motorFor(target);
    applyTuningGainsIfNeeded(target, pidTuningService.selectedGains(), pidTuningService.gainsVersion());
    stopAllExcept(target);

    if (target.isTurnMotor()) {
      selectedMotor.setControl(
          tuningPositionRequest
              .withPosition(pidTuningService.turnTargetPositionRotations(nowSeconds))
              .withSlot(0)
              .withEnableFOC(false)
              .withUpdateFreqHz(0));
      return;
    }

    holdSteerAtCapturedPosition(target.moduleIndex());
    selectedMotor.setControl(
        tuningVelocityRequest
            .withVelocity(pidTuningService.driveVelocitySetpointRps(nowSeconds))
            .withSlot(0)
            .withEnableFOC(false)
            .withUpdateFreqHz(0));
  }

  private void runAllDriveVelocityTuning(
      SwervePidTuningService pidTuningService, double nowSeconds) {
    stopAllDriveMotors();
    holdAllSteerAtCapturedPositions();
    double velocityRps = pidTuningService.driveVelocitySetpointRps(nowSeconds);
    for (TuningMotorTarget driveTarget : TuningMotorTarget.values()) {
      if (!driveTarget.isDriveMotor()) {
        continue;
      }
      applyTuningGainsIfNeeded(
          driveTarget, pidTuningService.gainsFor(driveTarget), pidTuningService.gainsVersion());
      motorFor(driveTarget)
          .setControl(
              tuningVelocityRequest
                  .withVelocity(velocityRps)
                  .withSlot(0)
                  .withEnableFOC(false)
                  .withUpdateFreqHz(0));
    }
  }

  private void runDriveFeedforwardCharacterization(
      SwervePidTuningService pidTuningService, double nowSeconds) {
    stopAllDriveMotors();
    holdAllSteerAtCapturedPositions();
    double volts = pidTuningService.driveCharacterizationVoltage(nowSeconds);
    for (TuningMotorTarget driveTarget : TuningMotorTarget.values()) {
      if (!driveTarget.isDriveMotor()) {
        continue;
      }
      TalonFX driveMotor = motorFor(driveTarget);
      driveMotor.setControl(voltageRequest(volts));
      pidTuningService.recordDriveCharacterizationSample(
          driveTarget, volts, driveMotor.getVelocity().refresh().getValue().in(RotationsPerSecond));
    }
  }

  private void stopPidTuningOrSingleMotorTest(SwervePidTuningService pidTuningService) {
    stopGyroPrecisionSpinTest();
    stopSingleMotorTest();
    restoreBaselinePidGains();
    pidTuningService.stopOutput("Test mode exited; PID tuner output stopped");
  }

  private void stopSingleMotorTest() {
    stopAllModuleMotors();
    SmartDashboard.putString(SINGLE_MOTOR_ACTIVE_KEY, "Disabled");
    SmartDashboard.putNumber(SINGLE_MOTOR_APPLIED_VOLTS_KEY, 0.0);
  }

  private void stopAllModuleMotors() {
    for (int moduleIndex = 0; moduleIndex < getModules().length; moduleIndex++) {
      getModule(moduleIndex).getDriveMotor().setControl(voltageRequest(0.0));
      getModule(moduleIndex).getSteerMotor().setControl(voltageRequest(0.0));
    }
  }

  private void stopAllDriveMotors() {
    for (int moduleIndex = 0; moduleIndex < getModules().length; moduleIndex++) {
      getModule(moduleIndex).getDriveMotor().setControl(voltageRequest(0.0));
    }
  }

  private void captureTuningSteerHoldPositions() {
    for (int moduleIndex = 0; moduleIndex < getModules().length; moduleIndex++) {
      tuningSteerHoldPositionsRotations[moduleIndex] =
          readPositionRotations(getModule(moduleIndex).getSteerMotor());
    }
  }

  private void holdAllSteerAtCapturedPositions() {
    for (int moduleIndex = 0; moduleIndex < getModules().length; moduleIndex++) {
      holdSteerAtCapturedPosition(moduleIndex);
    }
  }

  private void holdSteerAtCapturedPosition(int moduleIndex) {
    getModule(moduleIndex)
        .getSteerMotor()
        .setControl(
            tuningPositionRequest
                .withPosition(tuningSteerHoldPositionsRotations[moduleIndex])
                .withSlot(0)
                .withEnableFOC(false)
                .withUpdateFreqHz(0));
  }

  private void stopAllExcept(TuningMotorTarget selectedTarget) {
    for (int moduleIndex = 0; moduleIndex < getModules().length; moduleIndex++) {
      boolean selectedModule = selectedTarget.moduleIndex() == moduleIndex;
      boolean keepDrive = selectedModule && selectedTarget.isDriveMotor();
      boolean keepSteer = selectedModule && selectedTarget.isTurnMotor();
      if (!keepDrive) {
        getModule(moduleIndex).getDriveMotor().setControl(voltageRequest(0.0));
      }
      if (!keepSteer) {
        getModule(moduleIndex).getSteerMotor().setControl(voltageRequest(0.0));
      }
    }
  }

  private static VoltageOut voltageRequest(double volts) {
    return new VoltageOut(volts).withEnableFOC(false).withUpdateFreqHz(0);
  }

  public PidTuningTelemetry getPidTuningTelemetry(TuningMotorTarget target) {
    TalonFX motor = motorFor(target);
    try {
      return new PidTuningTelemetry(
          target,
          readPositionRotations(motor),
          motor.getVelocity().refresh().getValue().in(RotationsPerSecond),
          motor.getMotorVoltage().refresh().getValue().in(Volts),
          motor.getSupplyCurrent().refresh().getValue().in(Amps),
          motor.getStatorCurrent().refresh().getValue().in(Amps),
          motor.getClosedLoopError().refresh().getValue(),
          motor.getClosedLoopReference().refresh().getValue(),
          motor.getClosedLoopOutput().refresh().getValue());
    } catch (RuntimeException exception) {
      return PidTuningTelemetry.empty(target);
    }
  }

  private void applyTuningGainsIfNeeded(
      TuningMotorTarget target, PidGains gains, long gainsVersion) {
    Long lastAppliedVersion = lastAppliedTuningGainsVersions.get(target);
    if (lastAppliedVersion != null && lastAppliedVersion == gainsVersion) {
      return;
    }
    applyPidGains(target, gains);
    lastAppliedTuningGainsVersions.put(target, gainsVersion);
  }

  private void restoreBaselinePidGains() {
    if (!webPidTuningActive) {
      return;
    }
    for (TuningMotorTarget target : TuningMotorTarget.values()) {
      applyPidGains(target, baselinePidGains.get(target));
    }
    lastAppliedTuningGainsVersions.clear();
    webPidTuningActive = false;
  }

  private void applyPidGains(TuningMotorTarget target, PidGains gains) {
    motorFor(target).getConfigurator().apply(gains.toSlot0Configs(target.isTurnMotor()), 0.05);
  }

  private TalonFX motorFor(TuningMotorTarget target) {
    return target.isDriveMotor()
        ? getModule(target.moduleIndex()).getDriveMotor()
        : getModule(target.moduleIndex()).getSteerMotor();
  }

  private static double readPositionRotations(TalonFX motor) {
    return motor.getPosition().refresh().getValue().in(Rotations);
  }

  @Override
  public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
    super.addVisionMeasurement(visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds));
  }

  @Override
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    super.addVisionMeasurement(
        visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds), visionMeasurementStdDevs);
  }

  @Override
  public void periodic() {
    updateStartupFieldReference();
    publishPhoenixProTelemetry();
  }

  private void configurePhoenixProTelemetry() {
    for (int moduleIndex = 0; moduleIndex < getModules().length; moduleIndex++) {
      TalonFX driveMotor = getModule(moduleIndex).getDriveMotor();
      TalonFX steerMotor = getModule(moduleIndex).getSteerMotor();
      proLicenseSignals.add(driveMotor.getIsProLicensed(false));
      proLicenseSignals.add(steerMotor.getIsProLicensed(false));
      proLicenseSignals.add(getModule(moduleIndex).getEncoder().getIsProLicensed(false));
      unlicensedFeatureFaultSignals.add(driveMotor.getFault_UnlicensedFeatureInUse(false));
      unlicensedFeatureFaultSignals.add(steerMotor.getFault_UnlicensedFeatureInUse(false));
      fusedEncoderFallbackFaultSignals.add(
          steerMotor.getFault_UsingFusedCANcoderWhileUnlicensed(false));
    }
    proLicenseSignals.add(getPigeon2().getIsProLicensed(false));

    List<BaseStatusSignal> telemetrySignals = new ArrayList<>();
    telemetrySignals.addAll(proLicenseSignals);
    telemetrySignals.addAll(unlicensedFeatureFaultSignals);
    telemetrySignals.addAll(fusedEncoderFallbackFaultSignals);
    BaseStatusSignal.setUpdateFrequencyForAll(1.0, telemetrySignals);

    SmartDashboard.putBoolean(PRO_PREFIX + "FusedCANcoderRequested", true);
    SmartDashboard.putString(
        PRO_PREFIX + "DriveOutputMode",
        "Voltage closed-loop; TorqueCurrentFOC requires drivetrain retuning");
    SmartDashboard.putString(
        PRO_PREFIX + "UnavailableOnRioCan",
        "CANivore timesync and Dynamic Motion Magic are intentionally disabled");
  }

  private void publishPhoenixProTelemetry() {
    int licensedDeviceCount =
        (int)
            proLicenseSignals.stream()
                .filter(signal -> Boolean.TRUE.equals(signal.getValue()))
                .count();
    boolean unlicensedFeatureFault =
        unlicensedFeatureFaultSignals.stream()
            .anyMatch(signal -> Boolean.TRUE.equals(signal.getValue()));
    boolean fusedEncoderFallbackFault =
        fusedEncoderFallbackFaultSignals.stream()
            .anyMatch(signal -> Boolean.TRUE.equals(signal.getValue()));

    SmartDashboard.putNumber(PRO_PREFIX + "LicensedDeviceCount", licensedDeviceCount);
    SmartDashboard.putNumber(PRO_PREFIX + "DeviceCount", proLicenseSignals.size());
    SmartDashboard.putBoolean(
        PRO_PREFIX + "AllDevicesLicensed", licensedDeviceCount == proLicenseSignals.size());
    SmartDashboard.putBoolean(PRO_PREFIX + "UnlicensedFeatureFault", unlicensedFeatureFault);
    SmartDashboard.putBoolean(PRO_PREFIX + "FusedCANcoderFallbackFault", fusedEncoderFallbackFault);
  }

  private void updateStartupFieldReference() {
    pigeonYawSignal.refresh();
    double sampledYawDegrees = pigeonYawSignal.getValueAsDouble();
    Rotation2d currentPoseHeading = getPose().getRotation();
    boolean sampleHealthy =
        pigeonYawSignal.getStatus().isOK()
            && Double.isFinite(sampledYawDegrees)
            && Double.isFinite(currentPoseHeading.getRadians());
    if (sampleHealthy) {
      pigeonRawYawDegrees = sampledYawDegrees;
    }

    boolean capturedThisUpdate =
        startupFieldControlState.updateGyroSample(
            Timer.getFPGATimestamp(), sampleHealthy, currentPoseHeading);
    if (capturedThisUpdate) {
      setOperatorPerspectiveForward(startupFieldControlState.getStartupForward());
    }

    SmartDashboard.putBoolean(
        STARTUP_FORWARD_CAPTURED_KEY, startupFieldControlState.isStartupForwardCaptured());
    SmartDashboard.putBoolean(PIGEON_HEALTHY_KEY, startupFieldControlState.isPigeonHealthy());
    SmartDashboard.putNumber(PIGEON_RAW_YAW_DEG_KEY, pigeonRawYawDegrees);
    SmartDashboard.putNumber(
        STARTUP_FORWARD_FIELD_DEG_KEY,
        startupFieldControlState.getStartupForward().getDegrees());
    SmartDashboard.putNumber(
        STARTUP_RELATIVE_HEADING_DEG_KEY,
        startupFieldControlState.getStartupRelativeHeading(currentPoseHeading).getDegrees());
    SmartDashboard.putBoolean(
        GYRO_FAULT_LATCHED_KEY, startupFieldControlState.isGyroFaultLatched());
    SmartDashboard.putBoolean(HEADING_HOLD_ACTIVE_KEY, headingHoldActive);
    SmartDashboard.putNumber(HEADING_HOLD_TARGET_DEG_KEY, headingHoldTarget.getDegrees());
    SmartDashboard.putNumber(
        HEADING_HOLD_ERROR_DEG_KEY,
        headingHoldActive ? headingHoldTarget.minus(currentPoseHeading).getDegrees() : 0.0);
  }

  private void beginHeadingHold() {
    headingHoldTarget = getPose().getRotation();
    headingHoldTargetCaptured = false;
    teleopOmegaLimiter.reset(0.0);
    headingHoldActive = true;
  }

  private void runHeadingHold(
      double velocityXMetersPerSecond,
      double velocityYMetersPerSecond,
      boolean safetyTriggerHeld) {
    if (!startupFieldControlState.allowDrive(safetyTriggerHeld)) {
      resetTeleopLimiters();
      setIdleControl();
      return;
    }

    if (!headingHoldTargetCaptured) {
      headingHoldTarget = getPose().getRotation();
      headingHoldRequest.HeadingController.reset();
      headingHoldTargetCaptured = true;
    }

    setControl(
        headingHoldRequest
            .withVelocityX(teleopXLimiter.calculate(velocityXMetersPerSecond))
            .withVelocityY(teleopYLimiter.calculate(velocityYMetersPerSecond))
            .withTargetDirection(headingHoldTarget));
  }

  private void endHeadingHold() {
    headingHoldActive = false;
    headingHoldTargetCaptured = false;
    teleopOmegaLimiter.reset(0.0);
    setIdleControl();
  }

  private void startSimThread() {
    lastSimTimeSeconds = Utils.getCurrentTimeSeconds();
    simNotifier =
        new Notifier(
            () -> {
              double currentTime = Utils.getCurrentTimeSeconds();
              double deltaTime = currentTime - lastSimTimeSeconds;
              lastSimTimeSeconds = currentTime;
              updateSimState(deltaTime, RobotController.getBatteryVoltage());
            });
    simNotifier.setName("Lunar Exploration Swerve Sim");
    simNotifier.startPeriodic(SIM_LOOP_PERIOD_SECONDS);
  }

  private enum SingleMotorTarget {
    LF_TURN("LF-Turn", 1, 0, false),
    LF_FB("LF-FB", 2, 0, true),
    RF_TURN("RF-Turn", 3, 1, false),
    RF_FB("RF-FB", 4, 1, true),
    LB_TURN("LB-Turn", 5, 2, false),
    LB_FB("LB-FB", 6, 2, true),
    RB_TURN("RB-Turn", 7, 3, false),
    RB_FB("RB-FB", 8, 3, true);

    private final String name;
    private final int canId;
    private final int moduleIndex;
    private final boolean driveMotor;

    SingleMotorTarget(String name, int canId, int moduleIndex, boolean driveMotor) {
      this.name = name;
      this.canId = canId;
      this.moduleIndex = moduleIndex;
      this.driveMotor = driveMotor;
    }

    private String label() {
      return name + " (ID " + canId + ")";
    }
  }
}
