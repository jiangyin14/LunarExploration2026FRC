package frc.robot.localization;

import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.vision.VisionSeedEstimate;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.Supplier;

/** Coordinates disabled-only start-pose calibration from vision and autonomous/FMS context. */
public final class StartPoseCalibration {
  public static final double MAX_STATIONARY_LINEAR_SPEED_METERS_PER_SECOND = 0.05;
  public static final double MAX_STATIONARY_ANGULAR_SPEED_RADIANS_PER_SECOND =
      Math.toRadians(5.0);
  public static final double MAX_VISION_TO_AUTO_TRANSLATION_DELTA_METERS = 0.50;
  public static final double MAX_VISION_TO_AUTO_HEADING_DELTA_DEGREES = 15.0;

  public enum Source {
    NONE,
    VISION_MULTI_TAG,
    AUTO_FMS
  }

  public enum Request {
    BEST,
    VISION,
    AUTO_FMS
  }

  public record AutoStartPose(String autoName, Pose2d bluePose) {}

  public record Context(
      boolean resetAllowed,
      boolean stationary,
      Optional<Alliance> alliance,
      Optional<AutoStartPose> autoStart,
      Optional<VisionSeedEstimate> visionSeed) {}

  public record Decision(boolean allowed, Source source, Pose2d pose, String status) {
    private static Decision blocked(String status) {
      return new Decision(false, Source.NONE, Pose2d.kZero, status);
    }
  }

  private static final String DASHBOARD_PREFIX = "Elastic/StartPose/";
  private final Supplier<Pose2d> currentPoseSupplier;
  private final Supplier<ChassisSpeeds> speedsSupplier;
  private final Consumer<Pose2d> poseResetter;
  private final Supplier<Optional<VisionSeedEstimate>> visionSeedSupplier;
  private final Supplier<Optional<AutoStartPose>> autoStartSupplier;
  private final Supplier<String> selectedAutoNameSupplier;
  private final Field2d field = new Field2d();

  private boolean calibrated;
  private Source appliedSource = Source.NONE;
  private Pose2d appliedPose = Pose2d.kZero;
  private String appliedAutoName = "";
  private String appliedAlliance = "Unknown";
  private String status = "Waiting for Disabled calibration";
  private double appliedTimestampSeconds = Double.NaN;

  public StartPoseCalibration(
      Supplier<Pose2d> currentPoseSupplier,
      Supplier<ChassisSpeeds> speedsSupplier,
      Consumer<Pose2d> poseResetter,
      Supplier<Optional<VisionSeedEstimate>> visionSeedSupplier,
      Supplier<Optional<AutoStartPose>> autoStartSupplier,
      Supplier<String> selectedAutoNameSupplier) {
    this.currentPoseSupplier = currentPoseSupplier;
    this.speedsSupplier = speedsSupplier;
    this.poseResetter = poseResetter;
    this.visionSeedSupplier = visionSeedSupplier;
    this.autoStartSupplier = autoStartSupplier;
    this.selectedAutoNameSupplier = selectedAutoNameSupplier;
    SmartDashboard.putData(DASHBOARD_PREFIX + "Field", field);
  }

  public void update() {
    invalidateIfMatchContextChanged();
    publishDashboard();
  }

  public void applyBestFromDashboard() {
    apply(Request.BEST, false);
  }

  public void applyVisionFromDashboard() {
    apply(Request.VISION, false);
  }

  public void applyAutoFmsFromDashboard() {
    apply(Request.AUTO_FMS, false);
  }

  public void clearFromDashboard() {
    if (!DriverStation.isDisabled()) {
      status = "Clear blocked while robot is enabled";
      return;
    }
    calibrated = false;
    appliedSource = Source.NONE;
    appliedAutoName = "";
    appliedAlliance = "Unknown";
    appliedTimestampSeconds = Double.NaN;
    status = "Calibration cleared; odometry was not moved";
  }

  /** Applies a safe fallback before a PathPlanner auto begins. */
  public boolean prepareForAutonomous() {
    Optional<AutoStartPose> autoStart = autoStartSupplier.get();
    if (autoStart.isEmpty()) {
      status = "Selected auto has no path start; pose initialization is not required";
      return true;
    }
    if (calibrated && calibrationMatchesCurrentContext()) {
      status = "Using pre-match " + appliedSource + " calibration";
      return true;
    }

    Decision decision = apply(Request.BEST, true);
    if (!decision.allowed()) {
      status = "Autonomous blocked: " + decision.status();
    }
    return decision.allowed();
  }

  public boolean isCalibrated() {
    return calibrated;
  }

  public Source getAppliedSource() {
    return appliedSource;
  }

  public String getStatus() {
    return status;
  }

  private Decision apply(Request request, boolean autonomousStart) {
    boolean resetAllowed =
        DriverStation.isDisabled() || (autonomousStart && DriverStation.isAutonomous());
    Decision decision = evaluate(request, currentContext(resetAllowed));
    if (!decision.allowed()) {
      status = decision.status();
      return decision;
    }

    poseResetter.accept(decision.pose());
    calibrated = true;
    appliedSource = decision.source();
    appliedPose = decision.pose();
    appliedAutoName = selectedAutoNameSupplier.get();
    appliedAlliance = allianceName(DriverStation.getAlliance());
    appliedTimestampSeconds = Timer.getFPGATimestamp();
    status = decision.status();
    return decision;
  }

  private Context currentContext(boolean resetAllowed) {
    return new Context(
        resetAllowed,
        isStationary(speedsSupplier.get()),
        DriverStation.getAlliance(),
        autoStartSupplier.get(),
        visionSeedSupplier.get());
  }

  private void invalidateIfMatchContextChanged() {
    if (!calibrated || calibrationMatchesCurrentContext()) {
      return;
    }
    calibrated = false;
    status = "Alliance or selected auto changed; recalibration required";
  }

  private boolean calibrationMatchesCurrentContext() {
    return Objects.equals(appliedAutoName, selectedAutoNameSupplier.get())
        && Objects.equals(appliedAlliance, allianceName(DriverStation.getAlliance()));
  }

  private void publishDashboard() {
    Pose2d currentPose = currentPoseSupplier.get();
    ChassisSpeeds speeds = speedsSupplier.get();
    Optional<Alliance> alliance = DriverStation.getAlliance();
    Optional<AutoStartPose> autoStart = autoStartSupplier.get();
    Optional<VisionSeedEstimate> visionSeed = visionSeedSupplier.get();
    Optional<Pose2d> autoPose =
        autoStart.flatMap(start -> alliance.map(value -> alliancePose(start.bluePose(), value)));
    Context candidateContext =
        new Context(true, true, alliance, autoStart, visionSeed);
    Decision bestCandidate = evaluate(Request.BEST, candidateContext);
    Decision visionCandidate = evaluate(Request.VISION, candidateContext);
    boolean stationary = isStationary(speeds);
    boolean manualReady = DriverStation.isDisabled() && stationary && bestCandidate.allowed();

    field.setRobotPose(currentPose);
    field.getObject("AutoStart").setPoses(autoPose.map(List::of).orElseGet(List::of));
    field
        .getObject("VisionSeed")
        .setPoses(visionSeed.map(seed -> List.of(seed.pose())).orElseGet(List::of));
    field
        .getObject("AppliedStart")
        .setPoses(calibrated ? List.of(appliedPose) : List.of());

    SmartDashboard.putBoolean(DASHBOARD_PREFIX + "Ready", manualReady);
    SmartDashboard.putBoolean(DASHBOARD_PREFIX + "Calibrated", calibrated);
    SmartDashboard.putString(DASHBOARD_PREFIX + "Source", appliedSource.name());
    SmartDashboard.putString(DASHBOARD_PREFIX + "Status", status);
    SmartDashboard.putBoolean(DASHBOARD_PREFIX + "Stationary", stationary);
    SmartDashboard.putBoolean(DASHBOARD_PREFIX + "FMSAttached", DriverStation.isFMSAttached());
    SmartDashboard.putString(DASHBOARD_PREFIX + "Alliance", allianceName(alliance));
    SmartDashboard.putNumber(
        DASHBOARD_PREFIX + "Station", DriverStation.getLocation().orElse(0));
    SmartDashboard.putString(DASHBOARD_PREFIX + "Event", DriverStation.getEventName());
    SmartDashboard.putString(
        DASHBOARD_PREFIX + "Match",
        DriverStation.getMatchType().name() + " " + DriverStation.getMatchNumber());
    SmartDashboard.putString(
        DASHBOARD_PREFIX + "SelectedAuto", selectedAutoNameSupplier.get());
    SmartDashboard.putBoolean(DASHBOARD_PREFIX + "AutoPoseAvailable", autoPose.isPresent());
    publishPose("AutoPose", autoPose.orElse(Pose2d.kZero), autoPose.isPresent());

    SmartDashboard.putBoolean(DASHBOARD_PREFIX + "VisionStable", visionSeed.isPresent());
    SmartDashboard.putBoolean(DASHBOARD_PREFIX + "VisionCompatible", visionCandidate.allowed());
    SmartDashboard.putNumber(
        DASHBOARD_PREFIX + "VisionSamples",
        visionSeed.map(VisionSeedEstimate::sampleCount).orElse(0));
    SmartDashboard.putNumber(
        DASHBOARD_PREFIX + "VisionMinimumTags",
        visionSeed.map(VisionSeedEstimate::minimumTagCount).orElse(0));
    SmartDashboard.putNumber(
        DASHBOARD_PREFIX + "VisionAgeMs",
        visionSeed
            .map(seed -> (Timer.getFPGATimestamp() - seed.latestTimestampSeconds()) * 1000.0)
            .orElse(Double.NaN));
    SmartDashboard.putString(
        DASHBOARD_PREFIX + "VisionCameras",
        visionSeed.map(VisionSeedEstimate::cameraNames).orElse(""));
    publishPose(
        "VisionPose",
        visionSeed.map(VisionSeedEstimate::pose).orElse(Pose2d.kZero),
        visionSeed.isPresent());

    double translationDelta =
        visionSeed.isPresent() && autoPose.isPresent()
            ? visionSeed
                .get()
                .pose()
                .getTranslation()
                .getDistance(autoPose.get().getTranslation())
            : Double.NaN;
    double headingDelta =
        visionSeed.isPresent() && autoPose.isPresent()
            ? Math.abs(
                visionSeed
                    .get()
                    .pose()
                    .getRotation()
                    .minus(autoPose.get().getRotation())
                    .getDegrees())
            : Double.NaN;
    SmartDashboard.putNumber(DASHBOARD_PREFIX + "VisionAutoDeltaMeters", translationDelta);
    SmartDashboard.putNumber(DASHBOARD_PREFIX + "VisionAutoDeltaDegrees", headingDelta);
    SmartDashboard.putString(DASHBOARD_PREFIX + "RecommendedSource", bestCandidate.source().name());
    SmartDashboard.putString(DASHBOARD_PREFIX + "Recommendation", bestCandidate.status());
    publishPose("CurrentPose", currentPose, true);
    publishPose("AppliedPose", appliedPose, calibrated);
    SmartDashboard.putNumber(
        DASHBOARD_PREFIX + "AppliedTimestampSeconds", appliedTimestampSeconds);
    publishAlerts(
        stationary,
        alliance,
        autoStart,
        visionSeed,
        visionCandidate,
        bestCandidate);
  }

  private static void publishPose(String key, Pose2d pose, boolean valid) {
    String prefix = DASHBOARD_PREFIX + key + "/";
    SmartDashboard.putBoolean(prefix + "Valid", valid);
    SmartDashboard.putNumber(prefix + "XMeters", valid ? pose.getX() : Double.NaN);
    SmartDashboard.putNumber(prefix + "YMeters", valid ? pose.getY() : Double.NaN);
    SmartDashboard.putNumber(
        prefix + "HeadingDegrees", valid ? pose.getRotation().getDegrees() : Double.NaN);
  }

  private void publishAlerts(
      boolean stationary,
      Optional<Alliance> alliance,
      Optional<AutoStartPose> autoStart,
      Optional<VisionSeedEstimate> visionSeed,
      Decision visionCandidate,
      Decision bestCandidate) {
    List<String> errors = new ArrayList<>();
    List<String> warnings = new ArrayList<>();
    List<String> infos = new ArrayList<>();
    if (!DriverStation.isDisabled()) {
      errors.add("Start-pose dashboard commands are locked while enabled");
    }
    if (!stationary) {
      errors.add("Robot must be stationary before pose reset");
    }
    if (autoStart.isPresent() && alliance.isEmpty()) {
      errors.add("Alliance is unknown; FMS/DS auto pose cannot be flipped safely");
    }
    if (visionSeed.isEmpty()) {
      warnings.add("No stable multi-tag vision seed");
    } else if (!visionCandidate.allowed()) {
      warnings.add(visionCandidate.status());
    }
    if (!calibrated && autoStart.isPresent()) {
      warnings.add("Selected path start has not been calibrated");
    }
    infos.add("Recommended: " + bestCandidate.status());
    infos.add("FMS supplies alliance/station; exact pose comes from vision or selected auto");
    SmartDashboard.putStringArray(
        DASHBOARD_PREFIX + "Alerts/errors", errors.toArray(String[]::new));
    SmartDashboard.putStringArray(
        DASHBOARD_PREFIX + "Alerts/warnings", warnings.toArray(String[]::new));
    SmartDashboard.putStringArray(
        DASHBOARD_PREFIX + "Alerts/infos", infos.toArray(String[]::new));
  }

  public static Decision evaluate(Request request, Context context) {
    if (!context.resetAllowed()) {
      return Decision.blocked("Pose reset is allowed only while Disabled or at autonomous init");
    }
    if (!context.stationary()) {
      return Decision.blocked("Robot is moving; stop before calibrating pose");
    }

    return switch (request) {
      case VISION -> evaluateVision(context);
      case AUTO_FMS -> evaluateAutoFms(context);
      case BEST -> {
        Decision visionDecision = evaluateVision(context);
        if (visionDecision.allowed()) {
          yield visionDecision;
        }
        Decision autoDecision = evaluateAutoFms(context);
        if (autoDecision.allowed()) {
          yield new Decision(
              true,
              autoDecision.source(),
              autoDecision.pose(),
              "Vision unavailable/rejected; applying selected auto start using alliance");
        }
        yield Decision.blocked(
            "No valid source: " + visionDecision.status() + "; " + autoDecision.status());
      }
    };
  }

  private static Decision evaluateVision(Context context) {
    if (context.visionSeed().isEmpty()) {
      return Decision.blocked("Stable multi-tag vision seed is unavailable");
    }
    Pose2d visionPose = context.visionSeed().get().pose();
    if (!isFinite(visionPose)) {
      return Decision.blocked("Vision seed contains non-finite coordinates");
    }
    if (context.autoStart().isPresent() && context.alliance().isEmpty()) {
      return Decision.blocked("Alliance is unknown; vision cannot be checked against selected auto");
    }

    Optional<Pose2d> expectedAutoPose =
        context
            .autoStart()
            .flatMap(start -> context.alliance().map(alliance -> alliancePose(start.bluePose(), alliance)));
    if (expectedAutoPose.isPresent()) {
      double translationDelta =
          visionPose.getTranslation().getDistance(expectedAutoPose.get().getTranslation());
      double headingDelta =
          Math.abs(visionPose.getRotation().minus(expectedAutoPose.get().getRotation()).getDegrees());
      if (translationDelta > MAX_VISION_TO_AUTO_TRANSLATION_DELTA_METERS
          || headingDelta > MAX_VISION_TO_AUTO_HEADING_DELTA_DEGREES) {
        return Decision.blocked(
            String.format(
                java.util.Locale.US,
                "Vision disagrees with selected auto by %.2fm / %.1fdeg",
                translationDelta,
                headingDelta));
      }
    }
    return new Decision(
        true,
        Source.VISION_MULTI_TAG,
        visionPose,
        "Applying stable multi-tag vision start pose");
  }

  private static Decision evaluateAutoFms(Context context) {
    if (context.autoStart().isEmpty()) {
      return Decision.blocked("Selected auto has no starting pose");
    }
    if (context.alliance().isEmpty()) {
      return Decision.blocked("Alliance is unknown");
    }
    Pose2d pose =
        alliancePose(context.autoStart().get().bluePose(), context.alliance().get());
    if (!isFinite(pose)) {
      return Decision.blocked("Selected auto start contains non-finite coordinates");
    }
    return new Decision(
        true,
        Source.AUTO_FMS,
        pose,
        "Applying selected auto start using " + context.alliance().get().name() + " alliance");
  }

  public static Pose2d alliancePose(Pose2d bluePose, Alliance alliance) {
    return alliance == Alliance.Red ? FlippingUtil.flipFieldPose(bluePose) : bluePose;
  }

  public static boolean isStationary(ChassisSpeeds speeds) {
    return Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond)
            <= MAX_STATIONARY_LINEAR_SPEED_METERS_PER_SECOND
        && Math.abs(speeds.omegaRadiansPerSecond)
            <= MAX_STATIONARY_ANGULAR_SPEED_RADIANS_PER_SECOND;
  }

  private static boolean isFinite(Pose2d pose) {
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians());
  }

  private static String allianceName(Optional<Alliance> alliance) {
    return alliance.map(Enum::name).orElse("Unknown");
  }
}
