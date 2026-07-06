package frc.robot.tuning;

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;
import edu.wpi.first.wpilibj.DriverStation;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.URLDecoder;
import java.nio.charset.StandardCharsets;
import java.nio.file.DirectoryStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.Executors;
import java.util.function.Function;

public class SwervePidTuningService {
  private static final int HTTP_PORT = 5800;
  private static final double DEFAULT_DRIVE_VELOCITY_RPS = 0.35;
  private static final double DEFAULT_TURN_SWEEP_AMPLITUDE_ROTATIONS = 0.20;
  private static final double MAX_ABS_DRIVE_VELOCITY_RPS = 5.00;
  private static final double MAX_ABS_TURN_SWEEP_AMPLITUDE_ROTATIONS = 2.50;
  private static final double DEFAULT_CHARACTERIZATION_MAX_VOLTS = 2.00;
  private static final double MAX_ABS_CHARACTERIZATION_VOLTS = 4.00;
  private static final double CHARACTERIZATION_RAMP_RATE_VOLTS_PER_SECOND = 0.25;
  private static final double TURN_SWEEP_PERIOD_SECONDS = 3.0;
  private static final double DRIVE_SWEEP_PERIOD_SECONDS = 8.0;
  private static final Path ROBORIO_SAVE_PATH = Paths.get("/home/lvuser/pid-tuning-latest.json");
  private static final Path ROBORIO_INDEX_PATH = Paths.get("/home/lvuser/deploy/pid-tuner/index.html");
  private static final Path ROBORIO_DEPLOY_PATH = Paths.get("/home/lvuser/deploy");
  private static final Path DESKTOP_INDEX_PATH = Paths.get("src/main/deploy/pid-tuner/index.html");
  private static final Path DESKTOP_DEPLOY_PATH = Paths.get("src/main/deploy");

  private final Function<TuningMotorTarget, PidTuningTelemetry> telemetrySupplier;
  private final EnumMap<TuningMotorTarget, PidGains> baselineGains =
      new EnumMap<>(TuningMotorTarget.class);
  private final EnumMap<TuningMotorTarget, PidGains> activeGains =
      new EnumMap<>(TuningMotorTarget.class);
  private final EnumMap<TuningMotorTarget, TuningStepPlanner> planners =
      new EnumMap<>(TuningMotorTarget.class);
  private final EnumMap<TuningMotorTarget, DriveFeedforwardCharacterization>
      driveCharacterizations = new EnumMap<>(TuningMotorTarget.class);

  private HttpServer server;
  private TuningMotorTarget selectedTarget = TuningMotorTarget.LF_TURN;
  private TuningOutputMode outputMode = TuningOutputMode.SINGLE_MOTOR;
  private boolean outputRequested;
  private boolean capturePending;
  private boolean lastDeadmanEnabled;
  private boolean lastOutputApplied;
  private double turnSweepAmplitudeRotations = DEFAULT_TURN_SWEEP_AMPLITUDE_ROTATIONS;
  private double turnCenterPositionRotations;
  private double driveVelocityAmplitudeRps = DEFAULT_DRIVE_VELOCITY_RPS;
  private double characterizationMaxVolts = DEFAULT_CHARACTERIZATION_MAX_VOLTS;
  private double sweepStartTimeSeconds;
  private double lastTestReference;
  private long gainsVersion;
  private String statusMessage = "PID tuner ready";

  public SwervePidTuningService(
      Map<TuningMotorTarget, PidGains> initialGains,
      Function<TuningMotorTarget, PidTuningTelemetry> telemetrySupplier) {
    this.telemetrySupplier = telemetrySupplier;
    for (TuningMotorTarget target : TuningMotorTarget.values()) {
      PidGains gains = initialGains.get(target);
      if (gains == null) {
        gains = new PidGains(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
      }
      baselineGains.put(target, gains);
      activeGains.put(target, gains);
      planners.put(target, new TuningStepPlanner(target, gains));
      if (target.isDriveMotor()) {
        driveCharacterizations.put(target, new DriveFeedforwardCharacterization());
      }
    }
  }

  public synchronized void start() {
    if (server != null) {
      return;
    }

    try {
      server = HttpServer.create(new InetSocketAddress(HTTP_PORT), 0);
      server.createContext("/", this::handleIndex);
      server.createContext("/api/state", this::handleState);
      server.createContext("/api/select", this::handleSelect);
      server.createContext("/api/mode", this::handleMode);
      server.createContext("/api/gains", this::handleGains);
      server.createContext("/api/sweep", this::handleSweep);
      server.createContext("/api/start", this::handleStartOutput);
      server.createContext("/api/feedback", this::handleFeedback);
      server.createContext("/api/stop", this::handleStopOutput);
      server.createContext("/api/apply-characterization", this::handleApplyCharacterization);
      server.createContext("/api/clear-characterization", this::handleClearCharacterization);
      server.createContext("/api/save", this::handleSave);
      server.setExecutor(
          Executors.newSingleThreadExecutor(
              runnable -> {
                Thread thread = new Thread(runnable, "Swerve PID Tuner HTTP");
                thread.setDaemon(true);
                return thread;
              }));
      server.start();
      statusMessage = "PID tuner listening on port " + HTTP_PORT;
    } catch (IOException exception) {
      statusMessage = "Failed to start PID tuner: " + exception.getMessage();
      DriverStation.reportWarning(statusMessage, false);
    }
  }

  public synchronized void updateSafetySnapshot(boolean deadmanEnabled) {
    lastDeadmanEnabled = deadmanEnabled;
  }

  public synchronized boolean isOutputRequested() {
    return outputRequested
        && (outputMode.isDriveCharacterization() || !planners.get(selectedTarget).hasMechanicalHold());
  }

  public synchronized TuningMotorTarget selectedTarget() {
    return selectedTarget;
  }

  public synchronized TuningOutputMode outputMode() {
    return outputMode;
  }

  public synchronized PidGains selectedGains() {
    return activeGains.get(selectedTarget);
  }

  public synchronized PidGains gainsFor(TuningMotorTarget target) {
    return activeGains.get(target);
  }

  public synchronized long gainsVersion() {
    return gainsVersion;
  }

  public synchronized boolean isCapturePending() {
    return capturePending;
  }

  public synchronized void captureTurnCenter(double currentPositionRotations, double nowSeconds) {
    turnCenterPositionRotations = currentPositionRotations;
    sweepStartTimeSeconds = nowSeconds;
    capturePending = false;
  }

  public synchronized void markSetpointCaptured(double nowSeconds) {
    sweepStartTimeSeconds = nowSeconds;
    capturePending = false;
  }

  public synchronized double turnTargetPositionRotations(double nowSeconds) {
    lastTestReference =
        turnCenterPositionRotations
            + turnSweepAmplitudeRotations * triangleWave(nowSeconds - sweepStartTimeSeconds);
    return lastTestReference;
  }

  public synchronized double driveVelocitySetpointRps(double nowSeconds) {
    lastTestReference =
        driveVelocityAmplitudeRps * sineWave(nowSeconds - sweepStartTimeSeconds);
    return lastTestReference;
  }

  public synchronized double driveCharacterizationVoltage(double nowSeconds) {
    double elapsedSeconds = Math.max(0.0, nowSeconds - sweepStartTimeSeconds);
    lastTestReference =
        Math.min(characterizationMaxVolts, elapsedSeconds * CHARACTERIZATION_RAMP_RATE_VOLTS_PER_SECOND);
    return lastTestReference;
  }

  public synchronized void recordDriveCharacterizationSample(
      TuningMotorTarget target, double volts, double velocityRotationsPerSecond) {
    DriveFeedforwardCharacterization characterization = driveCharacterizations.get(target);
    if (characterization != null && outputMode.isDriveCharacterization() && outputRequested) {
      characterization.addSample(volts, velocityRotationsPerSecond);
    }
  }

  public synchronized void markControlApplied(boolean applied, String message) {
    lastOutputApplied = applied;
    statusMessage = message;
  }

  public synchronized void stopOutput(String message) {
    outputRequested = false;
    capturePending = true;
    lastOutputApplied = false;
    statusMessage = message;
  }

  public synchronized Map<TuningMotorTarget, PidGains> baselineGains() {
    return new EnumMap<>(baselineGains);
  }

  private void handleIndex(HttpExchange exchange) throws IOException {
    if (!"GET".equals(exchange.getRequestMethod())) {
      sendText(exchange, 405, "Method not allowed", "text/plain; charset=utf-8");
      return;
    }

    Map<String, String> query = parseForm(exchange.getRequestURI().getRawQuery());
    if ("json".equalsIgnoreCase(query.get("format"))) {
      sendJson(exchange, 200, elasticLayoutListJson());
      return;
    }

    Path jsonPath = resolveElasticLayoutJson(exchange.getRequestURI().getRawPath());
    if (jsonPath != null) {
      if (Files.exists(jsonPath) && Files.isRegularFile(jsonPath)) {
        sendBytes(exchange, 200, Files.readAllBytes(jsonPath), "application/json; charset=utf-8");
      } else {
        sendText(exchange, 404, "Layout JSON not found", "text/plain; charset=utf-8");
      }
      return;
    }

    Path indexPath = Files.exists(ROBORIO_INDEX_PATH) ? ROBORIO_INDEX_PATH : DESKTOP_INDEX_PATH;
    if (Files.exists(indexPath)) {
      byte[] body = Files.readAllBytes(indexPath);
      sendBytes(exchange, 200, body, "text/html; charset=utf-8");
      return;
    }

    sendText(
        exchange,
        200,
        "<!doctype html><title>PID Tuner</title><h1>PID tuner page not deployed</h1>",
        "text/html; charset=utf-8");
  }

  private void handleState(HttpExchange exchange) throws IOException {
    if (!"GET".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }
    sendJson(exchange, 200, stateJson());
  }

  private void handleSelect(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }

    Map<String, String> form = readForm(exchange);
    TuningMotorTarget target = parseTarget(form.get("target"));
    synchronized (this) {
      selectedTarget = target;
      sanitizeOutputModeForSelectedTarget();
      outputRequested = false;
      capturePending = true;
      lastOutputApplied = false;
      statusMessage = "Selected " + target.label();
    }
    sendJson(exchange, 200, stateJson());
  }

  private void handleMode(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }

    Map<String, String> form = readForm(exchange);
    synchronized (this) {
      outputMode = parseOutputMode(form.get("mode"));
      sanitizeOutputModeForSelectedTarget();
      outputRequested = false;
      capturePending = true;
      lastOutputApplied = false;
      statusMessage = "Output mode set to " + outputMode.label();
    }
    sendJson(exchange, 200, stateJson());
  }

  private void handleGains(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }

    Map<String, String> form = readForm(exchange);
    synchronized (this) {
      PidGains current = activeGains.get(selectedTarget);
      PidGains next =
          new PidGains(
              readDouble(form, "kP", current.kP()),
              readDouble(form, "kI", current.kI()),
              readDouble(form, "kD", current.kD()),
              readDouble(form, "kS", current.kS()),
              readDouble(form, "kV", current.kV()),
              readDouble(form, "kA", current.kA()))
              .clampedToLimits();
      activeGains.put(selectedTarget, next);
      planners.get(selectedTarget).reset(next);
      gainsVersion++;
      statusMessage = "Manual gains updated for " + selectedTarget.label();
    }
    sendJson(exchange, 200, stateJson());
  }

  private void handleStartOutput(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }

    Map<String, String> form = readForm(exchange);
    synchronized (this) {
      outputMode = parseOutputMode(form.get("mode"), outputMode);
      sanitizeOutputModeForSelectedTarget();
      updateSweepAmplitude(readDouble(form, "testSetpoint", currentSweepAmplitude()));

      if (outputMode.isDriveCharacterization()) {
        clearDriveCharacterizationSamples();
      } else {
        PidGains candidate = planners.get(selectedTarget).beginCandidate();
        activeGains.put(selectedTarget, candidate);
        gainsVersion++;
      }
      outputRequested = true;
      capturePending = true;
      lastOutputApplied = false;
      statusMessage = "Output armed for " + selectedTarget.label();
    }
    sendJson(exchange, 200, stateJson());
  }

  private void handleSweep(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }

    Map<String, String> form = readForm(exchange);
    synchronized (this) {
      outputMode = parseOutputMode(form.get("mode"), outputMode);
      sanitizeOutputModeForSelectedTarget();
      updateSweepAmplitude(readDouble(form, "testSetpoint", currentSweepAmplitude()));
      statusMessage =
          "Sweep amplitude updated for "
              + selectedTarget.label()
              + " to "
              + format(currentSweepAmplitude())
              + " "
              + currentSweepUnit();
    }
    sendJson(exchange, 200, stateJson());
  }

  private void handleFeedback(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }

    Map<String, String> form = readForm(exchange);
    TuningFeedback feedback = parseFeedback(form.get("feedback"));
    synchronized (this) {
      if (outputMode.isDriveCharacterization()) {
        statusMessage = "Feedback is ignored during FB characterization";
      } else {
        PidGains candidate = planners.get(selectedTarget).applyFeedback(feedback);
        activeGains.put(selectedTarget, candidate);
        gainsVersion++;
        if (feedback == TuningFeedback.MECHANICAL_GEARING) {
          outputRequested = false;
          capturePending = true;
          lastOutputApplied = false;
        }
        statusMessage = planners.get(selectedTarget).recommendation();
      }
    }
    sendJson(exchange, 200, stateJson());
  }

  private void handleStopOutput(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }
    stopOutput("Stopped from PID tuner page");
    sendJson(exchange, 200, stateJson());
  }

  private void handleApplyCharacterization(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }

    synchronized (this) {
      int appliedCount = 0;
      DriveFeedforwardCharacterization.Result average = averageDriveCharacterizationResult();
      for (TuningMotorTarget target : TuningMotorTarget.values()) {
        if (!target.isDriveMotor()) {
          continue;
        }
        DriveFeedforwardCharacterization.Result result =
            driveCharacterizations.get(target).calculate();
        if (!result.valid() && average.valid()) {
          result = average;
        }
        if (!result.valid()) {
          continue;
        }
        PidGains current = activeGains.get(target);
        PidGains next =
            new PidGains(current.kP(), current.kI(), current.kD(), result.kS(), result.kV(), current.kA());
        activeGains.put(target, next);
        planners.get(target).reset(next);
        appliedCount++;
      }
      if (appliedCount > 0) {
        gainsVersion++;
        statusMessage = "Applied characterized kS/kV to " + appliedCount + " FB motors";
      } else {
        statusMessage = "No valid FB characterization result to apply yet";
      }
    }
    sendJson(exchange, 200, stateJson());
  }

  private void handleClearCharacterization(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }

    synchronized (this) {
      clearDriveCharacterizationSamples();
      statusMessage = "FB characterization samples cleared";
    }
    sendJson(exchange, 200, stateJson());
  }

  private void handleSave(HttpExchange exchange) throws IOException {
    if (!"POST".equals(exchange.getRequestMethod())) {
      sendJson(exchange, 405, "{\"error\":\"Method not allowed\"}");
      return;
    }

    String json = saveJson();
    try {
      Path parent = ROBORIO_SAVE_PATH.getParent();
      if (parent != null) {
        Files.createDirectories(parent);
      }
      Files.writeString(ROBORIO_SAVE_PATH, json, StandardCharsets.UTF_8);
      synchronized (this) {
        statusMessage = "Saved to " + ROBORIO_SAVE_PATH;
      }
      sendJson(exchange, 200, stateJson());
    } catch (IOException exception) {
      sendJson(
          exchange,
          500,
          "{\"error\":\""
              + escapeJson("Save failed: " + exception.getMessage())
              + "\",\"state\":"
              + stateJson()
              + "}");
    }
  }

  private String stateJson() {
    TuningMotorTarget telemetryTarget;
    EnumMap<TuningMotorTarget, PidTuningTelemetry> driveTelemetry =
        new EnumMap<>(TuningMotorTarget.class);
    synchronized (this) {
      telemetryTarget = selectedTarget;
    }
    PidTuningTelemetry telemetry = telemetrySupplier.apply(telemetryTarget);
    for (TuningMotorTarget target : TuningMotorTarget.values()) {
      if (target.isDriveMotor()) {
        driveTelemetry.put(target, telemetrySupplier.apply(target));
      }
    }
    synchronized (this) {
      TuningStepPlanner planner = planners.get(selectedTarget);
      boolean testMode = DriverStation.isTest();
      boolean enabled = DriverStation.isEnabled();
      boolean canOutput =
          testMode
              && enabled
              && lastDeadmanEnabled
              && outputRequested
              && (outputMode.isDriveCharacterization() || !planner.hasMechanicalHold());

      return "{"
          + "\"selected\":\""
          + selectedTarget.name()
          + "\","
          + "\"selectedLabel\":\""
          + escapeJson(selectedTarget.label())
          + "\","
          + "\"outputMode\":\""
          + outputMode.name()
          + "\","
          + "\"outputModeLabel\":\""
          + escapeJson(outputMode.label())
          + "\","
          + "\"outputRequested\":"
          + outputRequested
          + ","
          + "\"outputApplied\":"
          + lastOutputApplied
          + ","
          + "\"canOutput\":"
          + canOutput
          + ","
          + "\"deadman\":"
          + lastDeadmanEnabled
          + ","
          + "\"driverStationMode\":\""
          + driverStationMode()
          + "\","
          + "\"enabled\":"
          + enabled
          + ","
          + "\"testMode\":"
          + testMode
          + ","
          + "\"capturePending\":"
          + capturePending
          + ","
          + "\"testSetpoint\":"
          + format(currentSweepAmplitude())
          + ","
          + "\"testSetpointUnit\":\""
          + currentSweepUnit()
          + "\","
          + "\"testSetpointMax\":"
          + format(currentSweepMax())
          + ","
          + "\"testReference\":"
          + format(lastTestReference)
          + ","
          + "\"turnCenterPositionRotations\":"
          + format(turnCenterPositionRotations)
          + ","
          + "\"characterizationRampRateVoltsPerSecond\":"
          + format(CHARACTERIZATION_RAMP_RATE_VOLTS_PER_SECOND)
          + ","
          + "\"gainsVersion\":"
          + gainsVersion
          + ","
          + "\"status\":\""
          + escapeJson(statusMessage)
          + "\","
          + "\"currentParameter\":\""
          + planner.currentParameterName()
          + "\","
          + "\"recommendation\":\""
          + escapeJson(planner.recommendation())
          + "\","
          + "\"mechanicalHold\":"
          + planner.hasMechanicalHold()
          + ","
          + "\"targets\":"
          + targetsJson()
          + ","
          + "\"outputModes\":"
          + outputModesJson()
          + ","
          + "\"gains\":"
          + gainsJson()
          + ","
          + "\"selectedGains\":"
          + activeGains.get(selectedTarget).toJson()
          + ","
          + "\"gainLimits\":"
          + gainLimitsJson()
          + ","
          + "\"bestGains\":"
          + planner.best().toJson()
          + ","
          + "\"history\":"
          + planner.historyJson()
          + ","
          + "\"telemetry\":"
          + telemetry.toJson()
          + ","
          + "\"driveTelemetry\":"
          + driveTelemetryJson(driveTelemetry)
          + ","
          + "\"driveCharacterization\":"
          + driveCharacterizationJson()
          + ","
          + "\"javaSnippet\":\""
          + escapeJson(javaSnippet())
          + "\""
          + "}";
    }
  }

  private synchronized String saveJson() {
    return "{"
        + "\"savedAtMillis\":"
        + System.currentTimeMillis()
        + ","
        + "\"selected\":\""
        + selectedTarget.name()
        + "\","
        + "\"gains\":"
        + gainsJson()
        + ","
        + "\"driveCharacterization\":"
        + driveCharacterizationJson()
        + ","
        + "\"javaSnippet\":\""
        + escapeJson(javaSnippet())
        + "\""
        + "}";
  }

  private synchronized String javaSnippet() {
    StringBuilder builder = new StringBuilder();
    for (TuningMotorTarget target : TuningMotorTarget.values()) {
      String helper = target.isTurnMotor() ? "steerGains" : "driveGains";
      builder
          .append("public static final Slot0Configs ")
          .append(target.javaConstantName())
          .append(" = ")
          .append(helper)
          .append('(')
          .append(activeGains.get(target).toJavaArgs())
          .append(");\n");
    }
    return builder.toString();
  }

  private synchronized String targetsJson() {
    StringBuilder builder = new StringBuilder("[");
    boolean first = true;
    for (TuningMotorTarget target : TuningMotorTarget.values()) {
      if (!first) {
        builder.append(',');
      }
      first = false;
      builder
          .append("{\"id\":\"")
          .append(target.name())
          .append("\",\"label\":\"")
          .append(escapeJson(target.label()))
          .append("\",\"displayName\":\"")
          .append(escapeJson(target.displayName()))
          .append("\",\"canId\":")
          .append(target.canId())
          .append(",\"driveMotor\":")
          .append(target.isDriveMotor())
          .append('}');
    }
    return builder.append(']').toString();
  }

  private synchronized String outputModesJson() {
    StringBuilder builder = new StringBuilder("[");
    boolean first = true;
    for (TuningOutputMode mode : TuningOutputMode.values()) {
      if (!first) {
        builder.append(',');
      }
      first = false;
      builder
          .append("{\"id\":\"")
          .append(mode.name())
          .append("\",\"label\":\"")
          .append(escapeJson(mode.label()))
          .append("\",\"requiresDrive\":")
          .append(mode.usesAllDriveMotors())
          .append('}');
    }
    return builder.append(']').toString();
  }

  private synchronized String gainsJson() {
    StringBuilder builder = new StringBuilder("{");
    boolean first = true;
    for (TuningMotorTarget target : TuningMotorTarget.values()) {
      if (!first) {
        builder.append(',');
      }
      first = false;
      builder.append('"').append(target.name()).append("\":").append(activeGains.get(target).toJson());
    }
    return builder.append('}').toString();
  }

  private static String gainLimitsJson() {
    StringBuilder builder = new StringBuilder("{");
    boolean first = true;
    for (PidGainParameter parameter : PidGainParameter.values()) {
      if (!first) {
        builder.append(',');
      }
      first = false;
      builder
          .append('"')
          .append(parameter.jsonKey())
          .append("\":{\"min\":0.0,\"max\":")
          .append(format(parameter.max()))
          .append(",\"step\":")
          .append(format(parameter.sliderStep()))
          .append(",\"digits\":")
          .append(parameter.displayDigits())
          .append('}');
    }
    return builder.append('}').toString();
  }

  private String driveTelemetryJson(Map<TuningMotorTarget, PidTuningTelemetry> telemetry) {
    StringBuilder builder = new StringBuilder("{");
    boolean first = true;
    for (TuningMotorTarget target : TuningMotorTarget.values()) {
      if (!target.isDriveMotor()) {
        continue;
      }
      if (!first) {
        builder.append(',');
      }
      first = false;
      builder.append('"').append(target.name()).append("\":").append(telemetry.get(target).toJson());
    }
    return builder.append('}').toString();
  }

  private synchronized String driveCharacterizationJson() {
    StringBuilder builder = new StringBuilder("{\"motors\":{");
    boolean first = true;
    for (TuningMotorTarget target : TuningMotorTarget.values()) {
      if (!target.isDriveMotor()) {
        continue;
      }
      if (!first) {
        builder.append(',');
      }
      first = false;
      builder
          .append('"')
          .append(target.name())
          .append("\":")
          .append(driveCharacterizations.get(target).calculate().toJson());
    }
    DriveFeedforwardCharacterization.Result average = averageDriveCharacterizationResult();
    return builder.append("},\"average\":").append(average.toJson()).append('}').toString();
  }

  private static Map<String, String> readForm(HttpExchange exchange) throws IOException {
    try (InputStream inputStream = exchange.getRequestBody()) {
      String body = new String(inputStream.readAllBytes(), StandardCharsets.UTF_8);
      return parseForm(body);
    }
  }

  private static Map<String, String> parseForm(String body) {
    Map<String, String> form = new java.util.HashMap<>();
    if (body == null || body.isBlank()) {
      return form;
    }
    for (String pair : body.split("&")) {
      int equalsIndex = pair.indexOf('=');
      if (equalsIndex < 0) {
        form.put(decode(pair), "");
      } else {
        form.put(decode(pair.substring(0, equalsIndex)), decode(pair.substring(equalsIndex + 1)));
      }
    }
    return form;
  }

  private static TuningMotorTarget parseTarget(String value) {
    if (value == null) {
      return TuningMotorTarget.LF_TURN;
    }
    try {
      return TuningMotorTarget.valueOf(value);
    } catch (IllegalArgumentException exception) {
      return TuningMotorTarget.LF_TURN;
    }
  }

  private static TuningOutputMode parseOutputMode(String value) {
    return parseOutputMode(value, TuningOutputMode.SINGLE_MOTOR);
  }

  private static TuningOutputMode parseOutputMode(String value, TuningOutputMode fallback) {
    if (value == null) {
      return fallback;
    }
    try {
      return TuningOutputMode.valueOf(value);
    } catch (IllegalArgumentException exception) {
      return fallback;
    }
  }

  private static TuningFeedback parseFeedback(String value) {
    if (value == null) {
      return TuningFeedback.LARGER;
    }
    try {
      return TuningFeedback.valueOf(value);
    } catch (IllegalArgumentException exception) {
      return TuningFeedback.LARGER;
    }
  }

  private static double readDouble(Map<String, String> form, String key, double fallback) {
    String value = form.get(key);
    if (value == null || value.isBlank()) {
      return fallback;
    }
    try {
      return Double.parseDouble(value);
    } catch (NumberFormatException exception) {
      return fallback;
    }
  }

  private synchronized void sanitizeOutputModeForSelectedTarget() {
    if (selectedTarget.isTurnMotor() && outputMode.usesAllDriveMotors()) {
      outputMode = TuningOutputMode.SINGLE_MOTOR;
    }
  }

  private synchronized void clearDriveCharacterizationSamples() {
    for (DriveFeedforwardCharacterization characterization : driveCharacterizations.values()) {
      characterization.clear();
    }
  }

  private synchronized DriveFeedforwardCharacterization.Result averageDriveCharacterizationResult() {
    int validCount = 0;
    int sampleCount = 0;
    double sumKS = 0.0;
    double sumKV = 0.0;
    for (DriveFeedforwardCharacterization characterization : driveCharacterizations.values()) {
      DriveFeedforwardCharacterization.Result result = characterization.calculate();
      sampleCount += result.sampleCount();
      if (!result.valid()) {
        continue;
      }
      validCount++;
      sumKS += result.kS();
      sumKV += result.kV();
    }

    if (validCount == 0) {
      return new DriveFeedforwardCharacterization.Result(
          sampleCount, false, 0.0, 0.0, "No valid FB characterization yet");
    }
    return new DriveFeedforwardCharacterization.Result(
        sampleCount, true, sumKS / validCount, sumKV / validCount, "Average of " + validCount + " FB motors");
  }

  private static String driverStationMode() {
    if (DriverStation.isDisabled()) {
      return "Disabled";
    }
    if (DriverStation.isAutonomous()) {
      return "Autonomous";
    }
    if (DriverStation.isTeleop()) {
      return "Teleop";
    }
    if (DriverStation.isTest()) {
      return "Test";
    }
    return "Unknown";
  }

  private static String elasticLayoutListJson() throws IOException {
    Path deployPath = elasticDeployPath();
    List<String> fileNames = new ArrayList<>();

    if (Files.isDirectory(deployPath)) {
      try (DirectoryStream<Path> stream = Files.newDirectoryStream(deployPath, "*.json")) {
        for (Path path : stream) {
          if (Files.isRegularFile(path)) {
            fileNames.add(path.getFileName().toString());
          }
        }
      }
    }

    fileNames.sort(String::compareTo);
    StringBuilder builder = new StringBuilder("{\"files\":[");
    for (int i = 0; i < fileNames.size(); i++) {
      if (i > 0) {
        builder.append(',');
      }
      builder.append("{\"name\":\"").append(escapeJson(fileNames.get(i))).append("\"}");
    }
    return builder.append("]}").toString();
  }

  private static Path resolveElasticLayoutJson(String rawPath) {
    if (rawPath == null || rawPath.length() <= 1 || !rawPath.endsWith(".json")) {
      return null;
    }

    String fileName = decode(rawPath.substring(1));
    if (fileName.contains("/") || fileName.contains("\\") || !fileName.endsWith(".json")) {
      return null;
    }

    Path deployPath = elasticDeployPath().normalize();
    Path candidate = deployPath.resolve(fileName).normalize();
    if (!candidate.startsWith(deployPath)) {
      return null;
    }
    return candidate;
  }

  private static Path elasticDeployPath() {
    return Files.exists(ROBORIO_DEPLOY_PATH) ? ROBORIO_DEPLOY_PATH : DESKTOP_DEPLOY_PATH;
  }

  private static void sendJson(HttpExchange exchange, int code, String body) throws IOException {
    sendText(exchange, code, body, "application/json; charset=utf-8");
  }

  private static void sendText(HttpExchange exchange, int code, String body, String contentType)
      throws IOException {
    sendBytes(exchange, code, body.getBytes(StandardCharsets.UTF_8), contentType);
  }

  private static void sendBytes(HttpExchange exchange, int code, byte[] body, String contentType)
      throws IOException {
    exchange.getResponseHeaders().set("Content-Type", contentType);
    exchange.getResponseHeaders().set("Cache-Control", "no-store");
    exchange.sendResponseHeaders(code, body.length);
    try (OutputStream outputStream = exchange.getResponseBody()) {
      outputStream.write(body);
    }
  }

  private static String decode(String value) {
    return URLDecoder.decode(value.replace("+", "%2B"), StandardCharsets.UTF_8).replace("%2B", "+");
  }

  private static double clamp(double value, double min, double max) {
    return Math.max(min, Math.min(max, value));
  }

  private synchronized void updateSweepAmplitude(double requestedAmplitude) {
    if (outputMode.isDriveCharacterization()) {
      characterizationMaxVolts =
          Math.abs(
              clamp(
                  requestedAmplitude,
                  -MAX_ABS_CHARACTERIZATION_VOLTS,
                  MAX_ABS_CHARACTERIZATION_VOLTS));
      if (characterizationMaxVolts < 0.05) {
        characterizationMaxVolts = DEFAULT_CHARACTERIZATION_MAX_VOLTS;
      }
    } else if (selectedTarget.isDriveMotor()) {
      driveVelocityAmplitudeRps =
          Math.abs(
              clamp(
                  requestedAmplitude,
                  -MAX_ABS_DRIVE_VELOCITY_RPS,
                  MAX_ABS_DRIVE_VELOCITY_RPS));
      if (driveVelocityAmplitudeRps < 0.001) {
        driveVelocityAmplitudeRps = DEFAULT_DRIVE_VELOCITY_RPS;
      }
    } else {
      turnSweepAmplitudeRotations =
          Math.abs(
              clamp(
                  requestedAmplitude,
                  -MAX_ABS_TURN_SWEEP_AMPLITUDE_ROTATIONS,
                  MAX_ABS_TURN_SWEEP_AMPLITUDE_ROTATIONS));
      if (turnSweepAmplitudeRotations < 0.001) {
        turnSweepAmplitudeRotations = DEFAULT_TURN_SWEEP_AMPLITUDE_ROTATIONS;
      }
    }
  }

  private synchronized double currentSweepAmplitude() {
    if (outputMode.isDriveCharacterization()) {
      return characterizationMaxVolts;
    }
    return selectedTarget.isDriveMotor() ? driveVelocityAmplitudeRps : turnSweepAmplitudeRotations;
  }

  private synchronized double currentSweepMax() {
    if (outputMode.isDriveCharacterization()) {
      return MAX_ABS_CHARACTERIZATION_VOLTS;
    }
    return selectedTarget.isDriveMotor()
        ? MAX_ABS_DRIVE_VELOCITY_RPS
        : MAX_ABS_TURN_SWEEP_AMPLITUDE_ROTATIONS;
  }

  private synchronized String currentSweepUnit() {
    if (outputMode.isDriveCharacterization()) {
      return "V";
    }
    return selectedTarget.isDriveMotor() ? "rps" : "rot";
  }

  private static double triangleWave(double elapsedSeconds) {
    double phase = ((elapsedSeconds % TURN_SWEEP_PERIOD_SECONDS) + TURN_SWEEP_PERIOD_SECONDS)
        % TURN_SWEEP_PERIOD_SECONDS;
    double normalized = phase / TURN_SWEEP_PERIOD_SECONDS;
    if (normalized < 0.25) {
      return normalized * 4.0;
    }
    if (normalized < 0.75) {
      return 2.0 - normalized * 4.0;
    }
    return normalized * 4.0 - 4.0;
  }

  private static double sineWave(double elapsedSeconds) {
    double phase = ((elapsedSeconds % DRIVE_SWEEP_PERIOD_SECONDS) + DRIVE_SWEEP_PERIOD_SECONDS)
        % DRIVE_SWEEP_PERIOD_SECONDS;
    return Math.sin(2.0 * Math.PI * phase / DRIVE_SWEEP_PERIOD_SECONDS);
  }

  private static String format(double value) {
    return String.format(Locale.US, "%.9f", value);
  }

  private static String escapeJson(String value) {
    return value
        .replace("\\", "\\\\")
        .replace("\"", "\\\"")
        .replace("\n", "\\n")
        .replace("\r", "\\r");
  }
}
