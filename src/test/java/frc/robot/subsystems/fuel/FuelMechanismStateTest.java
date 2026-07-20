package frc.robot.subsystems.fuel;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.constants.CanIdConstants;
import frc.robot.constants.FuelMechanismConstants;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.Test;

class FuelMechanismStateTest {
  @Test
  void shooterCanIdsAndPowerRampMatchKnownHardware() {
    assertEquals(11, CanIdConstants.SHOOTER_S1);
    assertEquals(12, CanIdConstants.SHOOTER_S2);
    assertEquals(13, CanIdConstants.SHOOTER_S3);
    assertEquals(0.47, FuelMechanismConstants.SHOOTER_DUTY_CYCLE);
    assertEquals(-0.47, FuelMechanismConstants.SHOOTER_FORWARD_DUTY_CYCLE);
    assertEquals(0.47, FuelMechanismConstants.SHOOTER_REVERSE_DUTY_CYCLE);
    assertEquals(0.80, FuelMechanismConstants.SHOOTER_RAMP_TIME_SECONDS);
    assertEquals(2.0, FuelMechanismConstants.SHOOTER_FEED_DELAY_SECONDS);
    assertEquals(
        0.5875,
        FuelMechanismConstants.SHOOTER_DUTY_CYCLE
            / FuelMechanismConstants.SHOOTER_RAMP_TIME_SECONDS,
        1e-9);
  }

  @Test
  void shooterAnglePwmPortsAndEndpointCommandsMatchWiring() {
    assertEquals(8, FuelMechanismConstants.SHOOTER_ANGLE_LEFT_PWM_PORT);
    assertEquals(9, FuelMechanismConstants.SHOOTER_ANGLE_RIGHT_PWM_PORT);
    assertEquals(1000, FuelMechanismConstants.SHOOTER_ANGLE_MIN_PULSE_MICROSECONDS);
    assertEquals(2000, FuelMechanismConstants.SHOOTER_ANGLE_MAX_PULSE_MICROSECONDS);
    assertEquals(0.0, FuelMechanismConstants.SHOOTER_ANGLE_FULLY_RETRACTED_POSITION);
    assertEquals(1.0, FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION);
    assertEquals(0.10, FuelMechanismConstants.SHOOTER_ANGLE_JOG_RATE_PER_SECOND);
  }

  @Test
  void shooterAngleJogMovesInSmallStepsAndClampsAtEndpoints() {
    assertEquals(0.51, PwmShooterAngleIO.calculateNextPosition(0.50, 1.0, 0.10), 1e-9);
    assertEquals(0.49, PwmShooterAngleIO.calculateNextPosition(0.50, -1.0, 0.10), 1e-9);
    assertEquals(0.989, PwmShooterAngleIO.calculateNextPosition(0.979, 1.0, 0.10), 1e-9);
    assertEquals(0.0, PwmShooterAngleIO.calculateNextPosition(0.001, -1.0, 0.10), 1e-9);
    assertEquals(1000, PwmShooterAngleIO.pulseMicrosecondsForPosition(0.0));
    assertEquals(1500, PwmShooterAngleIO.pulseMicrosecondsForPosition(0.5));
    assertEquals(2000, PwmShooterAngleIO.pulseMicrosecondsForPosition(1.0));
    assertEquals(
        2000,
        PwmShooterAngleIO.pulseMicrosecondsForPosition(
            FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION));
  }

  @Test
  void shooterAngleAbsoluteEncoderCalibrationHandlesSignedValuesAndWraparound() {
    assertEquals(0.98, PwmShooterAngleIO.normalizeAbsoluteRotations(-0.02), 1e-9);
    assertEquals(0.02, PwmShooterAngleIO.normalizeAbsoluteRotations(1.02), 1e-9);
    assertEquals(
        0.78173828125,
        PwmShooterAngleIO.normalizeAbsoluteRotations(-0.21826171875),
        1e-12);
    assertEquals(
        0.04,
        PwmShooterAngleIO.calculateEncoderDeltaFromMinimumRotations(0.02, 0.98),
        1e-9);
    assertEquals(
        -0.04,
        PwmShooterAngleIO.calculateEncoderDeltaFromMinimumRotations(0.98, 0.02),
        1e-9);
  }

  @Test
  void shooterAngleEndpointCalibrationCalculatesMeasuredZeroToOnePosition() {
    double minimum = 0.7890625;
    double maximum = 0.836669921875;
    double midpoint = (minimum + maximum) / 2.0;

    assertTrue(
        PwmShooterAngleIO.isCalibrationSpanValid(
            PwmShooterAngleIO.calculateEncoderDeltaFromMinimumRotations(maximum, minimum)));
    assertEquals(
        0.0,
        PwmShooterAngleIO.calculateUnboundedCalibratedPosition(minimum, minimum, maximum),
        1e-9);
    assertEquals(
        0.5,
        PwmShooterAngleIO.calculateUnboundedCalibratedPosition(midpoint, minimum, maximum),
        1e-9);
    assertEquals(
        1.0,
        PwmShooterAngleIO.calculateUnboundedCalibratedPosition(maximum, minimum, maximum),
        1e-9);
  }

  @Test
  void shooterAngleEndpointCalibrationHandlesBothWraparoundDirections() {
    assertEquals(
        0.5,
        PwmShooterAngleIO.calculateUnboundedCalibratedPosition(0.02, 0.98, 0.06),
        1e-9);
    assertEquals(
        0.5,
        PwmShooterAngleIO.calculateUnboundedCalibratedPosition(0.98, 0.02, 0.94),
        1e-9);
    assertTrue(
        Double.isNaN(
            PwmShooterAngleIO.calculateUnboundedCalibratedPosition(0.2, 0.2, 0.2)));
  }

  @Test
  void shooterAngleMeasuredPositionSnapsEncoderNoiseAtEndpoints() {
    assertEquals(0.0, PwmShooterAngleIO.clampAndSnapCalibratedPosition(-0.02), 1e-9);
    assertEquals(0.0, PwmShooterAngleIO.clampAndSnapCalibratedPosition(0.005), 1e-9);
    assertEquals(0.5, PwmShooterAngleIO.clampAndSnapCalibratedPosition(0.5), 1e-9);
    assertEquals(1.0, PwmShooterAngleIO.clampAndSnapCalibratedPosition(0.995), 1e-9);
    assertEquals(1.0, PwmShooterAngleIO.clampAndSnapCalibratedPosition(1.02), 1e-9);
    assertEquals(0.0, PwmShooterAngleIO.scaleCalibratedFractionToPosition(0.0), 1e-9);
    assertEquals(0.5, PwmShooterAngleIO.scaleCalibratedFractionToPosition(0.5), 1e-9);
    assertEquals(1.0, PwmShooterAngleIO.scaleCalibratedFractionToPosition(1.0), 1e-9);
  }

  @Test
  void intakeAndFeederCanIdsAndPerformanceOutputsMatchWiring() {
    assertEquals(10, CanIdConstants.INTAKE);
    assertEquals(21, CanIdConstants.FEEDER_H);
    assertEquals(22, CanIdConstants.FEEDER_V);
    assertEquals(24, CanIdConstants.INTAKE_F);
    assertEquals(30, CanIdConstants.SHOOTER_ANGLE_ENCODER);
    assertEquals(1.00, FuelMechanismConstants.INTAKE_FORWARD_DUTY_CYCLE);
    assertEquals(-1.00, FuelMechanismConstants.INTAKE_REVERSE_DUTY_CYCLE);
    assertEquals(0.80, FuelMechanismConstants.INTAKE_RAMP_TIME_SECONDS);
    assertEquals(-1.0, FuelMechanismConstants.INTAKE_OUTPUT_SIGN);
    assertTrue(FuelMechanismConstants.INTAKE_ENABLE_FOC);
    assertEquals(45.0, FuelMechanismConstants.INTAKE_SUPPLY_CURRENT_LIMIT_AMPS);
    assertEquals(30.0, FuelMechanismConstants.INTAKE_SUPPLY_CURRENT_LOWER_LIMIT_AMPS);
    assertEquals(0.50, FuelMechanismConstants.INTAKE_SUPPLY_CURRENT_LOWER_TIME_SECONDS);
    assertEquals(60.0, FuelMechanismConstants.INTAKE_STATOR_CURRENT_LIMIT_AMPS);
    assertEquals(0.05, FuelMechanismConstants.INTAKE_F_DEPLOY_DUTY_CYCLE);
    assertEquals(-0.05, FuelMechanismConstants.INTAKE_F_RETRACT_DUTY_CYCLE);
    assertEquals(1.0, FuelMechanismConstants.INTAKE_F_OUTPUT_SIGN);
    assertTrue(FuelMechanismConstants.INTAKE_F_ENABLE_FOC);
    assertEquals(1.00, FuelMechanismConstants.FEEDER_FORWARD_DUTY_CYCLE);
    assertEquals(-1.00, FuelMechanismConstants.FEEDER_REVERSE_DUTY_CYCLE);
    assertEquals(0.10, FuelMechanismConstants.FEEDER_V_RAMP_START_DUTY_CYCLE);
    assertEquals(0.40, FuelMechanismConstants.FEEDER_V_RAMP_MIDDLE_DUTY_CYCLE);
    assertEquals(1.00, FuelMechanismConstants.FEEDER_V_RAMP_FINAL_DUTY_CYCLE);
    assertEquals(0.30, FuelMechanismConstants.FEEDER_V_RAMP_STAGE_SECONDS);
    assertEquals(0.30, FuelMechanismConstants.FEEDER_H_JAM_CLEAR_DUTY_CYCLE);
    assertEquals(1.0, FuelMechanismConstants.FEEDER_H_JAM_CLEAR_PERIOD_SECONDS);
    assertEquals(0.50, FuelMechanismConstants.FEEDER_V_PULSE_DUTY_CYCLE);
    assertEquals(0.35, FuelMechanismConstants.FEEDER_V_PULSE_SECONDS);
    assertEquals(1.0, FuelMechanismConstants.FEEDER_H_OUTPUT_SIGN);
    assertEquals(-1.0, FuelMechanismConstants.FEEDER_V_OUTPUT_SIGN);
    assertTrue(FuelMechanismConstants.FEEDER_ENABLE_FOC);
    assertEquals(45.0, FuelMechanismConstants.FEEDER_SUPPLY_CURRENT_LIMIT_AMPS);
    assertEquals(30.0, FuelMechanismConstants.FEEDER_SUPPLY_CURRENT_LOWER_LIMIT_AMPS);
    assertEquals(0.50, FuelMechanismConstants.FEEDER_SUPPLY_CURRENT_LOWER_TIME_SECONDS);
    assertEquals(60.0, FuelMechanismConstants.FEEDER_STATOR_CURRENT_LIMIT_AMPS);
  }

  @Test
  void intakeToggleStartsAndStops() {
    RecordingIntakeIO io = new RecordingIntakeIO();
    FuelIntakeSubsystem intake = new FuelIntakeSubsystem(io);

    intake.toggleIntake();
    assertEquals(FuelIntakeSubsystem.Mode.INTAKING, intake.getMode());
    assertEquals("forward", io.output);

    intake.toggleIntake();
    assertEquals(FuelIntakeSubsystem.Mode.STOPPED, intake.getMode());
    assertEquals("stopped", io.output);
  }

  @Test
  void disconnectedIntakeKeepsToggleLogicWithoutProducingOutput() {
    IntakeIO.Disconnected io =
        new IntakeIO.Disconnected("DISABLED - burned motor removed from CAN");
    FuelIntakeSubsystem intake = new FuelIntakeSubsystem(io);

    intake.toggleIntake();

    assertEquals(FuelIntakeSubsystem.Mode.INTAKING, intake.getMode());
    assertTrue(intake.isIntakeLatched());
    assertFalse(io.isHardwareBound());
    assertFalse(io.isConnected());
    assertEquals(0.0, io.getAppliedDutyCycle());
    assertEquals("DISABLED - burned motor removed from CAN", io.getHardwareStatus());
  }

  @Test
  void intakeEjectingRunsOutwardClearsLatchAndStopsOnRelease() {
    RecordingIntakeIO io = new RecordingIntakeIO();
    FuelIntakeSubsystem intake = new FuelIntakeSubsystem(io);

    intake.toggleIntake();
    assertTrue(intake.isIntakeLatched());

    intake.beginEjecting();
    assertEquals(FuelIntakeSubsystem.Mode.EJECTING, intake.getMode());
    assertFalse(intake.isIntakeLatched());
    assertTrue(intake.isEjectingFuel());
    assertEquals("reverse", io.output);

    intake.endEjecting();
    assertEquals(FuelIntakeSubsystem.Mode.STOPPED, intake.getMode());
    assertEquals("stopped", io.output);
  }

  @Test
  void releasingSafetyTriggerStopsAndClearsLatchedIntake() {
    boolean[] safetyHeld = {true};
    RecordingIntakeIO io = new RecordingIntakeIO();
    FuelIntakeSubsystem intake = new FuelIntakeSubsystem(io, () -> safetyHeld[0]);

    intake.toggleIntake();
    assertTrue(intake.isIntakeLatched());

    safetyHeld[0] = false;
    intake.periodic();

    assertEquals(FuelIntakeSubsystem.Mode.STOPPED, intake.getMode());
    assertFalse(intake.isIntakeLatched());
    assertEquals("stopped", io.output);
  }

  @Test
  void shooterSpinsForTwoSecondsBeforeFeedStarts() {
    RecordingShooterIO shooterIO = new RecordingShooterIO();
    RecordingFeedIO feedIO = new RecordingFeedIO();
    MutableClock clock = new MutableClock();
    ShooterFeedSubsystem shooterFeed =
        new ShooterFeedSubsystem(shooterIO, feedIO, () -> true, clock);

    shooterFeed.beginShooting();
    assertEquals(ShooterFeedSubsystem.Mode.SPINNING_UP, shooterFeed.getMode());
    assertEquals("forward", shooterIO.output);
    assertEquals("stopped", feedIO.output);

    clock.nowSeconds = 1.999;
    shooterFeed.updateShootingSequence();
    assertEquals(ShooterFeedSubsystem.Mode.SPINNING_UP, shooterFeed.getMode());
    assertEquals("stopped", feedIO.output);

    clock.nowSeconds = 2.0;
    shooterFeed.updateShootingSequence();
    assertEquals(ShooterFeedSubsystem.Mode.SHOOTING, shooterFeed.getMode());
    assertEquals("forward", shooterIO.output);
    assertEquals("forward", feedIO.output);
    assertEquals(1.00, feedIO.horizontalDutyCycle);
    assertEquals(0.10, feedIO.verticalDutyCycle);

    clock.nowSeconds = 2.30;
    shooterFeed.updateVerticalFeedRamp();
    assertEquals(0.40, feedIO.verticalDutyCycle);

    clock.nowSeconds = 2.60;
    shooterFeed.updateVerticalFeedRamp();
    assertEquals(1.00, feedIO.verticalDutyCycle);

    shooterFeed.endShooting();
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertEquals("stopped", shooterIO.output);
    assertEquals("stopped", feedIO.output);
  }

  @Test
  void manualFeedRunsBothFeedersWithoutStartingShooter() {
    RecordingShooterIO shooterIO = new RecordingShooterIO();
    RecordingFeedIO feedIO = new RecordingFeedIO();
    ShooterFeedSubsystem shooterFeed = new ShooterFeedSubsystem(shooterIO, feedIO);

    shooterFeed.beginManualFeed();
    assertEquals(ShooterFeedSubsystem.Mode.MANUAL_FEEDING, shooterFeed.getMode());
    assertEquals("stopped", shooterIO.output);
    assertEquals("forward", feedIO.output);
    assertEquals(1.00, feedIO.horizontalDutyCycle);
    assertEquals(0.10, feedIO.verticalDutyCycle);

    shooterFeed.endManualFeed();
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertEquals("stopped", feedIO.output);
  }

  @Test
  void horizontalJamClearAlternatesEveryHalfSecondAndLeavesVerticalStopped() {
    MutableClock clock = new MutableClock();
    RecordingShooterIO shooterIO = new RecordingShooterIO();
    RecordingFeedIO feedIO = new RecordingFeedIO();
    ShooterFeedSubsystem shooterFeed =
        new ShooterFeedSubsystem(shooterIO, feedIO, () -> true, clock);

    shooterFeed.beginHorizontalJamClear();
    assertEquals(ShooterFeedSubsystem.Mode.HORIZONTAL_JAM_CLEARING, shooterFeed.getMode());
    assertEquals("stopped", shooterIO.output);
    assertEquals(0.30, feedIO.horizontalDutyCycle);
    assertEquals(0.0, feedIO.verticalDutyCycle);

    clock.nowSeconds = 0.499;
    shooterFeed.updateHorizontalJamClear();
    assertEquals(0.30, feedIO.horizontalDutyCycle);

    clock.nowSeconds = 0.5;
    shooterFeed.updateHorizontalJamClear();
    assertEquals(-0.30, feedIO.horizontalDutyCycle);
    assertEquals(0.0, feedIO.verticalDutyCycle);

    clock.nowSeconds = 1.0;
    shooterFeed.updateHorizontalJamClear();
    assertEquals(0.30, feedIO.horizontalDutyCycle);

    shooterFeed.endHorizontalJamClear();
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertEquals(0.0, feedIO.horizontalDutyCycle);
    assertEquals(0.0, feedIO.verticalDutyCycle);
  }

  @Test
  void horizontalEjectingRunsOnlyFeederHOutward() {
    RecordingShooterIO shooterIO = new RecordingShooterIO();
    RecordingFeedIO feedIO = new RecordingFeedIO();
    ShooterFeedSubsystem shooterFeed = new ShooterFeedSubsystem(shooterIO, feedIO);

    shooterFeed.beginHorizontalEjecting();
    assertEquals(ShooterFeedSubsystem.Mode.HORIZONTAL_EJECTING, shooterFeed.getMode());
    assertEquals("stopped", shooterIO.output);
    assertEquals("horizontal-only", feedIO.output);
    assertEquals(FuelMechanismConstants.FEEDER_REVERSE_DUTY_CYCLE, feedIO.horizontalDutyCycle);
    assertEquals(0.0, feedIO.verticalDutyCycle);

    shooterFeed.endHorizontalEjecting();
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertEquals("stopped", feedIO.output);
  }

  @Test
  void verticalFeedPulseRunsOnlyVerticalFeederAtHalfPower() {
    RecordingShooterIO shooterIO = new RecordingShooterIO();
    RecordingFeedIO feedIO = new RecordingFeedIO();
    ShooterFeedSubsystem shooterFeed = new ShooterFeedSubsystem(shooterIO, feedIO);

    shooterFeed.beginVerticalFeedPulse();
    assertEquals(ShooterFeedSubsystem.Mode.VERTICAL_FEED_PULSE, shooterFeed.getMode());
    assertEquals("stopped", shooterIO.output);
    assertEquals(0.0, feedIO.horizontalDutyCycle);
    assertEquals(0.50, feedIO.verticalDutyCycle);

    shooterFeed.endVerticalFeedPulse();
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertEquals(0.0, feedIO.horizontalDutyCycle);
    assertEquals(0.0, feedIO.verticalDutyCycle);
  }

  @Test
  void angleMotionUsesRequestedPhysicalDirectionAndStopsOnRelease() {
    RecordingAngleIO io = new RecordingAngleIO();
    ShooterAngleSubsystem angle = new ShooterAngleSubsystem(io);

    angle.beginLoweringAngle();
    assertEquals(ShooterAngleSubsystem.Motion.EXTENDING_LOWER_ANGLE, angle.getMotion());
    assertEquals("extend", io.output);

    angle.stop();
    assertEquals(ShooterAngleSubsystem.Motion.STOPPED, angle.getMotion());
    assertEquals("stopped", io.output);

    angle.beginRaisingAngle();
    assertEquals(ShooterAngleSubsystem.Motion.RETRACTING_HIGHER_ANGLE, angle.getMotion());
    assertEquals("retract", io.output);

    angle.stop();
    assertEquals("stopped", io.output);
  }

  @Test
  void intakeDeployMovesInRequestedDirectionAndStopsOnRelease() {
    RecordingIntakeDeployIO io = new RecordingIntakeDeployIO();
    IntakeDeploySubsystem intakeDeploy = new IntakeDeploySubsystem(io);

    intakeDeploy.beginDeploying();
    assertEquals(IntakeDeploySubsystem.Motion.DEPLOYING, intakeDeploy.getMotion());
    assertEquals("deploy", io.output);

    intakeDeploy.stop();
    assertEquals(IntakeDeploySubsystem.Motion.STOPPED, intakeDeploy.getMotion());
    assertEquals("stopped", io.output);

    intakeDeploy.beginRetracting();
    assertEquals(IntakeDeploySubsystem.Motion.RETRACTING, intakeDeploy.getMotion());
    assertEquals("retract", io.output);

    intakeDeploy.stop();
    assertEquals("stopped", io.output);
  }

  @Test
  void explicitModeStopResetsEveryMechanism() {
    FuelIntakeSubsystem intake = new FuelIntakeSubsystem(new RecordingIntakeIO());
    ShooterFeedSubsystem shooterFeed =
        new ShooterFeedSubsystem(new RecordingShooterIO(), new RecordingFeedIO());
    ShooterAngleSubsystem angle = new ShooterAngleSubsystem(new RecordingAngleIO());
    IntakeDeploySubsystem intakeDeploy = new IntakeDeploySubsystem(new RecordingIntakeDeployIO());

    intake.toggleIntake();
    shooterFeed.beginShooting();
    angle.beginLoweringAngle();
    intakeDeploy.beginDeploying();

    intake.stopAndReset();
    shooterFeed.stopAndReset();
    angle.stop();
    intakeDeploy.stop();

    assertEquals(FuelIntakeSubsystem.Mode.STOPPED, intake.getMode());
    assertFalse(intake.isIntakeLatched());
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertEquals(ShooterAngleSubsystem.Motion.STOPPED, angle.getMotion());
    assertEquals(IntakeDeploySubsystem.Motion.STOPPED, intakeDeploy.getMotion());
  }

  @Test
  void shooterEmergencyStopClearsModeAndBothOutputs() {
    RecordingShooterIO shooterIO = new RecordingShooterIO();
    RecordingFeedIO feedIO = new RecordingFeedIO();
    ShooterFeedSubsystem shooterFeed = new ShooterFeedSubsystem(shooterIO, feedIO);
    shooterFeed.beginShooting();

    shooterFeed.emergencyStop();

    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertEquals("stopped", shooterIO.output);
    assertEquals("stopped", feedIO.output);
    assertEquals(0.0, shooterFeed.getShootingSpinUpElapsedSeconds());
  }

  @Test
  void releasingShootResetsDelayBeforeNextShot() {
    MutableClock clock = new MutableClock();
    RecordingShooterIO shooterIO = new RecordingShooterIO();
    RecordingFeedIO feedIO = new RecordingFeedIO();
    ShooterFeedSubsystem shooterFeed =
        new ShooterFeedSubsystem(shooterIO, feedIO, () -> true, clock);

    shooterFeed.beginShooting();
    clock.nowSeconds = 1.5;
    shooterFeed.endShooting();
    assertEquals(0.0, shooterFeed.getShootingSpinUpElapsedSeconds());

    clock.nowSeconds = 10.0;
    shooterFeed.beginShooting();
    clock.nowSeconds = 11.5;
    shooterFeed.updateShootingSequence();
    assertEquals(ShooterFeedSubsystem.Mode.SPINNING_UP, shooterFeed.getMode());
    assertEquals("stopped", feedIO.output);

    clock.nowSeconds = 12.0;
    shooterFeed.updateShootingSequence();
    assertEquals(ShooterFeedSubsystem.Mode.SHOOTING, shooterFeed.getMode());
    assertEquals("forward", feedIO.output);
  }

  private static final class MutableClock implements DoubleSupplier {
    private double nowSeconds;

    @Override
    public double getAsDouble() {
      return nowSeconds;
    }
  }

  private static final class RecordingIntakeIO implements IntakeIO {
    private String output;

    @Override
    public void runForward() {
      output = "forward";
    }

    @Override
    public void runReverse() {
      output = "reverse";
    }

    @Override
    public void stop() {
      output = "stopped";
    }
  }

  private static final class RecordingShooterIO implements ShooterIO {
    private String output;

    @Override
    public void runForward() {
      output = "forward";
    }

    @Override
    public void runReverse() {
      output = "reverse";
    }

    @Override
    public void stop() {
      output = "stopped";
    }
  }

  private static final class RecordingFeedIO implements FeedIO {
    private String output;
    private double horizontalDutyCycle;
    private double verticalDutyCycle;

    @Override
    public void runForward() {
      output = "forward";
      horizontalDutyCycle = 1.0;
      verticalDutyCycle = 1.0;
    }

    @Override
    public void runForward(double requestedVerticalDutyCycle) {
      output = "forward";
      horizontalDutyCycle = FuelMechanismConstants.FEEDER_FORWARD_DUTY_CYCLE;
      verticalDutyCycle = requestedVerticalDutyCycle;
    }

    @Override
    public void runReverse() {
      output = "reverse";
      horizontalDutyCycle = -1.0;
      verticalDutyCycle = -1.0;
    }

    @Override
    public void runHorizontalOnly(double dutyCycle) {
      output = "horizontal-only";
      horizontalDutyCycle = dutyCycle;
      verticalDutyCycle = 0.0;
    }

    @Override
    public void runVerticalOnly(double dutyCycle) {
      output = "vertical-only";
      horizontalDutyCycle = 0.0;
      verticalDutyCycle = dutyCycle;
    }

    @Override
    public void stop() {
      output = "stopped";
      horizontalDutyCycle = 0.0;
      verticalDutyCycle = 0.0;
    }

    @Override
    public double getHorizontalAppliedDutyCycle() {
      return horizontalDutyCycle;
    }

    @Override
    public double getVerticalAppliedDutyCycle() {
      return verticalDutyCycle;
    }
  }

  private static final class RecordingAngleIO implements ShooterAngleIO {
    private String output;

    @Override
    public void extend() {
      output = "extend";
    }

    @Override
    public void retract() {
      output = "retract";
    }

    @Override
    public void stop() {
      output = "stopped";
    }
  }

  private static final class RecordingIntakeDeployIO implements IntakeDeployIO {
    private String output;

    @Override
    public void deploy() {
      output = "deploy";
    }

    @Override
    public void retract() {
      output = "retract";
    }

    @Override
    public void stop() {
      output = "stopped";
    }
  }
}
