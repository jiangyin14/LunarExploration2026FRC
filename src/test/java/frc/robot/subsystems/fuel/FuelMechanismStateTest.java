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
    assertEquals(0.70, FuelMechanismConstants.SHOOTER_DUTY_CYCLE);
    assertEquals(-0.70, FuelMechanismConstants.SHOOTER_FORWARD_DUTY_CYCLE);
    assertEquals(0.70, FuelMechanismConstants.SHOOTER_REVERSE_DUTY_CYCLE);
    assertEquals(0.80, FuelMechanismConstants.SHOOTER_RAMP_TIME_SECONDS);
    assertEquals(2.0, FuelMechanismConstants.SHOOTER_FEED_DELAY_SECONDS);
    assertEquals(
        0.875,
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
  }

  @Test
  void intakeAndFeederCanIdsAndInitialOutputsMatchWiring() {
    assertEquals(10, CanIdConstants.INTAKE);
    assertEquals(21, CanIdConstants.FEEDER_H);
    assertEquals(22, CanIdConstants.FEEDER_V);
    assertEquals(0.70, FuelMechanismConstants.INTAKE_FORWARD_DUTY_CYCLE);
    assertEquals(-0.30, FuelMechanismConstants.INTAKE_REVERSE_DUTY_CYCLE);
    assertEquals(-1.0, FuelMechanismConstants.INTAKE_OUTPUT_SIGN);
    assertEquals(0.75, FuelMechanismConstants.FEEDER_FORWARD_DUTY_CYCLE);
    assertEquals(-0.30, FuelMechanismConstants.FEEDER_REVERSE_DUTY_CYCLE);
    assertEquals(1.0, FuelMechanismConstants.FEEDER_H_OUTPUT_SIGN);
    assertEquals(-1.0, FuelMechanismConstants.FEEDER_V_OUTPUT_SIGN);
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
  void intakeReverseRestoresLatchedForwardStateAndIgnoresToggle() {
    RecordingIntakeIO io = new RecordingIntakeIO();
    FuelIntakeSubsystem intake = new FuelIntakeSubsystem(io);
    intake.toggleIntake();

    intake.beginReverse();
    intake.toggleIntake();
    assertEquals(FuelIntakeSubsystem.Mode.REVERSING, intake.getMode());
    assertTrue(intake.isIntakeLatched());
    assertEquals("reverse", io.output);

    intake.endReverse();
    assertEquals(FuelIntakeSubsystem.Mode.INTAKING, intake.getMode());
    assertEquals("forward", io.output);
  }

  @Test
  void intakeReverseRestoresStoppedState() {
    RecordingIntakeIO io = new RecordingIntakeIO();
    FuelIntakeSubsystem intake = new FuelIntakeSubsystem(io);

    intake.beginReverse();
    intake.endReverse();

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

    shooterFeed.endShooting();
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertEquals("stopped", shooterIO.output);
    assertEquals("stopped", feedIO.output);
  }

  @Test
  void reverseInterruptRequiresYReleaseBeforeShootingAgain() {
    RecordingShooterIO shooterIO = new RecordingShooterIO();
    RecordingFeedIO feedIO = new RecordingFeedIO();
    ShooterFeedSubsystem shooterFeed = new ShooterFeedSubsystem(shooterIO, feedIO);
    shooterFeed.beginShooting();

    shooterFeed.beginReverse(true);
    assertEquals(ShooterFeedSubsystem.Mode.REVERSING, shooterFeed.getMode());
    assertTrue(shooterFeed.isShootingRearmRequired());
    assertEquals("reverse", shooterIO.output);
    assertEquals("reverse", feedIO.output);

    shooterFeed.endReverse();
    shooterFeed.beginShooting();
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());

    shooterFeed.rearmShooting();
    shooterFeed.beginShooting();
    assertEquals(ShooterFeedSubsystem.Mode.SPINNING_UP, shooterFeed.getMode());
  }

  @Test
  void reverseWithoutYHeldDoesNotBlockNextShot() {
    ShooterFeedSubsystem shooterFeed =
        new ShooterFeedSubsystem(new RecordingShooterIO(), new RecordingFeedIO());

    shooterFeed.beginReverse(false);
    shooterFeed.endReverse();
    shooterFeed.beginShooting();

    assertEquals(ShooterFeedSubsystem.Mode.SPINNING_UP, shooterFeed.getMode());
    assertFalse(shooterFeed.isShootingRearmRequired());
  }

  @Test
  void pressingYAfterReverseStartsStillRequiresAFullYRepress() {
    ShooterFeedSubsystem shooterFeed =
        new ShooterFeedSubsystem(new RecordingShooterIO(), new RecordingFeedIO());

    shooterFeed.beginReverse(false);
    shooterFeed.maintainReverse(true);
    shooterFeed.endReverse();
    shooterFeed.beginShooting();

    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertTrue(shooterFeed.isShootingRearmRequired());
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
  void explicitModeStopResetsEveryMechanism() {
    FuelIntakeSubsystem intake = new FuelIntakeSubsystem(new RecordingIntakeIO());
    ShooterFeedSubsystem shooterFeed =
        new ShooterFeedSubsystem(new RecordingShooterIO(), new RecordingFeedIO());
    ShooterAngleSubsystem angle = new ShooterAngleSubsystem(new RecordingAngleIO());

    intake.toggleIntake();
    shooterFeed.beginShooting();
    angle.beginLoweringAngle();

    intake.stopAndReset();
    shooterFeed.stopAndReset();
    angle.stop();

    assertEquals(FuelIntakeSubsystem.Mode.STOPPED, intake.getMode());
    assertFalse(intake.isIntakeLatched());
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertFalse(shooterFeed.isShootingRearmRequired());
    assertEquals(ShooterAngleSubsystem.Motion.STOPPED, angle.getMotion());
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
    assertFalse(shooterFeed.isShootingRearmRequired());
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
}
