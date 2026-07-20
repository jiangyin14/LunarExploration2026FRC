package frc.robot.subsystems.fuel;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class FuelGlobalEnableTest {
  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize(500, 0));
  }

  @BeforeEach
  void enableTeleop() {
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setTest(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    assertTrue(DriverStation.isTeleopEnabled());
  }

  @AfterEach
  void disableRobot() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  @Test
  void releasingDriverGlobalEnableStopsEveryFuelMechanism() {
    boolean[] globalEnabled = {true};
    FuelIntakeSubsystem intake =
        new FuelIntakeSubsystem(new RecordingIntakeIO(), () -> globalEnabled[0]);
    ShooterFeedSubsystem shooterFeed =
        new ShooterFeedSubsystem(
            new RecordingShooterIO(), new RecordingFeedIO(), () -> globalEnabled[0]);
    ShooterAngleSubsystem shooterAngle =
        new ShooterAngleSubsystem(new RecordingAngleIO(), () -> globalEnabled[0]);
    IntakeDeploySubsystem intakeDeploy =
        new IntakeDeploySubsystem(new RecordingIntakeDeployIO(), () -> globalEnabled[0]);

    intake.toggleIntake();
    shooterFeed.beginShooting();
    shooterAngle.beginLoweringAngle();
    intakeDeploy.beginDeploying();

    globalEnabled[0] = false;
    intake.periodic();
    shooterFeed.periodic();
    shooterAngle.periodic();
    intakeDeploy.periodic();

    assertEquals(FuelIntakeSubsystem.Mode.STOPPED, intake.getMode());
    assertFalse(intake.isIntakeLatched());
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
    assertEquals(ShooterAngleSubsystem.Motion.STOPPED, shooterAngle.getMotion());
    assertEquals(IntakeDeploySubsystem.Motion.STOPPED, intakeDeploy.getMotion());

    globalEnabled[0] = true;
    shooterFeed.beginHorizontalJamClear();
    assertEquals(ShooterFeedSubsystem.Mode.HORIZONTAL_JAM_CLEARING, shooterFeed.getMode());

    globalEnabled[0] = false;
    shooterFeed.periodic();
    assertEquals(ShooterFeedSubsystem.Mode.STOPPED, shooterFeed.getMode());
  }

  private static final class RecordingIntakeIO implements IntakeIO {
    @Override
    public void runForward() {}

    @Override
    public void runReverse() {}

    @Override
    public void stop() {}
  }

  private static final class RecordingShooterIO implements ShooterIO {
    @Override
    public void runForward() {}

    @Override
    public void runReverse() {}

    @Override
    public void stop() {}
  }

  private static final class RecordingFeedIO implements FeedIO {
    @Override
    public void runForward() {}

    @Override
    public void runReverse() {}

    @Override
    public void runHorizontalOnly(double dutyCycle) {}

    @Override
    public void runVerticalOnly(double dutyCycle) {}

    @Override
    public void stop() {}
  }

  private static final class RecordingAngleIO implements ShooterAngleIO {
    @Override
    public void extend() {}

    @Override
    public void retract() {}

    @Override
    public void stop() {}
  }

  private static final class RecordingIntakeDeployIO implements IntakeDeployIO {
    @Override
    public void deploy() {}

    @Override
    public void retract() {}

    @Override
    public void stop() {}
  }
}
