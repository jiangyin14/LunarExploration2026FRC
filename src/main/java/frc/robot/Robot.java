package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  private RobotContainer robotContainer;
  private Command autonomousCommand;
  private Command testCommand;

  @Override
  public void robotInit() {
    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
    robotContainer.updatePidTuningServiceStatus();
    robotContainer.updateStartPoseCalibration();
    robotContainer.updateDashboardTelemetry();
    robotContainer.updateVisionFusion();
  }

  @Override
  public void autonomousInit() {
    cancelTestCommand();
    robotContainer.stopFuelMechanisms();
    boolean startPoseReady = robotContainer.prepareAutonomousStartPose();
    autonomousCommand = startPoseReady ? robotContainer.getAutonomousCommand() : null;
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    } else if (!startPoseReady) {
      DriverStation.reportError(
          "Autonomous blocked because no safe starting pose was available", false);
    }
  }

  @Override
  public void teleopInit() {
    cancelTestCommand();
    robotContainer.stopFuelMechanisms();
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
      autonomousCommand = null;
    }
  }

  @Override
  public void disabledInit() {
    cancelTestCommand();
    robotContainer.stopFuelMechanisms();
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
    robotContainer.stopFuelMechanisms();
    testCommand = robotContainer.getTestModeCommand();
    if (testCommand != null) {
      CommandScheduler.getInstance().schedule(testCommand);
    }
  }

  private void cancelTestCommand() {
    if (testCommand != null) {
      testCommand.cancel();
      testCommand = null;
    }
  }
}
