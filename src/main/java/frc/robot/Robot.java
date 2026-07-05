package frc.robot;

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
    robotContainer.updateDashboardTelemetry();
    robotContainer.updateVisionFusion();
  }

  @Override
  public void autonomousInit() {
    cancelTestCommand();
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  @Override
  public void teleopInit() {
    cancelTestCommand();
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
      autonomousCommand = null;
    }
  }

  @Override
  public void disabledInit() {
    cancelTestCommand();
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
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
