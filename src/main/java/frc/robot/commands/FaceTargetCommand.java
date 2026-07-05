package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import java.util.function.DoubleSupplier;

public class FaceTargetCommand extends Command {
  private final CommandSwerveDrivetrain drivetrain;
  private final Translation2d target;
  private final DoubleSupplier velocityXSupplier;
  private final DoubleSupplier velocityYSupplier;
  private final PIDController headingController = new PIDController(4.5, 0.0, 0.15);

  public FaceTargetCommand(
      CommandSwerveDrivetrain drivetrain,
      Translation2d target,
      DoubleSupplier velocityXSupplier,
      DoubleSupplier velocityYSupplier) {
    this.drivetrain = drivetrain;
    this.target = target;
    this.velocityXSupplier = velocityXSupplier;
    this.velocityYSupplier = velocityYSupplier;
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    headingController.setTolerance(Math.toRadians(2.0));
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    headingController.reset();
  }

  @Override
  public void execute() {
    var pose = drivetrain.getPose();
    double desiredHeadingRadians = target.minus(pose.getTranslation()).getAngle().getRadians();
    double rotationalRate =
        MathUtil.clamp(
            headingController.calculate(pose.getRotation().getRadians(), desiredHeadingRadians),
            -TunerConstants.kMaxAngularRateRadiansPerSecond,
            TunerConstants.kMaxAngularRateRadiansPerSecond);

    drivetrain.driveFieldRelative(
        velocityXSupplier.getAsDouble(), velocityYSupplier.getAsDouble(), rotationalRate);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
