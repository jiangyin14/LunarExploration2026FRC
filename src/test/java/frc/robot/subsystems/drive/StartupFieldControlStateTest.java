package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.SwerveRequest.TargetDirectionPerspectiveValue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.constants.OperatorConstants;
import frc.robot.generated.TunerConstants;
import org.junit.jupiter.api.Test;

class StartupFieldControlStateTest {
  private static final double EPSILON = 1.0e-9;

  @Test
  void capturesFirstHealthyHeadingOnlyOnce() {
    var state = new StartupFieldControlState(0.100);

    assertFalse(state.updateGyroSample(0.0, false, Rotation2d.fromDegrees(15.0)));
    assertFalse(state.isStartupForwardCaptured());
    assertFalse(state.isPigeonHealthy());

    assertTrue(state.updateGyroSample(0.01, true, Rotation2d.fromDegrees(30.0)));
    assertTrue(state.isStartupForwardCaptured());
    assertEquals(30.0, state.getStartupForward().getDegrees(), EPSILON);

    assertFalse(state.updateGyroSample(0.02, true, Rotation2d.fromDegrees(-45.0)));
    assertEquals(30.0, state.getStartupForward().getDegrees(), EPSILON);
    assertEquals(
        90.0,
        state.getStartupRelativeHeading(Rotation2d.fromDegrees(120.0)).getDegrees(),
        EPSILON);
  }

  @Test
  void gyroTimeoutLatchesStopUntilSignalRecoversAndTriggerIsReleased() {
    var state = new StartupFieldControlState(0.100);

    state.updateGyroSample(0.0, true, Rotation2d.kZero);
    assertTrue(state.allowDrive(true));

    state.updateGyroSample(0.099, false, Rotation2d.kZero);
    assertTrue(state.isPigeonHealthy());
    assertTrue(state.allowDrive(true));

    state.updateGyroSample(0.101, false, Rotation2d.kZero);
    assertFalse(state.isPigeonHealthy());
    assertTrue(state.isGyroFaultLatched());
    assertFalse(state.allowDrive(true));

    state.updateGyroSample(0.120, true, Rotation2d.fromDegrees(5.0));
    assertTrue(state.isPigeonHealthy());
    assertTrue(state.isGyroFaultLatched());
    assertFalse(state.allowDrive(true));

    assertFalse(state.allowDrive(false));
    assertFalse(state.isGyroFaultLatched());
    assertTrue(state.allowDrive(true));
  }

  @Test
  void startupRelativeHeadingMatchesWpilibFieldRelativeConversion() {
    var state = new StartupFieldControlState(0.100);
    state.updateGyroSample(0.0, true, Rotation2d.fromDegrees(20.0));

    Rotation2d ninetyDegreesFromStartup =
        state.getStartupRelativeHeading(Rotation2d.fromDegrees(110.0));
    ChassisSpeeds atNinetyDegrees =
        ChassisSpeeds.fromFieldRelativeSpeeds(1.0, 0.0, 0.0, ninetyDegreesFromStartup);
    assertEquals(0.0, atNinetyDegrees.vxMetersPerSecond, EPSILON);
    assertEquals(-1.0, atNinetyDegrees.vyMetersPerSecond, EPSILON);

    Rotation2d oneEightyDegreesFromStartup =
        state.getStartupRelativeHeading(Rotation2d.fromDegrees(-160.0));
    ChassisSpeeds atOneEightyDegrees =
        ChassisSpeeds.fromFieldRelativeSpeeds(1.0, 0.0, 0.0, oneEightyDegreesFromStartup);
    assertEquals(-1.0, atOneEightyDegrees.vxMetersPerSecond, EPSILON);
    assertEquals(0.0, atOneEightyDegrees.vyMetersPerSecond, EPSILON);
  }

  @Test
  void headingHoldUsesCtreFieldFacingRequestInTheCorrectReferenceFrames() {
    var request = CommandSwerveDrivetrain.createHeadingHoldRequest();

    assertEquals(DriveRequestType.Velocity, request.DriveRequestType);
    assertEquals(SteerRequestType.MotionMagicExpo, request.SteerRequestType);
    assertEquals(ForwardPerspectiveValue.OperatorPerspective, request.ForwardPerspective);
    assertEquals(
        TargetDirectionPerspectiveValue.BlueAlliance, request.TargetDirectionPerspective);
    assertEquals(
        TunerConstants.kMaxAngularRateRadiansPerSecond,
        request.MaxAbsRotationalRate,
        EPSILON);
    assertEquals(OperatorConstants.HEADING_HOLD_KP, request.HeadingController.getP(), EPSILON);
    assertEquals(OperatorConstants.HEADING_HOLD_KI, request.HeadingController.getI(), EPSILON);
    assertEquals(OperatorConstants.HEADING_HOLD_KD, request.HeadingController.getD(), EPSILON);
  }
}
