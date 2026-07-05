package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class TeleopTranslationSlewLimiterTest {
  @Test
  void startsFromCurrentModuleDirectionInsteadOfSnappingToRequestedDirection() {
    TeleopTranslationSlewLimiter limiter = new TeleopTranslationSlewLimiter(Math.PI, 0.05);

    ChassisSpeeds limited =
        limiter.calculate(new ChassisSpeeds(1.0, 1.0, 0.0), 10.0, Math.PI / 2.0);

    assertEquals(0.0, limited.vxMetersPerSecond, 1.0e-9);
    assertEquals(Math.sqrt(2.0), limited.vyMetersPerSecond, 1.0e-9);
  }

  @Test
  void limitsDirectionChangeByElapsedTime() {
    TeleopTranslationSlewLimiter limiter = new TeleopTranslationSlewLimiter(Math.PI, 0.05);

    limiter.calculate(new ChassisSpeeds(1.0, 1.0, 0.0), 10.0, Math.PI / 2.0);
    ChassisSpeeds limited =
        limiter.calculate(new ChassisSpeeds(1.0, 1.0, 0.0), 10.1, Math.PI / 2.0);
    double limitedDirection = Math.atan2(limited.vyMetersPerSecond, limited.vxMetersPerSecond);

    assertEquals(Math.PI / 2.0 - Math.PI * 0.1, limitedDirection, 1.0e-9);
  }

  @Test
  void resetsWhenTranslationCommandIsNearZero() {
    TeleopTranslationSlewLimiter limiter = new TeleopTranslationSlewLimiter(Math.PI, 0.05);

    limiter.calculate(new ChassisSpeeds(1.0, 1.0, 0.0), 10.0, Math.PI / 2.0);
    ChassisSpeeds stopped = limiter.calculate(new ChassisSpeeds(0.01, 0.0, 0.4), 10.1, 0.0);
    ChassisSpeeds restarted = limiter.calculate(new ChassisSpeeds(1.0, 0.0, 0.0), 10.2, 0.0);

    assertEquals(0.0, stopped.vxMetersPerSecond, 1.0e-9);
    assertEquals(0.0, stopped.vyMetersPerSecond, 1.0e-9);
    assertEquals(0.4, stopped.omegaRadiansPerSecond, 1.0e-9);
    assertTrue(restarted.vxMetersPerSecond > 0.99);
    assertEquals(0.0, restarted.vyMetersPerSecond, 1.0e-9);
  }
}
