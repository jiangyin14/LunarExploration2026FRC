package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

class GyroSpinCenterSelectionTest {
  private static final Translation2d LF = new Translation2d(1.0, 2.0);
  private static final Translation2d RF = new Translation2d(3.0, 4.0);
  private static final Translation2d LB = new Translation2d(5.0, 6.0);
  private static final Translation2d RB = new Translation2d(7.0, 8.0);
  private static final Translation2d[] MODULE_LOCATIONS = {LF, RF, LB, RB};

  @Test
  void noPovReturnsRobotCenter() {
    assertCenter(-1, "Robot Center", 0.0, 0.0);
  }

  @Test
  void povDirectionsSelectRequestedModuleCenters() {
    assertCenter(0, "RF", RF.getX(), RF.getY());
    assertCenter(270, "LF", LF.getX(), LF.getY());
    assertCenter(180, "LB", LB.getX(), LB.getY());
    assertCenter(90, "RB", RB.getX(), RB.getY());
  }

  @Test
  void invalidOrDiagonalPovReturnsRobotCenter() {
    assertCenter(45, "Robot Center", 0.0, 0.0);
    assertCenter(135, "Robot Center", 0.0, 0.0);
    assertCenter(315, "Robot Center", 0.0, 0.0);
  }

  private static void assertCenter(
      int povDegrees, String expectedName, double expectedX, double expectedY) {
    CommandSwerveDrivetrain.GyroSpinCenter center =
        CommandSwerveDrivetrain.selectGyroSpinCenterForPov(povDegrees, MODULE_LOCATIONS);

    assertEquals(expectedName, center.name());
    assertEquals(expectedX, center.translation().getX(), 1.0e-9);
    assertEquals(expectedY, center.translation().getY(), 1.0e-9);
  }
}
