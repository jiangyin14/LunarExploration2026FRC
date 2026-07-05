package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.constants.OperatorConstants;
import frc.robot.subsystems.vision.VisionMeasurement;
import org.junit.jupiter.api.Test;

class RobotContainerTest {
  @Test
  void globalVisionFusionGateStaysClosedByDefault() {
    var cameraFusionEnabledMeasurement =
        new VisionMeasurement(
            "cv1-front", new Pose2d(), 1.0, VecBuilder.fill(0.1, 0.1, 0.1), 2, 2.0, -1.0, true, true);

    assertFalse(OperatorConstants.USE_VISION_POSE_FUSION);
    assertFalse(RobotContainer.shouldFuseVisionMeasurement(cameraFusionEnabledMeasurement));
  }
}
