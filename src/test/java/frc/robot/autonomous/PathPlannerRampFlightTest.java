package frc.robot.autonomous;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Commands;
import java.nio.file.Files;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.junit.jupiter.api.Test;

class PathPlannerRampFlightTest {
  private static final double FIELD_WIDTH_METERS = 8.07;
  private static final double BUMP_NEAR_EDGE_X_METERS = 4.03;
  private static final double BUMP_FAR_EDGE_X_METERS = 5.158;
  private static final double MODULE_X_OR_Y_OFFSET_METERS = 0.273;
  private static final double ROTATED_MODULE_X_OFFSET_METERS =
      Math.sqrt(2.0) * MODULE_X_OR_Y_OFFSET_METERS;
  private static final double FIRST_MODULE_CONTACT_CENTER_X_METERS =
      BUMP_NEAR_EDGE_X_METERS - ROTATED_MODULE_X_OFFSET_METERS;
  private static final double LAST_MODULE_CLEAR_CENTER_X_METERS =
      BUMP_FAR_EDGE_X_METERS + ROTATED_MODULE_X_OFFSET_METERS;
  private static final double RAMP_VELOCITY_METERS_PER_SECOND = 2.5;

  @Test
  void mirroredRampFlightHoldsHeadingAndNeverSlowsDown() throws Exception {
    NamedCommands.registerCommand("Start Clockwise Auto Spin", Commands.none());
    PathPlannerPath.clearCache();
    PathPlannerPath left = PathPlannerPath.fromPathFile("\u5de6\u5f00");
    PathPlannerPath right = PathPlannerPath.fromPathFile("\u53f3\u5f00");
    RobotConfig config = RobotConfig.fromGUISettings();

    verifyMirror(left, right);
    double leftTime = verifyFlightProfile(left, config, -45.0);
    double rightTime = verifyFlightProfile(right, config, 45.0);
    assertEquals(leftTime, rightTime, 1e-6);
  }

  @Test
  void clockwiseSpinDropsFeedforwardsFromTheObsoletePlannedHeading() {
    var planned =
        new DriveFeedforwards(
            new double[] {1.0, 2.0, 3.0, 4.0},
            new double[] {5.0, 6.0, 7.0, 8.0},
            new double[] {9.0, 10.0, 11.0, 12.0},
            new double[] {13.0, 14.0, 15.0, 16.0},
            new double[] {17.0, 18.0, 19.0, 20.0});
    var zeroForSpin = DriveFeedforwards.zeros(4);

    assertSame(
        planned, PathPlannerAutos.selectAutoFeedforwards(false, planned, zeroForSpin));
    var duringSpin = PathPlannerAutos.selectAutoFeedforwards(true, planned, zeroForSpin);
    assertSame(zeroForSpin, duringSpin);
    assertArrayEquals(new double[4], duringSpin.robotRelativeForcesXNewtons());
    assertArrayEquals(new double[4], duringSpin.robotRelativeForcesYNewtons());
  }

  @Test
  void autosDoNotOverwriteElasticStartPoseCalibration() throws Exception {
    for (String autoName : new String[] {"\u5de6\u5f00", "\u53f3\u5f00"}) {
      String json =
          Files.readString(
              Filesystem.getDeployDirectory()
                  .toPath()
                  .resolve("pathplanner/autos/" + autoName + ".auto"));
      JSONObject auto = (JSONObject) new JSONParser().parse(json);
      assertEquals(Boolean.FALSE, auto.get("resetOdom"));
    }
  }

  private static double verifyFlightProfile(
      PathPlannerPath path, RobotConfig config, double expectedHeadingDegrees) {
    var trajectory = path.getIdealTrajectory(config).orElseThrow();
    double previousVelocity = Double.NaN;
    int checkedStates = 0;
    int lastContactStateIndex = -1;

    for (int i = 0; i < path.numPoints(); i++) {
      var state = trajectory.getState(i);
      double centerX = state.pose.getX();
      if (centerX < FIRST_MODULE_CONTACT_CENTER_X_METERS
          || centerX > LAST_MODULE_CLEAR_CENTER_X_METERS) {
        continue;
      }

      if (checkedStates == 0) {
        assertTrue(i > 0);
        var stateBeforeContact = trajectory.getState(i - 1);
        assertEquals(
            expectedHeadingDegrees, stateBeforeContact.pose.getRotation().getDegrees(), 1e-6);
        assertEquals(
            RAMP_VELOCITY_METERS_PER_SECOND, stateBeforeContact.linearVelocity, 1e-6);
      }

      assertEquals(expectedHeadingDegrees, state.pose.getRotation().getDegrees(), 1e-6);
      assertEquals(RAMP_VELOCITY_METERS_PER_SECOND, state.linearVelocity, 1e-6);
      if (!Double.isNaN(previousVelocity)) {
        assertTrue(
            state.linearVelocity + 1e-9 >= previousVelocity,
            "Ramp velocity dropped at center X "
                + centerX
                + ": "
                + previousVelocity
                + " -> "
                + state.linearVelocity);
      }
      previousVelocity = state.linearVelocity;
      checkedStates++;
      lastContactStateIndex = i;
    }

    assertTrue(checkedStates >= 5);
    assertTrue(lastContactStateIndex + 1 < path.numPoints());
    var stateAfterClearance = trajectory.getState(lastContactStateIndex + 1);
    assertEquals(expectedHeadingDegrees, stateAfterClearance.pose.getRotation().getDegrees(), 1e-6);
    assertTrue(
        stateAfterClearance.linearVelocity + 1e-9 >= RAMP_VELOCITY_METERS_PER_SECOND,
        "PathPlanner began decelerating before the final module cleared the BUMP");
    assertEquals(expectedHeadingDegrees, path.getGoalEndState().rotation().getDegrees(), 1e-9);
    return trajectory.getTotalTimeSeconds();
  }

  private static void verifyMirror(PathPlannerPath left, PathPlannerPath right) {
    assertEquals(left.getWaypoints().size(), right.getWaypoints().size());
    for (int i = 0; i < left.getWaypoints().size(); i++) {
      var leftWaypoint = left.getWaypoints().get(i);
      var rightWaypoint = right.getWaypoints().get(i);
      assertMirrored(leftWaypoint.anchor(), rightWaypoint.anchor());
      assertMirrored(leftWaypoint.prevControl(), rightWaypoint.prevControl());
      assertMirrored(leftWaypoint.nextControl(), rightWaypoint.nextControl());
    }
  }

  private static void assertMirrored(Translation2d left, Translation2d right) {
    if (left == null) {
      assertNull(right);
      return;
    }
    assertNotNull(right);
    assertEquals(left.getX(), right.getX(), 1e-9);
    assertEquals(FIELD_WIDTH_METERS, left.getY() + right.getY(), 1e-9);
  }
}
