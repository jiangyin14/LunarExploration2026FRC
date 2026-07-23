package frc.robot.autonomous;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.generated.TunerConstants;
import java.nio.file.Files;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.junit.jupiter.api.Test;

class PathPlannerRampFlightTest {
  private static final double FIELD_WIDTH_METERS = 8.07;

  @Test
  void routeAutosShuttleBetweenWaypoint7AndEndpointAtSixtyPercentSpin() throws Exception {
    for (PathPlannerPath path : loadRoutePaths()) {
      var sourceWaypoints = path.getWaypoints();
      var waypoint7 = sourceWaypoints.get(7).anchor();
      var endpoint = sourceWaypoints.get(sourceWaypoints.size() - 1).anchor();
      var shuttlePaths = PathPlannerAutos.createShuttlePaths(path);

      assertEquals(2, shuttlePaths.size());
      assertShuttleLeg(shuttlePaths.get(0), endpoint, waypoint7);
      assertShuttleLeg(shuttlePaths.get(1), waypoint7, endpoint);
      assertEquals(path.getGlobalConstraints(), shuttlePaths.get(0).getGlobalConstraints());
      assertEquals(path.getGlobalConstraints(), shuttlePaths.get(1).getGlobalConstraints());
    }
    assertEquals(
        TunerConstants.kMaxAngularRateRadiansPerSecond * 0.60,
        PathPlannerAutos.autoSpinRateRadiansPerSecond(),
        1e-9);
  }

  @Test
  void rightPathIsAnExactFieldWidthMirrorOfLeftPath() throws Exception {
    var paths = loadRoutePaths();
    PathPlannerPath left = paths[0];
    PathPlannerPath right = paths[1];

    assertEquals(left.getWaypoints().size(), right.getWaypoints().size());
    for (int i = 0; i < left.getWaypoints().size(); i++) {
      assertMirrored(left.getWaypoints().get(i).anchor(), right.getWaypoints().get(i).anchor());
      assertMirrored(
          left.getWaypoints().get(i).prevControl(), right.getWaypoints().get(i).prevControl());
      assertMirrored(
          left.getWaypoints().get(i).nextControl(), right.getWaypoints().get(i).nextControl());
    }

    assertEquals(left.getRotationTargets().size(), right.getRotationTargets().size());
    for (int i = 0; i < left.getRotationTargets().size(); i++) {
      var leftTarget = left.getRotationTargets().get(i);
      var rightTarget = right.getRotationTargets().get(i);
      assertEquals(leftTarget.position(), rightTarget.position(), 1e-9);
      assertEquals(-leftTarget.rotation().getDegrees(), rightTarget.rotation().getDegrees(), 1e-9);
    }
    assertEquals(left.getConstraintZones(), right.getConstraintZones());
    assertEquals(left.getGlobalConstraints(), right.getGlobalConstraints());
    assertEquals(
        -left.getGoalEndState().rotation().getDegrees(),
        right.getGoalEndState().rotation().getDegrees(),
        1e-9);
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
  void pathAutosOwnTheirStartPoseWithoutFmsOrVisionCalibration() throws Exception {
    for (String autoName : new String[] {"LeftGo", "RightGo"}) {
      String json =
          Files.readString(
              Filesystem.getDeployDirectory()
                  .toPath()
                  .resolve("pathplanner/autos/" + autoName + ".auto"));
      JSONObject auto = (JSONObject) new JSONParser().parse(json);
      assertEquals(Boolean.TRUE, auto.get("resetOdom"));
    }
  }

  @Test
  void chooserUsesDriverFriendlyRouteNames() {
    assertEquals("Left Go", PathPlannerAutos.autoDisplayName("LeftGo"));
    assertEquals("Right Go", PathPlannerAutos.autoDisplayName("RightGo"));
    assertEquals(true, PathPlannerAutos.isCompetitionAutoName("LeftGo"));
    assertEquals(true, PathPlannerAutos.isCompetitionAutoName("RightGo"));
    assertEquals(false, PathPlannerAutos.isCompetitionAutoName("\u5de6\u5f00"));
    assertEquals(false, PathPlannerAutos.isCompetitionAutoName("\u53f3\u5f00"));
  }

  private static void assertShuttleLeg(
      PathPlannerPath path, Translation2d expectedStart, Translation2d expectedEnd) {
    assertEquals(2, path.getWaypoints().size());
    assertEquals(expectedStart, path.getWaypoints().get(0).anchor());
    assertEquals(expectedEnd, path.getWaypoints().get(1).anchor());
    assertEquals(0.0, path.getIdealStartingState().velocityMPS(), 1e-9);
    assertEquals(0.0, path.getGoalEndState().velocityMPS(), 1e-9);
  }

  private static PathPlannerPath[] loadRoutePaths() throws Exception {
    NamedCommands.registerCommand("Start Clockwise Auto Spin", Commands.none());
    NamedCommands.registerCommand("Start Counterclockwise Auto Spin", Commands.none());
    PathPlannerPath.clearCache();
    return new PathPlannerPath[] {
      PathPlannerPath.fromPathFile("LeftGo"), PathPlannerPath.fromPathFile("RightGo")
    };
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
