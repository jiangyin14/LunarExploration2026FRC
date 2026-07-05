package frc.robot.tuning;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class TuningStepPlannerTest {
  @Test
  void smallerFeedbackAcceptsCandidateAndKeepsSearching() {
    PidGains initial = new PidGains(40.0, 0.0, 0.6, 0.10, 3.21, 0.0);
    TuningStepPlanner planner = new TuningStepPlanner(TuningMotorTarget.LF_TURN, initial);

    PidGains firstCandidate = planner.beginCandidate();
    PidGains nextCandidate = planner.applyFeedback(TuningFeedback.SMALLER);

    assertTrue(firstCandidate.kP() > initial.kP());
    assertEquals(firstCandidate, planner.best());
    assertTrue(nextCandidate.kP() >= planner.best().kP());
    assertFalse(planner.hasMechanicalHold());
  }

  @Test
  void largerFeedbackBacktracksAndNeverProducesNegativeGains() {
    PidGains initial = new PidGains(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    TuningStepPlanner planner = new TuningStepPlanner(TuningMotorTarget.LF_FB, initial);

    planner.beginCandidate();
    PidGains afterLarger = planner.applyFeedback(TuningFeedback.LARGER);

    assertTrue(afterLarger.kP() >= 0.0);
    assertTrue(afterLarger.kI() >= 0.0);
    assertTrue(afterLarger.kD() >= 0.0);
    assertTrue(afterLarger.kS() >= 0.0);
    assertTrue(afterLarger.kV() >= 0.0);
    assertTrue(afterLarger.kA() >= 0.0);
  }

  @Test
  void mechanicalFeedbackDoesNotPolluteBestCandidate() {
    PidGains initial = new PidGains(40.0, 0.0, 0.6, 0.10, 3.21, 0.0);
    TuningStepPlanner planner = new TuningStepPlanner(TuningMotorTarget.RF_TURN, initial);

    planner.beginCandidate();
    PidGains afterMechanical = planner.applyFeedback(TuningFeedback.MECHANICAL_GEARING);

    assertEquals(initial, planner.best());
    assertEquals(initial, afterMechanical);
    assertTrue(planner.hasMechanicalHold());
  }

  @Test
  void acceptedCandidatesStayWithinConfiguredLimits() {
    PidGains initial = new PidGains(249.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    TuningStepPlanner planner = new TuningStepPlanner(TuningMotorTarget.LB_TURN, initial);

    planner.beginCandidate();
    PidGains candidate = planner.applyFeedback(TuningFeedback.SMALLER);

    assertTrue(planner.best().kP() <= 250.0);
    assertTrue(candidate.kP() <= 250.0);
  }
}
