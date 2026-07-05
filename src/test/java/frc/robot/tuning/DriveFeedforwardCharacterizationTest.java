package frc.robot.tuning;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class DriveFeedforwardCharacterizationTest {
  @Test
  void fitsKsAndKvFromVoltageRampSamples() {
    DriveFeedforwardCharacterization characterization = new DriveFeedforwardCharacterization();

    for (int i = 1; i <= 30; i++) {
      double velocityRps = i * 0.08;
      double volts = 0.22 + 0.124 * velocityRps;
      characterization.addSample(volts, velocityRps);
    }

    DriveFeedforwardCharacterization.Result result = characterization.calculate();

    assertTrue(result.valid());
    assertEquals(0.22, result.kS(), 1.0e-9);
    assertEquals(0.124, result.kV(), 1.0e-9);
  }

  @Test
  void rejectsTooFewMovingSamples() {
    DriveFeedforwardCharacterization characterization = new DriveFeedforwardCharacterization();

    characterization.addSample(0.3, 0.2);
    characterization.addSample(0.4, 0.3);

    DriveFeedforwardCharacterization.Result result = characterization.calculate();

    assertFalse(result.valid());
    assertEquals(2, result.sampleCount());
  }

  @Test
  void rejectsSamplesWithoutVelocitySpread() {
    DriveFeedforwardCharacterization characterization = new DriveFeedforwardCharacterization();

    for (int i = 0; i < 12; i++) {
      characterization.addSample(0.5 + i * 0.01, 0.2);
    }

    DriveFeedforwardCharacterization.Result result = characterization.calculate();

    assertFalse(result.valid());
  }
}
