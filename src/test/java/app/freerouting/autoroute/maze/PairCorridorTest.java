package app.freerouting.autoroute.maze;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

import app.freerouting.settings.AutorouterSettings;
import org.junit.jupiter.api.Test;

/** free-router fork: geometry of the pair corridor, and that it is off by default. */
class PairCorridorTest {

  @Test
  void segmentDistanceOfParallelSegments() {
    double[] s = {0, 10, 100, 10};
    assertEquals(100.0, PairCorridor.segmentDistanceSquare(0, 0, 100, 0, s), 1e-9);
  }

  @Test
  void segmentDistanceOfCrossingSegmentsIsZero() {
    double[] s = {50, -10, 50, 10};
    assertEquals(0.0, PairCorridor.segmentDistanceSquare(0, 0, 100, 0, s), 1e-9);
  }

  @Test
  void segmentDistanceToEndPoint() {
    double[] s = {103, 4, 200, 4};
    // nearest points: (100, 0) and (103, 4) -> 3-4-5
    assertEquals(25.0, PairCorridor.segmentDistanceSquare(0, 0, 100, 0, s), 1e-9);
  }

  @Test
  void forkSettingsAreOffByDefault() {
    AutorouterSettings s = new AutorouterSettings();
    assertNull(s.pairs);
    assertNull(s.pairCorridorCost);
    assertNull(s.pairCouplePull);
    assertNull(s.pairSkewTargetMm);
  }
}
