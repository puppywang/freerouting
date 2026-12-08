package app.freerouting.autoroute.maze;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

import app.freerouting.settings.AutorouterSettings;
import app.freerouting.util.gson.GsonProvider;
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
    assertNull(s.meanderPlainRectangles);
    assertNull(s.pairSkewSourceWindowMm);
  }

  @Test
  void matchingSettingsReadFromJsonAndSurviveClone() {
    AutorouterSettings s =
        GsonProvider.GSON.fromJson(
            "{\"meander_plain_rectangles\": false, \"pair_skew_source_window_mm\": 5}",
            AutorouterSettings.class);
    assertEquals(Boolean.FALSE, s.meanderPlainRectangles);
    assertEquals(5.0, s.pairSkewSourceWindowMm, 1e-9);
    AutorouterSettings c = s.clone();
    assertEquals(Boolean.FALSE, c.meanderPlainRectangles);
    assertEquals(5.0, c.pairSkewSourceWindowMm, 1e-9);
  }
}
