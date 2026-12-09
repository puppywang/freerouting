package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.geometry.planar.FloatPoint;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import java.util.List;
import org.junit.jupiter.api.Test;

/** free-router fork: geometry of chamfered meander bumps. */
class MeanderGeometryTest {

  private static final IntPoint O = new IntPoint(0, 0);

  @Test
  void directionOfOrthogonalDiagonalAndOtherSegments() {
    assertArrayEquals(new int[] {1, 0}, MeanderGeometry.direction(O, new IntPoint(50, 0)));
    assertArrayEquals(new int[] {0, -1}, MeanderGeometry.direction(O, new IntPoint(0, -7)));
    assertArrayEquals(new int[] {-1, 1}, MeanderGeometry.direction(O, new IntPoint(-9, 9)));
    assertNull(MeanderGeometry.direction(O, new IntPoint(10, 3)));
    assertNull(MeanderGeometry.direction(O, O));
  }

  @Test
  void orthogonalBumpHasOnlyFortyFiveDegreeTurns() {
    int[] u = {1, 0};
    int[] nv = {0, 1};
    List<IntPoint> b = MeanderGeometry.bump(O, u, nv, 100, 60, 90, 20);
    assertEquals(
        List.of(
            new IntPoint(100, 0),
            new IntPoint(120, 20),
            new IntPoint(120, 70),
            new IntPoint(140, 90),
            new IntPoint(160, 90),
            new IntPoint(180, 70),
            new IntPoint(180, 20),
            new IntPoint(200, 0)),
        b);
    assertFortyFiveDegreeTurns(b);
    assertEquals(MeanderGeometry.span(60, 20), 200 - 100);
  }

  @Test
  void bumpOnTheOtherSideMirrors() {
    List<IntPoint> b = MeanderGeometry.bump(O, new int[] {1, 0}, new int[] {0, -1}, 0, 60, 90, 20);
    assertEquals(new IntPoint(40, -90), b.get(3));
    assertTrue(b.stream().allMatch(p -> p.y <= 0));
  }

  @Test
  void diagonalBumpStaysOnIntegerPointsWithFortyFiveDegreeTurns() {
    int[] u = {1, 1};
    int[] nv = MeanderGeometry.normals(u)[0];
    assertArrayEquals(new int[] {-1, 1}, nv);
    List<IntPoint> b = MeanderGeometry.bump(O, u, nv, 10, 30, 40, 10);
    assertFortyFiveDegreeTurns(b);
    // top corner: along 10 + 10 + 10 = 30 steps, out 40 steps
    assertEquals(new IntPoint(30 - 40, 30 + 40), b.get(3));
  }

  @Test
  void addedLengthMatchesTheCorners() {
    // orthogonal and diagonal, with and without chamfer
    for (int[] u : new int[][] {{1, 0}, {1, 1}}) {
      int[] nv = MeanderGeometry.normals(u)[1];
      for (long[] whc : new long[][] {{60, 90, 20}, {60, 90, 0}, {30, 12, 4}, {9, 9, 3}}) {
        List<IntPoint> b = MeanderGeometry.bump(O, u, nv, 0, whc[0], whc[1], whc[2]);
        double straight = MeanderGeometry.span(whc[0], whc[2]) * MeanderGeometry.unit(u);
        double expected = MeanderGeometry.length(b) - straight;
        assertEquals(
            expected,
            MeanderGeometry.addedLength(whc[1], whc[2], MeanderGeometry.unit(u)),
            1e-6,
            "w,h,c=" + whc[0] + "," + whc[1] + "," + whc[2]);
      }
    }
  }

  @Test
  void degenerateBumpDropsRepeatedCorners() {
    // h = 2c and w = 2c: no straight legs and no flat top, a plain triangle remains
    List<IntPoint> b = MeanderGeometry.bump(O, new int[] {1, 0}, new int[] {0, 1}, 0, 20, 20, 10);
    assertEquals(List.of(new IntPoint(0, 0), new IntPoint(20, 20), new IntPoint(40, 0)), b);
  }

  @Test
  void chamferIsASixthOfTheSmallerSide() {
    assertEquals(10, MeanderGeometry.chamfer(60, 90));
    assertEquals(2, MeanderGeometry.chamfer(60, 12));
    assertEquals(0, MeanderGeometry.chamfer(60, 5));
  }

  @Test
  void runOfBumpsKeepsTheLegsTheSpacingApart() {
    int[] u = {1, 0};
    int[] nv = {0, 1};
    long w = 60;
    long c = 15;
    long between = w - 2 * c;
    List<IntPoint> r = MeanderGeometry.run(O, u, nv, 0, 3, w, 90, c, between);
    assertFortyFiveDegreeTurns(r);
    assertEquals(new IntPoint(0, 0), r.get(0));
    assertEquals(
        new IntPoint((int) MeanderGeometry.runSpan(3, MeanderGeometry.span(w, c), between), 0),
        r.get(r.size() - 1));
    // legs: x = 15 and 75 for the first bump, 135 and 195 for the second: all 60 apart
    assertEquals(new IntPoint(75, 15), r.get(6));
    assertEquals(new IntPoint(135, 15), r.get(9));
    double straight = MeanderGeometry.runSpan(3, MeanderGeometry.span(w, c), between);
    assertEquals(
        3 * MeanderGeometry.addedLength(90, c, 1), MeanderGeometry.length(r) - straight, 1e-6);
  }

  @Test
  void heightForIsTheSmallestThatCovers() {
    double unit = 1;
    long h = MeanderGeometry.heightFor(100, 60, 5, 500, unit);
    assertTrue(MeanderGeometry.addedLength(h, MeanderGeometry.chamfer(60, h), unit) >= 100);
    assertTrue(MeanderGeometry.addedLength(h - 1, MeanderGeometry.chamfer(60, h - 1), unit) < 100);
    // capped at hMax, raised to hMin
    assertEquals(40, MeanderGeometry.heightFor(1e6, 60, 5, 40, unit));
    assertEquals(30, MeanderGeometry.heightFor(1, 60, 30, 40, unit));
    assertEquals(0, MeanderGeometry.heightFor(10, 60, 50, 40, unit));
  }

  @Test
  void spliceReplacesTheSegment() {
    Point[] c = {
      new IntPoint(-50, 0), new IntPoint(0, 0), new IntPoint(300, 0), new IntPoint(300, 80)
    };
    List<IntPoint> b =
        MeanderGeometry.bump(
            new IntPoint(0, 0), new int[] {1, 0}, new int[] {0, -1}, 100, 60, 90, 20);
    Point[] out = MeanderGeometry.splice(c, 1, b);
    // the corner at (0, 0) lies on the straight run from (-50, 0) to the bump and is dropped
    assertEquals(new IntPoint(-50, 0), out[0]);
    assertEquals(new IntPoint(100, 0), out[1]);
    assertEquals(new IntPoint(200, 0), out[out.length - 3]);
    assertEquals(new IntPoint(300, 80), out[out.length - 1]);
    assertEquals(4 + b.size() - 1, out.length);
  }

  @Test
  void lowAmplitudeCentrelineGrowthCannotPassThroughItsOwnCopper() {
    Point[] original = {new IntPoint(-1000, 0), new IntPoint(3000, 0)};
    List<IntPoint> bump =
        MeanderGeometry.bump(O, new int[] {1, 0}, new int[] {0, 1}, 0, 600, 50, 8);
    Point[] candidate = MeanderGeometry.splice(original, 0, bump);
    assertTrue(MeanderGeometry.length(List.of(candidate)) > 4000);
    assertFalse(
        MeanderGeometry.copperSeparated(candidate, 241.3),
        "A 50 um excursion inside 241.3 um copper is a shortcut, not valid delay");
  }

  @Test
  void fullSizeBumpsAndJoinedChamferCornersRemainLegal() {
    Point[] original = {new IntPoint(-1000, 0), new IntPoint(3000, 0)};
    List<IntPoint> bump =
        MeanderGeometry.bump(O, new int[] {1, 0}, new int[] {0, 1}, 0, 600, 600, 100);
    assertTrue(MeanderGeometry.copperSeparated(MeanderGeometry.splice(original, 0, bump), 395));
    Point[] corner = {new IntPoint(-1000, 0), O, new IntPoint(100, 100), new IntPoint(100, 1000)};
    assertTrue(MeanderGeometry.copperSeparated(corner, 395));
  }

  @Test
  void returningLegCannotShortAcrossTheInsideOfTurn() {
    Point[] hairpin = {O, new IntPoint(1000, 0), new IntPoint(1000, 200), new IntPoint(0, 200)};
    assertFalse(MeanderGeometry.copperSeparated(hairpin, 241.3));
  }

  @Test
  void segmentDistance() {
    FloatPoint a = new FloatPoint(0, 0);
    FloatPoint b = new FloatPoint(100, 0);
    assertEquals(
        10,
        MeanderGeometry.segmentDistance(a, b, new FloatPoint(0, 10), new FloatPoint(100, 10)),
        1e-9);
    assertEquals(
        0,
        MeanderGeometry.segmentDistance(a, b, new FloatPoint(50, -5), new FloatPoint(50, 5)),
        1e-9);
    assertEquals(
        5,
        MeanderGeometry.segmentDistance(a, b, new FloatPoint(103, 4), new FloatPoint(200, 4)),
        1e-9);
  }

  @Test
  void startsGoOutwardsFromTheCentreWithinBounds() {
    assertEquals(List.of(50L, 45L, 55L, 40L, 60L), PairLengthMatcher.starts(50, 40, 60, 5, 16));
    assertEquals(List.of(60L, 55L, 50L), PairLengthMatcher.starts(90, 50, 60, 5, 16));
    assertEquals(List.of(50L, 45L, 55L), PairLengthMatcher.starts(50, 0, 100, 5, 3));
  }

  private static void assertFortyFiveDegreeTurns(List<IntPoint> pts) {
    for (int i = 1; i + 1 < pts.size(); i++) {
      double ax = pts.get(i).x - pts.get(i - 1).x;
      double ay = pts.get(i).y - pts.get(i - 1).y;
      double bx = pts.get(i + 1).x - pts.get(i).x;
      double by = pts.get(i + 1).y - pts.get(i).y;
      double cos = (ax * bx + ay * by) / Math.hypot(ax, ay) / Math.hypot(bx, by);
      assertEquals(Math.sqrt(0.5), cos, 1e-9, "turn at corner " + i + " of " + pts);
    }
  }
}
