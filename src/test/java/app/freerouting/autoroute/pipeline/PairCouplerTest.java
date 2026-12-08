package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import org.junit.jupiter.api.Test;

/** free-router fork: geometry of the pair pull (segment shift and jog). */
class PairCouplerTest {

  private static IntPoint p(int x, int y) {
    return new IntPoint(x, y);
  }

  private static Point[] poly(int... xy) {
    Point[] out = new Point[xy.length / 2];
    for (int i = 0; i < out.length; i++) {
      out[i] = p(xy[2 * i], xy[2 * i + 1]);
    }
    return out;
  }

  /** Every segment orthogonal or diagonal, with integer corners. */
  private static void assertStraight45(Point[] c) {
    for (int i = 0; i + 1 < c.length; i++) {
      assertTrue(c[i] instanceof IntPoint, "integer corner " + i);
      assertNotNull(PairCoupler.seg(c[i], c[i + 1]), "45 degree segment " + i);
    }
  }

  private static void assertEndsKept(Point[] before, Point[] after) {
    assertEquals(before[0], after[0]);
    assertEquals(before[before.length - 1], after[after.length - 1]);
  }

  @Test
  void offsetAndOverlapOfParallelSegments() {
    PairCoupler.Seg m = PairCoupler.seg(p(0, 0), p(100, 0));
    PairCoupler.Seg s = PairCoupler.seg(p(80, 30), p(20, 30));
    assertEquals(30.0, PairCoupler.offset(m, s), 1e-9);
    // s runs the other way, so its normal points the other way too
    assertEquals(30.0, PairCoupler.offset(s, m), 1e-9);
    assertArrayEquals(new long[] {20, 80}, PairCoupler.overlap(m, s));
  }

  @Test
  void offsetOfDiagonalSegmentsIsTheEuclideanDistance() {
    PairCoupler.Seg m = PairCoupler.seg(p(0, 0), p(100, 100));
    PairCoupler.Seg s = PairCoupler.seg(p(-10, 10), p(90, 110));
    assertEquals(10 * Math.sqrt(2), Math.abs(PairCoupler.offset(m, s)), 1e-9);
  }

  @Test
  void nonStraightSegmentIsNotASeg() {
    assertNull(PairCoupler.seg(p(0, 0), p(100, 30)));
    assertNull(PairCoupler.seg(p(5, 5), p(5, 5)));
  }

  @Test
  void shiftOrthogonalSegmentBetweenOrthogonalNeighbours() {
    Point[] c = poly(0, 0, 0, 100, 200, 100, 200, 0);
    PairCoupler.Seg m = PairCoupler.seg(c[1], c[2]);
    Point[] out = PairCoupler.shifted(c, 1, m, -1, 30);
    assertArrayEquals(poly(0, 0, 0, 70, 200, 70, 200, 0), out);
  }

  @Test
  void shiftOrthogonalSegmentBetweenDiagonalNeighbours() {
    // corners slide along the 45 degree neighbours: the offset corner of the partner
    Point[] c = poly(0, 0, 50, 50, 150, 50, 200, 0);
    PairCoupler.Seg m = PairCoupler.seg(c[1], c[2]);
    Point[] out = PairCoupler.shifted(c, 1, m, -1, 10);
    assertArrayEquals(poly(0, 0, 40, 40, 160, 40, 200, 0), out);
    assertStraight45(out);
    assertEndsKept(c, out);
  }

  @Test
  void shiftDiagonalSegmentBetweenOrthogonalNeighbours() {
    Point[] c = poly(0, 0, 100, 0, 200, 100, 300, 100);
    PairCoupler.Seg m = PairCoupler.seg(c[1], c[2]);
    // normal of (1, 1) is (-1, 1): 10 steps move the line x - y = 100 to x - y = 80
    Point[] out = PairCoupler.shifted(c, 1, m, 1, 10);
    assertArrayEquals(poly(0, 0, 80, 0, 180, 100, 300, 100), out);
    assertStraight45(out);
  }

  @Test
  void shiftDiagonalSegmentBetweenDiagonalNeighbours() {
    // a 90 degree corner of two diagonals on each side
    Point[] c = poly(0, 0, 100, 100, 200, 0, 300, 100);
    PairCoupler.Seg m = PairCoupler.seg(c[1], c[2]);
    Point[] out = PairCoupler.shifted(c, 1, m, 1, 10);
    assertNotNull(out);
    assertStraight45(out);
    assertEndsKept(c, out);
    PairCoupler.Seg moved = PairCoupler.seg(out[1], out[2]);
    assertEquals(10 * Math.sqrt(2), Math.abs(PairCoupler.offset(m, moved)), 1e-9);
  }

  @Test
  void shiftThatWouldFoldANeighbourIsRefused() {
    Point[] c = poly(0, 0, 0, 5, 200, 5, 200, 0);
    PairCoupler.Seg m = PairCoupler.seg(c[1], c[2]);
    assertNull(PairCoupler.shifted(c, 1, m, -1, 10));
  }

  @Test
  void endSegmentsAreNotShifted() {
    Point[] c = poly(0, 0, 100, 0, 100, 100);
    assertNull(PairCoupler.shifted(c, 0, PairCoupler.seg(c[0], c[1]), 1, 10));
    assertNull(PairCoupler.shifted(c, 1, PairCoupler.seg(c[1], c[2]), 1, 10));
  }

  @Test
  void jogMovesTheOverlapWithFortyFiveDegreeJogs() {
    Point[] c = poly(0, 0, 1000, 0);
    PairCoupler.Seg m = PairCoupler.seg(c[0], c[1]);
    Point[] out = PairCoupler.jogged(c, 0, m, 200, 800, 1, 50);
    assertArrayEquals(poly(0, 0, 150, 0, 200, 50, 800, 50, 850, 0, 1000, 0), out);
    assertStraight45(out);
    assertEndsKept(c, out);
  }

  @Test
  void jogFromAnEndPointStartsAtThePad() {
    // pad exit: the overlap starts at the end point, the jog leaves the pad at 45 degrees
    Point[] c = poly(0, 0, 1000, 0, 1000, 500);
    PairCoupler.Seg m = PairCoupler.seg(c[0], c[1]);
    Point[] out = PairCoupler.jogged(c, 0, m, 0, 600, -1, 40);
    assertArrayEquals(poly(0, 0, 40, -40, 600, -40, 640, 0, 1000, 0, 1000, 500), out);
    assertStraight45(out);
    assertEndsKept(c, out);
  }

  @Test
  void jogOnADiagonalSegment() {
    Point[] c = poly(0, 0, 1000, 1000);
    PairCoupler.Seg m = PairCoupler.seg(c[0], c[1]);
    Point[] out = PairCoupler.jogged(c, 0, m, 200, 800, 1, 20);
    assertNotNull(out);
    assertStraight45(out);
    assertEndsKept(c, out);
    PairCoupler.Seg moved = PairCoupler.seg(out[2], out[3]);
    assertEquals(20 * Math.sqrt(2), Math.abs(PairCoupler.offset(m, moved)), 1e-9);
  }

  @Test
  void jogTooShortIsRefused() {
    Point[] c = poly(0, 0, 1000, 0);
    PairCoupler.Seg m = PairCoupler.seg(c[0], c[1]);
    assertNull(PairCoupler.jogged(c, 0, m, 500, 500, 1, 100));
  }

  @Test
  void movesOfAnInnerSegmentIncludeShiftAndJog() {
    Point[] c = poly(0, 0, 0, 100, 1000, 100, 1000, 0);
    PairCoupler.Seg m = PairCoupler.seg(c[1], c[2]);
    PairCoupler.Seg s = PairCoupler.seg(p(200, 40), p(800, 40));
    assertEquals(2, PairCoupler.moves(c, 1, m, s, -1, 30).size());
  }

  @Test
  void windowsStartWithTheWholeOverlapAndKeepLongParts() {
    java.util.List<long[]> w = PairCoupler.windows(0, 400, 150);
    assertArrayEquals(new long[] {0, 400}, w.get(0));
    // quarters trimmed (300 long), halves (200), middle half (200); all >= 150
    assertEquals(6, w.size());
    assertEquals(1, PairCoupler.windows(0, 400, 350).size());
    assertEquals(0, PairCoupler.windows(0, 100, 150).size());
  }

  @Test
  void jogOnPartOfTheOverlap() {
    Point[] c = poly(0, 0, 1000, 0);
    PairCoupler.Seg m = PairCoupler.seg(c[0], c[1]);
    PairCoupler.Seg s = PairCoupler.seg(p(100, 80), p(900, 80));
    // whole overlap, and parts of it: each a valid 45 degree polyline with the ends kept
    java.util.List<Point[]> all = PairCoupler.moves(c, 0, m, s, 1, 40, 200);
    assertTrue(all.size() > 1);
    for (Point[] out : all) {
      assertStraight45(out);
      assertEndsKept(c, out);
    }
  }

  @Test
  void costCountsAddedLengthAndSkewIncrease() {
    assertEquals(0.0, PairCoupler.cost(-5, 10, 10), 1e-9);
    assertEquals(3.0, PairCoupler.cost(3, 8, 10), 1e-9);
    assertEquals(3.0 + PairCoupler.SKEW_WEIGHT * 2, PairCoupler.cost(3, 12, 10), 1e-9);
  }

  @Test
  void lengthOfCorners() {
    assertEquals(
        200 + 100 * Math.sqrt(2), PairCoupler.length(poly(0, 0, 100, 0, 200, 100, 300, 100)), 1e-9);
  }
}
