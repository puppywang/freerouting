package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.geometry.planar.FloatPoint;
import java.util.List;
import org.junit.jupiter.api.Test;

/** free-router fork: where the length difference of a pair comes from. */
class SkewSourceTest {

  private static FloatPoint p(double x, double y) {
    return new FloatPoint(x, y);
  }

  @Test
  void mainPathJoinsTracesAndLeavesOutStubs() {
    // two traces joined at (100, 0) (one reversed), and a short stub off (50, 0)
    List<List<FloatPoint>> traces =
        List.of(
            List.of(p(0, 0), p(50, 0), p(100, 0)),
            List.of(p(300, 0), p(200, 0), p(100, 0)),
            List.of(p(50, 0), p(50, 10)));
    List<FloatPoint> path = SkewSource.mainPath(traces, 1);
    assertEquals(300.0, MeanderGeometry.floatLength(path), 1e-9);
    FloatPoint first = path.get(0);
    FloatPoint last = path.get(path.size() - 1);
    assertTrue((first.x == 0 && last.x == 300) || (first.x == 300 && last.x == 0), "ends " + path);
  }

  @Test
  void detourIsFoundWhereItIs() {
    // short leg straight along y = 0; long leg along y = 4 with a 20 high detour at x = 600..640
    List<FloatPoint> shortLeg = List.of(p(0, 0), p(1000, 0));
    List<FloatPoint> longLeg =
        List.of(p(0, 4), p(600, 4), p(600, 24), p(640, 24), p(640, 4), p(1000, 4));
    SkewSource.Result r = SkewSource.locate(shortLeg, longLeg, 5, 60);
    assertNotNull(r);
    assertEquals(620, r.at().x, 40);
    assertTrue(r.share() > 0.9, "share " + r.share());
  }

  @Test
  void reversedLongLegGivesTheSameSource() {
    List<FloatPoint> shortLeg = List.of(p(0, 0), p(1000, 0));
    List<FloatPoint> longLeg =
        List.of(p(1000, 4), p(300, 4), p(300, 34), p(330, 34), p(330, 4), p(0, 4));
    SkewSource.Result r = SkewSource.locate(shortLeg, longLeg, 5, 60);
    assertNotNull(r);
    assertEquals(315, r.at().x, 40);
  }

  @Test
  void extraLengthAtTheEndIsFoundAtTheEnd() {
    // the long leg goes on 30 beyond the end of the short one (an offset pad)
    List<FloatPoint> shortLeg = List.of(p(0, 0), p(1000, 0));
    List<FloatPoint> longLeg = List.of(p(0, 4), p(1000, 4), p(1000, 34));
    SkewSource.Result r = SkewSource.locate(shortLeg, longLeg, 5, 60);
    assertNotNull(r);
    assertTrue(r.at().x > 940, "at " + r.at());
  }

  @Test
  void noSourceWhenTheShortLegIsNotShorter() {
    List<FloatPoint> a = List.of(p(0, 0), p(1000, 0));
    List<FloatPoint> b = List.of(p(0, 4), p(1000, 4));
    assertNull(SkewSource.locate(a, b, 5, 60));
  }
}
