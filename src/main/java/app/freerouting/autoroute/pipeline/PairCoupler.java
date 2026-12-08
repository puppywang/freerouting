package app.freerouting.autoroute.pipeline;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.List;

/**
 * free-router fork: after routing, pulls the legs of each differential pair together.
 *
 * <p>The maze search with the pair corridor ({@link app.freerouting.autoroute.maze.PairCorridor})
 * makes the second leg take the same way as the first (same side of obstacles, same layers), but
 * the located trace may still run anywhere inside the free room next to the partner. This pass
 * looks for straight segments of one leg that run parallel to a segment of the other leg on the
 * same layer, a little too far apart, and moves the overlapping part of the segment towards the
 * partner with two 45 degree jogs, down to the pair pitch. End points stay where they are, so no
 * connection changes. Every candidate is checked with the board's clearance check before it
 * replaces the trace.
 *
 * <p>Off unless {@code autorouter.pair_couple_pull} is true.
 */
final class PairCoupler {

  private PairCoupler() {}

  /** A straight orthogonal or diagonal segment with integer end points. */
  private record Seg(IntPoint a, IntPoint b, int[] u, long steps) {}

  static String apply(RoutingBoard board, RouterSettings settings) {
    if (settings.autorouter == null || !Boolean.TRUE.equals(settings.autorouter.pairCouplePull)) {
      return null;
    }
    StringBuilder log = new StringBuilder();
    for (int[] pair : PairLengthMatcher.pairs(board, settings)) {
      int moves = 0;
      for (int guard = 0; guard < 200; guard++) {
        boolean moved = pullOnce(board, pair[1], pair[0]) || pullOnce(board, pair[0], pair[1]);
        if (!moved) {
          break;
        }
        moves++;
      }
      if (moves > 0) {
        log.append(log.isEmpty() ? "" : "; ")
            .append(board.rules.nets.get(pair[0]).name)
            .append('/')
            .append(board.rules.nets.get(pair[1]).name)
            .append(": ")
            .append(moves)
            .append(" segment(s) pulled");
      }
    }
    return log.isEmpty() ? null : "Pair coupling: " + log;
  }

  private static List<PolylineTrace> traces(RoutingBoard board, int netNo) {
    List<PolylineTrace> out = new ArrayList<>();
    for (Item item : board.getConnectableItems(netNo)) {
      if (item instanceof PolylineTrace t) {
        out.add(t);
      }
    }
    return out;
  }

  private static Seg seg(Point p, Point q) {
    if (!(p instanceof IntPoint a) || !(q instanceof IntPoint b)) {
      return null;
    }
    long dx = (long) b.x - a.x;
    long dy = (long) b.y - a.y;
    if (dx == 0 && dy == 0) {
      return null;
    }
    if (dx == 0 || dy == 0 || Math.abs(dx) == Math.abs(dy)) {
      return new Seg(
          a, b, new int[] {Long.signum(dx), Long.signum(dy)}, Math.max(Math.abs(dx), Math.abs(dy)));
    }
    return null;
  }

  /** Moves one segment of {@code moverNet} towards {@code anchorNet}; true if something moved. */
  private static boolean pullOnce(RoutingBoard board, int moverNet, int anchorNet) {
    List<PolylineTrace> anchors = traces(board, anchorNet);
    for (PolylineTrace mover : traces(board, moverNet)) {
      if (mover.isUserFixed()) {
        continue;
      }
      Point[] c = mover.polyline().corners();
      for (int i = 0; i + 1 < c.length; i++) {
        Seg m = seg(c[i], c[i + 1]);
        if (m == null) {
          continue;
        }
        for (PolylineTrace anchor : anchors) {
          if (anchor.getLayer() != mover.getLayer()) {
            continue;
          }
          int clearance =
              board.rules.clearanceMatrix.getValue(
                  mover.clearanceClassIndex(),
                  anchor.clearanceClassIndex(),
                  mover.getLayer(),
                  true);
          double pitch = mover.getHalfWidth() + anchor.getHalfWidth() + clearance;
          Point[] ac = anchor.polyline().corners();
          for (int j = 0; j + 1 < ac.length; j++) {
            Seg s = seg(ac[j], ac[j + 1]);
            if (s == null || !parallel(m.u(), s.u())) {
              continue;
            }
            Point[] moved = pulled(c, i, m, s, pitch);
            if (moved == null) {
              continue;
            }
            if (tryChange(board, mover, moved)) {
              return true;
            }
          }
        }
      }
    }
    return false;
  }

  private static boolean parallel(int[] u, int[] v) {
    return (u[0] == v[0] && u[1] == v[1]) || (u[0] == -v[0] && u[1] == -v[1]);
  }

  /** Mover corners with the overlap of m pulled towards s, or null. */
  private static Point[] pulled(Point[] c, int i, Seg m, Seg s, double pitch) {
    int[] u = m.u();
    double unit = (u[0] != 0 && u[1] != 0) ? Math.sqrt(2) : 1;
    int[] n = {-u[1], u[0]}; // same length as u
    // signed perpendicular distance of the anchor line from the mover line
    double d = ((double) (s.a().x - m.a().x) * n[0] + (double) (s.a().y - m.a().y) * n[1]) / unit;
    double gap = Math.abs(d);
    if (gap <= pitch * 1.05 || gap > pitch * 6) {
      return null;
    }
    int side = d > 0 ? 1 : -1;
    // anchor end points projected on the mover, in steps of u
    double uu = (double) u[0] * u[0] + (double) u[1] * u[1];
    double ta = ((double) (s.a().x - m.a().x) * u[0] + (double) (s.a().y - m.a().y) * u[1]) / uu;
    double tb = ((double) (s.b().x - m.a().x) * u[0] + (double) (s.b().y - m.a().y) * u[1]) / uu;
    long o0 = (long) Math.ceil(Math.max(0, Math.min(ta, tb)));
    long o1 = (long) Math.floor(Math.min(m.steps(), Math.max(ta, tb)));
    // jog depth in steps: the perpendicular move per step is `unit`
    long k = (long) Math.floor((gap - pitch * 1.02) / unit);
    if (k < 1 || (o1 - o0) * unit < 3 * pitch) {
      return null;
    }
    long a0 = Math.max(0, o0 - k);
    long a1 = Math.min(m.steps(), o1 + k);
    if (a1 - a0 < 2 * k + 1) {
      return null;
    }
    List<Point> out = new ArrayList<>();
    for (int q = 0; q <= i; q++) {
      out.add(c[q]);
    }
    if (a0 > 0) {
      out.add(at(m.a(), u, n, a0, 0));
    }
    out.add(at(m.a(), u, n, a0 + k, side * k));
    out.add(at(m.a(), u, n, a1 - k, side * k));
    if (a1 < m.steps()) {
      out.add(at(m.a(), u, n, a1, 0));
    }
    for (int q = i + 1; q < c.length; q++) {
      out.add(c[q]);
    }
    return out.toArray(new Point[0]);
  }

  private static IntPoint at(IntPoint a, int[] u, int[] n, long along, long out) {
    return new IntPoint(
        (int) (a.x + u[0] * along + n[0] * out), (int) (a.y + u[1] * along + n[1] * out));
  }

  private static boolean tryChange(RoutingBoard board, PolylineTrace trace, Point[] corners) {
    Polyline poly = new Polyline(corners);
    if (poly.cornerCount() < 2
        || !poly.firstCorner().equals(trace.firstCorner())
        || !poly.lastCorner().equals(trace.lastCorner())) {
      return false;
    }
    if (!board.checkPolylineTrace(
        poly,
        trace.getLayer(),
        trace.getHalfWidth(),
        trace.netNumbers,
        trace.clearanceClassIndex())) {
      return false;
    }
    trace.change(poly);
    return true;
  }
}
