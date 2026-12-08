package app.freerouting.autoroute.pipeline;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.structure.Unit;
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
 * <p>The pass looks for a straight segment of one leg that runs parallel to a segment of the other
 * leg on the same layer, a little too far apart, and brings them together down to the pair pitch
 * (half widths plus the larger of the clearance and the pair's coupled spacing). Ways to do it:
 *
 * <ul>
 *   <li><b>shift</b>: an inner segment moves sideways as a whole; its two corners slide along the
 *       neighbouring segments. Two neighbouring segments shifted this way meet in the offset
 *       corner, so the pair stays coupled round corners. On a 45 degree board the new corners are
 *       integer points.
 *   <li><b>jog</b>: the overlap of the segment moves sideways with two 45 degree jogs, the rest
 *       stays. Used where a shift does not fit, and for end segments (pad exits), whose end point
 *       cannot move.
 * </ul>
 *
 * Each of these is tried on either leg, and on both legs half way each. Candidates are tried for
 * the closest gap first (pitch, then 1.5 and 2 pitches); of the ones that pass the board's
 * clearance check the one adding the least length and skew wins. No move may make the pair's length
 * difference larger (hard limit, {@link #SKEW_TOLERANCE_MM}). End points of traces never move, so
 * no connection changes.
 *
 * <p>Runs on the pairs {@link PairRules} marks for pulling (off by default).
 */
final class PairCoupler {

  private PairCoupler() {}

  /** Gaps to pull down to, in pitches, closest first. */
  static final double[] LEVELS = {1.02, 1.5, 2.0};

  /** Segments farther apart than this many pitches do not run alongside each other. */
  static final double MAX_GAP = 6;

  /** The same for end segments (pad exits), where the legs often start a few pitches apart. */
  static final double MAX_GAP_END = 10;

  /** Weight of a skew increase against length added, when choosing between candidates. */
  static final double SKEW_WEIGHT = 4;

  /**
   * Hard limit: no move may make the length difference of the pair larger than this (mm), neither
   * against the skew before the move nor against the skew before the pass. Pulling is not length
   * matching; it must not undo it either.
   */
  static final double SKEW_TOLERANCE_MM = 0.01;

  /**
   * A straight orthogonal or diagonal segment with integer end points: a + t u, 0 <= t <= steps.
   */
  record Seg(IntPoint a, IntPoint b, int[] u, long steps) {
    /** Length of one step of u: 1, or sqrt 2 on a diagonal. */
    double unit() {
      return (u[0] != 0 && u[1] != 0) ? Math.sqrt(2) : 1;
    }

    /** Normal of u, same length as u. */
    int[] n() {
      return new int[] {-u[1], u[0]};
    }
  }

  /** A change of one or two traces. */
  private record Candidate(
      PolylineTrace t1, Point[] c1, PolylineTrace t2, Point[] c2, double cost) {}

  static String apply(RoutingBoard board, RouterSettings settings) {
    double perMm = board.communication.physicalToBoard(1.0, Unit.MM);
    StringBuilder log = new StringBuilder();
    for (PairRules.PairRule rule : PairRules.resolve(board, settings)) {
      if (!rule.pull()) {
        continue;
      }
      double before =
          Math.abs(
              PairLengthMatcher.netLength(board, rule.a())
                  - PairLengthMatcher.netLength(board, rule.b()));
      double tol = board.communication.physicalToBoard(SKEW_TOLERANCE_MM, Unit.MM);
      int moves = 0;
      for (int guard = 0; guard < 400; guard++) {
        if (!pullOnce(board, rule, before + tol, tol)) {
          break;
        }
        moves++;
      }
      if (moves > 0) {
        double after =
            Math.abs(
                PairLengthMatcher.netLength(board, rule.a())
                    - PairLengthMatcher.netLength(board, rule.b()));
        log.append(log.isEmpty() ? "" : "; ")
            .append(board.rules.nets.get(rule.a()).name)
            .append('/')
            .append(board.rules.nets.get(rule.b()).name)
            .append(": ")
            .append(moves)
            .append(" move(s), skew ")
            .append(String.format("%.2f -> %.2f mm", before / perMm, after / perMm));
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

  static Seg seg(Point p, Point q) {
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

  static boolean parallel(int[] u, int[] v) {
    return (u[0] == v[0] && u[1] == v[1]) || (u[0] == -v[0] && u[1] == -v[1]);
  }

  /** Signed distance of the line of s from the line of m, positive on the side of m's normal. */
  static double offset(Seg m, Seg s) {
    int[] n = m.n();
    return ((double) (s.a().x - m.a().x) * n[0] + (double) (s.a().y - m.a().y) * n[1]) / m.unit();
  }

  /** The part of m alongside s, in steps of m: {from, to}; empty if from >= to. */
  static long[] overlap(Seg m, Seg s) {
    int[] u = m.u();
    double uu = (double) u[0] * u[0] + (double) u[1] * u[1];
    double ta = ((double) (s.a().x - m.a().x) * u[0] + (double) (s.a().y - m.a().y) * u[1]) / uu;
    double tb = ((double) (s.b().x - m.a().x) * u[0] + (double) (s.b().y - m.a().y) * u[1]) / uu;
    long o0 = (long) Math.ceil(Math.max(0, Math.min(ta, tb)));
    long o1 = (long) Math.floor(Math.min(m.steps(), Math.max(ta, tb)));
    return new long[] {o0, o1};
  }

  /**
   * Moves one segment pair of the rule's legs closer; true if something moved. The skew afterwards
   * stays within {@code skewCap} and within the current skew plus {@code tol}.
   */
  private static boolean pullOnce(
      RoutingBoard board, PairRules.PairRule rule, double skewCap, double tol) {
    int[] nets = {rule.b(), rule.a()};
    double[] len = {
      PairLengthMatcher.netLength(board, nets[0]), PairLengthMatcher.netLength(board, nets[1])
    };
    double cap = Math.min(skewCap, Math.abs(len[0] - len[1]) + tol);
    for (int x = 0; x < 2; x++) {
      int y = 1 - x;
      List<PolylineTrace> ys = traces(board, nets[y]);
      for (PolylineTrace tx : traces(board, nets[x])) {
        Point[] cx = tx.polyline().corners();
        for (int i = 0; i + 1 < cx.length; i++) {
          Seg m = seg(cx[i], cx[i + 1]);
          if (m == null) {
            continue;
          }
          for (PolylineTrace ty : ys) {
            if (ty.getLayer() != tx.getLayer()) {
              continue;
            }
            double pitch = pitch(board, tx, ty, rule);
            Point[] cy = ty.polyline().corners();
            for (int j = 0; j + 1 < cy.length; j++) {
              Seg s = seg(cy[j], cy[j + 1]);
              if (s == null || !parallel(m.u(), s.u())) {
                continue;
              }
              double gap = Math.abs(offset(m, s));
              boolean end = i == 0 || i + 2 == cx.length || j == 0 || j + 2 == cy.length;
              if (gap <= pitch * 1.05 || gap > pitch * (end ? MAX_GAP_END : MAX_GAP)) {
                continue;
              }
              long[] o = overlap(m, s);
              if ((o[1] - o[0]) * m.unit() < 3 * pitch) {
                continue;
              }
              Candidate best =
                  choose(board, tx, cx, i, m, ty, cy, j, s, gap, pitch, len[x], len[y], cap);
              if (best != null) {
                Polyline old1 = best.t1().polyline();
                Polyline old2 = best.t2() != null ? best.t2().polyline() : null;
                change(best.t1(), best.c1());
                if (best.t2() != null) {
                  change(best.t2(), best.c2());
                }
                // the prediction should hold; if the board measures otherwise, undo and stop
                double skew =
                    Math.abs(
                        PairLengthMatcher.netLength(board, nets[0])
                            - PairLengthMatcher.netLength(board, nets[1]));
                if (skew > cap) {
                  best.t1().change(old1);
                  if (old2 != null) {
                    best.t2().change(old2);
                  }
                  return false;
                }
                return true;
              }
            }
          }
        }
      }
    }
    return false;
  }

  /** Centre distance the two traces may come to. */
  private static double pitch(
      RoutingBoard board, PolylineTrace a, PolylineTrace b, PairRules.PairRule rule) {
    int clearance =
        board.rules.clearanceMatrix.getValue(
            a.clearanceClassIndex(), b.clearanceClassIndex(), a.getLayer(), true);
    return a.getHalfWidth() + b.getHalfWidth() + Math.max(clearance, rule.gap());
  }

  /**
   * Best candidate for bringing segment m of tx (corners cx, index i) and segment s of ty (corners
   * cy, index j) together, or null if none passes the clearance check and keeps the skew within
   * {@code cap}.
   */
  private static Candidate choose(
      RoutingBoard board,
      PolylineTrace tx,
      Point[] cx,
      int i,
      Seg m,
      PolylineTrace ty,
      Point[] cy,
      int j,
      Seg s,
      double gap,
      double pitch,
      double lenX,
      double lenY,
      double cap) {
    boolean moveX = !tx.isUserFixed();
    boolean moveY = !ty.isUserFixed();
    int sideX = offset(m, s) > 0 ? 1 : -1; // tx moves this way along m's normal
    int sideY = offset(s, m) > 0 ? 1 : -1;
    double skew0 = Math.abs(lenX - lenY);
    double oldX = length(cx);
    double oldY = length(cy);
    for (double level : LEVELS) {
      long k = (long) Math.floor((gap - pitch * level) / m.unit());
      if (k < 1) {
        continue;
      }
      Candidate best = null;
      long minSteps = (long) Math.ceil(3 * pitch / m.unit());
      if (moveX) {
        for (Point[] c : moves(cx, i, m, s, sideX, k, minSteps)) {
          best = better(best, single(board, tx, c, oldX, lenX, lenY, skew0, cap));
        }
      }
      if (moveY) {
        for (Point[] c : moves(cy, j, s, m, sideY, k, minSteps)) {
          best = better(best, single(board, ty, c, oldY, lenY, lenX, skew0, cap));
        }
      }
      if (moveX && moveY && k >= 2) {
        List<Point[]> hy = moves(cy, j, s, m, sideY, k - k / 2);
        for (Point[] a : moves(cx, i, m, s, sideX, k / 2)) {
          for (Point[] b : hy) {
            best = better(best, both(board, tx, a, ty, b, oldX, oldY, lenX, lenY, skew0, cap));
          }
        }
      }
      if (best != null) {
        return best;
      }
    }
    return null;
  }

  /** Shifted and jogged versions of segment i (m) of c, k steps towards s. */
  static List<Point[]> moves(Point[] c, int i, Seg m, Seg s, int side, long k) {
    return moves(c, i, m, s, side, k, Long.MAX_VALUE);
  }

  /**
   * Shifted and jogged versions of segment i (m) of c, k steps towards s. With {@code minSteps}
   * set, jogs are also tried on parts of the overlap at least that long (see {@link #windows}), so
   * that a leg can come close where there is room even if something is in the way elsewhere along
   * the overlap; otherwise only on the whole overlap.
   */
  static List<Point[]> moves(Point[] c, int i, Seg m, Seg s, int side, long k, long minSteps) {
    List<Point[]> out = new ArrayList<>(2);
    Point[] shifted = shifted(c, i, m, side, k);
    if (shifted != null) {
      out.add(shifted);
    }
    long[] o = overlap(m, s);
    List<long[]> parts = minSteps == Long.MAX_VALUE ? List.of(o) : windows(o[0], o[1], minSteps);
    for (long[] w : parts) {
      Point[] jogged = jogged(c, i, m, w[0], w[1], side, k);
      if (jogged != null) {
        out.add(jogged);
      }
    }
    return out;
  }

  /**
   * The overlap [o0, o1] and parts of it, whole overlap first: without the first or last quarter,
   * the first or second half, the middle half. Parts shorter than {@code minSteps} are left out.
   */
  static List<long[]> windows(long o0, long o1, long minSteps) {
    long len = o1 - o0;
    long h = len / 2;
    long q = len / 4;
    long[][] all = {
      {o0, o1}, {o0 + q, o1}, {o0, o1 - q}, {o0, o0 + h}, {o0 + h, o1}, {o0 + q, o1 - q}
    };
    List<long[]> out = new ArrayList<>();
    for (long[] w : all) {
      if (w[1] - w[0] < minSteps) {
        continue;
      }
      boolean seen = false;
      for (long[] v : out) {
        seen |= v[0] == w[0] && v[1] == w[1];
      }
      if (!seen) {
        out.add(w);
      }
    }
    return out;
  }

  private static Candidate better(Candidate a, Candidate b) {
    if (a == null) {
      return b;
    }
    return b != null && b.cost() < a.cost() ? b : a;
  }

  private static Candidate single(
      RoutingBoard board,
      PolylineTrace t,
      Point[] c,
      double oldLen,
      double lenSelf,
      double lenOther,
      double skew0,
      double cap) {
    double added = length(c) - oldLen;
    double skew = Math.abs(lenSelf + added - lenOther);
    if (skew > cap || !check(board, t, c)) {
      return null;
    }
    return new Candidate(t, c, null, null, cost(added, skew, skew0));
  }

  private static Candidate both(
      RoutingBoard board,
      PolylineTrace tx,
      Point[] cx,
      PolylineTrace ty,
      Point[] cy,
      double oldX,
      double oldY,
      double lenX,
      double lenY,
      double skew0,
      double cap) {
    double addX = length(cx) - oldX;
    double addY = length(cy) - oldY;
    double skew = Math.abs(lenX + addX - lenY - addY);
    if (skew > cap || !check(board, tx, cx)) {
      return null;
    }
    // the second leg is checked against the first one in its new place
    Polyline old = tx.polyline();
    tx.change(new Polyline(cx));
    boolean ok = check(board, ty, cy);
    tx.change(old);
    if (!ok) {
      return null;
    }
    return new Candidate(tx, cx, ty, cy, cost(addX + addY, skew, skew0));
  }

  static double cost(double added, double skew, double skew0) {
    return Math.max(0, added) + SKEW_WEIGHT * Math.max(0, skew - skew0);
  }

  /**
   * Corners with inner segment i (m) moved k steps along side * normal of m, its corners sliding
   * along the neighbouring segments; null if i is an end segment, a neighbour is not a straight
   * orthogonal or diagonal segment, or the move would fold a neighbour or m itself.
   */
  static Point[] shifted(Point[] c, int i, Seg m, int side, long k) {
    if (i < 1 || i + 2 >= c.length) {
      return null;
    }
    Seg prev = seg(c[i - 1], c[i]);
    Seg next = seg(c[i + 1], c[i + 2]);
    if (prev == null || next == null) {
      return null;
    }
    int[] u = m.u();
    int[] n = m.n();
    long cvu = (long) side * k * ((long) n[0] * u[1] - (long) n[1] * u[0]); // cross(v, u)
    long cp = cross(prev.u(), u);
    long cn = cross(next.u(), u);
    if (cp == 0 || cn == 0 || cvu % cp != 0 || cvu % cn != 0) {
      return null;
    }
    // new corner = old corner + t * neighbour direction, on the shifted line
    long tp = cvu / cp;
    long tn = cvu / cn;
    if (prev.steps() + tp < 1 || next.steps() - tn < 1) {
      return null;
    }
    IntPoint a =
        new IntPoint(m.a().x + (int) (tp * prev.u()[0]), m.a().y + (int) (tp * prev.u()[1]));
    IntPoint b =
        new IntPoint(m.b().x + (int) (tn * next.u()[0]), m.b().y + (int) (tn * next.u()[1]));
    Seg moved = seg(a, b);
    if (moved == null || moved.u()[0] != u[0] || moved.u()[1] != u[1]) {
      return null;
    }
    Point[] out = c.clone();
    out[i] = a;
    out[i + 1] = b;
    return out;
  }

  /**
   * Corners with the part [o0, o1] of segment i (m) moved k steps along side * normal of m, with 45
   * degree jogs at both ends; null if the part is too short for the jogs.
   */
  static Point[] jogged(Point[] c, int i, Seg m, long o0, long o1, int side, long k) {
    int[] u = m.u();
    int[] n = m.n();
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

  private static long cross(int[] a, int[] b) {
    return (long) a[0] * b[1] - (long) a[1] * b[0];
  }

  private static IntPoint at(IntPoint a, int[] u, int[] n, long along, long out) {
    return new IntPoint(
        (int) (a.x + u[0] * along + n[0] * out), (int) (a.y + u[1] * along + n[1] * out));
  }

  static double length(Point[] c) {
    double len = 0;
    for (int q = 0; q + 1 < c.length; q++) {
      len += c[q].toFloat().distance(c[q + 1].toFloat());
    }
    return len;
  }

  private static boolean check(RoutingBoard board, PolylineTrace trace, Point[] corners) {
    Polyline poly = new Polyline(corners);
    return poly.cornerCount() >= 2
        && poly.firstCorner().equals(trace.firstCorner())
        && poly.lastCorner().equals(trace.lastCorner())
        && board.checkPolylineTrace(
            poly,
            trace.getLayer(),
            trace.getHalfWidth(),
            trace.netNumbers,
            trace.clearanceClassIndex());
  }

  private static void change(PolylineTrace trace, Point[] corners) {
    trace.change(new Polyline(corners));
  }
}
