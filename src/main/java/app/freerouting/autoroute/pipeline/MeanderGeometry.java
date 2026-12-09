package app.freerouting.autoroute.pipeline;

import app.freerouting.geometry.planar.FloatPoint;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import java.util.ArrayList;
import java.util.List;

/**
 * free-router fork: geometry of meander bumps, kept apart from the board so it can be unit tested.
 *
 * <p>A bump sits on a straight segment that runs along an orthogonal or diagonal unit step {@code
 * u}; it sticks out along the unit normal {@code nv} (also orthogonal or diagonal, perpendicular to
 * {@code u}). Positions are counted in steps: {@code along} steps of {@code u} and {@code out}
 * steps of {@code nv}, so every corner is an integer point. One step is 1 board unit for an
 * orthogonal segment and sqrt(2) for a diagonal one.
 *
 * <p>The bump is a rectangle of top width {@code w} and height {@code h} whose four 90 degree
 * corners are cut by 45 degree chamfers of {@code c} steps (all turns are 45 degrees):
 *
 * <pre>
 *            (s+c+c, h) ________ (s+c+w-c, h)
 *                     /          \
 *           (s+c, h-c)            (s+c+w, h-c)
 *                |                  |
 *            (s+c, c)             (s+c+w, c)
 *  ___________ /                      \ ___________
 *        (s, 0)                        (s+2c+w, 0)
 * </pre>
 *
 * It takes {@code 2c + w} steps of the segment and adds {@code 2h - (8 - 4 sqrt 2) c} steps of
 * length. With {@code c = 0} it is the plain rectangle of the prototype.
 */
final class MeanderGeometry {

  /** Length lost per step of chamfer: 8 - 4 sqrt(2). */
  static final double CHAMFER_LOSS = 8 - 4 * Math.sqrt(2);

  private MeanderGeometry() {}

  /** Unit step of an orthogonal or diagonal segment a-b, as integers, or null. */
  static int[] direction(IntPoint a, IntPoint b) {
    long dx = (long) b.x - a.x;
    long dy = (long) b.y - a.y;
    if (dx == 0 && dy == 0) {
      return null;
    }
    if (dx == 0 || dy == 0 || Math.abs(dx) == Math.abs(dy)) {
      return new int[] {Long.signum(dx), Long.signum(dy)};
    }
    return null;
  }

  /** Number of steps from a to b along u (a-b must run along u). */
  static long steps(IntPoint a, IntPoint b) {
    return Math.max(Math.abs((long) b.x - a.x), Math.abs((long) b.y - a.y));
  }

  /** Board length of one step along u. */
  static double unit(int[] u) {
    return u[0] != 0 && u[1] != 0 ? Math.sqrt(2) : 1.0;
  }

  /** The two normals of u, left (counter-clockwise) first. */
  static int[][] normals(int[] u) {
    return new int[][] {{-u[1], u[0]}, {u[1], -u[0]}};
  }

  /** Chamfer in steps for a bump of top width w and height h: a sixth of the smaller one. */
  static long chamfer(long w, long h) {
    long m = Math.min(w, h);
    return m >= 6 ? m / 6 : 0;
  }

  /** Steps of the segment a bump takes. */
  static long span(long w, long c) {
    return w + 2 * c;
  }

  /** Steps of the segment a run of n bumps takes, {@code between} steps between neighbours. */
  static long runSpan(long n, long span, long between) {
    return n * span + (n - 1) * between;
  }

  /** Corners of a run of n equal bumps starting s steps from a (see {@link #bump}). */
  static List<IntPoint> run(
      IntPoint a, int[] u, int[] nv, long s, long n, long w, long h, long c, long between) {
    List<IntPoint> raw = new ArrayList<>();
    long span = span(w, c);
    for (long k = 0; k < n; k++) {
      raw.addAll(bump(a, u, nv, s + k * (span + between), w, h, c));
    }
    return simplify(raw);
  }

  /** Board length a bump adds. */
  static double addedLength(long h, long c, double unit) {
    return unit * (2 * h - CHAMFER_LOSS * c);
  }

  /**
   * Smallest height in [hMin, hMax] steps whose bump adds at least {@code deficit}; hMax if none
   * does, hMin if hMin already adds more. Returns 0 if hMax < hMin.
   */
  static long heightFor(double deficit, long w, long hMin, long hMax, double unit) {
    if (hMax < hMin || hMax < 1) {
      return 0;
    }
    long lo = Math.max(1, hMin);
    long hi = hMax;
    if (addedLength(hi, chamfer(w, hi), unit) < deficit) {
      return hi;
    }
    // added length grows with h (2 per step, the chamfer takes at most 2.35 / 3 of that)
    while (lo < hi) {
      long mid = (lo + hi) / 2;
      if (addedLength(mid, chamfer(w, mid), unit) >= deficit) {
        hi = mid;
      } else {
        lo = mid + 1;
      }
    }
    return lo;
  }

  static IntPoint at(IntPoint a, int[] u, int[] nv, long along, long out) {
    return new IntPoint(
        (int) (a.x + u[0] * along + nv[0] * out), (int) (a.y + u[1] * along + nv[1] * out));
  }

  /**
   * Corners of one bump starting {@code s} steps from a: from the point on the segment where it
   * leaves the segment to the point where it comes back, without repeated or collinear corners.
   */
  static List<IntPoint> bump(IntPoint a, int[] u, int[] nv, long s, long w, long h, long c) {
    List<IntPoint> raw = new ArrayList<>();
    long l1 = s + c;
    long l2 = s + c + w;
    raw.add(at(a, u, nv, s, 0));
    raw.add(at(a, u, nv, l1, c));
    raw.add(at(a, u, nv, l1, h - c));
    raw.add(at(a, u, nv, l1 + c, h));
    raw.add(at(a, u, nv, l2 - c, h));
    raw.add(at(a, u, nv, l2, h - c));
    raw.add(at(a, u, nv, l2, c));
    raw.add(at(a, u, nv, l2 + c, 0));
    return simplify(raw);
  }

  /**
   * The corners of a polyline with the bump put into segment {@code index} (corners index and index
   * + 1). The bump's first and last corner lie on that segment.
   */
  static Point[] splice(Point[] corners, int index, List<IntPoint> bump) {
    List<Point> out = new ArrayList<>();
    for (int i = 0; i <= index; i++) {
      out.add(corners[i]);
    }
    out.addAll(bump);
    for (int i = index + 1; i < corners.length; i++) {
      out.add(corners[i]);
    }
    return simplifyPoints(out).toArray(new Point[0]);
  }

  /** Drops repeated corners and corners in the middle of a straight run. */
  static List<IntPoint> simplify(List<IntPoint> pts) {
    List<IntPoint> out = new ArrayList<>();
    for (IntPoint p : pts) {
      if (!out.isEmpty() && out.get(out.size() - 1).equals(p)) {
        continue;
      }
      while (out.size() >= 2 && collinear(out.get(out.size() - 2), out.get(out.size() - 1), p)) {
        out.remove(out.size() - 1);
      }
      out.add(p);
    }
    return out;
  }

  private static List<Point> simplifyPoints(List<Point> pts) {
    List<Point> out = new ArrayList<>();
    for (Point p : pts) {
      if (!out.isEmpty() && out.get(out.size() - 1).equals(p)) {
        continue;
      }
      while (out.size() >= 2
          && out.get(out.size() - 2) instanceof IntPoint x
          && out.get(out.size() - 1) instanceof IntPoint y
          && p instanceof IntPoint z
          && collinear(x, y, z)) {
        out.remove(out.size() - 1);
      }
      out.add(p);
    }
    return out;
  }

  /** Whether b lies on the straight run from a to c, going on in the same direction. */
  static boolean collinear(IntPoint a, IntPoint b, IntPoint c) {
    long x1 = (long) b.x - a.x;
    long y1 = (long) b.y - a.y;
    long x2 = (long) c.x - b.x;
    long y2 = (long) c.y - b.y;
    return x1 * y2 - y1 * x2 == 0 && x1 * x2 + y1 * y2 >= 0;
  }

  /** Length of a polyline through the given corners. */
  static double length(List<? extends Point> pts) {
    double len = 0;
    for (int i = 0; i + 1 < pts.size(); i++) {
      FloatPoint p = pts.get(i).toFloat();
      FloatPoint q = pts.get(i + 1).toFloat();
      len += Math.hypot(q.x - p.x, q.y - p.y);
    }
    return len;
  }

  /** Length of a polyline through the given float corners. */
  static double floatLength(List<FloatPoint> pts) {
    double len = 0;
    for (int i = 0; i + 1 < pts.size(); i++) {
      len += pts.get(i).distance(pts.get(i + 1));
    }
    return len;
  }

  /**
   * Rejects a copper shortcut between nonlocal parts of a proposed meander. A monotone turn of at
   * most 90 degrees is one joined corner; its adjacent chamfer supports may overlap normally.
   * Returning toward an earlier leg, changing turn direction, or a U-turn is not such a corner.
   */
  static boolean copperSeparated(Point[] path, double minimum) {
    for (int first = 0; first + 1 < path.length; first++) {
      for (int second = first + 2; second + 1 < path.length; second++) {
        if (oneJoinedCorner(path, first, second)) {
          continue;
        }
        if (segmentDistance(
                path[first].toFloat(), path[first + 1].toFloat(),
                path[second].toFloat(), path[second + 1].toFloat())
            < minimum) {
          return false;
        }
      }
    }
    return true;
  }

  private static boolean oneJoinedCorner(Point[] path, int first, int last) {
    double direction = 0;
    double total = 0;
    for (int at = first + 1; at <= last; at++) {
      FloatPoint a = path[at - 1].toFloat();
      FloatPoint b = path[at].toFloat();
      FloatPoint c = path[at + 1].toFloat();
      double dx1 = b.x - a.x;
      double dy1 = b.y - a.y;
      double dx2 = c.x - b.x;
      double dy2 = c.y - b.y;
      double angle = Math.atan2(dx1 * dy2 - dy1 * dx2, dx1 * dx2 + dy1 * dy2);
      if (Math.abs(angle) < 1e-12) {
        continue;
      }
      double sign = Math.signum(angle);
      if (direction != 0 && sign != direction) {
        return false;
      }
      direction = sign;
      total += Math.abs(angle);
      if (total > Math.PI / 2 + 1e-12) {
        return false;
      }
    }
    return true;
  }

  /** Distance between segments p1-p2 and q1-q2. */
  static double segmentDistance(FloatPoint p1, FloatPoint p2, FloatPoint q1, FloatPoint q2) {
    if (segmentsCross(p1, p2, q1, q2)) {
      return 0;
    }
    return Math.min(
        Math.min(pointSegment(p1, q1, q2), pointSegment(p2, q1, q2)),
        Math.min(pointSegment(q1, p1, p2), pointSegment(q2, p1, p2)));
  }

  /** Distance from p to segment a-b. */
  static double pointSegment(FloatPoint p, FloatPoint a, FloatPoint b) {
    double dx = b.x - a.x;
    double dy = b.y - a.y;
    double l2 = dx * dx + dy * dy;
    double t = l2 == 0 ? 0 : ((p.x - a.x) * dx + (p.y - a.y) * dy) / l2;
    t = Math.max(0, Math.min(1, t));
    return Math.hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
  }

  private static boolean segmentsCross(FloatPoint p1, FloatPoint p2, FloatPoint q1, FloatPoint q2) {
    double d1 = cross(q1, q2, p1);
    double d2 = cross(q1, q2, p2);
    double d3 = cross(p1, p2, q1);
    double d4 = cross(p1, p2, q2);
    return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
  }

  private static double cross(FloatPoint a, FloatPoint b, FloatPoint c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
  }
}
