package app.freerouting.autoroute.pipeline;

import app.freerouting.autoroute.maze.PairCorridor;
import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import app.freerouting.rules.DifferentialPair;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/**
 * free-router fork: length matching of differential pairs, approach (c) "meander insertion".
 *
 * <p>After routing, the shorter leg of each pair gets rectangular single-sided bumps on its longest
 * straight segments until the skew is within {@code autorouter.pair_skew_target_mm}. Every
 * candidate polyline is checked with the board's own clearance check ({@link
 * RoutingBoard#checkPolylineTrace}) before it replaces the trace, so the result is DRC clean by
 * construction. Bump amplitude, width and gap come from the meander_* router settings.
 *
 * <p>Off unless {@code pair_skew_target_mm > 0}.
 */
final class PairLengthMatcher {

  private PairLengthMatcher() {}

  /** Returns a log line, or null when nothing was done. */
  static String apply(RoutingBoard board, RouterSettings settings) {
    if (settings.autorouter == null
        || settings.autorouter.pairSkewTargetMm == null
        || settings.autorouter.pairSkewTargetMm <= 0) {
      return null;
    }
    double perMm = board.communication.physicalToBoard(1.0, Unit.MM);
    double target = settings.autorouter.pairSkewTargetMm * perMm;
    double hMin = mm(settings.meanderMinAmplitudeMm, 0.2) * perMm;
    double hMax = mm(settings.meanderMaxAmplitudeMm, 1.0) * perMm;
    double gap = mm(settings.meanderSpacingMm, 0.6) * perMm;
    StringBuilder log = new StringBuilder();
    for (int[] pair : pairs(board, settings)) {
      double lp = netLength(board, pair[0]);
      double ln = netLength(board, pair[1]);
      if (lp <= 0 || ln <= 0 || Math.abs(lp - ln) <= target) {
        continue;
      }
      int shortNet = lp < ln ? pair[0] : pair[1];
      int longNet = lp < ln ? pair[1] : pair[0];
      double before = Math.abs(lp - ln);
      double deficit = before;
      int bumps = 0;
      // Each pass meanders one segment; stop when matched or nothing more fits.
      for (int guard = 0; guard < 50 && deficit > target; guard++) {
        double added = meanderOnce(board, shortNet, longNet, deficit, hMin, hMax, gap);
        if (added <= 0) {
          break;
        }
        deficit -= added;
        bumps++;
      }
      double after = Math.abs(netLength(board, pair[0]) - netLength(board, pair[1]));
      log.append(
          String.format(
              "%s%s/%s skew %.2f -> %.2f mm (%d meander segment(s))",
              log.isEmpty() ? "" : "; ",
              board.rules.nets.get(pair[0]).name,
              board.rules.nets.get(pair[1]).name,
              before / perMm,
              after / perMm,
              bumps));
    }
    return log.isEmpty() ? null : "Pair length matching: " + log;
  }

  private static double mm(Double v, double dflt) {
    return v != null && v > 0 ? v : dflt;
  }

  /** Explicit and detected pairs as {P net, N net}, each once. */
  static List<int[]> pairs(RoutingBoard board, RouterSettings settings) {
    Set<String> seen = new LinkedHashSet<>();
    List<int[]> out = new ArrayList<>();
    for (int netNo = 1; netNo <= board.rules.nets.maxNetNumber(); netNo++) {
      int partner = PairCorridor.partnerNet(board, settings, netNo);
      if (partner > 0) {
        int a = Math.min(netNo, partner);
        int b = Math.max(netNo, partner);
        if (seen.add(a + "/" + b)) {
          out.add(new int[] {a, b});
        }
      }
    }
    for (DifferentialPair p : board.rules.differentialPairs.all()) {
      int a = Math.min(p.positiveNet().netNumber, p.negativeNet().netNumber);
      int b = Math.max(p.positiveNet().netNumber, p.negativeNet().netNumber);
      if (seen.add(a + "/" + b)) {
        out.add(new int[] {a, b});
      }
    }
    return out;
  }

  static double netLength(RoutingBoard board, int netNo) {
    double len = 0;
    for (Item item : board.getConnectableItems(netNo)) {
      if (item instanceof PolylineTrace t) {
        len += t.getLength();
      }
    }
    return len;
  }

  /**
   * Puts bumps on the longest straight segment of {@code netNo} that takes them, preferring
   * segments that do not run next to the partner (bumps there would break the coupling); returns
   * the length added (0 if no segment does).
   */
  private static double meanderOnce(
      RoutingBoard board,
      int netNo,
      int partnerNet,
      double deficit,
      double hMin,
      double hMax,
      double gap) {
    record Seg(PolylineTrace trace, int index, double length, boolean coupled) {}
    List<PolylineTrace> partner = new ArrayList<>();
    for (Item item : board.getConnectableItems(partnerNet)) {
      if (item instanceof PolylineTrace t) {
        partner.add(t);
      }
    }
    List<Seg> segs = new ArrayList<>();
    for (Item item : board.getConnectableItems(netNo)) {
      if (!(item instanceof PolylineTrace t) || t.isUserFixed()) {
        continue;
      }
      Point[] c = t.polyline().corners();
      for (int i = 0; i + 1 < c.length; i++) {
        if (c[i] instanceof IntPoint a
            && c[i + 1] instanceof IntPoint b
            && direction(a, b) != null) {
          segs.add(
              new Seg(t, i, Math.hypot(b.x - a.x, b.y - a.y), runsAlongside(t, a, b, partner)));
        }
      }
    }
    segs.sort(
        Comparator.comparing(Seg::coupled)
            .thenComparing(Comparator.comparingDouble(Seg::length).reversed()));
    for (Seg s : segs) {
      double added = tryBumps(board, s.trace(), s.index(), deficit, hMin, hMax, gap);
      if (added > 0) {
        return added;
      }
    }
    return 0;
  }

  /** Whether the middle of segment a-b lies within 2.5 pair pitches of a partner trace. */
  private static boolean runsAlongside(
      PolylineTrace t, IntPoint a, IntPoint b, List<PolylineTrace> partner) {
    app.freerouting.geometry.planar.FloatPoint mid =
        new app.freerouting.geometry.planar.FloatPoint(
            (a.x + (double) b.x) / 2, (a.y + (double) b.y) / 2);
    for (PolylineTrace p : partner) {
      if (p.getLayer() != t.getLayer()) {
        continue;
      }
      int clearance =
          t.board.rules.clearanceMatrix.getValue(
              t.clearanceClassIndex(), p.clearanceClassIndex(), t.getLayer(), false);
      double pitch = t.getHalfWidth() + p.getHalfWidth() + clearance;
      if (p.polyline().distance(mid) <= 2.5 * pitch) {
        return true;
      }
    }
    return false;
  }

  /** Unit step of an orthogonal or diagonal segment, as integers, or null. */
  private static int[] direction(IntPoint a, IntPoint b) {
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

  private static double tryBumps(
      RoutingBoard board,
      PolylineTrace trace,
      int index,
      double deficit,
      double hMin,
      double hMax,
      double gap) {
    Point[] c = trace.polyline().corners();
    IntPoint a = (IntPoint) c[index];
    IntPoint b = (IntPoint) c[index + 1];
    int[] u = direction(a, b);
    boolean diagonal = u[0] != 0 && u[1] != 0;
    double unit = diagonal ? Math.sqrt(2) : 1; // length of one step (u)
    double segLen = Math.hypot(b.x - a.x, b.y - a.y);
    double margin = Math.max(gap, 4.0 * trace.getHalfWidth());
    double usable = segLen - 2 * margin;
    // n bumps of width `gap` with gaps `gap` between them take (2n - 1) * gap along the segment
    int nMax = (int) Math.floor((usable / gap + 1) / 2);
    if (nMax < 1) {
      return 0;
    }
    // fewest bumps whose amplitude stays within hMax; amplitude at least hMin
    int n = Math.max(1, Math.min(nMax, (int) Math.ceil(deficit / (2 * hMax))));
    double h = Math.min(hMax, deficit / (2 * n));
    if (h < hMin) {
      if (deficit < 2 * hMin) {
        h = hMin; // overshoot a little rather than leave a small skew
        n = 1;
      }
    }
    int[][] normals = {{-u[1], u[0]}, {u[1], -u[0]}};
    // smaller amplitudes are tried when the full one does not fit
    for (double scale : new double[] {1.0, 0.75, 0.5, 0.35}) {
      double hh = h * scale;
      if (hh < hMin * 0.5) {
        break;
      }
      for (int[] nv : normals) {
        Point[] corners = bumpCorners(c, index, a, b, u, nv, unit, margin, gap, hh, n);
        if (corners == null) {
          continue;
        }
        Polyline poly = new Polyline(corners);
        if (board.checkPolylineTrace(
            poly,
            trace.getLayer(),
            trace.getHalfWidth(),
            trace.netNumbers,
            trace.clearanceClassIndex())) {
          double before = trace.getLength();
          trace.change(poly);
          return trace.getLength() - before;
        }
      }
    }
    return 0;
  }

  private static Point[] bumpCorners(
      Point[] c,
      int index,
      IntPoint a,
      IntPoint b,
      int[] u,
      int[] nv,
      double unit,
      double margin,
      double gap,
      double h,
      int n) {
    long stepGap = Math.round(gap / unit);
    long stepH = Math.round(h / unit);
    long stepMargin = Math.round(margin / unit);
    if (stepGap < 1 || stepH < 1) {
      return null;
    }
    List<Point> out = new ArrayList<>();
    for (int i = 0; i <= index; i++) {
      out.add(c[i]);
    }
    long along = stepMargin;
    for (int k = 0; k < n; k++) {
      out.add(at(a, u, nv, along, 0));
      out.add(at(a, u, nv, along, stepH));
      out.add(at(a, u, nv, along + stepGap, stepH));
      out.add(at(a, u, nv, along + stepGap, 0));
      along += 2 * stepGap;
    }
    // the last bump must end before b, with the margin left
    long total = Math.max(Math.abs((long) b.x - a.x), Math.abs((long) b.y - a.y));
    if (along - stepGap > total - stepMargin) {
      return null;
    }
    for (int i = index + 1; i < c.length; i++) {
      out.add(c[i]);
    }
    return out.toArray(new Point[0]);
  }

  private static IntPoint at(IntPoint a, int[] u, int[] nv, long along, long out) {
    return new IntPoint(
        (int) (a.x + u[0] * along + nv[0] * out), (int) (a.y + u[1] * along + nv[1] * out));
  }
}
