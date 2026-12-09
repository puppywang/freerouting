package app.freerouting.autoroute.pipeline;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.DrillItem;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.drc.NetIncompletes;
import app.freerouting.geometry.planar.FloatPoint;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import app.freerouting.rules.Net;
import app.freerouting.settings.AutorouterSettings;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;

/**
 * free-router fork: length matching by meanders, after routing.
 *
 * <ul>
 *   <li>Differential pairs ({@link PairRules} with a skew target): if the length difference is over
 *       the target, the shorter leg gets bumps until the difference is as small as they can make it
 *       (0.05 mm), no bump leaving a larger difference the other way.
 *   <li>Single nets with a minimum length ({@code (circuit (length max min))} in the design file):
 *       bumps until the net is at least that long. Nets of a matched pair are left to the pair.
 * </ul>
 *
 * <p>Bumps are rectangles with 45 degree chamfered corners ({@link MeanderGeometry}), put in as
 * runs of equal bumps on one segment: bump width and the distance between the legs of neighbouring
 * bumps are the meander spacing (at least the net's own clearance), so there is one bump every two
 * spacings; height and number sized to what is still missing, between the min and max meander
 * amplitude. Where they go:
 *
 * <ol>
 *   <li>Straight orthogonal or diagonal segments that do not run next to the partner leg, nearest
 *       first to where the length difference comes from ({@link SkewSource}); on a segment the
 *       position nearest to it first, the side away from the partner first, then the other side;
 *       height from the needed one down to the minimum.
 *   <li>Only when none of those takes a bump: segments next to the partner, on the side away from
 *       it only. If bumps of at most one pair pitch can make up the difference (estimated from the
 *       room on the segments before the first bump), they stay that low: the pair opens up by at
 *       most one pitch, so it still counts as running together. Otherwise they get the full height:
 *       fewer bumps for the same length, so the least length runs apart. If the low ones run out
 *       before the difference is made up (the estimate is only from the room before any bump), the
 *       rest goes in at full height.
 * </ol>
 *
 * Meandering both legs of a coupled stretch together would keep them together but does not change
 * the difference: at the two turns at the base of a bump one leg runs on the outside, at the two
 * turns at its top the other one, so both gain the same length.
 *
 * <p>If no chamfered bump fits anywhere, plain rectangles are tried as a last resort (they take a
 * little less room and add a little more); the log counts them. {@code
 * autorouter.meander_plain_rectangles=false} turns this off.
 *
 * <p>{@code autorouter.pair_skew_source_window_mm}: a pair's bumps only go where the middle of the
 * run is within that distance of the skew source (when one is found); what does not fit there is
 * left, and the log says so.
 *
 * <p>Every candidate is checked against the other segments of its own net on the layer (at least
 * the net's own clearance; the pieces leaving and joining the segment are not checked against the
 * segment's neighbours, which they meet along the copper) and with the board's clearance check
 * ({@link RoutingBoard#checkPolylineTrace}) before it replaces the trace, so the result is clean by
 * construction. User fixed traces are not changed.
 */
final class PairLengthMatcher {

  private PairLengthMatcher() {}

  /**
   * Meander parameters in board units; {@code plainOk}: plain rectangles as a last resort; {@code
   * window}: pair bumps only this close to the skew source, 0 = anywhere.
   */
  private record Params(
      double hMin,
      double hMax,
      double gap,
      double perMm,
      boolean plainOk,
      double window,
      boolean partialHeights,
      boolean trapezoidFirst) {}

  /** A segment that may take a bump; rank: lower first. */
  private record Seg(
      PolylineTrace trace, int index, IntPoint a, IntPoint b, boolean coupled, double rank) {}

  /**
   * A run of bumps put in: length added, distance of its middle from the source (-1 if none),
   * whether it is on a segment next to the partner, number of bumps.
   */
  private record Placed(double added, double fromSource, boolean coupled, int bumps) {}

  /** Returns a log line, or null when nothing was done. */
  static String apply(RoutingBoard board, RouterSettings settings) {
    return apply(board, settings, List.of());
  }

  static String apply(
      RoutingBoard board, RouterSettings settings, List<PairBranchPaths.Model> branchModels) {
    Params p = parameters(board, settings, false);
    StringBuilder log = new StringBuilder();
    Set<Integer> pairNets = new HashSet<>();
    for (PairRules.PairRule rule : PairRules.resolve(board, settings)) {
      if (rule.match()) {
        pairNets.add(rule.a());
        pairNets.add(rule.b());
        PairBranchPaths.Model model =
            branchModels.stream()
                .filter(branch -> branch.a() == rule.a() && branch.b() == rule.b())
                .findFirst()
                .orElse(null);
        matchPair(board, rule, p, log, model, () -> false);
      }
    }
    for (int netNo = 1; netNo <= board.rules.nets.maxNetNumber(); netNo++) {
      if (!pairNets.contains(netNo)) {
        matchNet(board, netNo, p, log);
      }
    }
    return log.isEmpty() ? null : "Length matching: " + log;
  }

  /** Match only the newly routed pair before later nets consume its physical compensation space. */
  static String applyJointPair(
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      PairBranchPaths.Model branchModel,
      BooleanSupplier stop) {
    if (!rule.match()) {
      return null;
    }
    Params params = parameters(board, settings, true);
    StringBuilder log = new StringBuilder();
    boolean keep = false;
    board.generateSnapshot();
    try {
      matchPair(board, rule, params, log, branchModel, stop);
      if (stop.getAsBoolean() || withinJointTarget(board, rule, branchModel)) {
        keep = true;
        return log.isEmpty() ? null : "Joint early length matching: " + log;
      }
    } finally {
      if (keep) {
        board.popSnapshot();
      } else {
        board.undo(null);
      }
    }
    // A greedy U-shaped run can fragment the straight interval needed for a legal smaller
    // correction. Retry the original copper once, rather than stacking tiny, shunted bumps.
    Params alternative =
        new Params(
            params.hMin(),
            params.hMax(),
            params.gap(),
            params.perMm(),
            params.plainOk(),
            params.window(),
            true,
            true);
    StringBuilder retry = new StringBuilder();
    matchPair(board, rule, alternative, retry, branchModel, stop);
    return "Joint early length matching (trapezoid retry): " + retry;
  }

  private static boolean withinJointTarget(
      RoutingBoard board, PairRules.PairRule rule, PairBranchPaths.Model branchModel) {
    if (branchModel == null) {
      var audit = PairBranchPaths.inspectPair(board, rule.a(), rule.b());
      return audit.matchingTransitions() && Math.abs(audit.skew()) <= rule.skewTarget();
    }
    var audit = PairBranchPaths.inspect(board, branchModel);
    return audit.matchingTransitions() && audit.maxSkew() <= rule.skewTarget();
  }

  private static Params parameters(RoutingBoard board, RouterSettings settings, boolean partial) {
    double perMm = board.communication.physicalToBoard(1.0, Unit.MM);
    AutorouterSettings ar = settings.autorouter;
    return new Params(
        mm(settings.meanderMinAmplitudeMm, 0.2) * perMm,
        mm(settings.meanderMaxAmplitudeMm, 1.0) * perMm,
        mm(settings.meanderSpacingMm, 0.6) * perMm,
        perMm,
        ar == null || !Boolean.FALSE.equals(ar.meanderPlainRectangles),
        ar != null && ar.pairSkewSourceWindowMm != null && ar.pairSkewSourceWindowMm > 0
            ? ar.pairSkewSourceWindowMm * perMm
            : 0,
        partial,
        false);
  }

  private static double mm(Double v, double dflt) {
    return v != null && v > 0 ? v : dflt;
  }

  private static void matchPair(
      RoutingBoard board,
      PairRules.PairRule rule,
      Params p,
      StringBuilder log,
      PairBranchPaths.Model branchModel,
      BooleanSupplier stop) {
    double target = rule.skewTarget();
    double lp = netLength(board, rule.a());
    double ln = netLength(board, rule.b());
    double offset = 0;
    if (branchModel != null) {
      PairBranchPaths.Audit audit = PairBranchPaths.inspect(board, branchModel);
      if (!audit.matchingTransitions() || audit.spread() > 2 * target) {
        log.append(log.isEmpty() ? "" : "; ")
            .append("connector path constraint no longer feasible");
        return;
      }
      offset = lp - ln - audit.midpointSkew();
      target -= audit.spread() / 2;
    } else if (p.partialHeights()) {
      PairBranchPaths.PairAudit audit = PairBranchPaths.inspectPair(board, rule.a(), rule.b());
      if (!audit.matchingTransitions()) {
        log.append(log.isEmpty() ? "" : "; ").append("unpaired endpoint barrel transitions");
        return;
      }
      offset = lp - ln - audit.skew();
    }
    double difference = lp - ln - offset;
    if (lp <= 0 || ln <= 0 || Math.abs(difference) <= target) {
      return;
    }
    int shortNet = difference < 0 ? rule.a() : rule.b();
    int longNet = difference < 0 ? rule.b() : rule.a();
    double before = Math.abs(difference);
    SkewSource.Result src =
        SkewSource.locate(
            path(board, shortNet), path(board, longNet), 0.25 * p.perMm(), 3.0 * p.perMm());
    FloatPoint at = src != null ? src.at() : null;
    // next to the partner: small bumps keep the pair coupled; if they cannot make up the
    // difference, full ones (fewest bumps, so the least length runs apart)
    boolean full =
        p.trapezoidFirst() || smallBumpCapacity(board, shortNet, longNet, at, p) < before - target;
    double deficit = before;
    int bumps = 0;
    int coupledBumps = 0;
    int plain = 0;
    boolean raised = false;
    double fromSource = 0;
    // once over the target, match as closely as the bumps allow
    double goal = Math.min(0.05 * p.perMm(), target);
    for (int guard = 0; guard < 100 && deficit > goal && !stop.getAsBoolean(); guard++) {
      Placed placed = placeOne(board, shortNet, longNet, deficit, at, p, full, false);
      if (placed == null && !full) {
        // the estimate said bumps of one pitch next to the partner would do, but they ran out:
        // full height for the rest
        full = true;
        raised = true;
        placed = placeOne(board, shortNet, longNet, deficit, at, p, full, false);
      }
      if (placed == null && p.plainOk()) {
        // last resort: plain rectangles take a little less room and add a little more
        placed = placeOne(board, shortNet, longNet, deficit, at, p, full, true);
        if (placed != null) {
          plain += placed.bumps();
        }
      }
      if (placed == null) {
        break;
      }
      bumps += placed.bumps();
      coupledBumps += placed.coupled() ? placed.bumps() : 0;
      fromSource += placed.fromSource() * placed.bumps();
      double residual = netLength(board, rule.a()) - netLength(board, rule.b()) - offset;
      deficit = shortNet == rule.a() ? -residual : residual;
    }
    double after = Math.abs(netLength(board, rule.a()) - netLength(board, rule.b()) - offset);
    boolean windowed = p.window() > 0 && at != null;
    log.append(log.isEmpty() ? "" : "; ")
        .append(
            String.format(
                "%s/%s skew %.2f -> %.2f mm (%d bump(s), %d plain rectangle(s), %d next to the"
                    + " partner, %s there",
                board.rules.nets.get(rule.a()).name,
                board.rules.nets.get(rule.b()).name,
                before / p.perMm(),
                after / p.perMm(),
                bumps,
                plain,
                coupledBumps,
                raised
                    ? "full height after the low ones ran out"
                    : full ? "full height" : "at most one pitch high"));
    if (windowed) {
      log.append(
          String.format(
              ", only within %.1f mm of the skew source%s",
              p.window() / p.perMm(), after > target ? ": no more room there" : ""));
    }
    if (at != null) {
      log.append(
          String.format(
              ", skew source (%.2f, %.2f) mm with %.0f%% of it within 3 mm",
              at.x / p.perMm(), at.y / p.perMm(), 100 * src.share()));
      if (bumps > 0) {
        log.append(
            String.format(", bumps %.1f mm from it on average", fromSource / bumps / p.perMm()));
      }
    }
    if (branchModel != null) {
      PairBranchPaths.Audit audit = PairBranchPaths.inspect(board, branchModel);
      log.append(
          String.format(
              java.util.Locale.ROOT,
              ", connector path skews %.4f/%.4f mm, layer changes %d/%d and %d/%d, copper-sum"
                  + " offset %.4f mm",
              audit.firstSkew() / p.perMm(),
              audit.secondSkew() / p.perMm(),
              audit.firstA().transitions(),
              audit.firstB().transitions(),
              audit.secondA().transitions(),
              audit.secondB().transitions(),
              offset / p.perMm()));
    }
    log.append(')');
  }

  private static void matchNet(RoutingBoard board, int netNo, Params p, StringBuilder log) {
    Net net = board.rules.nets.get(netNo);
    if (net == null) {
      return;
    }
    double min = net.getMinimumTraceLength();
    if (min <= 0) {
      return;
    }
    double before = netLength(board, netNo);
    if (before <= 0 || before >= min) {
      return;
    }
    if (new NetIncompletes(netNo, board.getConnectableItems(netNo), board).count() > 0) {
      return;
    }
    int bumps = 0;
    double len = before;
    for (int guard = 0; guard < 100 && len < min; guard++) {
      Placed placed = placeOne(board, netNo, -1, min - len, null, p, true, false);
      if (placed == null && p.plainOk()) {
        placed = placeOne(board, netNo, -1, min - len, null, p, true, true);
      }
      if (placed == null) {
        break;
      }
      bumps += placed.bumps();
      len = netLength(board, netNo);
    }
    log.append(log.isEmpty() ? "" : "; ")
        .append(
            String.format(
                "%s length %.2f -> %.2f mm, min %.2f mm (%d bump(s))",
                net.name, before / p.perMm(), len / p.perMm(), min / p.perMm(), bumps));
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

  private static List<PolylineTrace> traces(RoutingBoard board, int netNo) {
    List<PolylineTrace> out = new ArrayList<>();
    if (netNo <= 0) {
      return out;
    }
    for (Item item : board.getConnectableItems(netNo)) {
      if (item instanceof PolylineTrace t) {
        out.add(t);
      }
    }
    return out;
  }

  /** The main path of a net through its traces (see {@link SkewSource#mainPath}). */
  private static List<FloatPoint> path(RoutingBoard board, int netNo) {
    List<List<FloatPoint>> corners = new ArrayList<>();
    double tol = 1;
    for (PolylineTrace t : traces(board, netNo)) {
      List<FloatPoint> c = new ArrayList<>();
      for (Point q : t.polyline().corners()) {
        c.add(q.toFloat());
      }
      corners.add(c);
      tol = Math.max(tol, t.getHalfWidth());
    }
    return SkewSource.mainPath(corners, tol);
  }

  /**
   * Puts one run of bumps on {@code netNo}; null if none fits anywhere. {@code full}: bumps next to
   * the partner may be full height, else at most one pitch. {@code plain}: rectangles without
   * chamfers.
   */
  private static Placed placeOne(
      RoutingBoard board,
      int netNo,
      int partnerNet,
      double deficit,
      FloatPoint source,
      Params p,
      boolean full,
      boolean plain) {
    boolean overshootOk = partnerNet <= 0; // a single net must reach its minimum
    List<PolylineTrace> own = traces(board, netNo);
    List<PolylineTrace> partner = traces(board, partnerNet);
    List<Seg> candidates = segments(own, partner, source, p);
    if (!plain && p.trapezoidFirst()) {
      for (Seg s : candidates) {
        Placed placed = tryTrapezoid(board, s, own, partner, deficit, source, p, full);
        if (placed != null) {
          return placed;
        }
      }
    }
    for (Seg s : candidates) {
      Placed placed = tryBump(board, s, own, partner, deficit, source, p, full, plain, overshootOk);
      if (placed != null) {
        return placed;
      }
    }
    if (!plain && !p.trapezoidFirst()) {
      for (Seg s : candidates) {
        Placed placed = tryTrapezoid(board, s, own, partner, deficit, source, p, full);
        if (placed != null) {
          return placed;
        }
      }
    }
    return null;
  }

  /**
   * Length that bumps could add on the short leg if those next to the partner stay at most one
   * pitch high: an estimate from the room on each segment, before any bump is put in (only the
   * segments within the source window, when there is one).
   */
  private static double smallBumpCapacity(
      RoutingBoard board, int netNo, int partnerNet, FloatPoint source, Params p) {
    List<PolylineTrace> partner = traces(board, partnerNet);
    double cap = 0;
    for (Seg s : segments(traces(board, netNo), partner, p.window() > 0 ? source : null, p)) {
      PolylineTrace t = s.trace();
      double h = s.coupled() ? coupledHeight(t, partner, p) : p.hMax();
      double c = Math.min(p.gap(), h) / 6;
      double span = p.gap() + 2 * c;
      double between = p.gap() - 2 * c;
      double margin = endMargin(t, p);
      double usable = Math.hypot(s.b().x - s.a().x, s.b().y - s.a().y) - 2 * margin;
      if (usable >= span) {
        int n = (int) Math.floor((usable + between) / (span + between));
        cap += n * (2 * h - MeanderGeometry.CHAMFER_LOSS * c);
      }
    }
    return cap;
  }

  /**
   * Straight length kept at each end of a segment before a bump starts, so that a bump never starts
   * right at a corner (no sharp angles): a quarter of the meander spacing, at least the line width.
   * Whether a bump comes too close to the neighbouring segments is checked on its corners.
   */
  private static double endMargin(PolylineTrace t, Params p) {
    return Math.max(p.gap() / 4, 2.0 * t.getHalfWidth());
  }

  /** Height cap of a bump next to the partner: one pair pitch, at least the minimum amplitude. */
  private static double coupledHeight(PolylineTrace t, List<PolylineTrace> partner, Params p) {
    double pitch = Double.MAX_VALUE;
    for (PolylineTrace q : partner) {
      if (q.getLayer() == t.getLayer()) {
        pitch = Math.min(pitch, pitch(t, q));
      }
    }
    return Math.min(p.hMax(), Math.max(p.hMin(), pitch));
  }

  /**
   * Segments of {@code own} that may take a bump, in the order to try them: away from the partner
   * first, then nearest to the source (or longest first without one).
   */
  private static List<Seg> segments(
      List<PolylineTrace> own, List<PolylineTrace> partner, FloatPoint source, Params p) {
    List<Seg> segs = new ArrayList<>();
    for (PolylineTrace t : own) {
      if (t.isUserFixed()) {
        continue;
      }
      Point[] c = t.polyline().corners();
      for (int i = 0; i + 1 < c.length; i++) {
        if (c[i] instanceof IntPoint a
            && c[i + 1] instanceof IntPoint b
            && MeanderGeometry.direction(a, b) != null) {
          double len = Math.hypot((double) b.x - a.x, (double) b.y - a.y);
          if (len < 2 * endMargin(t, p) + p.gap()) {
            continue; // too short for any bump
          }
          double rank =
              source != null
                  ? MeanderGeometry.pointSegment(source, a.toFloat(), b.toFloat())
                  : -len;
          if (source != null && p.window() > 0 && rank > p.window()) {
            continue; // no part of it is close enough to the source
          }
          segs.add(new Seg(t, i, a, b, runsAlongside(t, a, b, partner), rank));
        }
      }
    }
    segs.sort(Comparator.comparing(Seg::coupled).thenComparingDouble(Seg::rank));
    return segs;
  }

  /** Whether the middle of segment a-b lies within 2.5 pair pitches of a partner trace. */
  private static boolean runsAlongside(
      PolylineTrace t, IntPoint a, IntPoint b, List<PolylineTrace> partner) {
    FloatPoint mid = new FloatPoint((a.x + (double) b.x) / 2, (a.y + (double) b.y) / 2);
    for (PolylineTrace q : partner) {
      if (q.getLayer() == t.getLayer() && q.polyline().distance(mid) <= 2.5 * pitch(t, q)) {
        return true;
      }
    }
    return false;
  }

  /** Centre to centre distance of t and q at minimum clearance. */
  private static double pitch(PolylineTrace t, PolylineTrace q) {
    int clearance =
        t.board.rules.clearanceMatrix.getValue(
            t.clearanceClassIndex(), q.clearanceClassIndex(), t.getLayer(), false);
    return t.getHalfWidth() + q.getHalfWidth() + clearance;
  }

  private static double partnerDistance(FloatPoint at, int layer, List<PolylineTrace> partner) {
    double best = Double.MAX_VALUE;
    for (PolylineTrace q : partner) {
      if (q.getLayer() == layer) {
        best = Math.min(best, q.polyline().distance(at));
      }
    }
    return best;
  }

  private static Placed tryBump(
      RoutingBoard board,
      Seg seg,
      List<PolylineTrace> own,
      List<PolylineTrace> partner,
      double deficit,
      FloatPoint source,
      Params p,
      boolean full,
      boolean plain,
      boolean overshootOk) {
    PolylineTrace t = seg.trace();
    IntPoint a = seg.a();
    IntPoint b = seg.b();
    int[] u = MeanderGeometry.direction(a, b);
    double unit = MeanderGeometry.unit(u);
    long total = MeanderGeometry.steps(a, b);
    double selfMin =
        2.0 * t.getHalfWidth()
            + board.rules.clearanceMatrix.getValue(
                t.clearanceClassIndex(), t.clearanceClassIndex(), t.getLayer(), false);
    // bump width = leg spacing: the meander spacing, at least the net's own clearance
    long w = Math.max(Math.max(1, Math.round(p.gap() / unit)), (long) Math.ceil(selfMin / unit));
    long margin = (long) Math.ceil(endMargin(t, p) / unit);
    double hMaxBoard = seg.coupled() && !full ? coupledHeight(t, partner, p) : p.hMax();
    long hMin = Math.max(1, (long) Math.ceil(p.hMin() / unit));
    long hMax = Math.max(hMin, (long) Math.floor(hMaxBoard / unit));
    long hNeed = MeanderGeometry.heightFor(deficit, w, hMin, hMax, unit);
    List<Long> heights = new ArrayList<>();
    for (double f : new double[] {1, 0.75, 0.55, 0.4, 0.3, 0.2}) {
      long h = Math.max(hMin, Math.round(hNeed * f));
      if (!heights.contains(h)) {
        heights.add(h);
      }
    }
    // sides: the one away from the partner first; next to the partner only that one
    int[][] normals = MeanderGeometry.normals(u);
    long mid = total / 2;
    double d0 =
        partnerDistance(
            MeanderGeometry.at(a, u, normals[0], mid, hNeed).toFloat(), t.getLayer(), partner);
    double d1 =
        partnerDistance(
            MeanderGeometry.at(a, u, normals[1], mid, hNeed).toFloat(), t.getLayer(), partner);
    if (d1 > d0) {
      normals = new int[][] {normals[1], normals[0]};
    }
    if (seg.coupled()) {
      normals = new int[][] {normals[0]};
    }
    // where along the segment: nearest to the source first, else from the middle
    double at = total / 2.0;
    if (source != null) {
      FloatPoint fa = a.toFloat();
      FloatPoint fb = b.toFloat();
      double dx = fb.x - fa.x;
      double dy = fb.y - fa.y;
      double par = ((source.x - fa.x) * dx + (source.y - fa.y) * dy) / (dx * dx + dy * dy);
      at = Math.max(0, Math.min(1, par)) * total;
    }
    Point[] corners = t.polyline().corners();
    for (long h : heights) {
      long c = plain ? 0 : MeanderGeometry.chamfer(w, h);
      double added = MeanderGeometry.addedLength(h, c, unit);
      if (added >= 2 * deficit && (h > hMin || !overshootOk)) {
        continue; // would leave a larger difference the other way
      }
      long span = MeanderGeometry.span(w, c);
      // legs of neighbouring bumps w apart, as within a bump: one bump every 2 w
      long between = Math.max(1, w - 2 * c);
      long room = total - 2 * margin;
      if (room < span) {
        continue;
      }
      long fit = (room - span) / (span + between) + 1;
      long need = Math.max(1, (long) Math.floor(deficit / added));
      long most = Math.min(fit, need);
      List<Long> counts = new ArrayList<>();
      for (long n : new long[] {most, (most + 1) / 2, 1}) {
        if (!counts.contains(n)) {
          counts.add(n);
        }
      }
      for (long n : counts) {
        long block = MeanderGeometry.runSpan(n, span, between);
        long lo = margin;
        long hi = total - margin - block;
        if (hi < lo) {
          continue;
        }
        List<Long> starts = starts(Math.round(at - block / 2.0), lo, hi, Math.max(1, w / 2), 16);
        for (int[] nv : normals) {
          for (long s : starts) {
            if (source != null
                && p.window() > 0
                && MeanderGeometry.at(a, u, nv, s + block / 2, 0).toFloat().distance(source)
                    > p.window()) {
              continue; // the run's middle is too far from the source
            }
            List<IntPoint> run = MeanderGeometry.run(a, u, nv, s, n, w, h, c, between);
            if (!clearOfOwnNet(run, t, seg.index(), own, selfMin)
                || (p.partialHeights() && !clearOfOwnDrills(board, t, run))) {
              continue;
            }
            Point[] local = MeanderGeometry.splice(new Point[] {a, b}, 0, run);
            if (!MeanderGeometry.copperSeparated(local, selfMin)) {
              continue; // Centreline growth is invalid if the same copper provides a shortcut.
            }
            Polyline poly = new Polyline(MeanderGeometry.splice(corners, seg.index(), run));
            if (board.checkPolylineTrace(
                poly, t.getLayer(), t.getHalfWidth(), t.netNumbers, t.clearanceClassIndex())) {
              double before = t.getLength();
              t.change(poly);
              FloatPoint middle = MeanderGeometry.at(a, u, nv, s + block / 2, 0).toFloat();
              return new Placed(
                  t.getLength() - before,
                  source != null ? middle.distance(source) : -1,
                  seg.coupled(),
                  (int) n);
            }
          }
        }
      }
    }
    return null;
  }

  /**
   * A four-turn, 45-degree trapezoid provides a smaller correction than a U-shaped rectangle. Its
   * height is limited by actual same-net copper separation, never by centreline length alone.
   */
  private static Placed tryTrapezoid(
      RoutingBoard board,
      Seg seg,
      List<PolylineTrace> own,
      List<PolylineTrace> partner,
      double deficit,
      FloatPoint source,
      Params p,
      boolean full) {
    PolylineTrace trace = seg.trace();
    IntPoint a = seg.a();
    IntPoint b = seg.b();
    int[] along = MeanderGeometry.direction(a, b);
    double unit = MeanderGeometry.unit(along);
    long total = MeanderGeometry.steps(a, b);
    double selfMin =
        2.0 * trace.getHalfWidth()
            + board.rules.clearanceMatrix.getValue(
                trace.clearanceClassIndex(), trace.clearanceClassIndex(), trace.getLayer(), false);
    long margin = (long) Math.ceil(endMargin(trace, p) / unit);
    // The short flat cuts the apex into two 45-degree turns. It adds no extra delay.
    long flat = Math.max(1, (long) Math.ceil(trace.getHalfWidth() / (2.0 * unit)));
    long minimum = Math.max(1, (long) Math.ceil(Math.max(p.hMin(), selfMin / Math.sqrt(2)) / unit));
    double cap = seg.coupled() && !full ? coupledHeight(trace, partner, p) : p.hMax();
    long maximum = Math.min((total - 2 * margin - flat) / 2, (long) Math.floor(cap / unit));
    if (maximum < minimum) {
      return null;
    }
    double increment = 2 * Math.sqrt(2) - 2;
    long requested = Math.max(minimum, Math.min(maximum, Math.round(deficit / (increment * unit))));
    List<Long> heights = new ArrayList<>();
    heights.add(requested);
    if (p.partialHeights()) {
      for (double factor : new double[] {.85, .75, .6, .4, .2, 0}) {
        long reduced = Math.max(minimum, Math.round(requested * factor));
        if (!heights.contains(reduced)) {
          heights.add(reduced);
        }
      }
    }
    for (long height : heights) {
      double added = increment * height * unit;
      if (added >= 2 * deficit) {
        continue;
      }
      long span = 2 * height + flat;
      long centre = (total - span) / 2;
      int[][] normals = MeanderGeometry.normals(along);
      double first =
          partnerDistance(
              MeanderGeometry.at(a, along, normals[0], total / 2, height).toFloat(),
              trace.getLayer(),
              partner);
      double second =
          partnerDistance(
              MeanderGeometry.at(a, along, normals[1], total / 2, height).toFloat(),
              trace.getLayer(),
              partner);
      if (second > first) {
        normals = new int[][] {normals[1], normals[0]};
      }
      if (seg.coupled()) {
        normals = new int[][] {normals[0]};
      }
      for (long start :
          starts(centre, margin, total - margin - span, Math.max(1, height / 4), 16)) {
        for (int[] normal : normals) {
          FloatPoint middle =
              MeanderGeometry.at(a, along, normal, start + span / 2, height).toFloat();
          if (source != null && p.window() > 0 && middle.distance(source) > p.window()) {
            continue;
          }
          List<IntPoint> run =
              List.of(
                  MeanderGeometry.at(a, along, normal, start, 0),
                  MeanderGeometry.at(a, along, normal, start + height, height),
                  MeanderGeometry.at(a, along, normal, start + height + flat, height),
                  MeanderGeometry.at(a, along, normal, start + span, 0));
          Point[] local = MeanderGeometry.splice(new Point[] {a, b}, 0, run);
          if (!MeanderGeometry.copperSeparated(local, selfMin)
              || !clearOfOwnNet(run, trace, seg.index(), own, selfMin)
              || (p.partialHeights() && !clearOfOwnDrills(board, trace, run))) {
            continue;
          }
          Polyline candidate =
              new Polyline(MeanderGeometry.splice(trace.polyline().corners(), seg.index(), run));
          if (!board.checkPolylineTrace(
              candidate,
              trace.getLayer(),
              trace.getHalfWidth(),
              trace.netNumbers,
              trace.clearanceClassIndex())) {
            continue;
          }
          double before = trace.getLength();
          trace.change(candidate);
          return new Placed(
              trace.getLength() - before,
              source != null ? middle.distance(source) : -1,
              seg.coupled(),
              1);
        }
      }
    }
    return null;
  }

  /** Up to {@code max} start positions in [lo, hi], from {@code centre} outwards. */
  static List<Long> starts(long centre, long lo, long hi, long step, int max) {
    List<Long> out = new ArrayList<>();
    long c = Math.max(lo, Math.min(hi, centre));
    out.add(c);
    for (int k = 1; out.size() < max; k++) {
      boolean any = false;
      long down = c - k * step;
      long up = c + k * step;
      if (down >= lo) {
        out.add(down);
        any = true;
      }
      if (up <= hi && out.size() < max) {
        out.add(up);
        any = true;
      }
      if (!any) {
        break;
      }
    }
    return out;
  }

  /** New compensation must lie outside same-net pad/via copper, which would bypass its delay. */
  private static boolean clearOfOwnDrills(
      RoutingBoard board, PolylineTrace trace, List<IntPoint> run) {
    var shapes = new Polyline(run.toArray(Point[]::new)).offsetShapes(trace.getHalfWidth());
    for (var item : board.getConnectableItems(trace.getNetNumber(0))) {
      if (!(item instanceof DrillItem drill) || !drill.isOnLayer(trace.getLayer())) {
        continue;
      }
      var copper = drill.getShapeOnLayer(trace.getLayer());
      if (copper == null) {
        continue;
      }
      for (var shape : shapes) {
        if (shape.intersects(copper)) {
          return false;
        }
      }
    }
    return true;
  }

  /**
   * Whether the bump keeps {@code minDist} from every segment of the net on its layer other than
   * the one it is put on.
   */
  private static boolean clearOfOwnNet(
      List<IntPoint> bump, PolylineTrace t, int index, List<PolylineTrace> own, double minDist) {
    for (PolylineTrace q : own) {
      if (q.getLayer() != t.getLayer()) {
        continue;
      }
      Point[] c = q.polyline().corners();
      for (int i = 0; i + 1 < c.length; i++) {
        if (q == t && i == index) {
          continue;
        }
        FloatPoint q1 = c[i].toFloat();
        FloatPoint q2 = c[i + 1].toFloat();
        boolean neighbour = q == t && (i == index - 1 || i == index + 1);
        for (int k = 0; k + 1 < bump.size(); k++) {
          if (neighbour && (k == 0 || k + 2 == bump.size())) {
            continue; // the pieces leaving and joining the segment meet its neighbours along it
          }
          if (MeanderGeometry.segmentDistance(
                  bump.get(k).toFloat(), bump.get(k + 1).toFloat(), q1, q2)
              < minDist) {
            return false;
          }
        }
      }
    }
    return true;
  }
}
