package app.freerouting.autoroute.pipeline;

import app.freerouting.autoroute.AutorouteAttemptState;
import app.freerouting.autoroute.maze.AutorouteControl;
import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.items.Trace;
import app.freerouting.board.model.items.Via;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.core.library.Padstack;
import app.freerouting.datastructures.Stoppable;
import app.freerouting.datastructures.TimeLimit;
import app.freerouting.drc.ClearanceViolation;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.drc.NetIncompletes;
import app.freerouting.geometry.planar.FloatPoint;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Line;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import app.freerouting.geometry.planar.TileShape;
import app.freerouting.rules.NetClass;
import app.freerouting.rules.ViaInfo;
import app.freerouting.rules.ViaRule;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.BooleanSupplier;

/**
 * A differential pair is searched once as a ribbon, not as two independent connections.
 *
 * <p>The A* state is the ribbon centre and heading. Its obstacle footprint reserves space for BOTH
 * legs, including the outside of a 45-degree corner. The two offset paths and their pin escapes are
 * clearance checked together and committed atomically. Successful pairs stay fixed while the
 * ordinary router routes the other nets. An unsupported or blocked pair is logged; falling back to
 * the ordinary router is never reported as a joint-routing success.
 *
 * <p>Off by default. No virtual nets, clearance classes, or user settings are changed.
 */
final class PairJointRouter {
  private PairJointRouter() {}

  static final int[][] DIR = {{1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}};
  private static final double SQRT2 = Math.sqrt(2);

  record End(Pin a, Pin b) {}

  record Piece(
      int net,
      int layer,
      int halfWidth,
      int clearance,
      Point[] path,
      boolean breakout,
      boolean protectedGeometry) {
    Piece(int net, int layer, int halfWidth, int clearance, Point[] path) {
      this(net, layer, halfWidth, clearance, path, false, false);
    }

    Piece(int net, int layer, int halfWidth, int clearance, Point[] path, boolean breakout) {
      this(net, layer, halfWidth, clearance, path, breakout, false);
    }
  }

  record Hole(int net, ViaInfo via, IntPoint centre) {}

  record Launch(
      IntPoint centre,
      int direction,
      int side,
      Point[] a,
      Point[] b,
      double cost,
      List<Piece> escapes,
      List<Hole> holes) {
    Launch(IntPoint centre, int direction, int side, Point[] a, Point[] b, double cost) {
      this(centre, direction, side, a, b, cost, List.of(), List.of());
    }
  }

  record Key(int x, int y, int direction, int side) {}

  /** Anchor the grid to the first pin pair; arbitrary file coordinates cannot move its corridor. */
  record Grid(int step, IntPoint origin) {
    IntPoint snap(double x, double y) {
      return new IntPoint(
          origin.x + (int) Math.round((x - origin.x) / step) * step,
          origin.y + (int) Math.round((y - origin.y) / step) * step);
    }

    Key key(IntPoint point, int direction, int side) {
      return new Key((point.x - origin.x) / step, (point.y - origin.y) / step, direction, side);
    }

    IntPoint point(Key key) {
      return new IntPoint(origin.x + key.x * step, origin.y + key.y * step);
    }
  }

  record Node(Key key, double cost, double estimate, Node parent, Launch launch, long order) {}

  record SearchResult(Point[] a, Point[] b, int expanded, String reason, Launch start, Launch end) {
    SearchResult(Point[] a, Point[] b, int expanded, String reason) {
      this(a, b, expanded, reason, null, null);
    }
  }

  record RouteResult(
      boolean routed,
      String reason,
      int expanded,
      int layer,
      double skewMm,
      int viaPairs,
      int breakoutPieces,
      double breakoutTotalMm,
      double breakoutLongestMm,
      List<Integer> protectedItems,
      PairBranchPaths.Model branchModel) {
    RouteResult(
        boolean routed,
        String reason,
        int expanded,
        int layer,
        double skewMm,
        int viaPairs,
        int breakoutPieces,
        double breakoutTotalMm,
        double breakoutLongestMm,
        List<Integer> protectedItems) {
      this(
          routed,
          reason,
          expanded,
          layer,
          skewMm,
          viaPairs,
          breakoutPieces,
          breakoutTotalMm,
          breakoutLongestMm,
          protectedItems,
          null);
    }

    RouteResult(boolean routed, String reason, int expanded, int layer, double skewMm) {
      this(routed, reason, expanded, layer, skewMm, 0, 0, 0, 0, List.of());
    }

    RouteResult(
        boolean routed,
        String reason,
        int expanded,
        int layer,
        double skewMm,
        int viaPairs,
        int breakoutPieces,
        double breakoutTotalMm,
        double breakoutLongestMm) {
      this(
          routed,
          reason,
          expanded,
          layer,
          skewMm,
          viaPairs,
          breakoutPieces,
          breakoutTotalMm,
          breakoutLongestMm,
          List.of());
    }
  }

  static String apply(RoutingBoard board, RouterSettings settings, List<Integer> fixedIds) {
    return apply(board, settings, fixedIds, () -> false);
  }

  static String apply(
      RoutingBoard board, RouterSettings settings, List<Integer> fixedIds, BooleanSupplier stop) {
    return apply(board, settings, fixedIds, new ArrayList<>(), stop);
  }

  static String apply(
      RoutingBoard board,
      RouterSettings settings,
      List<Integer> fixedIds,
      List<Integer> protectedIds,
      BooleanSupplier stop) {
    return apply(board, settings, fixedIds, protectedIds, new ArrayList<>(), stop);
  }

  static String apply(
      RoutingBoard board,
      RouterSettings settings,
      List<Integer> fixedIds,
      List<Integer> protectedIds,
      List<PairBranchPaths.Model> branchModels,
      BooleanSupplier stop) {
    if (settings == null
        || settings.autorouter == null
        || !Boolean.TRUE.equals(settings.autorouter.pairJointRoute)) {
      return null;
    }
    List<String> lines = new ArrayList<>();
    int routed = 0;
    int failed = 0;
    int skipped = 0;
    List<PairRules.PairRule> rules = new ArrayList<>(PairRules.resolve(board, settings));
    // Explicit priority nets first (a pair whose escape is the scarce resource), then tighter
    // electrical constraints, then short pairs. Time never changes order. Without priority nets
    // the order is the same as before.
    // Among priority pairs, the order of autorouter.priority_net_classes is kept.
    rules.sort(
        Comparator.comparingInt((PairRules.PairRule r) -> priorityRank(board, settings, r))
            .thenComparingDouble(r -> r.match() ? r.skewTarget() : Double.POSITIVE_INFINITY)
            .thenComparingDouble(r -> endpointDistance(board, r)));
    for (PairRules.PairRule rule : rules) {
      if (!rule.pull()
          && !rule.match()
          && (settings.autorouter.pairs == null || settings.autorouter.pairs.isBlank())) {
        continue;
      }
      String name = board.rules.nets.get(rule.a()).name + "/" + board.rules.nets.get(rule.b()).name;
      if (stop.getAsBoolean()) {
        lines.add(name + ": stopped before search");
        skipped++;
        continue;
      }
      RouteResult result;
      try {
        result = routeAndMatch(board, settings, rule, fixedIds, stop);
      } catch (RuntimeException ex) {
        result =
            new RouteResult(
                false,
                "joint search error: " + ex.getClass().getSimpleName() + ": " + ex.getMessage(),
                0,
                -1,
                0);
      }
      if (result.routed) {
        protectedIds.addAll(result.protectedItems);
        if (result.branchModel != null) {
          branchModels.add(result.branchModel);
        }
        routed++;
        lines.add(
            String.format(
                Locale.ROOT,
                "%s: %s, layer %s, %d states, %d via pairs, skew %.4f mm, "
                    + "%d breakout paths (total %.4f mm, longest %.4f mm)",
                name,
                result.reason,
                board.layerStructure.layers[result.layer].name,
                result.expanded,
                result.viaPairs,
                result.skewMm,
                result.breakoutPieces,
                result.breakoutTotalMm,
                result.breakoutLongestMm));
      } else {
        if (result.reason.startsWith("unsupported") || result.reason.startsWith("already")) {
          skipped++;
        } else {
          failed++;
        }
        lines.add(name + ": " + result.reason + " (" + result.expanded + " states)");
      }
    }
    return "Pair joint routing: "
        + routed
        + " routed, "
        + failed
        + " failed, "
        + skipped
        + " skipped; "
        + String.join("; ", lines);
  }

  /** A pair owns its physical matching space before another net can occupy it. */
  static RouteResult routeAndMatch(
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      List<Integer> fixedIds,
      BooleanSupplier stop) {
    Set<Integer> beforeIds = new HashSet<>();
    for (Item item : board.getItems()) {
      beforeIds.add(item.getId());
    }
    Set<String> beforePhysical = physicalClearanceKeys(board);
    List<Integer> inserted = new ArrayList<>();
    boolean accepted = false;
    board.generateSnapshot();
    try {
      RouteResult result = route(board, settings, rule, inserted, stop);
      if (!result.routed()) {
        return result;
      }
      releaseForMatching(board, inserted, result.protectedItems());
      final String matching =
          PairLengthMatcher.applyJointPair(board, settings, rule, result.branchModel(), stop);
      if (stop.getAsBoolean()) {
        return new RouteResult(false, "stopped during early matching", result.expanded(), -1, 0);
      }
      double skew;
      boolean transitions;
      if (result.branchModel() == null) {
        var audit = PairBranchPaths.inspectPair(board, rule.a(), rule.b());
        skew = Math.abs(audit.skew());
        transitions = audit.matchingTransitions();
      } else {
        var audit = PairBranchPaths.inspect(board, result.branchModel());
        skew = audit.maxSkew();
        transitions = audit.matchingTransitions();
      }
      double perMm = board.communication.physicalToBoard(1.0, Unit.MM);
      if (!transitions || (rule.match() && skew > rule.skewTarget())) {
        return new RouteResult(
            false,
            String.format(
                Locale.ROOT,
                "early physical path matching rejected: skew %.6f mm, target %.6f mm, paired"
                    + " transitions %s",
                skew / perMm,
                rule.skewTarget() / perMm,
                transitions),
            result.expanded(),
            -1,
            skew / perMm);
      }
      if (incomplete(board, rule.a()) != 0
          || incomplete(board, rule.b()) != 0
          || !noNewPhysicalClearance(board, beforePhysical)) {
        return new RouteResult(
            false,
            "early matching lost connectivity or added physical clearance",
            result.expanded(),
            -1,
            skew / perMm);
      }
      // Matching can replace a trace with a new ID. Protect the resulting copper, not stale IDs.
      List<Integer> retained = new ArrayList<>();
      for (Item item : board.getItems()) {
        if (!beforeIds.contains(item.getId())) {
          item.setFixedState(FixedState.USER_FIXED);
          retained.add(item.getId());
        }
      }
      fixedIds.addAll(retained);
      accepted = true;
      return new RouteResult(
          true,
          result.reason() + (matching == null ? "" : "; " + matching),
          result.expanded(),
          result.layer(),
          skew / perMm,
          result.viaPairs(),
          result.breakoutPieces(),
          result.breakoutTotalMm(),
          result.breakoutLongestMm(),
          result.protectedItems(),
          result.branchModel());
    } finally {
      if (accepted) {
        board.popSnapshot();
      } else {
        board.undo(null);
      }
    }
  }

  static String release(RoutingBoard board, List<Integer> fixedIds) {
    return releaseSelectedItems(board, fixedIds, Set.of(), false);
  }

  /** Keep audited local branches and neckdowns unchanged while matching only the remote trunk. */
  static String releaseForMatching(
      RoutingBoard board, List<Integer> fixedIds, List<Integer> protectedIds) {
    return releaseSelectedItems(board, fixedIds, new HashSet<>(protectedIds), true);
  }

  private static String releaseSelectedItems(
      RoutingBoard board,
      List<Integer> fixedIds,
      Set<Integer> protectedIds,
      boolean preserveNarrow) {
    if (fixedIds.isEmpty()) {
      return null;
    }
    Set<Integer> ids = new HashSet<>(fixedIds);
    int released = 0;
    for (Item item : board.getItems()) {
      if (ids.contains(item.getId())
          && item.getFixedState() == FixedState.USER_FIXED
          && !protectedIds.contains(item.getId())
          && !(preserveNarrow && narrow(board, item))) {
        item.setFixedState(FixedState.UNFIXED);
        released++;
      }
    }
    return "Pair joint routing: released " + released + " generated items for length matching.";
  }

  private static boolean narrow(RoutingBoard board, Item item) {
    if (!(item instanceof Trace trace)) {
      return false;
    }
    for (int i = 0; i < trace.netCount(); i++) {
      var netClass = board.rules.nets.get(trace.getNetNumber(i)).getNetClass();
      if (trace.getHalfWidth() < netClass.getTraceHalfWidth(trace.getLayer())) {
        return true;
      }
    }
    return false;
  }

  private static List<Pin> pins(RoutingBoard board, int net) {
    return board.getConnectableItems(net).stream()
        .filter(i -> i instanceof Pin)
        .map(i -> (Pin) i)
        .sorted(Comparator.comparingInt(Item::getId))
        .toList();
  }

  private static double endpointDistance(RoutingBoard board, PairRules.PairRule rule) {
    List<Pin> a = pins(board, rule.a());
    return a.size() == 2
        ? a.get(0).getCenter().toFloat().distance(a.get(1).getCenter().toFloat())
        : Double.POSITIVE_INFINITY;
  }

  static RouteResult route(
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      List<Integer> fixedIds,
      BooleanSupplier stop) {
    return route(board, settings, rule, fixedIds, stop, -1);
  }

  /** Tries a selected trunk layer first without disabling legal pad escapes on other layers. */
  static RouteResult route(
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      List<Integer> fixedIds,
      BooleanSupplier stop,
      int preferredLayer) {
    List<Pin> a = pins(board, rule.a());
    List<Pin> b = pins(board, rule.b());
    int timeout =
        settings.autorouter.pairJointTimeoutMs == null
            ? 15000
            : Math.max(1, settings.autorouter.pairJointTimeoutMs);
    long deadline = System.nanoTime() + timeout * 1_000_000L;
    if (incomplete(board, rule.a()) == 0 && incomplete(board, rule.b()) == 0) {
      return new RouteResult(false, "already connected; existing copper preserved", 0, -1, 0);
    }
    for (int net : new int[] {rule.a(), rule.b()}) {
      for (Item item : board.getConnectableItems(net)) {
        if (item instanceof Trace t
            && t.getFixedState().ordinal() >= FixedState.USER_FIXED.ordinal()
            && t.getLength() > board.communication.physicalToBoard(2, Unit.MM)) {
          return new RouteResult(false, "unsupported existing protected route", 0, -1, 0);
        }
      }
    }
    if (a.size() != 2 || b.size() != 2) {
      if (a.size() == 3 && b.size() == 3) {
        return routeConnectorBranch(board, settings, rule, a, b, fixedIds, stop, deadline);
      }
      return new RouteResult(
          false, "unsupported endpoint count " + a.size() + "/" + b.size(), 0, -1, 0);
    }
    double direct = distance(a.get(0), b.get(0)) + distance(a.get(1), b.get(1));
    double crossed = distance(a.get(0), b.get(1)) + distance(a.get(1), b.get(0));
    End from = new End(a.get(0), b.get(crossed < direct ? 1 : 0));
    End to = new End(a.get(1), b.get(crossed < direct ? 0 : 1));
    return routeBetween(
        board,
        settings,
        rule,
        from,
        to,
        fixedIds,
        stop,
        deadline,
        true,
        Double.POSITIVE_INFINITY,
        preferredLayer);
  }

  private static RouteResult routeBetween(
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      End from,
      End to,
      List<Integer> fixedIds,
      BooleanSupplier stop,
      long deadline,
      boolean requireConnected,
      double maxLegLength) {
    return routeBetween(
        board,
        settings,
        rule,
        from,
        to,
        fixedIds,
        stop,
        deadline,
        requireConnected,
        maxLegLength,
        -1);
  }

  private static RouteResult routeBetween(
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      End from,
      End to,
      List<Integer> fixedIds,
      BooleanSupplier stop,
      long deadline,
      boolean requireConnected,
      double maxLegLength,
      int preferredLayer) {
    double perMm = board.communication.physicalToBoard(1, Unit.MM);
    NetClass ca = board.rules.nets.get(rule.a()).getNetClass();
    NetClass cb = board.rules.nets.get(rule.b()).getNetClass();
    int totalExpanded = 0;
    String reason = "no common allowed signal layer";
    int firstLayer =
        preferredLayer >= 0 && preferredLayer < board.getLayerCount() ? preferredLayer : 0;
    for (int index = 0; index < board.getLayerCount(); index++) {
      int layer = (firstLayer + index) % board.getLayerCount();
      if (!board.layerStructure.layers[layer].isSignal
          || !layerAllowed(settings, layer)
          || !ca.isActiveRoutingLayer(layer)
          || !cb.isActiveRoutingLayer(layer)) {
        continue;
      }
      int wa = ca.getTraceHalfWidth(layer);
      int wb = cb.getTraceHalfWidth(layer);
      if (wa <= 0 || wb <= 0) {
        continue;
      }
      double gap =
          Math.max(
              rule.gap(),
              board.rules.clearanceMatrix.getValue(
                  ca.getTraceClearanceClass(), cb.getTraceClearanceClass(), layer, true));
      // One board-unit on each side prevents integer rounding from undershooting the rule.
      int offset = (int) Math.ceil((wa + wb + gap) / 2) + 2;
      double gridMm =
          settings.autorouter.pairJointGridMm == null
              ? 0.15
              : Math.max(0.01, settings.autorouter.pairJointGridMm);
      final int step = Math.max((int) Math.ceil(offset), (int) Math.round(gridMm * perMm));
      IntPoint firstOrigin =
          from.a.getCenter().toFloat().middlePoint(from.b.getCenter().toFloat()).round();
      IntPoint secondOrigin =
          to.a.getCenter().toFloat().middlePoint(to.b.getCenter().toFloat()).round();
      IntPoint firstGuide = GuidedPairLaunches.anchor(board, settings, from, rule);
      IntPoint secondGuide = GuidedPairLaunches.anchor(board, settings, to, rule);
      if (firstGuide != null) {
        firstOrigin = firstGuide;
      }
      if (secondGuide != null) {
        secondOrigin = secondGuide;
      }
      List<IntPoint> origins = new ArrayList<>(List.of(firstOrigin));
      if ((secondOrigin.x - firstOrigin.x) % step != 0
          || (secondOrigin.y - firstOrigin.y) % step != 0) {
        origins.add(secondOrigin);
      }
      int layerExpanded = 0;
      int layerBudget =
          settings.autorouter.pairJointMaxExpansions == null
              ? 80000
              : Math.max(1, settings.autorouter.pairJointMaxExpansions);
      for (IntPoint origin : origins) {
        if (layerExpanded >= layerBudget || stop.getAsBoolean() || System.nanoTime() >= deadline) {
          break;
        }
        Grid grid = new Grid(step, origin);
        List<Launch> starts = launches(board, settings, from, layer, rule, wa, wb, offset, grid);
        List<Launch> ends = launches(board, settings, to, layer, rule, wa, wb, offset, grid);
        if (Boolean.TRUE.equals(settings.autorouter.pairJointDiagnostics)) {
          app.freerouting.logger.FRLogger.info(
              "JOINT-LAUNCH "
                  + board.rules.nets.get(rule.a()).name
                  + "/"
                  + board.rules.nets.get(rule.b()).name
                  + " layer "
                  + layer
                  + " from "
                  + from.a().name()
                  + "/"
                  + from.b().name()
                  + " to "
                  + to.a().name()
                  + "/"
                  + to.b().name()
                  + ": "
                  + starts.size()
                  + "/"
                  + ends.size());
        }
        if (starts.isEmpty() || ends.isEmpty()) {
          reason =
              "no legal paired pin escape on "
                  + board.layerStructure.layers[layer].name
                  + " ("
                  + starts.size()
                  + "/"
                  + ends.size()
                  + ")";
          continue;
        }
        SearchResult result =
            search(
                board,
                rule,
                layer,
                wa,
                wb,
                offset,
                grid,
                starts,
                ends,
                deadline,
                stop,
                requireConnected,
                maxLegLength,
                layerBudget - layerExpanded,
                Boolean.TRUE.equals(settings.autorouter.pairJointDiagnostics));
        totalExpanded += result.expanded;
        layerExpanded += result.expanded;
        reason = result.reason;
        List<Piece> escapes = new ArrayList<>();
        List<Hole> holes = new ArrayList<>();
        Set<Hole> protectedHoles = new HashSet<>();
        if (result.start != null) {
          escapes.addAll(result.start.escapes);
          escapes.addAll(result.end.escapes);
          holes.addAll(result.start.holes);
          holes.addAll(result.end.holes);
          for (Launch launch : List.of(result.start, result.end)) {
            if (launch.escapes.stream().anyMatch(Piece::protectedGeometry)) {
              protectedHoles.addAll(launch.holes);
            }
          }
        }
        int firstGeneratedId = fixedIds.size();
        if (result.a != null
            && commitPaths(
                board,
                rule,
                layer,
                wa,
                wb,
                result.a,
                result.b,
                escapes,
                holes,
                fixedIds,
                true,
                requireConnected)) {
          double la = length(result.a);
          double lb = length(result.b);
          for (Piece escape : escapes) {
            if (escape.net == rule.a()) {
              la += length(escape.path);
            } else {
              lb += length(escape.path);
            }
          }
          final double skew = Math.abs(la - lb) / perMm;
          int breakouts = 0;
          double breakoutTotal = 0;
          double breakoutLongest = 0;
          for (Piece escape : escapes) {
            if (!escape.breakout) {
              continue;
            }
            breakouts++;
            double mm = length(escape.path) / perMm;
            breakoutTotal += mm;
            breakoutLongest = Math.max(breakoutLongest, mm);
          }
          List<Integer> protectedEscapes = new ArrayList<>();
          for (int i = 0; i < holes.size(); i++) {
            if (protectedHoles.contains(holes.get(i))) {
              protectedEscapes.add(fixedIds.get(firstGeneratedId + i));
            }
          }
          for (int i = 0; i < escapes.size(); i++) {
            if (escapes.get(i).protectedGeometry) {
              protectedEscapes.add(fixedIds.get(firstGeneratedId + holes.size() + i));
            }
          }
          return new RouteResult(
              true,
              protectedEscapes.isEmpty() ? "joint" : "joint with validated endpoint guides",
              totalExpanded,
              layer,
              skew,
              (int) holes.stream().filter(hole -> hole.net == rule.a()).count(),
              breakouts,
              breakoutTotal,
              breakoutLongest,
              List.copyOf(protectedEscapes));
        }
        if (result.a != null) {
          reason = "joint candidate rejected by exact clearance/connectivity check";
        }
        if (System.nanoTime() >= deadline || stop.getAsBoolean()) {
          break;
        }
      }
      if (System.nanoTime() >= deadline || stop.getAsBoolean()) {
        break;
      }
    }
    return new RouteResult(false, reason, totalExpanded, -1, 0);
  }

  /** Two nearby duplicated pins per leg on one connector, plus one remote endpoint. */
  private static RouteResult routeConnectorBranch(
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      List<Pin> a,
      List<Pin> b,
      List<Integer> fixedIds,
      BooleanSupplier stop,
      long deadline) {
    double clusterLimit = board.communication.physicalToBoard(2, Unit.MM);
    List<Pin> ca = nearbyDuplicatePins(a, clusterLimit);
    List<Pin> cb = nearbyDuplicatePins(b, clusterLimit);
    if (ca.isEmpty() || cb.isEmpty() || ca.get(0).getComponentId() != cb.get(0).getComponentId()) {
      return new RouteResult(
          false, "unsupported branched topology; no matching two-pin connector cluster", 0, -1, 0);
    }
    double centres =
        ca.get(0)
            .getCenter()
            .toFloat()
            .middlePoint(ca.get(1).getCenter().toFloat())
            .distance(cb.get(0).getCenter().toFloat().middlePoint(cb.get(1).getCenter().toFloat()));
    if (centres > clusterLimit) {
      return new RouteResult(false, "unsupported separated connector leg clusters", 0, -1, 0);
    }
    double direct = distance(ca.get(0), cb.get(0)) + distance(ca.get(1), cb.get(1));
    double crossed = distance(ca.get(0), cb.get(1)) + distance(ca.get(1), cb.get(0));
    End[] cluster = {
      new End(ca.get(0), cb.get(crossed < direct ? 1 : 0)),
      new End(ca.get(1), cb.get(crossed < direct ? 0 : 1))
    };
    End remote =
        new End(
            a.stream().filter(p -> !ca.contains(p)).findFirst().orElseThrow(),
            b.stream().filter(p -> !cb.contains(p)).findFirst().orElseThrow());
    String reason = "no legal paired connector branch";
    int expanded = 0;
    for (int primary = 0; primary < 2; primary++) {
      long now = System.nanoTime();
      if (stop.getAsBoolean() || now >= deadline) {
        break;
      }
      // A mirrored local branch can consume an unlimited board-sized search while no legal
      // <= 4 mm ribbon exists. Reserve time for the physical stitch, remote trunk, and the
      // alternative real connector root without increasing this pair's overall deadline.
      long attemptDeadline = primary == 0 ? now + (deadline - now) / 2 : deadline;
      long branchDeadline = now + Math.max(1, (attemptDeadline - now) / 5);
      List<Integer> ids = new ArrayList<>();
      boolean accepted = false;
      board.generateSnapshot();
      try {
        final int beforeA = incomplete(board, rule.a());
        final int beforeB = incomplete(board, rule.b());
        final Set<String> beforePhysical = physicalClearanceKeys(board);
        board.generateSnapshot();
        RouteResult branch =
            routeBetween(
                board,
                settings,
                rule,
                cluster[1 - primary],
                cluster[primary],
                ids,
                stop,
                branchDeadline,
                false,
                board.communication.physicalToBoard(4, Unit.MM));
        expanded += branch.expanded;
        connectorStageDiagnostic(settings, primary, "paired-local", branch);
        double branchTargetMm =
            rule.match()
                ? rule.skewTarget() / (2 * board.communication.physicalToBoard(1, Unit.MM))
                : Double.POSITIVE_INFINITY;
        if (branch.routed && branch.skewMm <= branchTargetMm) {
          board.popSnapshot();
        } else {
          board.undo(null);
          ids.clear();
          if (branch.routed) {
            branch =
                new RouteResult(false, "paired connector branch exceeds skew allocation", 0, -1, 0);
          }
        }
        if (!branch.routed && !stop.getAsBoolean() && System.nanoTime() < attemptDeadline) {
          long stitchStart = System.nanoTime();
          long stitchDeadline = stitchStart + Math.max(1, (attemptDeadline - stitchStart) / 2);
          branch =
              stitchConnectorPins(
                  board,
                  settings,
                  rule,
                  cluster[1 - primary],
                  cluster[primary],
                  ids,
                  stop,
                  stitchDeadline,
                  primary,
                  true);
          connectorStageDiagnostic(settings, primary, "physical-stitch", branch);
        }
        reason = "connector branch: " + branch.reason;
        if (!branch.routed
            || incomplete(board, rule.a()) >= beforeA
            || incomplete(board, rule.b()) >= beforeB) {
          continue;
        }
        final List<Integer> protectedBranch = new ArrayList<>(ids);
        RouteResult trunk =
            routeBetween(
                board,
                settings,
                rule,
                cluster[primary],
                remote,
                ids,
                stop,
                attemptDeadline,
                true,
                Double.POSITIVE_INFINITY,
                ConnectorTrunkLaunches.preferredLayer(board, cluster[primary], rule.a(), rule.b()));
        expanded += trunk.expanded;
        connectorStageDiagnostic(settings, primary, "joint-trunk", trunk);
        reason = "connector trunk: " + trunk.reason;
        if (!trunk.routed) {
          if (Boolean.TRUE.equals(settings.autorouter.pairJointDiagnostics)) {
            app.freerouting.logger.FRLogger.info(
                "CONNECTOR-PRIMARY-REJECT " + primary + ": " + reason);
          }
          continue;
        }
        if (!noNewPhysicalClearance(board, beforePhysical)) {
          reason = "connector composite introduced a physical clearance violation";
          continue;
        }
        PairBranchPaths.Model model =
            new PairBranchPaths.Model(rule.a(), rule.b(), remote, cluster[0], cluster[1]);
        PairBranchPaths.Audit audit;
        try {
          audit = PairBranchPaths.inspect(board, model);
        } catch (IllegalStateException ex) {
          reason = ex.getMessage();
          if (Boolean.TRUE.equals(settings.autorouter.pairJointDiagnostics)) {
            app.freerouting.logger.FRLogger.info(
                "CONNECTOR-PRIMARY-REJECT " + primary + ": " + reason);
          }
          continue;
        }
        if (Boolean.TRUE.equals(settings.autorouter.pairJointDiagnostics)) {
          app.freerouting.logger.FRLogger.info(
              "CONNECTOR-PATH-CANDIDATE "
                  + new com.google.gson.Gson()
                      .toJson(
                          Map.of(
                              "nets",
                              List.of(
                                  board.rules.nets.get(rule.a()).name,
                                  board.rules.nets.get(rule.b()).name),
                              "remote_pins",
                              List.of(remote.a().name(), remote.b().name()),
                              "first_pins",
                              List.of(cluster[0].a().name(), cluster[0].b().name()),
                              "second_pins",
                              List.of(cluster[1].a().name(), cluster[1].b().name()),
                              "board_units_per_mm",
                              board.communication.physicalToBoard(1, Unit.MM),
                              "audit",
                              audit,
                              "branch",
                              branch.reason,
                              "protected_branch_ids",
                              protectedBranch,
                              "primary",
                              primary)));
        }
        if (!audit.matchingTransitions()
            || (rule.match() && audit.spread() > 2 * rule.skewTarget())) {
          reason =
              String.format(
                  Locale.ROOT,
                  "connector paths cannot share one trunk correction (crossings %d/%d and %d/%d;"
                      + " spread %.4f mm)",
                  audit.firstA().transitions(),
                  audit.firstB().transitions(),
                  audit.secondA().transitions(),
                  audit.secondB().transitions(),
                  audit.spread() / board.communication.physicalToBoard(1, Unit.MM));
          continue;
        }
        protectedBranch.addAll(trunk.protectedItems);
        accepted = true;
        fixedIds.addAll(ids);
        return new RouteResult(
            true,
            branch.reason.startsWith("local connector stitches")
                ? "joint trunk with " + branch.reason
                : "joint with paired connector branch",
            expanded,
            trunk.layer,
            audit.maxSkew() / board.communication.physicalToBoard(1, Unit.MM),
            (int)
                board.getConnectableItems(rule.a()).stream().filter(i -> i instanceof Via).count(),
            branch.breakoutPieces + trunk.breakoutPieces,
            branch.breakoutTotalMm + trunk.breakoutTotalMm,
            Math.max(branch.breakoutLongestMm, trunk.breakoutLongestMm),
            protectedBranch,
            model);
      } finally {
        if (accepted) {
          board.popSnapshot();
        } else {
          board.undo(null);
        }
      }
    }
    return new RouteResult(false, reason, expanded, -1, 0);
  }

  private static void connectorStageDiagnostic(
      RouterSettings settings, int primary, String stage, RouteResult result) {
    if (Boolean.TRUE.equals(settings.autorouter.pairJointDiagnostics)) {
      app.freerouting.logger.FRLogger.info(
          "CONNECTOR-STAGE " + primary + " " + stage + ": " + result);
    }
  }

  /**
   * A Type-C connector can mirror the duplicated USB2 pins. Only these local (<= 2 mm)
   * duplicate-pin connections may use the ordinary maze, bounded to 4 mm of copper per leg. The
   * remote connection is still required to pass the shared ribbon search.
   */
  static RouteResult stitchConnectorPins(
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      End from,
      End to,
      List<Integer> fixedIds,
      BooleanSupplier stop,
      long deadline,
      int order) {
    return stitchConnectorPins(
        board, settings, rule, from, to, fixedIds, stop, deadline, order, false);
  }

  private static RouteResult stitchConnectorPins(
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      End from,
      End to,
      List<Integer> fixedIds,
      BooleanSupplier stop,
      long deadline,
      int order,
      boolean pendingTrunkAudit) {
    Set<Integer> before = new HashSet<>();
    for (Item item : board.getItems()) {
      before.add(item.getId());
    }
    final Set<String> beforePhysical = physicalClearanceKeys(board);
    RouterSettings local = settings.clone();
    local.setLayerCount(board.getLayerCount());
    local.automaticNeckdown = false;
    Stoppable stopper =
        new Stoppable() {
          private boolean requested;

          @Override
          public void requestStop() {
            requested = true;
          }

          @Override
          public boolean isStopRequested() {
            return requested || stop.getAsBoolean() || System.nanoTime() >= deadline;
          }
        };
    boolean accepted = false;
    board.generateSnapshot();
    try {
      int[] nets = order == 0 ? new int[] {rule.a(), rule.b()} : new int[] {rule.b(), rule.a()};
      for (int net : nets) {
        if (stopper.isStopRequested()) {
          return new RouteResult(false, "local connector stitch stopped", 0, -1, 0);
        }
        final Pin source = net == rule.a() ? from.a : from.b;
        final Pin target = net == rule.a() ? to.a : to.b;
        if (ConnectorStitchRouter.route(
            board,
            local,
            source,
            target,
            net,
            board.communication.physicalToBoard(4, Unit.MM),
            stopper::isStopRequested)) {
          continue;
        }
        if (stopper.isStopRequested()) {
          return new RouteResult(false, "local connector stitch stopped", 0, -1, 0);
        }
        // A short connector stitch should use a via before making a long loop around its pins.
        AutorouteControl ctrl = new AutorouteControl(board, net, local, 1, local.getTraceCosts());
        ctrl.ripupAllowed = false;
        ctrl.removeUnconnectedVias = false;
        ctrl.maxShoveTraceRecursionDepth = 0;
        ctrl.maxShoveViaRecursionDepth = 0;
        ctrl.maxSpringOverRecursionDepth = 0;
        var engine =
            board.initAutoroute(
                net,
                ctrl.traceClearanceClassIndex,
                stopper,
                new TimeLimit(Integer.MAX_VALUE),
                false);
        var attempt =
            engine.autorouteConnection(Set.of(source), Set.of(target), ctrl, new TreeSet<>(), null);
        board.finishAutoroute();
        if (attempt.state != AutorouteAttemptState.ROUTED
            && attempt.state != AutorouteAttemptState.ALREADY_CONNECTED) {
          return new RouteResult(false, "local connector stitch " + attempt.state, 0, -1, 0);
        }
      }
      List<Item> generated =
          board.getItems().stream().filter(i -> !before.contains(i.getId())).toList();
      double tolerance = rule.match() ? rule.skewTarget() / 2 : 0;
      double firstLength = generatedLength(generated, rule.a());
      double secondLength = generatedLength(generated, rule.b());
      long firstVias = generatedVias(generated, rule.a());
      long secondVias = generatedVias(generated, rule.b());
      if (!pendingTrunkAudit
          && (firstVias != secondVias
              || (rule.match() && Math.abs(firstLength - secondLength) > tolerance))) {
        int replaceNet =
            firstVias != secondVias
                ? (firstVias < secondVias ? rule.a() : rule.b())
                : (firstLength < secondLength ? rule.a() : rule.b());
        double targetLength = replaceNet == rule.a() ? secondLength : firstLength;
        int targetVias = (int) (replaceNet == rule.a() ? secondVias : firstVias);
        for (Item item : generated) {
          if (item.containsNet(replaceNet)) {
            board.removeItem(item);
          }
        }
        Pin source = replaceNet == rule.a() ? from.a : from.b;
        Pin target = replaceNet == rule.a() ? to.a : to.b;
        boolean balanced =
            targetVias <= 1
                && ConnectorStitchRouter.route(
                    board,
                    local,
                    source,
                    target,
                    replaceNet,
                    rule.match() ? Math.max(0, targetLength - tolerance) : 0,
                    Math.min(
                        board.communication.physicalToBoard(4, Unit.MM),
                        rule.match() ? targetLength + tolerance : Double.POSITIVE_INFINITY),
                    targetVias,
                    stopper::isStopRequested);
        if (!balanced) {
          return new RouteResult(
              false,
              String.format(
                  Locale.ROOT,
                  "local connector branch cannot balance %.4f/%.4f mm and %d/%d real vias",
                  firstLength / board.communication.physicalToBoard(1, Unit.MM),
                  secondLength / board.communication.physicalToBoard(1, Unit.MM),
                  firstVias,
                  secondVias),
              0,
              -1,
              0);
        }
        generated = board.getItems().stream().filter(i -> !before.contains(i.getId())).toList();
      }
      double lengthA = 0;
      double lengthB = 0;
      int viasA = 0;
      int viasB = 0;
      for (Item item : generated) {
        if (item.clearanceViolationCount() != 0) {
          return new RouteResult(false, "local connector stitch physical clearance", 0, -1, 0);
        }
        if (item instanceof Trace trace) {
          if (item.containsNet(rule.a())) {
            lengthA += trace.getLength();
          } else if (item.containsNet(rule.b())) {
            lengthB += trace.getLength();
          } else {
            return new RouteResult(false, "local connector stitch changed another net", 0, -1, 0);
          }
        } else if (item instanceof Via) {
          if (item.containsNet(rule.a())) {
            viasA++;
          } else if (item.containsNet(rule.b())) {
            viasB++;
          }
        }
      }
      double perMm = board.communication.physicalToBoard(1, Unit.MM);
      if (lengthA > 4 * perMm
          || lengthB > 4 * perMm
          || (!pendingTrunkAudit
              && (viasA != viasB || (rule.match() && Math.abs(lengthA - lengthB) > tolerance)))
          || !from.a.getConnectedSet(rule.a()).contains(to.a)
          || !from.b.getConnectedSet(rule.b()).contains(to.b)) {
        return new RouteResult(
            false,
            String.format(
                Locale.ROOT,
                "local connector stitch length/skew/via/connectivity limit (%.4f/%.4f mm; connected"
                    + " %s/%s)",
                lengthA / perMm,
                lengthB / perMm,
                from.a.getConnectedSet(rule.a()).contains(to.a),
                from.b.getConnectedSet(rule.b()).contains(to.b)),
            0,
            -1,
            0);
      }
      if (!noNewPhysicalClearance(board, beforePhysical)) {
        return new RouteResult(
            false, "local connector stitch reverse physical clearance", 0, -1, 0);
      }
      for (Item item : generated) {
        item.setFixedState(FixedState.USER_FIXED);
        fixedIds.add(item.getId());
      }
      accepted = true;
      return new RouteResult(
          true,
          String.format(
              Locale.ROOT,
              "local connector stitches (%.4f/%.4f mm, %d/%d vias; not a paired branch)",
              lengthA / perMm,
              lengthB / perMm,
              viasA,
              viasB),
          0,
          -1,
          Math.abs(lengthA - lengthB) / perMm);
    } finally {
      board.finishAutoroute();
      if (accepted) {
        board.popSnapshot();
      } else {
        board.undo(null);
      }
    }
  }

  private static double generatedLength(List<Item> items, int net) {
    return items.stream()
        .filter(i -> i.containsNet(net) && i instanceof Trace)
        .mapToDouble(i -> ((Trace) i).getLength())
        .sum();
  }

  private static long generatedVias(List<Item> items, int net) {
    return items.stream().filter(i -> i.containsNet(net) && i instanceof Via).count();
  }

  private static List<Pin> nearbyDuplicatePins(List<Pin> pins, double limit) {
    List<Pin> best = List.of();
    double bestDistance = Double.POSITIVE_INFINITY;
    for (int i = 0; i < pins.size(); i++) {
      for (int j = i + 1; j < pins.size(); j++) {
        Pin a = pins.get(i);
        Pin b = pins.get(j);
        double separation = distance(a, b);
        if (a.getComponentId() <= 0
            || a.getComponentId() != b.getComponentId()
            || separation > limit
            || separation >= bestDistance) {
          continue;
        }
        boolean remote = true;
        for (Pin p : pins) {
          if (p != a && p != b && (distance(p, a) <= limit || distance(p, b) <= limit)) {
            remote = false;
          }
        }
        if (remote) {
          best = List.of(a, b);
          bestDistance = separation;
        }
      }
    }
    return best;
  }

  private static int incomplete(RoutingBoard board, int net) {
    return new NetIncompletes(net, board.getConnectableItems(net), board).count();
  }

  static Set<String> physicalClearanceKeys(RoutingBoard board) {
    Set<String> result = new HashSet<>();
    for (ClearanceViolation violation :
        new DesignRulesChecker(board, null).getAllClearanceViolations()) {
      int a = violation.firstItem.getId();
      int b = violation.secondItem.getId();
      result.add(
          Math.min(a, b)
              + ":"
              + Math.max(a, b)
              + ":"
              + violation.layer
              + ":"
              + violation.holeToHole);
    }
    return result;
  }

  static boolean noNewPhysicalClearance(RoutingBoard board, Set<String> before) {
    return before.containsAll(physicalClearanceKeys(board));
  }

  /**
   * 0.. for a pair with a priority net: the position of its first net class in {@code
   * priority_net_classes} (or the list length when the net is routed first for another reason);
   * {@link Integer#MAX_VALUE} for every other pair.
   */
  static int priorityRank(RoutingBoard board, RouterSettings settings, PairRules.PairRule r) {
    var a = board.rules.nets.get(r.a());
    var b = board.rules.nets.get(r.b());
    if (!a.isRoutedFirst() && !b.isRoutedFirst()) {
      return Integer.MAX_VALUE;
    }
    String[] order = settings.autorouter.priorityNetClasses;
    int rank = order == null ? 0 : order.length;
    for (int i = 0; order != null && i < order.length; i++) {
      String name = order[i] == null ? "" : order[i].trim();
      if (name.equals(a.getNetClass().getName()) || name.equals(b.getNetClass().getName())) {
        rank = i;
        break;
      }
    }
    return rank;
  }

  static boolean layerAllowed(RouterSettings settings, int layer) {
    return settings.layers == null
        || layer >= settings.layers.length
        || settings.getLayerActive(layer);
  }

  private static double distance(Pin a, Pin b) {
    return a.getCenter().toFloat().distance(b.getCenter().toFloat());
  }

  static List<Launch> launches(
      RoutingBoard board,
      RouterSettings settings,
      End end,
      int layer,
      PairRules.PairRule rule,
      int wa,
      int wb,
      int offset,
      Grid grid) {
    List<Launch> guided =
        GuidedPairLaunches.launches(board, settings, end, layer, rule, wa, wb, offset, grid);
    if (guided != null) {
      return guided;
    }
    List<Launch> reused =
        ConnectorTrunkLaunches.launches(board, settings, end, layer, rule, wa, wb, offset, grid);
    if (reused != null) {
      return reused;
    }
    if (!end.a.isOnLayer(layer) || !end.b.isOnLayer(layer)) {
      return viaLaunches(board, settings, end, layer, rule, wa, wb, offset, grid);
    }
    final int step = grid.step;
    IntPoint pa = end.a.getCenter().toFloat().round();
    IntPoint pb = end.b.getCenter().toFloat().round();
    double mx = (pa.x + (double) pb.x) / 2;
    double my = (pa.y + (double) pb.y) / 2;
    double vx = pa.x - (double) pb.x;
    double vy = pa.y - (double) pb.y;
    double pinDistance = Math.hypot(vx, vy);
    int classA = board.rules.nets.get(rule.a()).getNetClass().getTraceClearanceClass();
    int classB = board.rules.nets.get(rule.b()).getNetClass().getTraceClearanceClass();
    List<Launch> out = new ArrayList<>();
    Set<String> seen = new HashSet<>();
    int[] reaches = {1, 2, 3, 4, 6, 8, 12, 16, 24};
    for (int d = 0; d < DIR.length; d++) {
      int ux = DIR[d][0];
      int uy = DIR[d][1];
      double unit = d % 2 == 0 ? 1 : SQRT2;
      if (Math.abs(vx * ux + vy * uy) > .72 * pinDistance * unit) {
        continue;
      }
      int side = vx * -uy + vy * ux > 0 ? 1 : -1;
      for (int reach : reaches) {
        IntPoint centre =
            grid.snap(mx + ux * reach * (double) step, my + uy * reach * (double) step);
        String key = centre.x + ":" + centre.y + ":" + d;
        if (!seen.add(key)) {
          continue;
        }
        IntPoint qa = offsetPoint(centre, d, side * offset);
        IntPoint qb = offsetPoint(centre, d, -side * offset);
        Point[] fa = fanout(pa, qa, d);
        Point[] fb = fanout(pb, qb, d);
        if (fa == null || fb == null) {
          continue;
        }
        addBreakoutLaunch(
            out, board, settings, layer, rule, wa, wb, offset, step, centre, d, side, fa, fb,
            classA, classB);
        if (!check(board, fa, layer, wa, rule.a(), classA)
            || !check(board, fb, layer, wb, rule.b(), classB)) {
          continue;
        }
        if (!separated(fa, fb, wa + wb + Math.max(0, rule.gap()) - 1)) {
          continue;
        }
        out.add(new Launch(centre, d, side, fa, fb, (length(fa) + length(fb)) / 2));
      }
    }
    removeInvalidLaunches(out, board, rule, layer, wa, wb);
    out.sort(Comparator.comparingDouble(Launch::cost));
    return out;
  }

  /**
   * A breakout is an explicit, bounded manufacturing exception. It never changes the net-class
   * width or clearance, and the SES records its real width as a separate trace.
   */
  static int breakoutHalfWidth(RoutingBoard board, RouterSettings settings, int wa, int wb) {
    Double width = settings.autorouter.pairJointBreakoutWidthMm;
    Double max = settings.autorouter.pairJointBreakoutMaxMm;
    if (width == null
        || max == null
        || !Double.isFinite(width)
        || !Double.isFinite(max)
        || width <= 0
        || max <= 0) {
      return 0;
    }
    int half = (int) Math.ceil(board.communication.physicalToBoard(width, Unit.MM) / 2);
    return half >= board.rules.getMinAllowedTraceHalfWidth() && half < Math.min(wa, wb) ? half : 0;
  }

  private static boolean withinBreakout(
      RoutingBoard board, RouterSettings settings, Point[] a, Point[] b) {
    double limit =
        board.communication.physicalToBoard(settings.autorouter.pairJointBreakoutMaxMm, Unit.MM);
    return length(a) <= limit && length(b) <= limit;
  }

  private static void addBreakoutLaunch(
      List<Launch> out,
      RoutingBoard board,
      RouterSettings settings,
      int layer,
      PairRules.PairRule rule,
      int wa,
      int wb,
      int offset,
      int step,
      IntPoint centre,
      int direction,
      int side,
      Point[] fa,
      Point[] fb,
      int classA,
      int classB) {
    int half = breakoutHalfWidth(board, settings, wa, wb);
    if (half == 0) {
      return;
    }
    for (int tail : new int[] {0, 1}) {
      IntPoint transition =
          new IntPoint(
              centre.x + DIR[direction][0] * tail * step,
              centre.y + DIR[direction][1] * tail * step);
      Point[] narrowA =
          tail == 0
              ? fa
              : join(
                  fa,
                  new Point[] {
                    fa[fa.length - 1], offsetPoint(transition, direction, side * offset)
                  });
      Point[] narrowB =
          tail == 0
              ? fb
              : join(
                  fb,
                  new Point[] {
                    fb[fb.length - 1], offsetPoint(transition, direction, -side * offset)
                  });
      if (!withinBreakout(board, settings, narrowA, narrowB)
          || !check(board, narrowA, layer, half, rule.a(), classA)
          || !check(board, narrowB, layer, half, rule.b(), classB)
          || !separated(narrowA, narrowB, 2 * half + Math.max(0, rule.gap()) - 1)) {
        continue;
      }
      IntPoint next =
          new IntPoint(
              transition.x + DIR[direction][0] * step, transition.y + DIR[direction][1] * step);
      Point[] aa = {narrowA[narrowA.length - 1], offsetPoint(next, direction, side * offset)};
      Point[] bb = {narrowB[narrowB.length - 1], offsetPoint(next, direction, -side * offset)};
      if (!check(board, aa, layer, wa, rule.a(), classA)
          || !check(board, bb, layer, wb, rule.b(), classB)) {
        continue;
      }
      out.add(
          new Launch(
              next,
              direction,
              side,
              aa,
              bb,
              (length(narrowA) + length(narrowB) + length(aa) + length(bb)) / 2
                  + board.communication.physicalToBoard(.25, Unit.MM),
              List.of(
                  new Piece(rule.a(), layer, half, classA, narrowA, true),
                  new Piece(rule.b(), layer, half, classB, narrowB, true)),
              List.of()));
    }
  }

  /**
   * Enter an alternate signal layer with TWO vias at each required endpoint. Both legs have the
   * same padstack/span, and taper from via pitch to trace pitch before the shared search starts.
   * This is deliberately bounded to endpoint transitions; a mid-route layer change is not guessed.
   */
  private static List<Launch> viaLaunches(
      RoutingBoard board,
      RouterSettings settings,
      End end,
      int layer,
      PairRules.PairRule rule,
      int wa,
      int wb,
      int offset,
      Grid grid) {
    final int step = grid.step;
    NetClass ca = board.rules.nets.get(rule.a()).getNetClass();
    NetClass cb = board.rules.nets.get(rule.b()).getNetClass();
    int padLayer = -1;
    for (int l = 0; l < board.getLayerCount(); l++) {
      if (end.a.isOnLayer(l)
          && end.b.isOnLayer(l)
          && layerAllowed(settings, l)
          && ca.isActiveRoutingLayer(l)
          && cb.isActiveRoutingLayer(l)) {
        padLayer = l;
        break;
      }
    }
    if (padLayer < 0) {
      return List.of();
    }
    ViaInfo va = viaFor(ca.getViaRule(), padLayer, layer);
    ViaInfo vb = viaFor(cb.getViaRule(), padLayer, layer);
    if (va == null
        || vb == null
        || va.getPadstack().fromLayer() != vb.getPadstack().fromLayer()
        || va.getPadstack().toLayer() != vb.getPadstack().toLayer()) {
      return List.of();
    }
    // Symmetric transitions need equal via geometry, not just equal via counts.
    if (va.getPadstack() != vb.getPadstack()) {
      return List.of();
    }
    int viaClearance = 0;
    for (int l = va.getPadstack().fromLayer(); l <= va.getPadstack().toLayer(); l++) {
      viaClearance =
          Math.max(
              viaClearance,
              board.rules.clearanceMatrix.getValue(
                  va.getClearanceClassIndex(), vb.getClearanceClassIndex(), l, true));
    }
    int viaOffset =
        (int)
                Math.ceil(
                    (viaRadius(va.getPadstack()) + viaRadius(vb.getPadstack()) + viaClearance) / 2)
            + 3;
    viaOffset = Math.max(viaOffset, offset);
    int taperSteps = (int) Math.ceil(2.0 * viaOffset / step) + 2;
    int approachSteps =
        Math.max(
            1,
            (int)
                Math.ceil((viaRadius(va.getPadstack()) + viaClearance + Math.max(wa, wb)) / step));
    int padWa = ca.getTraceHalfWidth(padLayer);
    int padWb = cb.getTraceHalfWidth(padLayer);
    if (padWa <= 0 || padWb <= 0) {
      return List.of();
    }
    IntPoint pa = end.a.getCenter().toFloat().round();
    IntPoint pb = end.b.getCenter().toFloat().round();
    double mx = (pa.x + (double) pb.x) / 2;
    double my = (pa.y + (double) pb.y) / 2;
    double vx = pa.x - (double) pb.x;
    double vy = pa.y - (double) pb.y;
    double pinDistance = Math.hypot(vx, vy);
    List<Launch> out = new ArrayList<>();
    for (int d = 0; d < DIR.length; d++) {
      int ux = DIR[d][0];
      int uy = DIR[d][1];
      double unit = d % 2 == 0 ? 1 : SQRT2;
      if (Math.abs(vx * ux + vy * uy) > .72 * pinDistance * unit) {
        continue;
      }
      int side = vx * -uy + vy * ux > 0 ? 1 : -1;
      for (int reach : new int[] {3, 4, 6, 8, 12, 16, 24}) {
        IntPoint vm = grid.snap(mx + ux * reach * (double) step, my + uy * reach * (double) step);
        IntPoint ha = offsetPoint(vm, d, side * viaOffset);
        IntPoint hb = offsetPoint(vm, d, -side * viaOffset);
        IntPoint centre =
            new IntPoint(vm.x + ux * taperSteps * step, vm.y + uy * taperSteps * step);
        IntPoint qa = offsetPoint(centre, d, side * offset);
        IntPoint qb = offsetPoint(centre, d, -side * offset);
        IntPoint beforeA =
            new IntPoint(ha.x - ux * approachSteps * step, ha.y - uy * approachSteps * step);
        IntPoint beforeB =
            new IntPoint(hb.x - ux * approachSteps * step, hb.y - uy * approachSteps * step);
        Point[] fa = join(fanout(pa, beforeA, d), new Point[] {beforeA, ha});
        Point[] fb = join(fanout(pb, beforeB, d), new Point[] {beforeB, hb});
        Point[] ta = fanout(ha, qa, d);
        Point[] tb = fanout(hb, qb, d);
        if (fa == null || fb == null || ta == null || tb == null) {
          continue;
        }
        if (!check(board, ta, layer, wa, rule.a(), ca.getTraceClearanceClass())
            || !check(board, tb, layer, wb, rule.b(), cb.getTraceClearanceClass())
            || !separated(ta, tb, wa + wb + Math.max(0, rule.gap()) - 1)) {
          continue;
        }
        List<Piece> escapeA =
            pinEscape(board, settings, fa, padLayer, padWa, rule.a(), ca.getTraceClearanceClass());
        List<Piece> escapeB =
            pinEscape(board, settings, fb, padLayer, padWb, rule.b(), cb.getTraceClearanceClass());
        if (escapeA == null || escapeB == null) {
          continue;
        }
        List<Piece> escapePieces = new ArrayList<>(escapeA);
        escapePieces.addAll(escapeB);
        Hole aa = new Hole(rule.a(), va, ha);
        Hole bb = new Hole(rule.b(), vb, hb);
        if (!viaClear(board, aa) || !viaClear(board, bb)) {
          continue;
        }
        double cost =
            (length(fa) + length(fb) + length(ta) + length(tb)) / 2
                + board.communication.physicalToBoard(5, Unit.MM);
        out.add(new Launch(centre, d, side, ta, tb, cost, escapePieces, List.of(aa, bb)));
      }
    }
    removeInvalidLaunches(out, board, rule, layer, wa, wb);
    out.sort(Comparator.comparingDouble(Launch::cost));
    return out;
  }

  static List<Piece> pinEscape(
      RoutingBoard board,
      RouterSettings settings,
      Point[] path,
      int layer,
      int fullWidth,
      int net,
      int clearance) {
    if (check(board, path, layer, fullWidth, net, clearance)) {
      return List.of(new Piece(net, layer, fullWidth, clearance, path));
    }
    int thin = breakoutHalfWidth(board, settings, fullWidth, fullWidth);
    if (thin == 0) {
      return null;
    }
    double max =
        board.communication.physicalToBoard(settings.autorouter.pairJointBreakoutMaxMm, Unit.MM);
    for (double fraction : new double[] {.5, .75, 1}) {
      Point[][] parts = splitAtLength(path, Math.max(1, max * fraction - 2));
      if (!check(board, parts[0], layer, thin, net, clearance)) {
        continue;
      }
      if (length(parts[0]) > max) {
        continue;
      }
      List<Piece> pieces = new ArrayList<>();
      pieces.add(new Piece(net, layer, thin, clearance, parts[0], true));
      if (parts[1].length >= 2) {
        if (!check(board, parts[1], layer, fullWidth, net, clearance)) {
          continue;
        }
        pieces.add(new Piece(net, layer, fullWidth, clearance, parts[1]));
      }
      return pieces;
    }
    return null;
  }

  static Point[][] splitAtLength(Point[] path, double distance) {
    List<Point> prefix = new ArrayList<>();
    List<Point> suffix = new ArrayList<>();
    prefix.add(path[0]);
    boolean split = false;
    for (int i = 1; i < path.length; i++) {
      if (split) {
        suffix.add(path[i]);
        continue;
      }
      FloatPoint a = path[i - 1].toFloat();
      FloatPoint b = path[i].toFloat();
      double segment = a.distance(b);
      if (segment <= distance) {
        prefix.add(path[i]);
        distance -= segment;
      } else {
        double f = distance / segment;
        IntPoint p = new FloatPoint(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f).round();
        prefix.add(p);
        suffix.add(p);
        suffix.add(path[i]);
        split = true;
      }
    }
    return new Point[][] {
      compact(prefix.toArray(Point[]::new)), compact(suffix.toArray(Point[]::new))
    };
  }

  static void removeInvalidLaunches(
      List<Launch> launches,
      RoutingBoard board,
      PairRules.PairRule rule,
      int layer,
      int wa,
      int wb) {
    removeInvalidLaunches(launches, board, rule, layer, wa, wb, Integer.MAX_VALUE);
  }

  /**
   * Validate before retaining a bounded prefix; cheap invalid candidates must not hide valid ones.
   */
  static void removeInvalidLaunches(
      List<Launch> launches,
      RoutingBoard board,
      PairRules.PairRule rule,
      int layer,
      int wa,
      int wb,
      int limit) {
    int kept = 0;
    var iterator = launches.iterator();
    while (iterator.hasNext()) {
      Launch launch = iterator.next();
      if (kept >= limit
          || !commitPaths(
              board,
              rule,
              layer,
              wa,
              wb,
              launch.a,
              launch.b,
              launch.escapes,
              launch.holes,
              new ArrayList<>(),
              false,
              false)) {
        iterator.remove();
      } else {
        kept++;
      }
    }
  }

  private static ViaInfo viaFor(ViaRule rule, int from, int to) {
    if (rule == null) {
      return null;
    }
    for (int i = 0; i < rule.viaCount(); i++) {
      ViaInfo v = rule.getVia(i);
      if (v.getPadstack().fromLayer() <= Math.min(from, to)
          && v.getPadstack().toLayer() >= Math.max(from, to)) {
        return v;
      }
    }
    return null;
  }

  private static double viaRadius(Padstack padstack) {
    double radius = 0;
    for (int layer = padstack.fromLayer(); layer <= padstack.toLayer(); layer++) {
      if (padstack.getShape(layer) == null) {
        continue;
      }
      var box = padstack.getShape(layer).boundingBox();
      radius = Math.max(radius, Math.max(box.ur.x - box.ll.x, box.ur.y - box.ll.y) / 2.0);
    }
    return radius;
  }

  static boolean viaClear(RoutingBoard board, Hole hole) {
    Via v =
        new Via(
            hole.via.getPadstack(),
            hole.centre,
            new int[] {hole.net},
            hole.via.getClearanceClassIndex(),
            0,
            0,
            FixedState.USER_FIXED,
            hole.via.attachSmdAllowed(),
            board);
    for (int layer = v.firstLayer(); layer <= v.lastLayer(); layer++) {
      TileShape shape = v.getTileShapeOnLayer(layer);
      if (shape != null && !shape.isContainedIn(board.boundingBox)) {
        return false;
      }
    }
    return v.clearanceViolationCount() == 0;
  }

  /** Pin escape in the selected outward direction, then at most one 45-degree bend. */
  static Point[] fanout(IntPoint start, IntPoint end, int direction) {
    int ux = DIR[direction][0];
    int uy = DIR[direction][1];
    long dx = (long) end.x - start.x;
    long dy = (long) end.y - start.y;
    if (dx == 0 && dy == 0) {
      return null;
    }
    IntPoint bend;
    if (ux != 0 && uy != 0) {
      if (dx * ux <= 0 || dy * uy <= 0) {
        return null;
      }
      long run = Math.min(Math.abs(dx), Math.abs(dy));
      bend = new IntPoint((int) (start.x + ux * run), (int) (start.y + uy * run));
    } else {
      long along = ux != 0 ? dx * ux : dy * uy;
      long across = ux != 0 ? Math.abs(dy) : Math.abs(dx);
      if (along <= across) {
        return null;
      }
      long run = along - across;
      bend = new IntPoint((int) (start.x + ux * run), (int) (start.y + uy * run));
    }
    return bend.equals(end) ? new Point[] {start, end} : new Point[] {start, bend, end};
  }

  static IntPoint offsetPoint(IntPoint centre, int direction, int signedOffset) {
    int amount =
        direction % 2 == 0
            ? signedOffset
            : (int) Math.copySign(Math.ceil(Math.abs(signedOffset) / SQRT2), signedOffset);
    return new IntPoint(
        centre.x - DIR[direction][1] * amount, centre.y + DIR[direction][0] * amount);
  }

  static SearchResult search(
      RoutingBoard board,
      PairRules.PairRule rule,
      int layer,
      int wa,
      int wb,
      int offset,
      Grid grid,
      List<Launch> starts,
      List<Launch> ends,
      long deadline,
      BooleanSupplier stop,
      boolean requireConnected,
      double maxLegLength,
      int max,
      boolean diagnose) {
    final int step = grid.step;
    int envelope = (int) Math.ceil(offset * 1.01) + Math.max(wa, wb) + 4;
    int classA = board.rules.nets.get(rule.a()).getNetClass().getTraceClearanceClass();
    int classB = board.rules.nets.get(rule.b()).getNetClass().getTraceClearanceClass();
    Map<Key, List<Launch>> goals = new HashMap<>();
    for (Launch end : ends) {
      Key k = grid.key(end.centre, (end.direction + 4) % 8, -end.side);
      goals.computeIfAbsent(k, ignored -> new ArrayList<>()).add(end);
    }
    PriorityQueue<Node> queue =
        new PriorityQueue<>(
            Comparator.comparingDouble(Node::estimate).thenComparingLong(Node::order));
    Map<Key, Double> best = new HashMap<>();
    long serial = 0;
    for (Launch start : starts) {
      Key k = grid.key(start.centre, start.direction, start.side);
      if (start.cost >= best.getOrDefault(k, Double.POSITIVE_INFINITY)) {
        continue;
      }
      best.put(k, start.cost);
      queue.add(
          new Node(k, start.cost, start.cost + heuristic(k, ends, grid), null, start, serial++));
    }
    int expanded = 0;
    int rejected = 0;
    while (!queue.isEmpty() && expanded < max) {
      if ((expanded & 127) == 0 && (stop.getAsBoolean() || System.nanoTime() >= deadline)) {
        return new SearchResult(
            null,
            null,
            expanded,
            stop.getAsBoolean() ? "stopped" : "joint search deadline reached");
      }
      Node node = queue.poll();
      if (node.cost > best.getOrDefault(node.key, Double.POSITIVE_INFINITY) + 1e-6) {
        continue;
      }
      expanded++;
      List<Launch> reached = goals.get(node.key);
      if (reached != null) {
        Point[] centres = node.parent == null ? null : path(node, grid);
        Point[] oa = centres == null ? null : offset(centres, node.key.side * offset);
        Point[] ob = centres == null ? null : offset(centres, -node.key.side * offset);
        for (Launch end : reached) {
          Point[] pa =
              centres == null
                  ? join(node.launch.a, reversed(end.a))
                  : join(node.launch.a, oa, reversed(end.a));
          Point[] pb =
              centres == null
                  ? join(node.launch.b, reversed(end.b))
                  : join(node.launch.b, ob, reversed(end.b));
          if (pa == null || pb == null) {
            continue;
          }
          if (check(board, pa, layer, wa, rule.a(), classA)
              && check(board, pb, layer, wb, rule.b(), classB)
              && separated(pa, pb, wa + wb + Math.max(0, rule.gap()) - 1)) {
            List<Piece> escapePieces = new ArrayList<>(node.launch.escapes);
            escapePieces.addAll(end.escapes);
            List<Hole> pairedHoles = new ArrayList<>(node.launch.holes);
            pairedHoles.addAll(end.holes);
            double lengthA = length(pa);
            double lengthB = length(pb);
            for (Piece piece : escapePieces) {
              if (piece.net == rule.a()) {
                lengthA += length(piece.path);
              } else {
                lengthB += length(piece.path);
              }
            }
            if (lengthA <= maxLegLength
                && lengthB <= maxLegLength
                && commitPaths(
                    board,
                    rule,
                    layer,
                    wa,
                    wb,
                    pa,
                    pb,
                    escapePieces,
                    pairedHoles,
                    new ArrayList<>(),
                    false,
                    requireConnected)) {
              return new SearchResult(pa, pb, expanded, "joint", node.launch, end);
            }
          }
          if (diagnose && rejected < 5) {
            rejectionDiagnostic(board, rule, layer, wa, wb, pa, pb, node.launch, end, maxLegLength);
          }
          rejected++;
        }
      }
      IntPoint here = grid.point(node.key);
      for (int turn : new int[] {0, -1, 1}) {
        if (node.parent == null && turn != 0) {
          continue;
        }
        int direction = (node.key.direction + turn + 8) % 8;
        Key next =
            new Key(
                node.key.x + DIR[direction][0],
                node.key.y + DIR[direction][1],
                direction,
                node.key.side);
        IntPoint there = grid.point(next);
        if (!board.boundingBox.contains(there)) {
          continue;
        }
        double cost =
            node.cost + (direction % 2 == 0 ? step : step * SQRT2) + (turn == 0 ? 0 : step * .12);
        if (cost >= best.getOrDefault(next, Double.POSITIVE_INFINITY)) {
          continue;
        }
        Point[] checkPath =
            turn == 0 || node.parent == null
                ? new Point[] {here, there}
                : new Point[] {grid.point(node.parent.key), here, there};
        if (!envelopeClear(board, checkPath, layer, envelope, rule, classA, classB)
            || !legsClearExistingCopper(
                board, checkPath, layer, wa, wb, offset, node.key.side, rule)) {
          continue;
        }
        best.put(next, cost);
        queue.add(
            new Node(next, cost, cost + heuristic(next, ends, grid), node, node.launch, serial++));
      }
    }
    return new SearchResult(
        null,
        null,
        expanded,
        (expanded >= max ? "joint search expansion limit" : "no shared clearance corridor")
            + "; exact candidate rejections "
            + rejected);
  }

  private static void rejectionDiagnostic(
      RoutingBoard board,
      PairRules.PairRule rule,
      int layer,
      int wa,
      int wb,
      Point[] a,
      Point[] b,
      Launch start,
      Launch end,
      double maxLegLength) {
    double unit = board.communication.physicalToBoard(1, Unit.MM);
    int ca = board.rules.nets.get(rule.a()).getNetClass().getTraceClearanceClass();
    int cb = board.rules.nets.get(rule.b()).getNetClass().getTraceClearanceClass();
    var ta =
        new PolylineTrace(
            new Polyline(a),
            layer,
            wa,
            new int[] {rule.a()},
            ca,
            0,
            0,
            FixedState.USER_FIXED,
            board);
    var tb =
        new PolylineTrace(
            new Polyline(b),
            layer,
            wb,
            new int[] {rule.b()},
            cb,
            0,
            0,
            FixedState.USER_FIXED,
            board);
    Map<String, Object> report = new java.util.LinkedHashMap<>();
    report.put(
        "nets", List.of(board.rules.nets.get(rule.a()).name, board.rules.nets.get(rule.b()).name));
    report.put("layer", layer);
    report.put("widths_mm", List.of(2 * wa / unit, 2 * wb / unit));
    report.put("gap_mm", rule.gap() / unit);
    report.put(
        "compensated_checks",
        List.of(
            check(board, a, layer, wa, rule.a(), ca), check(board, b, layer, wb, rule.b(), cb)));
    report.put(
        "actual_trace_checks",
        List.of(ta.clearanceViolationCount() == 0, tb.clearanceViolationCount() == 0));
    report.put("legs_separated", separated(a, b, wa + wb + Math.max(0, rule.gap()) - 1));
    report.put("paths_mm", List.of(coordinates(a, unit), coordinates(b, unit)));
    List<Piece> escapes = new ArrayList<>(start.escapes);
    escapes.addAll(end.escapes);
    double lengthA = length(a);
    double lengthB = length(b);
    for (Piece piece : escapes) {
      if (piece.net == rule.a()) {
        lengthA += length(piece.path);
      } else {
        lengthB += length(piece.path);
      }
    }
    report.put("leg_lengths_mm", List.of(lengthA / unit, lengthB / unit));
    if (Double.isFinite(maxLegLength)) {
      report.put("max_leg_length_mm", maxLegLength / unit);
      report.put("within_length_bound", lengthA <= maxLegLength && lengthB <= maxLegLength);
    }
    report.put(
        "escapes",
        escapes.stream()
            .map(
                piece ->
                    Map.of(
                        "net",
                        piece.net,
                        "layer",
                        piece.layer,
                        "width_mm",
                        2 * piece.halfWidth / unit,
                        "path_mm",
                        coordinates(piece.path, unit)))
            .toList());
    List<Hole> holes = new ArrayList<>(start.holes);
    holes.addAll(end.holes);
    report.put(
        "new_vias",
        holes.stream()
            .map(
                hole ->
                    Map.of(
                        "net",
                        hole.net,
                        "point_mm",
                        List.of(hole.centre.x / unit, hole.centre.y / unit),
                        "padstack",
                        hole.via.getPadstack().name))
            .toList());
    List<Object> existing = new ArrayList<>();
    for (int net : new int[] {rule.a(), rule.b()}) {
      for (Item item : board.getConnectableItems(net)) {
        if (item instanceof PolylineTrace trace) {
          existing.add(
              Map.of(
                  "net",
                  net,
                  "kind",
                  "trace",
                  "layer",
                  trace.getLayer(),
                  "width_mm",
                  2 * trace.getHalfWidth() / unit,
                  "path_mm",
                  coordinates(trace.polyline().corners(), unit)));
        } else if (item instanceof Via via) {
          existing.add(
              Map.of(
                  "net",
                  net,
                  "kind",
                  "via",
                  "point_mm",
                  List.of(via.getCenter().toFloat().x / unit, via.getCenter().toFloat().y / unit),
                  "padstack",
                  via.getPadstack().name));
        }
      }
    }
    report.put("existing_pair_copper", existing);
    report.put(
        "actual_violations",
        java.util.stream.Stream.concat(
                ta.clearanceViolations().stream(), tb.clearanceViolations().stream())
            .limit(8)
            .map(
                v ->
                    Map.of(
                        "other_id",
                        v.secondItem.getId(),
                        "other_type",
                        v.secondItem.getClass().getSimpleName(),
                        "other_nets",
                        v.secondItem.netNumbers,
                        "layer",
                        v.layer,
                        "expected_mm",
                        v.expectedClearance / unit,
                        "actual_mm",
                        v.actualClearance / unit,
                        "region",
                        v.shape.boundingBox().toString()))
            .toList());
    app.freerouting.logger.FRLogger.info(
        "JOINT-REJECT " + new com.google.gson.Gson().toJson(report));
  }

  private static double[][] coordinates(Point[] points, double unit) {
    double[][] result = new double[points.length][2];
    for (int i = 0; i < points.length; i++) {
      result[i][0] = points[i].toFloat().x / unit;
      result[i][1] = points[i].toFloat().y / unit;
    }
    return result;
  }

  private static double heuristic(Key key, List<Launch> ends, Grid grid) {
    double best = Double.POSITIVE_INFINITY;
    for (Launch end : ends) {
      if (-end.side != key.side) {
        continue;
      }
      double dx = Math.abs(grid.origin.x + key.x * (double) grid.step - end.centre.x);
      double dy = Math.abs(grid.origin.y + key.y * (double) grid.step - end.centre.y);
      best = Math.min(best, Math.max(dx, dy) + (SQRT2 - 1) * Math.min(dx, dy) + end.cost);
    }
    return best;
  }

  /** Each real leg must avoid the other net, even when the shared envelope ignores both. */
  static boolean legsClearExistingCopper(
      RoutingBoard board,
      Point[] centre,
      int layer,
      int wa,
      int wb,
      int offset,
      int side,
      PairRules.PairRule rule) {
    Point[] a = offset(centre, side * offset);
    Point[] b = offset(centre, -side * offset);
    return check(
            board,
            a,
            layer,
            wa,
            rule.a(),
            board.rules.nets.get(rule.a()).getNetClass().getTraceClearanceClass())
        && check(
            board,
            b,
            layer,
            wb,
            rule.b(),
            board.rules.nets.get(rule.b()).getNetClass().getTraceClearanceClass());
  }

  private static boolean envelopeClear(
      RoutingBoard board,
      Point[] path,
      int layer,
      int halfWidth,
      PairRules.PairRule rule,
      int classA,
      int classB) {
    Polyline poly = new Polyline(path);
    int[] nets = {rule.a(), rule.b()};
    for (TileShape shape : poly.offsetShapes(halfWidth)) {
      if (!board.checkTraceShape(shape, layer, nets, classA, null)) {
        return false;
      }
      if (classA != classB && !board.checkTraceShape(shape, layer, nets, classB, null)) {
        return false;
      }
    }
    return true;
  }

  private static Point[] path(Node node, Grid grid) {
    List<Point> result = new ArrayList<>();
    for (Node n = node; n != null; n = n.parent) {
      result.add(grid.point(n.key));
    }
    java.util.Collections.reverse(result);
    return compact(result.toArray(Point[]::new));
  }

  /** Parallel 45-degree offset; both legs use the SAME centreline and opposite signed offset. */
  static Point[] offset(Point[] centre, int signedOffset) {
    Polyline poly = new Polyline(centre);
    Line[] lines = poly.lines.clone();
    for (int i = 1; i + 1 < lines.length; i++) {
      IntPoint p = lines[i].a.toFloat().round();
      IntPoint q = lines[i].b.toFloat().round();
      double dist = signedOffset;
      if (p.x != q.x && p.y != q.y) {
        dist = Math.copySign(Math.ceil(Math.abs(signedOffset) / SQRT2) * SQRT2, signedOffset);
      }
      lines[i] = lines[i].translate(dist);
    }
    Polyline shifted = new Polyline(lines);
    return shifted.cornerCount() >= 2 ? shifted.corners() : null;
  }

  private static Point[] reversed(Point[] points) {
    Point[] result = points.clone();
    for (int i = 0; i < result.length / 2; i++) {
      Point t = result[i];
      result[i] = result[result.length - 1 - i];
      result[result.length - 1 - i] = t;
    }
    return result;
  }

  private static Point[] join(Point[]... parts) {
    List<Point> out = new ArrayList<>();
    for (Point[] part : parts) {
      if (part == null || part.length < 2) {
        return null;
      }
      if (!out.isEmpty() && !out.get(out.size() - 1).equals(part[0])) {
        return null;
      }
      for (Point p : part) {
        if (out.isEmpty() || !out.get(out.size() - 1).equals(p)) {
          out.add(p);
        }
      }
    }
    return compact(out.toArray(Point[]::new));
  }

  static Point[] compact(Point[] points) {
    List<Point> out = new ArrayList<>();
    for (Point p : points) {
      if (!out.isEmpty() && out.get(out.size() - 1).equals(p)) {
        continue;
      }
      while (out.size() >= 2) {
        FloatPoint a = out.get(out.size() - 2).toFloat();
        FloatPoint b = out.get(out.size() - 1).toFloat();
        FloatPoint c = p.toFloat();
        double cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
        double dot = (b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y);
        if (Math.abs(cross) > 1e-6 || dot < 0) {
          break;
        }
        out.remove(out.size() - 1);
      }
      out.add(p);
    }
    return out.toArray(Point[]::new);
  }

  static boolean check(
      RoutingBoard board, Point[] path, int layer, int width, int net, int clearance) {
    if (path == null || path.length < 2) {
      return false;
    }
    Polyline poly = new Polyline(path);
    return poly.cornerCount() >= 2
        && board.checkPolylineTrace(poly, layer, width, new int[] {net}, clearance);
  }

  static double length(Point[] points) {
    double length = 0;
    for (int i = 1; i < points.length; i++) {
      length += points[i - 1].toFloat().distance(points[i].toFloat());
    }
    return length;
  }

  /** A cheap pair-to-pair rejection before the authoritative board DRC. */
  static boolean separated(Point[] a, Point[] b, double pitch) {
    for (int i = 1; i < a.length; i++) {
      for (int j = 1; j < b.length; j++) {
        if (segmentDistance(a[i - 1].toFloat(), a[i].toFloat(), b[j - 1].toFloat(), b[j].toFloat())
                + 1e-6
            < pitch) {
          return false;
        }
      }
    }
    return true;
  }

  private static double segmentDistance(FloatPoint a, FloatPoint b, FloatPoint c, FloatPoint d) {
    double abx = b.x - a.x;
    double aby = b.y - a.y;
    double cdx = d.x - c.x;
    double cdy = d.y - c.y;
    double det = abx * cdy - aby * cdx;
    if (Math.abs(det) > 1e-9) {
      double t = ((c.x - a.x) * cdy - (c.y - a.y) * cdx) / det;
      double u = ((c.x - a.x) * aby - (c.y - a.y) * abx) / det;
      if (t >= 0 && t <= 1 && u >= 0 && u <= 1) {
        return 0;
      }
    }
    return Math.min(
        Math.min(pointSegment(a, c, d), pointSegment(b, c, d)),
        Math.min(pointSegment(c, a, b), pointSegment(d, a, b)));
  }

  private static double pointSegment(FloatPoint p, FloatPoint a, FloatPoint b) {
    double dx = b.x - a.x;
    double dy = b.y - a.y;
    double den = dx * dx + dy * dy;
    double t = den == 0 ? 0 : Math.max(0, Math.min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy) / den));
    return Math.hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
  }

  /** No half pair survives an exception, clearance rejection, or failed connectivity validation. */
  static boolean commit(
      RoutingBoard board,
      PairRules.PairRule rule,
      int layer,
      int wa,
      int wb,
      Point[] a,
      Point[] b,
      List<Integer> fixedIds) {
    return commitPaths(board, rule, layer, wa, wb, a, b, List.of(), List.of(), fixedIds);
  }

  private static boolean commitPaths(
      RoutingBoard board,
      PairRules.PairRule rule,
      int layer,
      int wa,
      int wb,
      Point[] a,
      Point[] b,
      List<Piece> escapes,
      List<Hole> holes,
      List<Integer> fixedIds) {
    return commitPaths(board, rule, layer, wa, wb, a, b, escapes, holes, fixedIds, true);
  }

  private static boolean commitPaths(
      RoutingBoard board,
      PairRules.PairRule rule,
      int layer,
      int wa,
      int wb,
      Point[] a,
      Point[] b,
      List<Piece> escapes,
      List<Hole> holes,
      List<Integer> fixedIds,
      boolean retain) {
    return commitPaths(board, rule, layer, wa, wb, a, b, escapes, holes, fixedIds, retain, true);
  }

  private static boolean commitPaths(
      RoutingBoard board,
      PairRules.PairRule rule,
      int layer,
      int wa,
      int wb,
      Point[] a,
      Point[] b,
      List<Piece> escapes,
      List<Hole> holes,
      List<Integer> fixedIds,
      boolean retain,
      boolean requireConnected) {
    int ca = board.rules.nets.get(rule.a()).getNetClass().getTraceClearanceClass();
    int cb = board.rules.nets.get(rule.b()).getNetClass().getTraceClearanceClass();
    if (!check(board, a, layer, wa, rule.a(), ca) || !check(board, b, layer, wb, rule.b(), cb)) {
      return false;
    }
    List<Piece> pieces = new ArrayList<>(escapes);
    pieces.add(new Piece(rule.a(), layer, wa, ca, a));
    pieces.add(new Piece(rule.b(), layer, wb, cb, b));
    List<Item> inserted = new ArrayList<>();
    Set<String> beforePhysical = retain || requireConnected ? physicalClearanceKeys(board) : null;
    boolean accepted = false;
    board.generateSnapshot();
    try {
      for (Hole h : holes) {
        if (!viaClear(board, h)) {
          return false;
        }
        Via via =
            board.insertVia(
                h.via.getPadstack(),
                h.centre,
                new int[] {h.net},
                h.via.getClearanceClassIndex(),
                FixedState.USER_FIXED,
                h.via.attachSmdAllowed());
        if (via == null) {
          return false;
        }
        inserted.add(via);
      }
      for (Piece piece : pieces) {
        PolylineTrace trace =
            board.insertTraceWithoutCleaning(
                new Polyline(piece.path),
                piece.layer,
                piece.halfWidth,
                new int[] {piece.net},
                piece.clearance,
                FixedState.USER_FIXED);
        if (trace == null) {
          return false;
        }
        inserted.add(trace);
      }
      // This is the authoritative physical-copper DRC. Compensated search-tree checks alone
      // can falsely reject the inside of a valid coupled 45-degree corner.
      int violations = 0;
      for (Item item : inserted) {
        violations += item.clearanceViolationCount();
      }
      int ia = incomplete(board, rule.a());
      int ib = incomplete(board, rule.b());
      boolean reverseViolation =
          beforePhysical != null && !noNewPhysicalClearance(board, beforePhysical);
      if (violations > 0 || reverseViolation || (requireConnected && (ia != 0 || ib != 0))) {
        if (!requireConnected) {
          return false;
        }
        String pairName =
            board.rules.nets.get(rule.a()).name + "/" + board.rules.nets.get(rule.b()).name;
        String details =
            inserted.stream()
                .flatMap(i -> i.clearanceViolations().stream())
                .limit(2)
                .map(
                    v ->
                        v.firstItem.getClass().getSimpleName()
                            + " / "
                            + v.secondItem.getClass().getSimpleName()
                            + " ["
                            + java.util.Arrays.toString(v.secondItem.netNumbers)
                            + "]"
                            + " layer "
                            + v.layer
                            + " expected "
                            + v.expectedClearance
                            + " actual "
                            + v.actualClearance
                            + " at "
                            + v.shape.boundingBox())
                .collect(java.util.stream.Collectors.joining("; "));
        app.freerouting.logger.FRLogger.warn(
            "Joint pair "
                + pairName
                + ": final clearance "
                + violations
                + ", reverse physical violation "
                + reverseViolation
                + ", incomplete "
                + ia
                + "/"
                + ib
                + "; "
                + details);
        return false;
      }
      accepted = true;
      if (retain) {
        for (Item item : inserted) {
          fixedIds.add(item.getId());
        }
      }
      return true;
    } finally {
      // undo already consumes this level; popping again would discard a caller's snapshot.
      if (!accepted || !retain) {
        board.undo(null);
      } else {
        board.popSnapshot();
      }
    }
  }
}
