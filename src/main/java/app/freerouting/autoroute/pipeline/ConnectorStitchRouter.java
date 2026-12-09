package app.freerouting.autoroute.pipeline;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.items.Via;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import app.freerouting.rules.ViaInfo;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;

/**
 * Bounded local connections between duplicated connector pins. The remote P/N trunk is still routed
 * by the shared ribbon search. These local templates never count as a paired branch.
 */
final class ConnectorStitchRouter {
  private static final int[][] DIRECTIONS = {
    {1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}
  };

  private ConnectorStitchRouter() {}

  private record Piece(Point[] path, int layer, int halfWidth, int clearance) {}

  /**
   * Prefer a direct 45-degree stitch. If one pin is through-hole, one endpoint via can reach it on
   * another signal layer. The full class width, physical clearance and length bound apply.
   */
  static boolean route(
      RoutingBoard board,
      RouterSettings settings,
      Pin source,
      Pin target,
      int net,
      double maxLength,
      BooleanSupplier stop) {
    return route(board, settings, source, target, net, 0, maxLength, -1, stop);
  }

  /** Restricts an audited branch to a real via count and a physical length interval. */
  static boolean route(
      RoutingBoard board,
      RouterSettings settings,
      Pin source,
      Pin target,
      int net,
      double minLength,
      double maxLength,
      int requiredVias,
      BooleanSupplier stop) {
    if (source.getConnectedSet(net).contains(target)) {
      return requiredVias < 0 && minLength == 0;
    }
    if (requiredVias > 1 || minLength > maxLength) {
      return false;
    }
    var netClass = board.rules.nets.get(net).getNetClass();
    for (int layer = 0; requiredVias <= 0 && layer < board.getLayerCount(); layer++) {
      if (!board.layerStructure.layers[layer].isSignal
          || !PairJointRouter.layerAllowed(settings, layer)
          || !netClass.isActiveRoutingLayer(layer)
          || !source.isOnLayer(layer)
          || !target.isOnLayer(layer)) {
        continue;
      }
      int width = netClass.getTraceHalfWidth(layer);
      if (width <= 0 || width < board.rules.getMinAllowedTraceHalfWidth()) {
        continue;
      }
      for (Point[] path :
          paths(
              board, source.getCenter().toFloat().round(), target.getCenter().toFloat().round())) {
        if (stop.getAsBoolean()) {
          return false;
        }
        double length = PairJointRouter.length(path);
        if (length < minLength || length > maxLength) {
          continue;
        }
        List<Piece> pieces =
            legalPieces(
                board, settings, path, layer, width, netClass.getTraceClearanceClass(), net, stop);
        if (pieces != null && commit(board, source, target, net, pieces, null, null)) {
          return true;
        }
      }
    }
    return requiredVias != 0
        && (viaRoute(board, settings, source, target, net, minLength, maxLength, stop)
            || viaRoute(board, settings, target, source, net, minLength, maxLength, stop));
  }

  private static boolean viaRoute(
      RoutingBoard board,
      RouterSettings settings,
      Pin source,
      Pin target,
      int net,
      double minLength,
      double maxLength,
      BooleanSupplier stop) {
    var netClass = board.rules.nets.get(net).getNetClass();
    var viaRule = netClass.getViaRule();
    if (viaRule == null) {
      return false;
    }
    IntPoint from = source.getCenter().toFloat().round();
    IntPoint to = target.getCenter().toFloat().round();
    double perMm = board.communication.physicalToBoard(1, Unit.MM);
    for (int padLayer = 0; padLayer < board.getLayerCount(); padLayer++) {
      if (!source.isOnLayer(padLayer)
          || !board.layerStructure.layers[padLayer].isSignal
          || !PairJointRouter.layerAllowed(settings, padLayer)
          || !netClass.isActiveRoutingLayer(padLayer)) {
        continue;
      }
      for (int targetLayer = 0; targetLayer < board.getLayerCount(); targetLayer++) {
        if (targetLayer == padLayer
            || source.isOnLayer(targetLayer)
            || !target.isOnLayer(targetLayer)
            || !board.layerStructure.layers[targetLayer].isSignal
            || !PairJointRouter.layerAllowed(settings, targetLayer)
            || !netClass.isActiveRoutingLayer(targetLayer)) {
          continue;
        }
        int sourceWidth = netClass.getTraceHalfWidth(padLayer);
        int targetWidth = netClass.getTraceHalfWidth(targetLayer);
        int clearance = netClass.getTraceClearanceClass();
        if (sourceWidth < board.rules.getMinAllowedTraceHalfWidth()
            || targetWidth < board.rules.getMinAllowedTraceHalfWidth()
            || sourceWidth <= 0
            || targetWidth <= 0) {
          continue;
        }
        for (int viaIndex = 0; viaIndex < viaRule.viaCount(); viaIndex++) {
          ViaInfo via = viaRule.getVia(viaIndex);
          if (via.getPadstack().fromLayer() > Math.min(padLayer, targetLayer)
              || via.getPadstack().toLayer() < Math.max(padLayer, targetLayer)) {
            continue;
          }
          // A finite physical sampling radius; the final full path must still fit maxLength.
          for (int radiusStep = 1; radiusStep <= 20; radiusStep++) {
            double radius = radiusStep * .1 * perMm;
            if (radius > maxLength) {
              break;
            }
            for (int direction = 0; direction < DIRECTIONS.length; direction++) {
              if (stop.getAsBoolean()) {
                return false;
              }
              IntPoint centre = shifted(from, direction, radius);
              Via candidate =
                  new Via(
                      via.getPadstack(),
                      centre,
                      new int[] {net},
                      via.getClearanceClassIndex(),
                      0,
                      0,
                      FixedState.USER_FIXED,
                      via.attachSmdAllowed(),
                      board);
              boolean contained = true;
              for (int layer = candidate.firstLayer(); layer <= candidate.lastLayer(); layer++) {
                var shape = candidate.getTileShapeOnLayer(layer);
                if (shape != null && !shape.isContainedIn(board.boundingBox)) {
                  contained = false;
                  break;
                }
              }
              if (!contained
                  || candidate.clearanceViolationCount() != 0
                  || !legalAttachment(board, via, centre, net)) {
                continue;
              }
              List<List<Piece>> starts = new ArrayList<>();
              for (Point[] path : paths(board, from, centre)) {
                if (stop.getAsBoolean()) {
                  return false;
                }
                if (PairJointRouter.length(path) > maxLength) {
                  continue;
                }
                List<Piece> pieces =
                    legalPieces(board, settings, path, padLayer, sourceWidth, clearance, net, stop);
                if (pieces != null) {
                  starts.add(pieces);
                }
              }
              if (starts.isEmpty()) {
                continue;
              }
              for (Point[] path : paths(board, centre, to)) {
                if (stop.getAsBoolean()) {
                  return false;
                }
                List<Piece> ends =
                    legalPieces(
                        board, settings, path, targetLayer, targetWidth, clearance, net, stop);
                if (ends == null) {
                  continue;
                }
                for (List<Piece> start : starts) {
                  List<Piece> pieces = new ArrayList<>(start);
                  pieces.addAll(ends);
                  double length =
                      pieces.stream()
                          .mapToDouble(piece -> PairJointRouter.length(piece.path))
                          .sum();
                  if (length < minLength
                      || length > maxLength
                      || !withinThinLimit(board, settings, pieces, net)) {
                    continue;
                  }
                  if (commit(board, source, target, net, pieces, via, centre)) {
                    return true;
                  }
                }
              }
            }
          }
        }
      }
    }
    return false;
  }

  /** A short terminal leg resolves narrow 45-degree channels that a single bend misses. */
  private static List<Point[]> paths(RoutingBoard board, IntPoint from, IntPoint to) {
    List<Point[]> result = new ArrayList<>();
    Set<String> seen = new HashSet<>();
    double perMm = board.communication.physicalToBoard(1, Unit.MM);
    for (int direction = 0; direction < DIRECTIONS.length; direction++) {
      add(result, seen, PairJointRouter.fanout(from, to, direction));
      Point[] reverse = PairJointRouter.fanout(to, from, direction);
      if (reverse != null) {
        Point[] reversed = new Point[reverse.length];
        for (int i = 0; i < reverse.length; i++) {
          reversed[i] = reverse[reverse.length - 1 - i];
        }
        add(result, seen, reversed);
      }
      for (double tailMm :
          new double[] {.005, .01, .015, .02, .025, .05, .1, .2, .3, .4, .5, .6, .8}) {
        for (int terminal = 0; terminal < DIRECTIONS.length; terminal++) {
          IntPoint before = shifted(to, terminal, tailMm * perMm);
          Point[] prefix = PairJointRouter.fanout(from, before, direction);
          if (prefix != null && !before.equals(to)) {
            Point[] path = java.util.Arrays.copyOf(prefix, prefix.length + 1);
            path[path.length - 1] = to;
            add(result, seen, path);
          }
          IntPoint after = shifted(from, terminal, tailMm * perMm);
          Point[] suffix = PairJointRouter.fanout(after, to, direction);
          if (suffix != null) {
            Point[] led = new Point[suffix.length + 1];
            led[0] = from;
            System.arraycopy(suffix, 0, led, 1, suffix.length);
            add(result, seen, led);
          }
        }
      }
    }
    result.sort(Comparator.comparingDouble(PairJointRouter::length));
    return result;
  }

  private static void add(List<Point[]> paths, Set<String> seen, Point[] path) {
    if (path != null && seen.add(java.util.Arrays.toString(path))) {
      paths.add(path);
    }
  }

  private static IntPoint shifted(IntPoint point, int direction, double distance) {
    double unit = direction % 2 == 0 ? 1 : Math.sqrt(2);
    return new IntPoint(
        point.x + (int) Math.round(DIRECTIONS[direction][0] * distance / unit),
        point.y + (int) Math.round(DIRECTIONS[direction][1] * distance / unit));
  }

  /** Reject forbidden same-net pad attachments once per hole, before enumerating trace paths. */
  static boolean legalAttachment(RoutingBoard board, ViaInfo via, IntPoint centre, int net) {
    if (via.attachSmdAllowed()) {
      return true;
    }
    board.generateSnapshot();
    try {
      Via inserted =
          board.insertVia(
              via.getPadstack(),
              centre,
              new int[] {net},
              via.getClearanceClassIndex(),
              FixedState.USER_FIXED,
              false);
      if (inserted == null) {
        return false;
      }
      for (Pin pin : board.getPins()) {
        if (!pin.containsNet(net)) {
          continue;
        }
        for (var violation : pin.clearanceViolations()) {
          if (violation.secondItem.getId() == inserted.getId()) {
            return false;
          }
        }
      }
      return true;
    } finally {
      board.undo(null);
    }
  }

  /** A single bounded narrow interval may cross a local connector channel; both tails recover. */
  private static List<Piece> legalPieces(
      RoutingBoard board,
      RouterSettings settings,
      Point[] path,
      int layer,
      int width,
      int clearance,
      int net,
      BooleanSupplier stop) {
    if (!MeanderGeometry.copperSeparated(path, 2 * width)) {
      return null;
    }
    Piece full = new Piece(path, layer, width, clearance);
    if (clear(board, full, net)) {
      return List.of(full);
    }
    int thin = PairJointRouter.breakoutHalfWidth(board, settings, width, width);
    if (thin == 0 || !clear(board, new Piece(path, layer, thin, clearance), net)) {
      return null;
    }
    double limit =
        board.communication.physicalToBoard(settings.autorouter.pairJointBreakoutMaxMm, Unit.MM)
            - 2;
    double step =
        Math.max(1, Math.min(limit / 8, board.communication.physicalToBoard(.05, Unit.MM)));
    double length = PairJointRouter.length(path);
    for (double start = 0; start < length; start += step) {
      if (stop.getAsBoolean()) {
        return null;
      }
      Point[][] first = PairJointRouter.splitAtLength(path, start);
      Point[][] second = PairJointRouter.splitAtLength(first[1], limit);
      List<Piece> pieces = new ArrayList<>();
      if (PairJointRouter.length(first[0]) > 0) {
        pieces.add(new Piece(first[0], layer, width, clearance));
      }
      if (PairJointRouter.length(second[0]) > limit + 1) {
        continue;
      }
      pieces.add(new Piece(second[0], layer, thin, clearance));
      if (PairJointRouter.length(second[1]) > 0) {
        pieces.add(new Piece(second[1], layer, width, clearance));
      }
      if (pieces.stream().allMatch(piece -> clear(board, piece, net))) {
        return pieces;
      }
    }
    return null;
  }

  private static boolean withinThinLimit(
      RoutingBoard board, RouterSettings settings, List<Piece> pieces, int net) {
    var netClass = board.rules.nets.get(net).getNetClass();
    double narrow =
        pieces.stream()
            .filter(piece -> piece.halfWidth < netClass.getTraceHalfWidth(piece.layer))
            .mapToDouble(piece -> PairJointRouter.length(piece.path))
            .sum();
    return narrow == 0
        || narrow
            <= board.communication.physicalToBoard(
                settings.autorouter.pairJointBreakoutMaxMm, Unit.MM);
  }

  private static boolean clear(RoutingBoard board, Piece piece, int net) {
    Polyline polyline = new Polyline(piece.path);
    if (board.checkPolylineTrace(
        polyline, piece.layer, piece.halfWidth, new int[] {net}, piece.clearance)) {
      return true;
    }
    // The compensated maze envelope can reject a legal narrow 45-degree channel. Validate
    // actual copper here; the transaction also checks reverse and same-net pad/via violations.
    for (var shape : polyline.offsetShapes(piece.halfWidth)) {
      if (!shape.isContainedIn(board.boundingBox)) {
        return false;
      }
    }
    PolylineTrace candidate =
        new PolylineTrace(
            polyline,
            piece.layer,
            piece.halfWidth,
            new int[] {net},
            piece.clearance,
            0,
            0,
            FixedState.USER_FIXED,
            board);
    return candidate.clearanceViolationCount() == 0;
  }

  private static boolean connectedWithout(Pin source, Pin target, int net, Item excluded) {
    ArrayDeque<Item> queue = new ArrayDeque<>();
    Set<Integer> seen = new HashSet<>();
    queue.add(source);
    seen.add(source.getId());
    while (!queue.isEmpty()) {
      Item current = queue.removeFirst();
      if (current.getId() == target.getId()) {
        return true;
      }
      for (Item contact : current.getAllContacts()) {
        if (contact.getId() != excluded.getId()
            && contact.containsNet(net)
            && seen.add(contact.getId())) {
          queue.addLast(contact);
        }
      }
    }
    return false;
  }

  private static boolean commit(
      RoutingBoard board,
      Pin source,
      Pin target,
      int net,
      List<Piece> pieces,
      ViaInfo via,
      IntPoint centre) {
    boolean accepted = false;
    Set<String> beforePhysical = PairJointRouter.physicalClearanceKeys(board);
    List<Item> generated = new ArrayList<>();
    board.generateSnapshot();
    try {
      if (via != null) {
        Via inserted =
            board.insertVia(
                via.getPadstack(),
                centre,
                new int[] {net},
                via.getClearanceClassIndex(),
                FixedState.USER_FIXED,
                via.attachSmdAllowed());
        if (inserted == null) {
          return false;
        }
        generated.add(inserted);
      }
      for (Piece piece : pieces) {
        var trace =
            board.insertTraceWithoutCleaning(
                new Polyline(piece.path),
                piece.layer,
                piece.halfWidth,
                new int[] {net},
                piece.clearance,
                FixedState.USER_FIXED);
        if (trace == null) {
          return false;
        }
        generated.add(trace);
      }
      for (Item item : generated) {
        if (item.clearanceViolationCount() != 0) {
          return false;
        }
      }
      if (via != null && connectedWithout(source, target, net, generated.getFirst())) {
        return false; // A redundant via cannot masquerade as a matched layer transition.
      }
      accepted =
          source.getConnectedSet(net).contains(target)
              && PairJointRouter.noNewPhysicalClearance(board, beforePhysical);
      return accepted;
    } finally {
      if (accepted) {
        board.popSnapshot();
      } else {
        board.undo(null);
      }
    }
  }
}
