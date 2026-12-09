package app.freerouting.autoroute.pipeline;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.items.Via;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.rules.ViaInfo;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/**
 * Reuse one connector stitch via as a real joint-trunk endpoint instead of creating a second via.
 */
final class ConnectorTrunkLaunches {
  private ConnectorTrunkLaunches() {}

  static int preferredLayer(RoutingBoard board, PairJointRouter.End end, int a, int b) {
    for (int layer = 0; layer < board.getLayerCount(); layer++) {
      if (board.layerStructure.layers[layer].isSignal
          && (!end.a().isOnLayer(layer) || !end.b().isOnLayer(layer))
          && (!connectedVias(end.a(), a, layer).isEmpty()
              || !connectedVias(end.b(), b, layer).isEmpty())) {
        return layer;
      }
    }
    return -1;
  }

  /** Null means no existing endpoint via is available; otherwise do not invent a duplicate. */
  static List<PairJointRouter.Launch> launches(
      RoutingBoard board,
      RouterSettings settings,
      PairJointRouter.End end,
      int layer,
      PairRules.PairRule rule,
      int wa,
      int wb,
      int offset,
      PairJointRouter.Grid grid) {
    List<Via> a = connectedVias(end.a(), rule.a(), layer);
    List<Via> b = connectedVias(end.b(), rule.b(), layer);
    if (a.isEmpty() && b.isEmpty()) {
      return null;
    }
    if (a.size() > 1 || b.size() > 1) {
      return List.of();
    }
    List<PairJointRouter.Launch> out = new ArrayList<>();
    if (!a.isEmpty() && !b.isEmpty()) {
      if (a.getFirst().getPadstack() == b.getFirst().getPadstack()) {
        add(
            out,
            board,
            settings,
            rule,
            layer,
            wa,
            wb,
            offset,
            grid,
            a.getFirst().getCenter().toFloat().round(),
            b.getFirst().getCenter().toFloat().round(),
            List.of(),
            List.of());
      }
    } else {
      boolean existingA = !a.isEmpty();
      Via existing = existingA ? a.getFirst() : b.getFirst();
      Pin source = existingA ? end.b() : end.a();
      int net = existingA ? rule.b() : rule.a();
      var netClass = board.rules.nets.get(net).getNetClass();
      ViaInfo via = null;
      if (netClass.getViaRule() != null) {
        for (int i = 0; i < netClass.getViaRule().viaCount(); i++) {
          var candidate = netClass.getViaRule().getVia(i);
          if (candidate.getPadstack() == existing.getPadstack()) {
            via = candidate;
          }
        }
      }
      if (via == null) {
        return List.of();
      }
      for (int padLayer = source.firstLayer(); padLayer <= source.lastLayer(); padLayer++) {
        if (padLayer == layer
            || !source.isOnLayer(padLayer)
            || !board.layerStructure.layers[padLayer].isSignal
            || !PairJointRouter.layerAllowed(settings, padLayer)
            || !netClass.isActiveRoutingLayer(padLayer)) {
          continue;
        }
        int width = netClass.getTraceHalfWidth(padLayer);
        int clearance = netClass.getTraceClearanceClass();
        if (width <= 0 || width < board.rules.getMinAllowedTraceHalfWidth()) {
          continue;
        }
        IntPoint from = source.getCenter().toFloat().round();
        double perMm = board.communication.physicalToBoard(1, Unit.MM);
        for (int radiusStep = 1; radiusStep <= 20; radiusStep++) {
          double radius = radiusStep * .1 * perMm;
          for (int d = 0; d < PairJointRouter.DIR.length; d++) {
            double unit = d % 2 == 0 ? 1 : Math.sqrt(2);
            int ux = PairJointRouter.DIR[d][0];
            int uy = PairJointRouter.DIR[d][1];
            // A via needs more lateral room than the trace leaving a fine-pitch connector.
            // Bounded transverse offsets allow an early 45-degree escape before that via.
            for (int transverse : new int[] {0, 1, -1, 2, -2, 4, -4}) {
              double shift = transverse * .05 * perMm;
              IntPoint centre =
                  new IntPoint(
                      from.x + (int) Math.round((ux * radius - uy * shift) / unit),
                      from.y + (int) Math.round((uy * radius + ux * shift) / unit));
              if (from.toFloat().distance(centre.toFloat()) > 2 * perMm) {
                continue;
              }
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
              if (candidate.clearanceViolationCount() != 0
                  || !ConnectorStitchRouter.legalAttachment(board, via, centre, net)) {
                continue;
              }
              List<PairJointRouter.Piece> escape = null;
              for (int heading = 0;
                  heading < PairJointRouter.DIR.length && escape == null;
                  heading++) {
                Point[] path = PairJointRouter.fanout(from, centre, heading);
                if (path == null) {
                  continue;
                }
                var pieces =
                    PairJointRouter.pinEscape(
                        board, settings, path, padLayer, width, net, clearance);
                if (pieces != null) {
                  escape = new ArrayList<>();
                  for (var piece : pieces) {
                    escape.add(
                        new PairJointRouter.Piece(
                            piece.net(),
                            piece.layer(),
                            piece.halfWidth(),
                            piece.clearance(),
                            piece.path(),
                            piece.breakout(),
                            true));
                  }
                }
              }
              if (escape == null) {
                continue;
              }
              IntPoint old = existing.getCenter().toFloat().round();
              add(
                  out,
                  board,
                  settings,
                  rule,
                  layer,
                  wa,
                  wb,
                  offset,
                  grid,
                  existingA ? old : centre,
                  existingA ? centre : old,
                  escape,
                  List.of(new PairJointRouter.Hole(net, via, centre)));
            }
          }
        }
      }
    }
    out.sort(Comparator.comparingDouble(PairJointRouter.Launch::cost));
    int generated = out.size();
    PairJointRouter.removeInvalidLaunches(out, board, rule, layer, wa, wb, 256);
    if (Boolean.TRUE.equals(settings.autorouter.pairJointDiagnostics)) {
      app.freerouting.logger.FRLogger.info(
          "JOINT-REUSED-LAUNCH "
              + board.rules.nets.get(rule.a()).name
              + "/"
              + board.rules.nets.get(rule.b()).name
              + " layer "
              + layer
              + ": "
              + generated
              + " candidates, "
              + out.size()
              + " physically valid retained");
    }
    return out;
  }

  private static List<Via> connectedVias(Pin pin, int net, int layer) {
    if (pin.isOnLayer(layer)) {
      return List.of();
    }
    return pin.getConnectedSet(net).stream()
        .filter(item -> item instanceof Via && item.isOnLayer(layer))
        .map(item -> (Via) item)
        .sorted(Comparator.comparingInt(Via::getId))
        .toList();
  }

  private static void add(
      List<PairJointRouter.Launch> out,
      RoutingBoard board,
      RouterSettings settings,
      PairRules.PairRule rule,
      int layer,
      int wa,
      int wb,
      int offset,
      PairJointRouter.Grid grid,
      IntPoint pa,
      IntPoint pb,
      List<PairJointRouter.Piece> escapes,
      List<PairJointRouter.Hole> holes) {
    double vx = pa.x - (double) pb.x;
    double vy = pa.y - (double) pb.y;
    double distance = Math.hypot(vx, vy);
    for (int direction = 0; direction < PairJointRouter.DIR.length; direction++) {
      int ux = PairJointRouter.DIR[direction][0];
      int uy = PairJointRouter.DIR[direction][1];
      double unit = direction % 2 == 0 ? 1 : Math.sqrt(2);
      if (Math.abs(vx * ux + vy * uy) > .72 * distance * unit) {
        continue;
      }
      int side = vx * -uy + vy * ux > 0 ? 1 : -1;
      for (int reach : new int[] {3, 4, 6, 8, 12}) {
        IntPoint centre =
            grid.snap(
                (pa.x + (double) pb.x) / 2 + ux * reach * grid.step(),
                (pa.y + (double) pb.y) / 2 + uy * reach * grid.step());
        Point[] a =
            PairJointRouter.fanout(
                pa, PairJointRouter.offsetPoint(centre, direction, side * offset), direction);
        Point[] b =
            PairJointRouter.fanout(
                pb, PairJointRouter.offsetPoint(centre, direction, -side * offset), direction);
        if (a == null
            || b == null
            || !PairJointRouter.separated(a, b, wa + wb + Math.max(0, rule.gap()) - 1)
            || !PairJointRouter.check(
                board,
                a,
                layer,
                wa,
                rule.a(),
                board.rules.nets.get(rule.a()).getNetClass().getTraceClearanceClass())
            || !PairJointRouter.check(
                board,
                b,
                layer,
                wb,
                rule.b(),
                board.rules.nets.get(rule.b()).getNetClass().getTraceClearanceClass())) {
          continue;
        }
        double cost = PairJointRouter.length(a) + PairJointRouter.length(b);
        for (var piece : escapes) {
          cost += PairJointRouter.length(piece.path());
        }
        out.add(
            new PairJointRouter.Launch(centre, direction, side, a, b, cost / 2, escapes, holes));
      }
    }
  }
}
