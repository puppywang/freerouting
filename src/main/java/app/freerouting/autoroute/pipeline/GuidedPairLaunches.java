package app.freerouting.autoroute.pipeline;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.rules.ViaInfo;
import app.freerouting.settings.PairJointEndpointGuide;
import app.freerouting.settings.RouterSettings;
import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonParseException;
import com.google.gson.Strictness;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Validated full-width endpoint geometry; every remote connection still uses one ribbon search. */
final class GuidedPairLaunches {
  private static final Gson GUIDE_JSON =
      new GsonBuilder().setStrictness(Strictness.STRICT).create();

  private GuidedPairLaunches() {}

  private record Leg(
      Pin pin,
      List<PairJointRouter.Piece> pieces,
      PairJointRouter.Hole hole,
      IntPoint terminal,
      int layer,
      double length) {}

  private record Guide(
      Leg a, Leg b, int direction, double maxLength, List<PairJointRouter.Hole> referenceHoles) {}

  static IntPoint anchor(
      RoutingBoard board,
      RouterSettings settings,
      PairJointRouter.End end,
      PairRules.PairRule rule) {
    Guide guide = resolve(board, settings, end, rule);
    return guide == null
        ? null
        : guide.a.terminal.toFloat().middlePoint(guide.b.terminal.toFloat()).round();
  }

  /** Null means no guide applies; an empty list means an explicit guide is physically blocked. */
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
    Guide guide = resolve(board, settings, end, rule);
    if (guide == null) {
      return null;
    }
    if (guide.a.layer != layer || guide.b.layer != layer) {
      return List.of();
    }
    int direction = guide.direction;
    int ux = PairJointRouter.DIR[direction][0];
    int uy = PairJointRouter.DIR[direction][1];
    IntPoint pa = guide.a.terminal;
    IntPoint pb = guide.b.terminal;
    double vx = pa.x - (double) pb.x;
    double vy = pa.y - (double) pb.y;
    double longitudinal = Math.abs(vx * ux + vy * uy) / (direction % 2 == 0 ? 1 : Math.sqrt(2));
    if (longitudinal > board.communication.physicalToBoard(.002, Unit.MM)) {
      throw invalid("the two coupled terminals are not perpendicular to their common heading");
    }
    int side = vx * -uy + vy * ux > 0 ? 1 : -1;
    List<PairJointRouter.Piece> escapes = new ArrayList<>(guide.a.pieces);
    escapes.addAll(guide.b.pieces);
    List<PairJointRouter.Hole> holes = new ArrayList<>(guide.referenceHoles);
    if (guide.a.hole != null) {
      holes.add(guide.a.hole);
      holes.add(guide.b.hole);
    }
    List<PairJointRouter.Launch> result = new ArrayList<>();
    for (int reach : new int[] {1, 2, 3, 4}) {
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
          || guide.a.length + PairJointRouter.length(a) > guide.maxLength
          || guide.b.length + PairJointRouter.length(b) > guide.maxLength
          || !PairJointRouter.separated(a, b, wa + wb + Math.max(0, rule.gap()) - 1)) {
        continue;
      }
      result.add(
          new PairJointRouter.Launch(
              centre,
              direction,
              side,
              a,
              b,
              (guide.a.length
                      + guide.b.length
                      + PairJointRouter.length(a)
                      + PairJointRouter.length(b))
                  / 2,
              List.copyOf(escapes),
              List.copyOf(holes)));
    }
    PairJointRouter.removeInvalidLaunches(result, board, rule, layer, wa, wb);
    result.sort(Comparator.comparingDouble(PairJointRouter.Launch::cost));
    return result;
  }

  private static Guide resolve(
      RoutingBoard board,
      RouterSettings settings,
      PairJointRouter.End end,
      PairRules.PairRule rule) {
    var guides = configuredGuides(settings);
    if (guides == null || guides.length == 0) {
      return null;
    }
    String netA = board.rules.nets.get(rule.a()).name;
    String netB = board.rules.nets.get(rule.b()).name;
    Guide found = null;
    for (PairJointEndpointGuide guide : guides) {
      if (guide == null
          || guide.legs == null
          || guide.legs.length != 2
          || guide.legs[0] == null
          || guide.legs[1] == null) {
        throw invalid("exactly two legs are required");
      }
      var first = guide.legs[0];
      var second = guide.legs[1];
      if (netB.equals(first.net) && netA.equals(second.net)) {
        first = guide.legs[1];
        second = guide.legs[0];
      }
      if (!netA.equals(first.net) || !netB.equals(second.net)) {
        continue;
      }
      Pin pinA = pin(board, first, rule.a());
      Pin pinB = pin(board, second, rule.b());
      if (pinA.getId() != end.a().getId() || pinB.getId() != end.b().getId()) {
        continue;
      }
      if (found != null) {
        throw invalid("multiple guides select the same endpoint");
      }
      if (guide.direction == null
          || guide.direction < 0
          || guide.direction >= 8
          || guide.maxLengthMm == null
          || !Double.isFinite(guide.maxLengthMm)
          || guide.maxLengthMm <= 0) {
        throw invalid("finite positive length and a 45-degree heading are required");
      }
      Leg a = leg(board, settings, first, pinA, rule.a(), guide.direction);
      Leg b = leg(board, settings, second, pinB, rule.b(), guide.direction);
      if (a.layer != b.layer
          || (a.hole == null) != (b.hole == null)
          || (a.hole != null && a.hole.via().getPadstack() != b.hole.via().getPadstack())) {
        throw invalid(
            "both legs must have the same terminal layer and the same via geometry/count");
      }
      double limit = board.communication.physicalToBoard(guide.maxLengthMm, Unit.MM);
      if (a.length > limit || b.length > limit) {
        throw invalid("explicit escape exceeds its length bound");
      }
      found = new Guide(a, b, guide.direction, limit, referenceHoles(board, guide));
    }
    return found;
  }

  private static List<PairJointRouter.Hole> referenceHoles(
      RoutingBoard board, PairJointEndpointGuide guide) {
    if (guide.referenceVias == null) {
      return List.of();
    }
    List<PairJointRouter.Hole> holes = new ArrayList<>();
    for (var reference : guide.referenceVias) {
      if (reference == null || reference.net == null) {
        throw invalid("reference via needs its actual net");
      }
      var net = board.rules.nets.get(reference.net, 1);
      if (net == null) {
        throw invalid("unknown reference-via net " + reference.net);
      }
      if (reference.net.equals(guide.legs[0].net) || reference.net.equals(guide.legs[1].net)) {
        throw invalid("a reference via cannot add an unpaired signal transition");
      }
      IntPoint centre = point(board, reference.pointMm);
      ViaInfo chosen = null;
      var rule = net.getNetClass().getViaRule();
      if (rule != null) {
        for (int i = 0; i < rule.viaCount(); i++) {
          var candidate = rule.getVia(i);
          if (candidate.getPadstack().name.equals(reference.padstack)) {
            chosen = candidate;
          }
        }
      }
      if (chosen == null) {
        throw invalid("reference-via padstack is not allowed for its net");
      }
      for (var hole : holes) {
        if (hole.centre().equals(centre)) {
          throw invalid("duplicate reference-via position");
        }
      }
      final ViaInfo selected = chosen;
      boolean exists =
          board.getConnectableItems(net.netNumber).stream()
              .anyMatch(
                  item ->
                      item instanceof app.freerouting.board.model.items.Via via
                          && via.getCenter().equals(centre)
                          && via.getPadstack() == selected.getPadstack());
      if (!exists) {
        holes.add(new PairJointRouter.Hole(net.netNumber, chosen, centre));
      }
    }
    return List.copyOf(holes);
  }

  private static Pin pin(RoutingBoard board, PairJointEndpointGuide.Leg leg, int net) {
    List<Pin> matches =
        board.getPins().stream()
            .filter(
                pin ->
                    pin.containsNet(net)
                        && leg.component != null
                        && leg.pin != null
                        && leg.component.equals(board.components.get(pin.getComponentId()).name)
                        && leg.pin.equals(pin.name()))
            .toList();
    if (matches.size() != 1) {
      throw invalid(
          "pin/net identity does not resolve exactly once: "
              + leg.component
              + "/"
              + leg.pin
              + "/"
              + leg.net);
    }
    return matches.getFirst();
  }

  private static Leg leg(
      RoutingBoard board,
      RouterSettings settings,
      PairJointEndpointGuide.Leg leg,
      Pin pin,
      int net,
      int direction) {
    if (leg.segments == null
        || leg.segments.length < 1
        || leg.segments.length > 2
        || (leg.via == null) != (leg.segments.length == 1)) {
      throw invalid("one same-layer segment or two segments joined by one via are required");
    }
    var netClass = board.rules.nets.get(net).getNetClass();
    List<PairJointRouter.Piece> pieces = new ArrayList<>();
    double length = 0;
    IntPoint previous = null;
    int previousLayer = -1;
    IntPoint terminal = null;
    int terminalLayer = -1;
    for (int index = 0; index < leg.segments.length; index++) {
      var segment = leg.segments[index];
      if (segment == null) {
        throw invalid("null segment");
      }
      int layer = -1;
      for (int i = 0; i < board.getLayerCount(); i++) {
        if (board.layerStructure.layers[i].name.equals(segment.layer)) {
          layer = i;
        }
      }
      if (layer < 0
          || !board.layerStructure.layers[layer].isSignal
          || !PairJointRouter.layerAllowed(settings, layer)
          || !netClass.isActiveRoutingLayer(layer)) {
        throw invalid("guide uses an unavailable signal layer: " + segment.layer);
      }
      int width = netClass.getTraceHalfWidth(layer);
      if (width <= 0 || width < board.rules.getMinAllowedTraceHalfWidth()) {
        throw invalid("class width violates the hard floor");
      }
      if (segment.pointsMm == null || segment.pointsMm.length < 2) {
        throw invalid("a segment needs at least two points");
      }
      Point[] path = new Point[segment.pointsMm.length];
      for (int i = 0; i < path.length; i++) {
        path[i] = point(board, segment.pointsMm[i]);
      }
      if (index == 0) {
        if (!pin.isOnLayer(layer)
            || pin.getCenter().toFloat().distance(path[0].toFloat())
                > board.communication.physicalToBoard(.001, Unit.MM)) {
          throw invalid("guide does not start at its actual pin");
        }
        path[0] = pin.getCenter().toFloat().round();
      } else if (previousLayer == layer || !previous.equals(path[0])) {
        throw invalid("the two layers must meet at exactly one via centre");
      }
      for (int i = 1; i < path.length; i++) {
        double dx = Math.abs(path[i].toFloat().x - path[i - 1].toFloat().x);
        double dy = Math.abs(path[i].toFloat().y - path[i - 1].toFloat().y);
        double rounding = Math.max(2, board.communication.physicalToBoard(.001, Unit.MM));
        if ((dx == 0 && dy == 0)
            || (dx > rounding && dy > rounding && Math.abs(dx - dy) > rounding)) {
          throw invalid("only nonzero 45-degree segments are supported");
        }
      }
      if (!MeanderGeometry.copperSeparated(path, 2 * width)) {
        throw invalid("endpoint path shorts across itself");
      }
      pieces.add(
          new PairJointRouter.Piece(
              net, layer, width, netClass.getTraceClearanceClass(), path, false, true));
      length += PairJointRouter.length(path);
      previous = (IntPoint) path[path.length - 1];
      previousLayer = layer;
      terminal = previous;
      terminalLayer = layer;
    }
    PairJointRouter.Hole hole = null;
    if (leg.via != null) {
      IntPoint centre = point(board, leg.via.pointMm);
      if (!centre.equals(pieces.get(0).path()[pieces.get(0).path().length - 1])
          || !centre.equals(pieces.get(1).path()[0])) {
        throw invalid("via does not join both exact segment ends");
      }
      ViaInfo chosen = null;
      var rule = netClass.getViaRule();
      if (rule != null) {
        for (int i = 0; i < rule.viaCount(); i++) {
          var candidate = rule.getVia(i);
          if (candidate.getPadstack().name.equals(leg.via.padstack)
              && candidate.getPadstack().fromLayer()
                  <= Math.min(pieces.get(0).layer(), pieces.get(1).layer())
              && candidate.getPadstack().toLayer()
                  >= Math.max(pieces.get(0).layer(), pieces.get(1).layer())) {
            chosen = candidate;
          }
        }
      }
      if (chosen == null) {
        throw invalid("via padstack is not allowed for this net and layer span");
      }
      hole = new PairJointRouter.Hole(net, chosen, centre);
    }
    Point[] tail = pieces.getLast().path();
    double dx = tail[tail.length - 1].toFloat().x - tail[tail.length - 2].toFloat().x;
    double dy = tail[tail.length - 1].toFloat().y - tail[tail.length - 2].toFloat().y;
    int ux = PairJointRouter.DIR[direction][0];
    int uy = PairJointRouter.DIR[direction][1];
    if (dx * ux + dy * uy <= 0 || Math.abs(dx * uy - dy * ux) > 2) {
      throw invalid("terminal heading differs from the guide heading");
    }
    return new Leg(pin, List.copyOf(pieces), hole, terminal, terminalLayer, length);
  }

  private static IntPoint point(RoutingBoard board, double[] xy) {
    if (xy == null || xy.length != 2 || !Double.isFinite(xy[0]) || !Double.isFinite(xy[1])) {
      throw invalid("coordinates must be finite millimetres");
    }
    double x = board.communication.physicalToBoard(xy[0], Unit.MM);
    double y = board.communication.physicalToBoard(xy[1], Unit.MM);
    if (x < Integer.MIN_VALUE
        || x > Integer.MAX_VALUE
        || y < Integer.MIN_VALUE
        || y > Integer.MAX_VALUE) {
      throw invalid("coordinate overflow");
    }
    return new IntPoint((int) Math.round(x), (int) Math.round(y));
  }

  private static PairJointEndpointGuide[] configuredGuides(RouterSettings settings) {
    var guides = settings.autorouter.pairJointEndpointGuides;
    String json = settings.autorouter.pairJointEndpointGuidesJson;
    if (json == null || json.isBlank()) {
      return guides;
    }
    if (guides != null && guides.length > 0) {
      throw invalid("use either the typed array or pair_joint_endpoint_guides_json, not both");
    }
    try {
      var parsed = GUIDE_JSON.fromJson(json, PairJointEndpointGuide[].class);
      if (parsed == null) {
        throw invalid("pair_joint_endpoint_guides_json must be a JSON array");
      }
      return parsed;
    } catch (JsonParseException ex) {
      throw invalid(
          "pair_joint_endpoint_guides_json is not a valid JSON array: " + ex.getMessage());
    }
  }

  private static IllegalArgumentException invalid(String message) {
    return new IllegalArgumentException("invalid joint endpoint guide: " + message);
  }
}
