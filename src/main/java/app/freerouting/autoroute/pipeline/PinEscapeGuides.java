package app.freerouting.autoroute.pipeline;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.items.Via;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.geometry.planar.Circle;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import app.freerouting.rules.ViaInfo;
import app.freerouting.settings.RouterSettings;
import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonParseException;
import com.google.gson.Strictness;
import com.google.gson.annotations.SerializedName;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;

/**
 * Explicit, bounded single-pin fanouts; no global neck width or differential routing is implied.
 */
final class PinEscapeGuides {
  private static final Gson JSON = new GsonBuilder().setStrictness(Strictness.STRICT).create();

  private PinEscapeGuides() {}

  private record Source(String component, String pin, String net) {}

  private record Segment(
      String layer,
      @SerializedName("width_mm") Double widthMm,
      @SerializedName("points_mm") double[][] pointsMm) {}

  private record Hole(String padstack, @SerializedName("point_mm") double[] pointMm) {}

  private record Launch(
      String layer,
      @SerializedName("point_mm") double[] pointMm,
      @SerializedName("width_mm") Double widthMm) {}

  private record Input(
      Source source,
      Segment[] segments,
      Hole via,
      Launch launch,
      @SerializedName("max_total_length_mm") Double maxTotalLengthMm,
      @SerializedName("max_narrow_length_mm") Double maxNarrowLengthMm) {}

  private record Plan(
      Pin source,
      int net,
      List<PairJointRouter.Piece> pieces,
      PairJointRouter.Hole hole,
      int launchLayer,
      IntPoint launchPoint,
      int launchHalfWidth) {}

  private record Added(Plan plan, Via via, List<PolylineTrace> traces) {}

  /**
   * Null/empty is a legacy no-op even when joint routing is disabled. The entire batch is atomic.
   */
  static String apply(
      RoutingBoard board, RouterSettings settings, List<Integer> fixedIds, BooleanSupplier stop) {
    if (settings == null
        || settings.autorouter == null
        || settings.autorouter.pinEscapeGuidesJson == null
        || settings.autorouter.pinEscapeGuidesJson.isBlank()) {
      return null;
    }
    Input[] inputs;
    try {
      inputs = JSON.fromJson(settings.autorouter.pinEscapeGuidesJson, Input[].class);
    } catch (JsonParseException ex) {
      throw invalid("pin_escape_guides_json must be a strict JSON array: " + ex.getMessage());
    }
    if (inputs == null) {
      throw invalid("pin_escape_guides_json must be a JSON array");
    }
    if (inputs.length == 0) {
      return null;
    }
    Set<Integer> differentialNets = new HashSet<>();
    for (var pair : PairRules.resolve(board, settings)) {
      differentialNets.add(pair.a());
      differentialNets.add(pair.b());
    }
    List<Plan> plans = new ArrayList<>();
    Set<Integer> sources = new HashSet<>();
    for (Input input : inputs) {
      Plan plan = resolve(board, settings, input, differentialNets);
      if (!sources.add(plan.source.getId())) {
        throw invalid("a source pin is declared more than once");
      }
      plans.add(plan);
    }
    Set<String> beforePhysical = PairJointRouter.physicalClearanceKeys(board);
    List<Added> added = new ArrayList<>();
    boolean accepted = false;
    board.generateSnapshot();
    try {
      for (Plan plan : plans) {
        if (stop.getAsBoolean()) {
          throw invalid("stopped before the complete batch was committed");
        }
        if (!PairJointRouter.viaClear(board, plan.hole)) {
          throw invalid("blocked via at " + plan.hole.centre());
        }
        Via via =
            board.insertVia(
                plan.hole.via().getPadstack(),
                plan.hole.centre(),
                new int[] {plan.net},
                plan.hole.via().getClearanceClassIndex(),
                FixedState.USER_FIXED,
                plan.hole.via().attachSmdAllowed());
        if (via == null) {
          throw invalid("via insertion failed");
        }
        List<PolylineTrace> traces = new ArrayList<>();
        for (var piece : plan.pieces) {
          if (!PairJointRouter.check(
              board, piece.path(), piece.layer(), piece.halfWidth(), plan.net, piece.clearance())) {
            throw invalid(
                "blocked escape from " + plan.source.name() + " on layer " + piece.layer());
          }
          PolylineTrace trace =
              board.insertTraceWithoutCleaning(
                  new Polyline(piece.path()),
                  piece.layer(),
                  piece.halfWidth(),
                  new int[] {plan.net},
                  piece.clearance(),
                  FixedState.USER_FIXED);
          if (trace == null) {
            throw invalid("trace insertion failed");
          }
          traces.add(trace);
        }
        added.add(new Added(plan, via, traces));
      }
      // Validate after all escapes have been inserted: one wide launch must also avoid the
      // other guides' vias. The final narrow trace is a genuine maze connection item, whose
      // centreline target is clipped by the ordinary class-width safe-room test.
      for (Added item : added) {
        Plan plan = item.plan;
        int clearance = board.rules.nets.get(plan.net).getNetClass().getTraceClearanceClass();
        if (!board.checkShape(
            new Circle(plan.launchPoint, plan.launchHalfWidth),
            plan.launchLayer,
            new int[] {plan.net},
            clearance)) {
          throw invalid("ordinary-width launch is blocked for " + plan.source.name());
        }
        Set<Item> connected = plan.source.getConnectedSet(plan.net);
        if (!connected.contains(item.via) || !connected.containsAll(item.traces)) {
          throw invalid("source/via/launch is not physically connected");
        }
      }
      if (!PairJointRouter.noNewPhysicalClearance(board, beforePhysical)) {
        throw invalid("batch adds a physical clearance or via-to-pad violation");
      }
      Map<Integer, RoutingBoard.ConnectionAnchor> anchors =
          new HashMap<>(board.getConnectionAnchors());
      Set<Integer> suppressed = new HashSet<>(board.getSuppressedConnectionItems());
      for (Added item : added) {
        final int terminal =
            item.traces.size() == 1 ? item.via.getId() : item.traces.getLast().getId();
        suppressed.add(item.plan.source.getId());
        suppressed.add(item.via.getId());
        for (PolylineTrace trace : item.traces) {
          suppressed.add(trace.getId());
        }
        suppressed.remove(terminal);
        anchors.put(
            terminal,
            new RoutingBoard.ConnectionAnchor(
                item.plan.launchLayer, item.plan.launchPoint, item.plan.launchHalfWidth));
        fixedIds.add(item.via.getId());
        for (PolylineTrace trace : item.traces) {
          fixedIds.add(trace.getId());
        }
      }
      board.setConnectionHints(anchors, suppressed);
      accepted = true;
      return "Pin escape guides: "
          + plans.size()
          + " committed atomically; bounded local widths and ordinary-width launches verified.";
    } finally {
      if (accepted) {
        board.popSnapshot();
      } else {
        board.undo(null);
      }
    }
  }

  private static Plan resolve(
      RoutingBoard board, RouterSettings settings, Input input, Set<Integer> differentialNets) {
    if (input == null
        || input.source == null
        || input.source.net == null
        || input.source.component == null
        || input.source.pin == null) {
      throw invalid("source component/pin/net identity is required");
    }
    var net = board.rules.nets.get(input.source.net, 1);
    if (net == null || differentialNets.contains(net.netNumber)) {
      throw invalid("unknown net or a differential leg was selected");
    }
    List<Pin> matches =
        board.getPins().stream()
            .filter(
                pin ->
                    pin.containsNet(net.netNumber)
                        && input.source.pin.equals(pin.name())
                        && input.source.component.equals(
                            board.components.get(pin.getComponentId()).name))
            .toList();
    if (matches.size() != 1 || matches.getFirst().netCount() != 1) {
      throw invalid("source identity does not resolve to one unambiguous pin");
    }
    Pin source = matches.getFirst();
    if (source.firstLayer() != source.lastLayer()) {
      throw invalid("source must be a single-layer SMD pin");
    }
    if (source.getConnectedSet(net.netNumber).stream()
        .anyMatch(item -> item instanceof Via || item instanceof PolylineTrace)) {
      throw invalid("source already has routed copper");
    }
    if (input.segments == null
        || input.segments.length < 1
        || input.segments.length > 2
        || input.via == null) {
      throw invalid("one or two layer segments joined by one via are required");
    }
    double maxTotal = positive(input.maxTotalLengthMm, "max_total_length_mm");
    double maxNarrow = positive(input.maxNarrowLengthMm, "max_narrow_length_mm");
    double perMm = board.communication.physicalToBoard(1, Unit.MM);
    var netClass = net.getNetClass();
    List<PairJointRouter.Piece> pieces = new ArrayList<>();
    Point previous = null;
    int previousLayer = -1;
    double total = 0;
    double narrow = 0;
    for (int index = 0; index < input.segments.length; index++) {
      Segment segment = input.segments[index];
      if (segment == null || segment.pointsMm == null || segment.pointsMm.length < 2) {
        throw invalid("each segment needs an explicit path");
      }
      int layer = layer(board, settings, segment.layer, net.netNumber);
      int width = (int) Math.round(positive(segment.widthMm, "width_mm") * perMm / 2);
      if (width <= 0 || width < board.rules.getMinAllowedTraceHalfWidth()) {
        throw invalid("a segment violates the hard minimum trace width");
      }
      Point[] path = new Point[segment.pointsMm.length];
      for (int i = 0; i < path.length; i++) {
        path[i] = point(board, segment.pointsMm[i]);
      }
      if (index == 0) {
        if (!source.isOnLayer(layer)
            || source.getCenter().toFloat().distance(path[0].toFloat()) > .001 * perMm) {
          throw invalid("path does not start at the actual source pin");
        }
        path[0] = source.getCenter().toFloat().round();
      } else if (layer == previousLayer || !path[0].equals(previous)) {
        throw invalid("layer segments must meet at their exact common via");
      }
      for (int i = 1; i < path.length; i++) {
        double dx = Math.abs(path[i].toFloat().x - path[i - 1].toFloat().x);
        double dy = Math.abs(path[i].toFloat().y - path[i - 1].toFloat().y);
        double rounding = Math.max(2, .001 * perMm);
        if ((dx == 0 && dy == 0)
            || (dx > rounding && dy > rounding && Math.abs(dx - dy) > rounding)) {
          throw invalid("only nonzero 45-degree path segments are supported");
        }
      }
      if (!MeanderGeometry.copperSeparated(path, 2 * width)) {
        throw invalid("escape has a same-net copper shortcut");
      }
      double length = PairJointRouter.length(path);
      total += length;
      if (width < netClass.getTraceHalfWidth(layer)) {
        narrow += length;
      }
      pieces.add(
          new PairJointRouter.Piece(
              net.netNumber, layer, width, netClass.getTraceClearanceClass(), path, false, true));
      previous = path[path.length - 1];
      previousLayer = layer;
    }
    if (total > maxTotal * perMm || narrow > maxNarrow * perMm) {
      throw invalid("escape exceeds its declared total/narrow length bound");
    }
    IntPoint centre = point(board, input.via.pointMm);
    var first = pieces.getFirst();
    if (!centre.equals(first.path()[first.path().length - 1])
        || (pieces.size() == 2 && !centre.equals(pieces.getLast().path()[0]))) {
      throw invalid("via does not join the declared exact segment ends");
    }
    ViaInfo chosen = null;
    var viaRule = netClass.getViaRule();
    if (viaRule != null) {
      for (int i = 0; i < viaRule.viaCount(); i++) {
        var candidate = viaRule.getVia(i);
        if (candidate.getPadstack().name.equals(input.via.padstack)
            && candidate.getPadstack().fromLayer() <= Math.min(first.layer(), previousLayer)
            && candidate.getPadstack().toLayer() >= Math.max(first.layer(), previousLayer)) {
          chosen = candidate;
        }
      }
    }
    if (chosen == null) {
      throw invalid("via padstack is not allowed by the net and layer span");
    }
    int launchLayer = previousLayer;
    IntPoint launchPoint = (IntPoint) previous;
    if (pieces.size() == 1) {
      launchLayer = -1;
      for (int i = chosen.getPadstack().fromLayer(); i <= chosen.getPadstack().toLayer(); i++) {
        if (i != first.layer()
            && board.layerStructure.layers[i].isSignal
            && PairJointRouter.layerAllowed(settings, i)
            && netClass.isActiveRoutingLayer(i)) {
          if (launchLayer != -1) {
            throw invalid("via has ambiguous signal launch layers; provide a two-layer escape");
          }
          launchLayer = i;
        }
      }
      if (launchLayer < 0) {
        throw invalid("via has no available signal launch layer");
      }
    } else if (input.launch == null) {
      throw invalid("a two-layer escape requires its ordinary-width launch");
    }
    int launchWidth = netClass.getTraceHalfWidth(launchLayer);
    if (input.launch != null) {
      int declaredLayer = layer(board, settings, input.launch.layer, net.netNumber);
      int declaredWidth =
          (int) Math.round(positive(input.launch.widthMm, "launch.width_mm") * perMm / 2);
      if (declaredLayer != launchLayer
          || !point(board, input.launch.pointMm).equals(launchPoint)
          || declaredWidth != launchWidth) {
        throw invalid("launch must equal the final endpoint and the unchanged net-class width");
      }
    }
    if (launchWidth <= 0 || launchWidth < board.rules.getMinAllowedTraceHalfWidth()) {
      throw invalid("ordinary launch width violates the hard floor");
    }
    return new Plan(
        source,
        net.netNumber,
        List.copyOf(pieces),
        new PairJointRouter.Hole(net.netNumber, chosen, centre),
        launchLayer,
        launchPoint,
        launchWidth);
  }

  private static int layer(RoutingBoard board, RouterSettings settings, String name, int net) {
    for (int layer = 0; layer < board.getLayerCount(); layer++) {
      if (board.layerStructure.layers[layer].name.equals(name)
          && board.layerStructure.layers[layer].isSignal
          && PairJointRouter.layerAllowed(settings, layer)
          && board.rules.nets.get(net).getNetClass().isActiveRoutingLayer(layer)) {
        return layer;
      }
    }
    throw invalid("unavailable signal layer " + name);
  }

  private static IntPoint point(RoutingBoard board, double[] xy) {
    if (xy == null || xy.length != 2 || !Double.isFinite(xy[0]) || !Double.isFinite(xy[1])) {
      throw invalid("coordinates must be finite DSN millimetres");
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

  private static double positive(Double value, String name) {
    if (value == null || !Double.isFinite(value) || value <= 0) {
      throw invalid(name + " must be finite and positive");
    }
    return value;
  }

  private static IllegalArgumentException invalid(String message) {
    return new IllegalArgumentException("invalid pin escape guide: " + message);
  }
}
