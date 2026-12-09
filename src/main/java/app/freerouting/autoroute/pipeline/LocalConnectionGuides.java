package app.freerouting.autoroute.pipeline;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import app.freerouting.settings.RouterSettings;
import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonParseException;
import com.google.gson.Strictness;
import com.google.gson.annotations.SerializedName;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.stream.Collectors;

/** Explicit same-net pin-to-pin copper, inserted without routing or changing existing items. */
final class LocalConnectionGuides {
  private static final Gson JSON = new GsonBuilder().setStrictness(Strictness.STRICT).create();

  private LocalConnectionGuides() {}

  private record Endpoint(String component, String pin, String net) {}

  private record Segment(
      String layer,
      @SerializedName("width_mm") Double widthMm,
      @SerializedName("points_mm") double[][] pointsMm) {}

  private record Input(
      String id,
      Endpoint source,
      Endpoint target,
      Segment[] segments,
      @SerializedName("max_length_mm") Double maxLengthMm) {}

  private record Plan(
      String label,
      Pin source,
      Pin target,
      int net,
      int layer,
      int halfWidth,
      int clearance,
      Point[] path) {}

  private record Connection(int net, int firstPin, int secondPin) {}

  private record Added(Plan plan, PolylineTrace trace) {}

  /**
   * Absent settings and an empty array are exact no-ops. A nonempty batch either commits all its
   * traces or restores its snapshot; existing source connections and shared-source branches are
   * allowed.
   */
  static String apply(
      RoutingBoard board, RouterSettings settings, List<Integer> fixedIds, BooleanSupplier stop) {
    if (settings == null
        || settings.autorouter == null
        || settings.autorouter.localConnectionGuidesJson == null
        || settings.autorouter.localConnectionGuidesJson.isBlank()) {
      return null;
    }
    Input[] inputs;
    try {
      inputs = JSON.fromJson(settings.autorouter.localConnectionGuidesJson, Input[].class);
    } catch (JsonParseException ex) {
      throw invalid("local_connection_guides_json must be a strict JSON array: " + ex.getMessage());
    }
    if (inputs == null) {
      throw invalid("local_connection_guides_json must be a JSON array");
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
    Set<Connection> connections = new HashSet<>();
    Set<String> labels = new HashSet<>();
    for (Input input : inputs) {
      checkStopped(stop);
      Plan plan = resolve(board, settings, input, differentialNets);
      Connection key =
          new Connection(
              plan.net,
              Math.min(plan.source.getId(), plan.target.getId()),
              Math.max(plan.source.getId(), plan.target.getId()));
      if (!connections.add(key)) {
        throw invalid("the same source/target connection is declared more than once");
      }
      if (input.id != null && (input.id.isBlank() || !labels.add(input.id))) {
        throw invalid("an optional connection id must be nonblank and unique");
      }
      plans.add(plan);
    }
    Set<Integer> originalIds = itemIds(board);
    Set<String> beforePhysical = PairJointRouter.physicalClearanceKeys(board);
    List<Added> added = new ArrayList<>();
    boolean accepted = false;
    board.generateSnapshot();
    try {
      for (Plan plan : plans) {
        checkStopped(stop);
        if (!PairJointRouter.check(
            board, plan.path, plan.layer, plan.halfWidth, plan.net, plan.clearance)) {
          throw invalid("blocked local connection " + plan.label);
        }
        PolylineTrace trace =
            board.insertTraceWithoutCleaning(
                new Polyline(plan.path),
                plan.layer,
                plan.halfWidth,
                new int[] {plan.net},
                plan.clearance,
                FixedState.USER_FIXED);
        if (trace == null) {
          throw invalid("trace insertion failed for " + plan.label);
        }
        added.add(new Added(plan, trace));
      }
      checkStopped(stop);
      for (Added item : added) {
        Set<Item> connected = item.plan.source.getConnectedSet(item.plan.net);
        if (!connected.contains(item.plan.target) || !connected.contains(item.trace)) {
          throw invalid("actual source/target/trace connectivity failed for " + item.plan.label);
        }
      }
      Set<Integer> currentIds = itemIds(board);
      if (!currentIds.containsAll(originalIds)
          || currentIds.size() != originalIds.size() + added.size()) {
        throw invalid("insertion changed pre-existing board items");
      }
      if (!PairJointRouter.noNewPhysicalClearance(board, beforePhysical)) {
        throw invalid("batch adds a physical clearance or mechanical-hole violation");
      }
      checkStopped(stop);
      // Publish protection IDs only after every member and the complete physical delta passed.
      fixedIds.addAll(added.stream().map(item -> item.trace.getId()).toList());
      accepted = true;
      return "Local connection guides: "
          + plans.size()
          + " committed atomically; endpoint connectivity and physical clearance verified.";
    } finally {
      if (accepted) {
        board.popSnapshot();
      } else {
        board.undo(null);
        if (!itemIds(board).equals(originalIds)) {
          throw new IllegalStateException("local connection guide rollback did not restore items");
        }
      }
    }
  }

  private static Plan resolve(
      RoutingBoard board, RouterSettings settings, Input input, Set<Integer> differentialNets) {
    if (input == null || input.source == null || input.target == null) {
      throw invalid("source and target component/pin/net identities are required");
    }
    validateIdentity(input.source);
    validateIdentity(input.target);
    if (!input.source.net.equals(input.target.net)) {
      throw invalid("source and target must declare the exact same net");
    }
    var net = board.rules.nets.get(input.source.net, 1);
    if (net == null || differentialNets.contains(net.netNumber)) {
      throw invalid("unknown net or a differential leg was selected");
    }
    Pin source = endpoint(board, input.source, net.netNumber);
    Pin target = endpoint(board, input.target, net.netNumber);
    if (source.getId() == target.getId()) {
      throw invalid("source and target must be different physical pins");
    }
    if (input.segments == null || input.segments.length != 1 || input.segments[0] == null) {
      throw invalid("exactly one single-layer segment is required");
    }
    Segment segment = input.segments[0];
    int layer = layer(board, settings, segment.layer, net.netNumber);
    if (!source.isOnLayer(layer) || !target.isOnLayer(layer)) {
      throw invalid("both physical endpoint pins must be present on the selected layer");
    }
    double perMm = board.communication.physicalToBoard(1, Unit.MM);
    double halfWidth = positive(segment.widthMm, "width_mm") * perMm / 2;
    if (!Double.isFinite(halfWidth) || halfWidth > Integer.MAX_VALUE) {
      throw invalid("trace width overflow");
    }
    int width = (int) Math.round(halfWidth);
    if (width <= 0 || width < board.rules.getMinAllowedTraceHalfWidth()) {
      throw invalid("the local trace violates the hard minimum width");
    }
    if (segment.pointsMm == null || segment.pointsMm.length < 2) {
      throw invalid("an explicit path with at least two points is required");
    }
    Point[] path = new Point[segment.pointsMm.length];
    for (int i = 0; i < path.length; i++) {
      path[i] = point(board, segment.pointsMm[i]);
    }
    if (source.getCenter().toFloat().distance(path[0].toFloat()) > .001 * perMm
        || target.getCenter().toFloat().distance(path[path.length - 1].toFloat()) > .001 * perMm) {
      throw invalid("path endpoints do not match the actual source and target pin centres");
    }
    // Only the same unit rounding used for DSN pin positions is permitted.
    path[0] = source.getCenter().toFloat().round();
    path[path.length - 1] = target.getCenter().toFloat().round();
    Set<Point> visited = new HashSet<>();
    for (int i = 0; i < path.length; i++) {
      if (!visited.add(path[i])) {
        throw invalid("a local path repeats a point");
      }
      if (i == 0) {
        continue;
      }
      double dx = Math.abs(path[i].toFloat().x - path[i - 1].toFloat().x);
      double dy = Math.abs(path[i].toFloat().y - path[i - 1].toFloat().y);
      double rounding = Math.max(2, .001 * perMm);
      if (dx > rounding && dy > rounding && Math.abs(dx - dy) > rounding) {
        throw invalid("only orthogonal or 45-degree path segments are supported");
      }
    }
    double maxLength = positive(input.maxLengthMm, "max_length_mm") * perMm;
    if (!Double.isFinite(maxLength) || PairJointRouter.length(path) > maxLength) {
      throw invalid("local connection exceeds its declared length bound");
    }
    String label =
        input.id == null
            ? input.source.component + "." + input.source.pin + " -> " + input.target.pin
            : input.id;
    return new Plan(
        label,
        source,
        target,
        net.netNumber,
        layer,
        width,
        net.getNetClass().getTraceClearanceClass(),
        path);
  }

  private static void validateIdentity(Endpoint endpoint) {
    if (endpoint.component == null
        || endpoint.component.isBlank()
        || endpoint.pin == null
        || endpoint.pin.isBlank()
        || endpoint.net == null
        || endpoint.net.isBlank()) {
      throw invalid("each endpoint needs a nonblank component, pin and net");
    }
  }

  private static Pin endpoint(RoutingBoard board, Endpoint endpoint, int net) {
    List<Pin> matches =
        board.getPins().stream()
            .filter(
                pin ->
                    endpoint.pin.equals(pin.name())
                        && board.components.get(pin.getComponentId()) != null
                        && endpoint.component.equals(
                            board.components.get(pin.getComponentId()).name))
            .toList();
    if (matches.size() != 1
        || matches.getFirst().netCount() != 1
        || !matches.getFirst().containsNet(net)) {
      throw invalid("an endpoint does not resolve to one unambiguous pin on the declared net");
    }
    return matches.getFirst();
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
    if (!Double.isFinite(x)
        || !Double.isFinite(y)
        || x < Integer.MIN_VALUE
        || x > Integer.MAX_VALUE
        || y < Integer.MIN_VALUE
        || y > Integer.MAX_VALUE) {
      throw invalid("coordinate overflow");
    }
    return new IntPoint((int) Math.round(x), (int) Math.round(y));
  }

  private static Set<Integer> itemIds(RoutingBoard board) {
    return board.getItems().stream().map(Item::getId).collect(Collectors.toSet());
  }

  private static void checkStopped(BooleanSupplier stop) {
    if (stop.getAsBoolean()) {
      throw invalid("stopped before the complete batch was committed");
    }
  }

  private static double positive(Double value, String name) {
    if (value == null || !Double.isFinite(value) || value <= 0) {
      throw invalid(name + " must be finite and positive");
    }
    return value;
  }

  private static IllegalArgumentException invalid(String message) {
    return new IllegalArgumentException("invalid local connection guide: " + message);
  }
}
