package app.freerouting.autoroute.pipeline;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.DrillItem;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.geometry.planar.Point;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;

/** Exact trace-centre graph for an audited two-branch connector, with distinct copper layers. */
final class PairBranchPaths {
  private PairBranchPaths() {}

  record Model(
      int a,
      int b,
      PairJointRouter.End remote,
      PairJointRouter.End first,
      PairJointRouter.End second) {}

  /** Copper-centre distance and barrel crossings; typed counts do not imply equal EM delay. */
  record Path(
      double planarLength,
      int transitions,
      int viaTransitions,
      int pinTransitions,
      List<Step> steps) {}

  /** A real graph edge in DSN millimetres, with copper layer and drilled-item type retained. */
  record Step(
      int fromLayer, int toLayer, String kind, double[] fromMm, double[] toMm, int itemId) {}

  record Audit(Path firstA, Path firstB, Path secondA, Path secondB) {
    double firstSkew() {
      return firstA.planarLength - firstB.planarLength;
    }

    double secondSkew() {
      return secondA.planarLength - secondB.planarLength;
    }

    double midpointSkew() {
      return (firstSkew() + secondSkew()) / 2;
    }

    double spread() {
      return Math.abs(firstSkew() - secondSkew());
    }

    boolean matchingTransitions() {
      return firstA.transitions == firstB.transitions && secondA.transitions == secondB.transitions;
    }

    double maxSkew() {
      return Math.max(Math.abs(firstSkew()), Math.abs(secondSkew()));
    }
  }

  record PairAudit(Path a, Path b) {
    double skew() {
      return a.planarLength - b.planarLength;
    }

    boolean matchingTransitions() {
      return a.transitions == b.transitions;
    }
  }

  private record Vertex(int layer, Point point) {}

  private record PadContact(DrillItem pin, int layer) {}

  private record Edge(
      Vertex end,
      double length,
      int transitions,
      int pinTransitions,
      int itemId,
      boolean padCopper) {}

  private record State(
      Vertex vertex,
      double length,
      int transitions,
      int pinTransitions,
      long order,
      State previous,
      Edge arrival) {}

  static Audit inspect(RoutingBoard board, Model model) {
    Map<Vertex, List<Edge>> a = graph(board, model.a);
    Map<Vertex, List<Edge>> b = graph(board, model.b);
    return new Audit(
        path(board, a, model.remote.a(), model.first.a()),
        path(board, b, model.remote.b(), model.first.b()),
        path(board, a, model.remote.a(), model.second.a()),
        path(board, b, model.remote.b(), model.second.b()));
  }

  static PairAudit inspectPair(RoutingBoard board, int a, int b) {
    List<Pin> first =
        board.getPins().stream()
            .filter(pin -> pin.containsNet(a))
            .sorted(Comparator.comparingInt(Pin::getId))
            .toList();
    List<Pin> second =
        board.getPins().stream()
            .filter(pin -> pin.containsNet(b))
            .sorted(Comparator.comparingInt(Pin::getId))
            .toList();
    if (first.size() != 2 || second.size() != 2) {
      throw new IllegalStateException("single-path pair needs exactly two pins per leg");
    }
    return new PairAudit(
        path(board, graph(board, a), first.getFirst(), first.getLast()),
        path(board, graph(board, b), second.getFirst(), second.getLast()));
  }

  private static Map<Vertex, List<Edge>> graph(RoutingBoard board, int net) {
    Map<Vertex, List<Edge>> graph = new HashMap<>();
    Set<PadContact> padContacts = new HashSet<>();
    List<Item> items = new ArrayList<>(board.getConnectableItems(net));
    for (Item item : items) {
      if (item instanceof DrillItem drill) {
        Vertex previous = null;
        for (int layer = drill.firstLayer(); layer <= drill.lastLayer(); layer++) {
          if (!board.layerStructure.layers[layer].isSignal || !drill.isOnLayer(layer)) {
            continue;
          }
          Vertex vertex = new Vertex(layer, drill.getCenter());
          graph.computeIfAbsent(vertex, unused -> new ArrayList<>());
          if (previous != null) {
            edge(graph, previous, vertex, 0, 1, drill instanceof Pin ? 1 : 0, drill.getId());
          }
          previous = vertex;
        }
      }
    }
    for (Item item : items) {
      if (!(item instanceof PolylineTrace trace)) {
        continue;
      }
      List<Point> contacts = new ArrayList<>();
      for (Item contact : trace.getAllContacts()) {
        if (!contact.containsNet(net)) {
          continue;
        }
        Point point = trace.normalContactPoint(contact);
        if (point == null) {
          Point inPad =
              contact instanceof DrillItem drill ? inPadPrefix(trace, drill, items) : null;
          if (inPad == null) {
            throw new IllegalStateException(
                "branched pair has a non-centreline copper contact/shunt at trace "
                    + trace.getId()
                    + " against "
                    + contact.getClass().getSimpleName()
                    + " "
                    + contact.getId());
          }
          padContacts.add(new PadContact((DrillItem) contact, trace.getLayer()));
          point = inPad;
        }
        contacts.add(point);
      }
      Point[] corners = trace.polyline().corners();
      for (int i = 0; i + 1 < corners.length; i++) {
        Point start = corners[i];
        Point end = corners[i + 1];
        List<Point> split = new ArrayList<>(List.of(start, end));
        double length = start.toFloat().distance(end.toFloat());
        for (Point point : contacts) {
          if (!split.contains(point)
              && Math.abs(
                      start.toFloat().distance(point.toFloat())
                          + point.toFloat().distance(end.toFloat())
                          - length)
                  < .001) {
            split.add(point);
          }
        }
        split.sort(Comparator.comparingDouble(point -> start.toFloat().distance(point.toFloat())));
        for (int j = 0; j + 1 < split.size(); j++) {
          edge(
              graph,
              new Vertex(trace.getLayer(), split.get(j)),
              new Vertex(trace.getLayer(), split.get(j + 1)),
              split.get(j).toFloat().distance(split.get(j + 1).toFloat()),
              0,
              0,
              trace.getId());
        }
      }
    }
    for (PadContact contact : padContacts) {
      normalizePadPrefix(graph, contact);
    }
    Set<Vertex> visited = new HashSet<>();
    for (Vertex vertex : graph.keySet()) {
      if (!visited.contains(vertex)) {
        assertTree(graph, vertex, null, visited);
      }
    }
    return graph;
  }

  /** Only a real centreline prefix wholly inside the exact convex pad can explain a split neck. */
  private static Point inPadPrefix(PolylineTrace trace, DrillItem pin, List<Item> items) {
    int layer = trace.getLayer();
    for (Point endpoint : List.of(trace.firstCorner(), trace.lastCorner())) {
      if (!insidePad(pin, layer, endpoint)) {
        continue;
      }
      Map<Point, Set<Point>> links = new HashMap<>();
      for (Item item : items) {
        if (!(item instanceof PolylineTrace prefix)
            || prefix == trace
            || prefix.getLayer() != layer) {
          continue;
        }
        Point[] corners = prefix.polyline().corners();
        for (int i = 0; i + 1 < corners.length; i++) {
          if (insidePad(pin, layer, corners[i]) && insidePad(pin, layer, corners[i + 1])) {
            links.computeIfAbsent(corners[i], unused -> new HashSet<>()).add(corners[i + 1]);
            links.computeIfAbsent(corners[i + 1], unused -> new HashSet<>()).add(corners[i]);
          }
        }
      }
      Set<Point> seen = new HashSet<>();
      ArrayDeque<Point> pending = new ArrayDeque<>();
      pending.add(pin.getCenter());
      while (!pending.isEmpty()) {
        Point current = pending.removeFirst();
        if (!seen.add(current)) {
          continue;
        }
        if (current.equals(endpoint)) {
          return endpoint;
        }
        pending.addAll(links.getOrDefault(current, Set.of()));
      }
    }
    return null;
  }

  private static boolean insidePad(DrillItem pin, int layer, Point point) {
    if (!pin.isOnLayer(layer)) {
      return false;
    }
    if (pin instanceof Pin pad) {
      var oval = pad.getPlacedOval(layer - pin.firstLayer());
      if (oval != null) {
        return MeanderGeometry.pointSegment(point.toFloat(), oval.start(), oval.end())
            <= oval.radius();
      }
    }
    var shape = pin.getShapeOnLayer(layer);
    return (shape instanceof app.freerouting.geometry.planar.Circle
            || shape instanceof app.freerouting.geometry.planar.TileShape)
        && (pin instanceof Pin pad ? pad.containsCopper(point, layer) : !shape.isOutside(point));
  }

  /** Replace proven in-pad bends by their physical pad chord, retaining all outside copper. */
  private static void normalizePadPrefix(Map<Vertex, List<Edge>> graph, PadContact contact) {
    Vertex centre = new Vertex(contact.layer, contact.pin.getCenter());
    Set<Vertex> inside = new HashSet<>();
    ArrayDeque<Vertex> pending = new ArrayDeque<>();
    pending.add(centre);
    while (!pending.isEmpty()) {
      Vertex current = pending.removeFirst();
      if (!inside.add(current)) {
        continue;
      }
      for (Edge edge : graph.getOrDefault(current, List.of())) {
        if (edge.transitions == 0
            && edge.end.layer == contact.layer
            && insidePad(contact.pin, contact.layer, edge.end.point)) {
          pending.add(edge.end);
        }
      }
    }
    Set<Vertex> boundary = new HashSet<>();
    for (Vertex vertex : inside) {
      if (graph.getOrDefault(vertex, List.of()).stream()
          .anyMatch(edge -> edge.transitions != 0 || !inside.contains(edge.end))) {
        boundary.add(vertex);
      }
    }
    for (Vertex vertex : inside) {
      var adjacent = graph.get(vertex);
      if (adjacent != null) {
        adjacent.removeIf(edge -> edge.transitions == 0 && inside.contains(edge.end));
        if (adjacent.isEmpty() && !vertex.equals(centre) && !boundary.contains(vertex)) {
          graph.remove(vertex);
        }
      }
    }
    for (Vertex vertex : boundary) {
      if (!vertex.equals(centre)) {
        edge(
            graph,
            centre,
            vertex,
            centre.point.toFloat().distance(vertex.point.toFloat()),
            0,
            0,
            contact.pin.getId(),
            true);
      }
    }
  }

  private static void assertTree(
      Map<Vertex, List<Edge>> graph, Vertex vertex, Vertex parent, Set<Vertex> visited) {
    if (!visited.add(vertex)) {
      throw new IllegalStateException("branched pair has a copper loop/shunt");
    }
    for (Edge edge : graph.getOrDefault(vertex, List.of())) {
      if (!edge.end.equals(parent)) {
        assertTree(graph, edge.end, vertex, visited);
      }
    }
  }

  private static void edge(
      Map<Vertex, List<Edge>> graph,
      Vertex a,
      Vertex b,
      double length,
      int transitions,
      int pinTransitions,
      int itemId) {
    edge(graph, a, b, length, transitions, pinTransitions, itemId, false);
  }

  private static void edge(
      Map<Vertex, List<Edge>> graph,
      Vertex a,
      Vertex b,
      double length,
      int transitions,
      int pinTransitions,
      int itemId,
      boolean padCopper) {
    if (a.equals(b)) {
      return;
    }
    List<Edge> from = graph.computeIfAbsent(a, unused -> new ArrayList<>());
    if (from.stream().noneMatch(edge -> edge.end.equals(b))) {
      from.add(new Edge(b, length, transitions, pinTransitions, itemId, padCopper));
    }
    List<Edge> to = graph.computeIfAbsent(b, unused -> new ArrayList<>());
    if (to.stream().noneMatch(edge -> edge.end.equals(a))) {
      to.add(new Edge(a, length, transitions, pinTransitions, itemId, padCopper));
    }
  }

  /** Fewer barrel transitions first, then the shortest planar route; pins never collapse layers. */
  private static Path path(
      RoutingBoard board, Map<Vertex, List<Edge>> graph, Pin source, Pin target) {
    Vertex from = landing(board, source);
    Vertex to = landing(board, target);
    Comparator<State> order =
        Comparator.comparingInt(State::transitions)
            .thenComparingDouble(State::length)
            .thenComparingLong(State::order);
    PriorityQueue<State> queue = new PriorityQueue<>(order);
    Map<Vertex, State> best = new HashMap<>();
    Set<Vertex> done = new HashSet<>();
    State initial = new State(from, 0, 0, 0, 0, null, null);
    best.put(from, initial);
    queue.add(initial);
    long next = 1;
    while (!queue.isEmpty()) {
      State current = queue.remove();
      if (!done.add(current.vertex)) {
        continue;
      }
      if (current.vertex.equals(to)) {
        return new Path(
            current.length,
            current.transitions,
            current.transitions - current.pinTransitions,
            current.pinTransitions,
            steps(board, current));
      }
      for (Edge edge : graph.getOrDefault(current.vertex, List.of())) {
        State candidate =
            new State(
                edge.end,
                current.length + edge.length,
                current.transitions + edge.transitions,
                current.pinTransitions + edge.pinTransitions,
                next++,
                current,
                edge);
        State previous = best.get(edge.end);
        if (previous == null || order.compare(candidate, previous) < 0) {
          best.put(edge.end, candidate);
          queue.add(candidate);
        }
      }
    }
    throw new IllegalStateException(
        "branched pair has no explicit-layer path to "
            + board.components.get(target.getComponentId()).name
            + "/"
            + target.name());
  }

  private static List<Step> steps(RoutingBoard board, State end) {
    double unit = board.communication.physicalToBoard(1, Unit.MM);
    List<Step> result = new ArrayList<>();
    for (State current = end; current.previous != null; current = current.previous) {
      Vertex from = current.previous.vertex;
      Vertex to = current.vertex;
      var a = from.point.toFloat();
      var b = to.point.toFloat();
      String kind =
          current.arrival.transitions == 0
              ? current.arrival.padCopper ? "pad" : "trace"
              : current.arrival.pinTransitions == 0 ? "via" : "plated_pin";
      result.add(
          new Step(
              from.layer,
              to.layer,
              kind,
              new double[] {a.x / unit, a.y / unit},
              new double[] {b.x / unit, b.y / unit},
              current.arrival.itemId));
    }
    java.util.Collections.reverse(result);
    return List.copyOf(result);
  }

  private static Vertex landing(RoutingBoard board, Pin pin) {
    int begin = pin.isPlacedOnFront() ? pin.firstLayer() : pin.lastLayer();
    int step = pin.isPlacedOnFront() ? 1 : -1;
    for (int layer = begin; layer >= pin.firstLayer() && layer <= pin.lastLayer(); layer += step) {
      if (board.layerStructure.layers[layer].isSignal && pin.isOnLayer(layer)) {
        return new Vertex(layer, pin.getCenter());
      }
    }
    throw new IllegalStateException("connector pin has no signal landing layer");
  }
}
