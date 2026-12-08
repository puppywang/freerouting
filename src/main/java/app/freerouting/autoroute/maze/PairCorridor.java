package app.freerouting.autoroute.maze;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.geometry.planar.FloatLine;
import app.freerouting.geometry.planar.FloatPoint;
import app.freerouting.logger.FRLogger;
import app.freerouting.rules.DifferentialPair;
import app.freerouting.rules.Net;
import app.freerouting.settings.AutorouterSettings;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.Collection;
import java.util.List;

/**
 * free-router fork: coupled routing of a differential pair, approach (a) "the second leg follows
 * the first".
 *
 * <p>When one leg of a pair is routed and its partner already has traces, the maze search charges
 * an extra cost for every step that leaves the corridor along the partner's traces on the same
 * layer. A step is in the corridor when its door entry is at most {@code radius} from a partner
 * trace centre line; the partner's own copper (with the pair clearance) keeps the leg at least one
 * pitch away, so the cheapest path runs at the pair pitch. Only a surcharge is added, never a
 * discount, so the destination distance stays a lower bound and the search stays an A* search.
 *
 * <p>Off unless {@code autorouter.pair_corridor_cost > 0}.
 */
public final class PairCorridor {

  /** Partner trace centre lines per layer: x1, y1, x2, y2. */
  private final List<List<double[]>> segmentsByLayer;

  /** Board units: a door entry this close to a partner centre line is in the corridor. */
  public final double radius;

  /** Surcharge per unit of weighted step length outside the corridor. */
  public final double costFactor;

  public final int partnerNet;

  /**
   * Free zones x, y, r: around a pin of the routed net whose nearest partner pin is far away (the
   * legs cannot be coupled there), no surcharge within 0.6 of that distance plus one pitch, so the
   * leg first heads for its partner instead of detouring along it.
   */
  private final List<double[]> freeZones;

  private PairCorridor(
      List<List<double[]>> segmentsByLayer,
      double radius,
      double costFactor,
      int partnerNet,
      List<double[]> freeZones) {
    this.segmentsByLayer = segmentsByLayer;
    this.radius = radius;
    this.costFactor = costFactor;
    this.partnerNet = partnerNet;
    this.freeZones = freeZones;
  }

  /**
   * The partner net of {@code netNo}: an explicit pair from {@code autorouter.pairs} ("P/N,P/N"),
   * else a pair registered in the board rules (auto-detected by name). -1 if none.
   */
  public static int partnerNet(RoutingBoard board, RouterSettings settings, int netNo) {
    Net net = board.rules.nets.get(netNo);
    if (net == null) {
      return -1;
    }
    AutorouterSettings ar = settings.autorouter;
    if (ar != null && ar.pairs != null && !ar.pairs.isBlank()) {
      for (String spec : ar.pairs.split("[,;]")) {
        String[] pn = spec.trim().split("/");
        if (pn.length != 2) {
          continue;
        }
        String other = null;
        if (pn[0].trim().equals(net.name)) {
          other = pn[1].trim();
        } else if (pn[1].trim().equals(net.name)) {
          other = pn[0].trim();
        }
        if (other != null) {
          Collection<Net> nets = board.rules.nets.get(other);
          if (!nets.isEmpty()) {
            return nets.iterator().next().netNumber;
          }
        }
      }
    }
    DifferentialPair pair = board.rules.differentialPairs.findForNet(net);
    if (pair != null) {
      Net partner = pair.getPartner(net);
      return partner == null ? -1 : partner.netNumber;
    }
    return -1;
  }

  /**
   * The corridor for routing {@code netNo}, or null when the feature is off, the net is not in a
   * pair, or the partner has no traces yet (the partner is then the leader and routes freely).
   */
  public static PairCorridor build(
      RoutingBoard board, RouterSettings settings, int netNo, AutorouteControl ctrl) {
    AutorouterSettings ar = settings.autorouter;
    if (ar == null || ar.pairCorridorCost == null || ar.pairCorridorCost <= 0) {
      return null;
    }
    int partner = partnerNet(board, settings, netNo);
    if (partner <= 0) {
      return null;
    }
    int layerCount = board.getLayerCount();
    List<List<double[]>> byLayer = new ArrayList<>(layerCount);
    for (int i = 0; i < layerCount; i++) {
      byLayer.add(new ArrayList<>());
    }
    double pitch = 0;
    int count = 0;
    Collection<Item> partnerItems = board.getConnectableItems(partner);
    // Follow a complete partner only: a partly routed one (e.g. exit stubs) is no guide.
    for (Item item : partnerItems) {
      if (item instanceof Pin && !item.getUnconnectedSet(partner).isEmpty()) {
        return null;
      }
    }
    for (Item item : partnerItems) {
      if (!(item instanceof PolylineTrace trace)) {
        continue;
      }
      int layer = trace.getLayer();
      FloatPoint[] corners = trace.polyline().cornerApproxArr();
      for (int i = 0; i + 1 < corners.length; i++) {
        byLayer
            .get(layer)
            .add(new double[] {corners[i].x, corners[i].y, corners[i + 1].x, corners[i + 1].y});
      }
      int clearance =
          board.rules.clearanceMatrix.getValue(
              ctrl.traceClearanceClassIndex, trace.clearanceClassIndex(), layer, false);
      pitch = Math.max(pitch, ctrl.traceHalfWidth[layer] + trace.getHalfWidth() + clearance);
      count++;
    }
    if (count == 0 || pitch <= 0) {
      return null;
    }
    double radiusFactor =
        ar.pairCorridorRadius != null && ar.pairCorridorRadius > 1 ? ar.pairCorridorRadius : 1.5;
    if (FRLogger.isTraceEnabled()) {
      FRLogger.trace(
          "PairCorridor net=" + netNo + " partner=" + partner + " pitch=" + pitch + " n=" + count);
    }
    List<double[]> freeZones = new ArrayList<>();
    for (Item own : board.getConnectableItems(netNo)) {
      if (!(own instanceof Pin pin)) {
        continue;
      }
      FloatPoint c = pin.getCenter().toFloat();
      double nearest = Double.MAX_VALUE;
      for (Item other : partnerItems) {
        if (other instanceof Pin q) {
          nearest = Math.min(nearest, c.distance(q.getCenter().toFloat()));
        }
      }
      if (nearest < Double.MAX_VALUE && nearest > 2 * pitch) {
        freeZones.add(new double[] {c.x, c.y, 0.6 * nearest + pitch});
      }
    }
    return new PairCorridor(byLayer, radiusFactor * pitch, ar.pairCorridorCost, partner, freeZones);
  }

  /** Extra cost of a maze step from {@code from} to {@code to} on {@code layer}. */
  public double surcharge(FloatLine from, FloatLine to, int layer, double stepCost) {
    if (stepCost <= 0) {
      return 0;
    }
    int out = (inCorridor(from, layer) ? 0 : 1) + (inCorridor(to, layer) ? 0 : 1);
    return out == 0 ? 0 : costFactor * stepCost * out / 2.0;
  }

  boolean inCorridor(FloatLine entry, int layer) {
    if (entry == null || layer < 0 || layer >= segmentsByLayer.size()) {
      return false;
    }
    double mx = (entry.a.x + entry.b.x) / 2;
    double my = (entry.a.y + entry.b.y) / 2;
    for (double[] z : freeZones) {
      double dx = mx - z[0];
      double dy = my - z[1];
      if (dx * dx + dy * dy <= z[2] * z[2]) {
        return true;
      }
    }
    double r2 = radius * radius;
    for (double[] s : segmentsByLayer.get(layer)) {
      if (segmentDistanceSquare(entry.a.x, entry.a.y, entry.b.x, entry.b.y, s) <= r2) {
        return true;
      }
    }
    return false;
  }

  /** Squared distance between segment (ax,ay)-(bx,by) and segment s. */
  static double segmentDistanceSquare(double ax, double ay, double bx, double by, double[] s) {
    if (segmentsCross(ax, ay, bx, by, s[0], s[1], s[2], s[3])) {
      return 0;
    }
    double d = pointSegmentSquare(ax, ay, s[0], s[1], s[2], s[3]);
    d = Math.min(d, pointSegmentSquare(bx, by, s[0], s[1], s[2], s[3]));
    d = Math.min(d, pointSegmentSquare(s[0], s[1], ax, ay, bx, by));
    return Math.min(d, pointSegmentSquare(s[2], s[3], ax, ay, bx, by));
  }

  private static double pointSegmentSquare(
      double px, double py, double x1, double y1, double x2, double y2) {
    double dx = x2 - x1;
    double dy = y2 - y1;
    double len2 = dx * dx + dy * dy;
    double t = len2 > 0 ? ((px - x1) * dx + (py - y1) * dy) / len2 : 0;
    t = Math.max(0, Math.min(1, t));
    double ex = x1 + t * dx - px;
    double ey = y1 + t * dy - py;
    return ex * ex + ey * ey;
  }

  private static boolean segmentsCross(
      double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy) {
    double d1 = cross(cx, cy, dx, dy, ax, ay);
    double d2 = cross(cx, cy, dx, dy, bx, by);
    double d3 = cross(ax, ay, bx, by, cx, cy);
    double d4 = cross(ax, ay, bx, by, dx, dy);
    return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
  }

  private static double cross(double ox, double oy, double ax, double ay, double bx, double by) {
    return (ax - ox) * (by - oy) - (ay - oy) * (bx - ox);
  }
}
