package app.freerouting.autoroute.pipeline;

import app.freerouting.geometry.planar.FloatPoint;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * free-router fork: where along a differential pair its length difference comes from.
 *
 * <p>Each leg is reduced to one path (the longest path through its traces, joined where trace ends
 * meet; stubs are left out). The short leg is walked from the end next to the start of the long
 * leg; every few tenths of a millimetre the nearest point further along the long leg is taken, and
 * {@code d(s) = length of the long leg up to there - length of the short leg up to s}. {@code d}
 * starts near 0 and ends at the full length difference; it grows where the long leg takes a way the
 * short one does not (a detour, an asymmetric pad). The source is the middle of the window of given
 * length in which {@code d} grows most.
 */
final class SkewSource {

  /** Where the difference comes from, and how much of it comes from the window there. */
  record Result(FloatPoint at, double share) {}

  private SkewSource() {}

  /**
   * The longest path through traces given as corner lists: trace ends closer than {@code tol} are
   * joined. Returns the corners along the path, or an empty list.
   */
  static List<FloatPoint> mainPath(List<List<FloatPoint>> traces, double tol) {
    List<FloatPoint> nodes = new ArrayList<>();
    List<int[]> edges = new ArrayList<>(); // from node, to node, trace index
    for (int t = 0; t < traces.size(); t++) {
      List<FloatPoint> c = traces.get(t);
      if (c.size() < 2) {
        continue;
      }
      int a = node(nodes, c.get(0), tol);
      int b = node(nodes, c.get(c.size() - 1), tol);
      if (a != b) {
        edges.add(new int[] {a, b, t});
      }
    }
    if (edges.isEmpty()) {
      return List.of();
    }
    Map<Integer, List<int[]>> adj = new HashMap<>();
    for (int[] e : edges) {
      adj.computeIfAbsent(e[0], k -> new ArrayList<>()).add(e);
      adj.computeIfAbsent(e[1], k -> new ArrayList<>()).add(e);
    }
    double[] len = new double[traces.size()];
    for (int[] e : edges) {
      len[e[2]] = MeanderGeometry.floatLength(traces.get(e[2]));
    }
    // the longest of the farthest-node sweeps from every leaf (nets are small)
    List<int[]> best = List.of();
    double bestLen = -1;
    for (int start : adj.keySet()) {
      if (adj.get(start).size() != 1) {
        continue;
      }
      Map<Integer, int[]> via = new HashMap<>();
      Map<Integer, Double> dist = new HashMap<>();
      farthest(start, adj, len, dist, via);
      for (Map.Entry<Integer, Double> d : dist.entrySet()) {
        if (d.getValue() > bestLen) {
          bestLen = d.getValue();
          List<int[]> path = new ArrayList<>();
          for (int n = d.getKey(); n != start; ) {
            int[] e = via.get(n);
            path.add(e);
            n = e[0] == n ? e[1] : e[0];
          }
          Collections.reverse(path);
          best = withStart(path, start);
        }
      }
    }
    if (best.isEmpty()) {
      return List.of();
    }
    List<FloatPoint> out = new ArrayList<>();
    for (int[] step : best) { // step: edge, oriented: {from, to, trace}
      List<FloatPoint> c = new ArrayList<>(traces.get(step[2]));
      if (c.get(0).distance(nodes.get(step[0]))
          > c.get(c.size() - 1).distance(nodes.get(step[0]))) {
        Collections.reverse(c);
      }
      if (!out.isEmpty()) {
        c = c.subList(1, c.size());
      }
      out.addAll(c);
    }
    return out;
  }

  private static List<int[]> withStart(List<int[]> path, int start) {
    List<int[]> out = new ArrayList<>();
    int at = start;
    for (int[] e : path) {
      int next = e[0] == at ? e[1] : e[0];
      out.add(new int[] {at, next, e[2]});
      at = next;
    }
    return out;
  }

  private static void farthest(
      int start,
      Map<Integer, List<int[]>> adj,
      double[] len,
      Map<Integer, Double> dist,
      Map<Integer, int[]> via) {
    // tree or small graph: plain Dijkstra without a heap
    dist.put(start, 0.0);
    List<Integer> open = new ArrayList<>(List.of(start));
    java.util.Set<Integer> done = new java.util.HashSet<>();
    while (!open.isEmpty()) {
      int bi = 0;
      for (int i = 1; i < open.size(); i++) {
        if (dist.get(open.get(i)) < dist.get(open.get(bi))) {
          bi = i;
        }
      }
      int n = open.remove(bi);
      if (!done.add(n)) {
        continue;
      }
      for (int[] e : adj.getOrDefault(n, List.of())) {
        int m = e[0] == n ? e[1] : e[0];
        double nd = dist.get(n) + len[e[2]];
        if (!done.contains(m) && (!dist.containsKey(m) || nd < dist.get(m))) {
          dist.put(m, nd);
          via.put(m, e);
          open.add(m);
        }
      }
    }
  }

  private static int node(List<FloatPoint> nodes, FloatPoint p, double tol) {
    for (int i = 0; i < nodes.size(); i++) {
      if (nodes.get(i).distance(p) <= tol) {
        return i;
      }
    }
    nodes.add(p);
    return nodes.size() - 1;
  }

  /**
   * Where along {@code shortPath} the length difference to {@code longPath} comes from, or null.
   *
   * @param step sampling distance along the short path
   * @param window length of the window along the short path
   */
  static Result locate(
      List<FloatPoint> shortPath, List<FloatPoint> longPath, double step, double window) {
    if (shortPath.size() < 2 || longPath.size() < 2 || step <= 0) {
      return null;
    }
    List<FloatPoint> l = new ArrayList<>(longPath);
    FloatPoint s0 = shortPath.get(0);
    FloatPoint s1 = shortPath.get(shortPath.size() - 1);
    if (s0.distance(l.get(0)) + s1.distance(l.get(l.size() - 1))
        > s0.distance(l.get(l.size() - 1)) + s1.distance(l.get(0))) {
      Collections.reverse(l);
    }
    double[] lCum = cumulative(l);
    double sTotal = cumulative(shortPath)[shortPath.size() - 1];
    double lTotal = lCum[l.size() - 1];
    // samples: s along the short path, d = l(s) - s; a leading 0 and the final total difference
    List<double[]> sd = new ArrayList<>();
    sd.add(new double[] {0, 0});
    int seg = 0;
    double segPar = 0;
    int n = Math.max(1, (int) Math.ceil(sTotal / step));
    for (int i = 0; i <= n; i++) {
      double s = Math.min(sTotal, i * step);
      FloatPoint p = pointAt(shortPath, s);
      // nearest point on the long path at or after the last one
      double bestD = Double.MAX_VALUE;
      int bestSeg = seg;
      double bestPar = segPar;
      for (int j = seg; j + 1 < l.size(); j++) {
        FloatPoint a = l.get(j);
        FloatPoint b = l.get(j + 1);
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        double l2 = dx * dx + dy * dy;
        double t = l2 == 0 ? 0 : ((p.x - a.x) * dx + (p.y - a.y) * dy) / l2;
        t = Math.max(j == seg ? segPar : 0, Math.min(1, t));
        double d = Math.hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
        if (d < bestD - 1e-9) {
          bestD = d;
          bestSeg = j;
          bestPar = t;
        }
      }
      seg = bestSeg;
      segPar = bestPar;
      double lAt = lCum[seg] + segPar * (lCum[seg + 1] - lCum[seg]);
      sd.add(new double[] {s, lAt - s});
    }
    sd.add(new double[] {sTotal, lTotal - sTotal});
    double total = lTotal - sTotal;
    if (total <= 0) {
      return null;
    }
    double bestGain = -Double.MAX_VALUE;
    double from = 0;
    double to = 0;
    int j = 0;
    for (int i = 0; i < sd.size(); i++) {
      j = Math.max(j, i);
      while (j + 1 < sd.size() && sd.get(j + 1)[0] - sd.get(i)[0] <= window) {
        j++;
      }
      // the largest d reached inside the window, against d at its start
      for (int k = i; k <= j; k++) {
        double gain = sd.get(k)[1] - sd.get(i)[1];
        if (gain > bestGain + 1e-9) {
          bestGain = gain;
          from = sd.get(i)[0];
          to = sd.get(k)[0];
        }
      }
    }
    return new Result(
        pointAt(shortPath, (from + to) / 2), Math.min(1, Math.max(0, bestGain) / total));
  }

  private static double[] cumulative(List<FloatPoint> pts) {
    double[] c = new double[pts.size()];
    for (int i = 1; i < pts.size(); i++) {
      c[i] = c[i - 1] + pts.get(i - 1).distance(pts.get(i));
    }
    return c;
  }

  /** The point at path length s along the corners. */
  static FloatPoint pointAt(List<FloatPoint> pts, double s) {
    double acc = 0;
    for (int i = 0; i + 1 < pts.size(); i++) {
      double len = pts.get(i).distance(pts.get(i + 1));
      if (acc + len >= s && len > 0) {
        double t = (s - acc) / len;
        FloatPoint a = pts.get(i);
        FloatPoint b = pts.get(i + 1);
        return new FloatPoint(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
      }
      acc += len;
    }
    return pts.get(pts.size() - 1);
  }
}
