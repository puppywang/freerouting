package app.freerouting.io.specctra.parser;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.io.CoordinateTransform;
import app.freerouting.logger.FRLogger;
import app.freerouting.rules.DifferentialPair;
import app.freerouting.rules.DifferentialPairs;
import app.freerouting.rules.Net;
import java.io.IOException;
import java.util.Collection;

/**
 * free-router fork: a differential pair declared in the network scope of a DSN file.
 *
 * <pre>
 * (pair &lt;name&gt; (nets &lt;P&gt; &lt;N&gt;) (gap &lt;v&gt;) (max_skew &lt;v&gt;))
 * </pre>
 *
 * {@code gap} is the edge-to-edge spacing of the two legs and {@code max_skew} the allowed length
 * difference, both in DSN units (the resolution of the file); both are optional. The pair is
 * registered in the board rules ({@link DifferentialPairs}), replacing a pair the name detector
 * would find for the same nets. Upstream Freerouting skips the unknown {@code pair} scope, so the
 * file stays readable there.
 *
 * @param name pair name, used as the base name of the registered pair
 * @param positive positive net name
 * @param negative negative net name
 * @param gap edge-to-edge spacing in DSN units, 0 if not given
 * @param maxSkew allowed length difference in DSN units, 0 if not given
 */
record DiffPairScope(String name, String positive, String negative, double gap, double maxSkew) {

  static final String KEYWORD = "pair";

  /**
   * Reads the scope after the {@code pair} token up to and including its closing bracket. Returns
   * null (after a warning) when the scope is incomplete; unknown sub scopes are skipped.
   */
  static DiffPairScope read(IJFlexScanner scanner) {
    scanner.yybegin(SpecctraDsnStreamReader.NAME);
    String name = scanner.nextString();
    String p = null;
    String n = null;
    double gap = 0;
    double maxSkew = 0;
    Object prev = null;
    Object token = null;
    for (; ; ) {
      prev = token;
      try {
        token = scanner.nextToken();
      } catch (IOException e) {
        FRLogger.error("Network.read_scope: IO error reading pair " + name, e);
        return null;
      }
      if (token == null) {
        FRLogger.warn("Network.read_scope: unexpected end of file in pair " + name);
        return null;
      }
      if (token == Keyword.CLOSED_BRACKET) {
        break;
      }
      if (prev != Keyword.OPEN_BRACKET) {
        continue;
      }
      if ("nets".equals(token)) {
        String[] nets = scanner.nextStringList();
        if (nets.length == 2) {
          p = nets[0];
          n = nets[1];
        } else {
          FRLogger.warn("Network.read_scope: pair " + name + " needs exactly two nets");
        }
        if (!scanner.nextClosingBracket()) {
          return null;
        }
      } else if ("gap".equals(token) || "max_skew".equals(token)) {
        Double v = scanner.nextDouble();
        if (v == null || v < 0) {
          FRLogger.warn("Network.read_scope: bad " + token + " in pair " + name);
        } else if ("gap".equals(token)) {
          gap = v;
        } else {
          maxSkew = v;
        }
        if (!scanner.nextClosingBracket()) {
          return null;
        }
      } else {
        ScopeKeyword.skipScope(scanner);
      }
      token = null;
    }
    if (name == null || name.isEmpty() || p == null || n == null) {
      FRLogger.warn("Network.read_scope: pair " + name + " without two nets, ignored");
      return null;
    }
    return new DiffPairScope(name, p, n, gap, maxSkew);
  }

  /** Registers the pairs in the board rules; pairs whose nets are missing are skipped. */
  static void insert(
      Collection<DiffPairScope> pairs, RoutingBoard board, CoordinateTransform transform) {
    DifferentialPairs registry = board.rules.differentialPairs;
    for (DiffPairScope d : pairs) {
      Net p = net(board, d.positive);
      Net n = net(board, d.negative);
      if (p == null || n == null || p.netNumber == n.netNumber) {
        FRLogger.warn(
            "Network.read_scope: pair "
                + d.name
                + " ("
                + d.positive
                + ", "
                + d.negative
                + ") names a missing net or the same net twice, ignored");
        continue;
      }
      for (Net net : new Net[] {p, n}) {
        DifferentialPair old = registry.findForNet(net);
        if (old != null) {
          registry.remove(old);
        }
      }
      DifferentialPair old = registry.get(d.name);
      if (old != null) {
        registry.remove(old);
      }
      DifferentialPair pair =
          new DifferentialPair(
              p, n, d.name, transform.dsnToBoard(d.gap), transform.dsnToBoard(d.maxSkew));
      try {
        registry.add(pair);
        FRLogger.info(
            "Differential pair from the design file: "
                + d.name
                + " ("
                + p.name
                + ", "
                + n.name
                + "), gap "
                + d.gap
                + ", max skew "
                + d.maxSkew);
      } catch (IllegalArgumentException e) {
        FRLogger.warn("Network.read_scope: pair " + d.name + " ignored: " + e.getMessage());
      }
    }
  }

  private static Net net(RoutingBoard board, String name) {
    Collection<Net> nets = board.rules.nets.get(name);
    if (nets == null || nets.isEmpty()) {
      return null;
    }
    Net best = null;
    for (Net net : nets) {
      if (best == null || net.subnetNumber < best.subnetNumber) {
        best = net;
      }
    }
    return best;
  }
}
