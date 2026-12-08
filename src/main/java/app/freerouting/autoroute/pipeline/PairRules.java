package app.freerouting.autoroute.pipeline;

import app.freerouting.autoroute.maze.PairCorridor;
import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.rules.DifferentialPair;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * free-router fork: the differential pairs the post-processing works on, with a target per pair.
 *
 * <p>Pairs come from {@code autorouter.pairs}, from the name detector and from the board rules
 * ({@link app.freerouting.rules.BoardRules#differentialPairs}); each pair is listed once, as {lower
 * net number, higher net number}, in net number order.
 *
 * <p>Targets:
 *
 * <ul>
 *   <li>pull: on for every pair when {@code autorouter.pair_couple_pull} is true, otherwise only
 *       for pairs whose rule has a coupled spacing (a pair declared with a gap in the design file).
 *   <li>length matching: {@code autorouter.pair_skew_target_mm} applies to every pair when set;
 *       otherwise a pair is matched to the max skew of its rule, if it has one.
 * </ul>
 *
 * Pairs found only by name have neither a spacing nor a max skew, so with both settings off nothing
 * is done and the board is the same as without this class.
 */
public final class PairRules {

  private PairRules() {}

  /**
   * One pair. Net numbers {@code a < b}. {@code gap}: coupled spacing from the rule in board units,
   * 0 = take it from the clearance rules. {@code skewTarget}: length difference to match to in
   * board units, 0 = no length matching.
   */
  public record PairRule(int a, int b, double gap, double skewTarget, boolean pull) {
    public boolean match() {
      return this.skewTarget > 0;
    }
  }

  /** All pairs with their targets (see the class comment). */
  public static List<PairRule> resolve(RoutingBoard board, RouterSettings settings) {
    boolean pullAll =
        settings.autorouter != null && Boolean.TRUE.equals(settings.autorouter.pairCouplePull);
    double skewAll =
        settings.autorouter != null
                && settings.autorouter.pairSkewTargetMm != null
                && settings.autorouter.pairSkewTargetMm > 0
            ? settings.autorouter.pairSkewTargetMm
                * board.communication.physicalToBoard(1.0, Unit.MM)
            : 0;
    Map<String, DifferentialPair> declared = new LinkedHashMap<>();
    for (DifferentialPair p : board.rules.differentialPairs.all()) {
      declared.put(key(p.positiveNet().netNumber, p.negativeNet().netNumber), p);
    }
    List<PairRule> out = new ArrayList<>();
    Map<String, Boolean> seen = new LinkedHashMap<>();
    for (int netNo = 1; netNo <= board.rules.nets.maxNetNumber(); netNo++) {
      int partner = PairCorridor.partnerNet(board, settings, netNo);
      if (partner > 0 && seen.putIfAbsent(key(netNo, partner), Boolean.TRUE) == null) {
        out.add(rule(netNo, partner, declared.get(key(netNo, partner)), pullAll, skewAll));
      }
    }
    for (DifferentialPair p : declared.values()) {
      int a = p.positiveNet().netNumber;
      int b = p.negativeNet().netNumber;
      if (seen.putIfAbsent(key(a, b), Boolean.TRUE) == null) {
        out.add(rule(a, b, p, pullAll, skewAll));
      }
    }
    return out;
  }

  private static PairRule rule(int x, int y, DifferentialPair p, boolean pullAll, double skewAll) {
    double gap = p != null ? p.coupledSpacing() : 0;
    double skew = skewAll > 0 ? skewAll : p != null ? p.maxSkew() : 0;
    return new PairRule(Math.min(x, y), Math.max(x, y), gap, skew, pullAll || gap > 0);
  }

  private static String key(int x, int y) {
    return Math.min(x, y) + "/" + Math.max(x, y);
  }
}
