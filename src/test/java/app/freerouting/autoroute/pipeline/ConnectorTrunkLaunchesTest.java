package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import org.junit.jupiter.api.Test;

class ConnectorTrunkLaunchesTest {
  private static final String DSN =
      """
      (pcb reuse (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 12000 10000)) (via V)
          (rule (width 242) (clearance 154)))
        (placement (component C (place C 0 0 front 0)))
        (library (image C (pin S P1 2000 6000) (pin S N1 2000 5500)
          (pin S P2 9000 6000) (pin S N2 9000 5500) (pin S X 2000 5000))
          (padstack S (shape (rect top -450 -140 450 140)))
          (padstack V (shape (circle top 460)) (shape (circle bottom 460)) (attach off)))
        (network (net P (pins C-P1 C-P2)) (net N (pins C-N1 C-N2)) (net X (pins C-X))
          (pair pair (nets P N) (gap 154) (max_skew 254))))
      """;

  @Test
  void earlyLateralEscapeClearsTheExistingViaWithoutRelaxingSpacing() {
    final var board = PairJointRouterTest.board(DSN);
    final var settings = PairJointRouterTest.settings();
    final var rule = PairRules.resolve(board, settings).getFirst();
    int p = board.rules.nets.get("P", 1).netNumber;
    int n = board.rules.nets.get("N", 1).netNumber;
    var via = board.rules.nets.get(p).getNetClass().getViaRule().getVia(0);
    board.insertVia(
        via.getPadstack(),
        new IntPoint(2700, 6000),
        new int[] {p},
        via.getClearanceClassIndex(),
        FixedState.USER_FIXED,
        false);
    int cp = board.rules.nets.get(p).getNetClass().getTraceClearanceClass();
    int cn = board.rules.nets.get(n).getNetClass().getTraceClearanceClass();
    board.insertTraceWithoutCleaning(
        new Polyline(new Point[] {new IntPoint(2000, 6000), new IntPoint(2700, 6000)}),
        0,
        121,
        new int[] {p},
        cp,
        FixedState.USER_FIXED);
    assertFalse(
        PairJointRouter.check(
            board, new Point[] {new IntPoint(2000, 5500), new IntPoint(3100, 5500)}, 0, 121, n, cn),
        "the horizontal escape misses the real via-to-track clearance by 5 micrometres");
    Pin pa =
        board.getPins().stream()
            .filter(pin -> pin.containsNet(rule.a()) && pin.name().endsWith("1"))
            .findFirst()
            .orElseThrow();
    Pin pb =
        board.getPins().stream()
            .filter(pin -> pin.containsNet(rule.b()) && pin.name().endsWith("1"))
            .findFirst()
            .orElseThrow();
    var launches =
        ConnectorTrunkLaunches.launches(
            board,
            settings,
            new PairJointRouter.End(pa, pb),
            1,
            rule,
            121,
            121,
            200,
            new PairJointRouter.Grid(200, new IntPoint(2000, 5750)));
    assertTrue(
        launches.stream()
            .anyMatch(
                launch ->
                    launch.holes().stream()
                        .anyMatch(
                            hole ->
                                hole.net() == n
                                    && hole.centre().x > 2700
                                    && hole.centre().y < 5500
                                    && hole.centre().y >= 5300
                                    && hole.centre().x - 2000 != 5500 - hole.centre().y)),
        "a bounded early diagonal followed by a straight exit supplies a physically legal launch");
    assertTrue(
        launches.stream()
            .flatMap(launch -> launch.escapes().stream())
            .allMatch(piece -> piece.halfWidth() == 121));
  }
}
