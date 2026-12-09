package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.board.model.structure.FixedState;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import org.junit.jupiter.api.Test;

class PairExistingCopperTest {
  private static final String DSN =
      """
      (pcb existing (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 20000 10000)) (via V) (rule (width 200) (clearance 100)))
        (placement (component C (place L 2000 5000 front 0) (place R 18000 5000 front 0)))
        (library (image C (pin S 1 0 250) (pin S 2 0 -250))
          (padstack S (shape (circle top 300)))
          (padstack V (shape (circle top 400)) (shape (circle bottom 400)) (attach off)))
        (network (net P (pins L-1 R-1)) (net N (pins L-2 R-2))
          (pair pair (nets P N) (gap 100) (max_skew 100))))
      """;

  @Test
  void realLegAvoidsTheOtherNetsBranchEvenWhenSharedEnvelopePasses() {
    final var board = PairJointRouterTest.board(DSN);
    final var rule = PairRules.resolve(board, PairJointRouterTest.settings()).getFirst();
    Point[] centre = {new IntPoint(5000, 5000), new IntPoint(15000, 5000)};
    int clearance = board.rules.nets.get(rule.b()).getNetClass().getTraceClearanceClass();
    var branch =
        board.insertTraceWithoutCleaning(
            new Polyline(new Point[] {new IntPoint(10000, 5000), new IntPoint(10000, 5400)}),
            0,
            100,
            new int[] {rule.b()},
            clearance,
            FixedState.USER_FIXED);
    assertTrue(
        board.checkPolylineTrace(
            new Polyline(centre), 0, 300, new int[] {rule.a(), rule.b()}, clearance));
    assertFalse(PairJointRouter.legsClearExistingCopper(board, centre, 0, 100, 100, 200, 1, rule));
    branch.setFixedState(FixedState.UNFIXED);
    board.removeItem(branch);
    assertFalse(board.getItems().contains(branch));
    board.insertTraceWithoutCleaning(
        new Polyline(new Point[] {new IntPoint(10000, 5200), new IntPoint(10000, 5600)}),
        0,
        100,
        new int[] {rule.a()},
        clearance,
        FixedState.USER_FIXED);
    assertTrue(
        PairJointRouter.legsClearExistingCopper(board, centre, 0, 100, 100, 200, 1, rule),
        "the real leg retains access to its own legal junction");
  }

  @Test
  void otherLegThroughHoleRemainsAnObstacleOnEverySignalLayer() {
    String dsn =
        DSN.replace("(placement ", "(placement (component K (place X 10000 5200 front 0)) ")
            .replace(
                "(library ",
                "(library (image K (pin H 1 0 0)) (padstack H (shape (circle top 300)) (shape"
                    + " (circle bottom 300))) ")
            .replace("(pins L-2 R-2)", "(pins L-2 R-2 X-1)");
    var board = PairJointRouterTest.board(dsn);
    var rule = PairRules.resolve(board, PairJointRouterTest.settings()).getFirst();
    Point[] centre = {new IntPoint(5000, 5000), new IntPoint(15000, 5000)};
    for (int layer = 0; layer < 2; layer++) {
      assertFalse(
          PairJointRouter.legsClearExistingCopper(board, centre, layer, 100, 100, 200, 1, rule));
    }
  }
}
