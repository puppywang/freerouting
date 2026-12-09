package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import java.util.List;
import org.junit.jupiter.api.Test;

class PairBranchPathsTest {
  private static final String DSN =
      """
      (pcb paths (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 15000 10000)) (via V)
          (rule (width 200) (clearance 100)))
        (placement (component C (place C 0 0 front 0)))
        (library (image C (pin S PR 2000 5000) (pin S NR 2000 6000)
          (pin S PA 9000 5000) (pin S NA 9000 6000)
          (pin H PB 9000 4000) (pin H NB 10000 6000))
          (padstack S (shape (circle top 300)))
          (padstack H (shape (circle top 300)) (shape (circle bottom 300)))
          (padstack V (shape (circle top 400)) (shape (circle bottom 400)) (attach off)))
        (network (net P (pins C-PR C-PA C-PB)) (net N (pins C-NR C-NA C-NB))
          (pair pair (nets P N) (gap 100) (max_skew 254))))
      """;

  private static int net(RoutingBoard board, String name) {
    return board.rules.nets.get(name, 1).netNumber;
  }

  private static Pin pin(RoutingBoard board, String name) {
    return board.getPins().stream().filter(p -> name.equals(p.name())).findFirst().orElseThrow();
  }

  private static void trace(RoutingBoard board, String name, int layer, int... xy) {
    Point[] path = new Point[xy.length / 2];
    for (int i = 0; i < path.length; i++) {
      path[i] = new IntPoint(xy[2 * i], xy[2 * i + 1]);
    }
    int net = net(board, name);
    board.insertTraceWithoutCleaning(
        new Polyline(path),
        layer,
        100,
        new int[] {net},
        board.rules.nets.get(net).getNetClass().getTraceClearanceClass(),
        FixedState.UNFIXED);
  }

  private static void via(RoutingBoard board, String name, int x, int y) {
    int net = net(board, name);
    var via = board.rules.nets.get(net).getNetClass().getViaRule().getVia(0);
    board.insertVia(
        via.getPadstack(),
        new IntPoint(x, y),
        new int[] {net},
        via.getClearanceClassIndex(),
        FixedState.UNFIXED,
        false);
  }

  private static RoutingBoard fixture(boolean extraConnectorVia) {
    RoutingBoard board = PairJointRouterTest.board(DSN);
    via(board, "P", 3000, 5000);
    via(board, "P", 8000, 5000);
    via(board, "N", 3000, 6000);
    via(board, "N", 8000, 6000);
    trace(board, "P", 0, 2000, 5000, 3000, 5000);
    if (extraConnectorVia) {
      via(board, "P", 7000, 5000);
      trace(board, "P", 1, 3000, 5000, 7000, 5000);
      trace(board, "P", 0, 7000, 5000, 8000, 5000, 9000, 5000);
      trace(board, "P", 1, 8000, 5000, 9000, 5000, 9000, 4000);
    } else {
      trace(board, "P", 1, 3000, 5000, 8000, 5000, 9000, 5000, 9000, 4000);
      trace(board, "P", 0, 8000, 5000, 9000, 5000);
    }
    trace(board, "N", 0, 2000, 6000, 3000, 6000);
    trace(board, "N", 1, 3000, 6000, 8000, 6000);
    trace(board, "N", 0, 8000, 6000, 9000, 6000, 10000, 6000);
    return board;
  }

  private static PairBranchPaths.Model model(RoutingBoard board) {
    return new PairBranchPaths.Model(
        net(board, "P"),
        net(board, "N"),
        new PairJointRouter.End(pin(board, "PR"), pin(board, "NR")),
        new PairJointRouter.End(pin(board, "PA"), pin(board, "NA")),
        new PairJointRouter.End(pin(board, "PB"), pin(board, "NB")));
  }

  @Test
  void equalEndpointPathsCanRequireAnUnequalCopperSum() {
    var board = fixture(false);
    var model = model(board);
    var audit = PairBranchPaths.inspect(board, model);
    assertEquals(0, audit.firstSkew(), 1e-8);
    assertEquals(0, audit.secondSkew(), 1e-8);
    assertTrue(audit.matchingTransitions());
    assertEquals(2, audit.firstA().transitions());
    assertEquals(2, audit.secondA().transitions());
    assertEquals(2, audit.firstA().viaTransitions());
    assertEquals(0, audit.firstA().pinTransitions());
    assertEquals(1, audit.secondA().viaTransitions());
    assertEquals(1, audit.secondA().pinTransitions());
    assertEquals(2, audit.secondB().viaTransitions());
    assertEquals(0, audit.secondB().pinTransitions());
    assertEquals(2.0, audit.firstA().steps().getFirst().fromMm()[0], 1e-9);
    assertEquals(5.0, audit.firstA().steps().getFirst().fromMm()[1], 1e-9);
    var last = audit.secondA().steps().getLast();
    assertEquals("plated_pin", last.kind());
    assertEquals(1, last.fromLayer());
    assertEquals(0, last.toLayer());
    assertEquals(pin(board, "PB").getId(), last.itemId());
    assertEquals(
        1000,
        PairLengthMatcher.netLength(board, model.a())
            - PairLengthMatcher.netLength(board, model.b()),
        1e-8);
    assertNull(
        PairLengthMatcher.apply(board, PairJointRouterTest.settings(), List.of(model)),
        "matching must not zero copper totals when both endpoint paths already match");
  }

  @Test
  void throughHolePinDoesNotHideTheExtraTwoBarrelTransitions() {
    var board = fixture(true);
    var audit = PairBranchPaths.inspect(board, model(board));
    assertEquals(2, audit.firstA().transitions());
    assertEquals(2, audit.firstB().transitions());
    assertEquals(4, audit.secondA().transitions());
    assertEquals(3, audit.secondA().viaTransitions());
    assertEquals(1, audit.secondA().pinTransitions());
    assertEquals(2, audit.secondB().transitions());
    assertFalse(audit.matchingTransitions());
  }

  private static RoutingBoard splitNeck(boolean insideCircle) {
    String dsn =
        DSN.replace("(pin S PA 9000 5000)", "(pin S PA 9000 5000)")
            .replace(" (pin H PB 9000 4000)", "")
            .replace(" (pin H NB 10000 6000)", "")
            .replace(" C-PB", "")
            .replace(" C-NB", "")
            .replace("(circle top 300)", "(circle top 400)");
    RoutingBoard board = PairJointRouterTest.board(dsn);
    int y = insideCircle ? 4980 : 4820;
    trace(board, "P", 0, 2000, 5000, 2180, 5000, 2180, y);
    int net = net(board, "P");
    board.insertTraceWithoutCleaning(
        new Polyline(
            new Point[] {
              new IntPoint(2180, y),
              new IntPoint(2600, y - 420),
              new IntPoint(8500, y - 420),
              new IntPoint(9000, 5000)
            }),
        0,
        64,
        new int[] {net},
        board.rules.nets.get(net).getNetClass().getTraceClearanceClass(),
        FixedState.UNFIXED);
    trace(board, "N", 0, 2000, 6000, 9000, 6000);
    return board;
  }

  @Test
  void genuineSplitNeckInsidePadUsesARealPadChord() {
    var board = splitNeck(true);
    var audit = PairBranchPaths.inspectPair(board, net(board, "P"), net(board, "N"));
    assertEquals(0, audit.a().transitions());
    assertTrue(audit.a().steps().stream().anyMatch(step -> step.kind().equals("pad")));
    double prefix = Math.hypot(180, 20);
    double expected = prefix + Math.hypot(420, 420) + 5900 + Math.hypot(500, 440);
    assertEquals(expected, audit.a().planarLength(), 1e-7);
    assertTrue(audit.a().planarLength() < PairLengthMatcher.netLength(board, net(board, "P")));
  }

  @Test
  void circularPadBoundingBoxCannotLegalizeAnOutsidePadShortcut() {
    var board = splitNeck(false);
    assertThrows(
        IllegalStateException.class,
        () -> PairBranchPaths.inspectPair(board, net(board, "P"), net(board, "N")));
  }

  private static RoutingBoard splitViaNeck(boolean insideCircle) {
    String dsn =
        DSN.replace(" (pin H PB 9000 4000)", "")
            .replace(" (pin H NB 10000 6000)", "")
            .replace(" C-PB", "")
            .replace(" C-NB", "");
    RoutingBoard board = PairJointRouterTest.board(dsn);
    via(board, "P", 3000, 5000);
    via(board, "P", 8500, 5000);
    trace(board, "P", 0, 2000, 5000, 3000, 5000);
    int y = insideCircle ? 4980 : 4820;
    trace(board, "P", 1, 3000, 5000, 3180, 5000, 3180, y);
    int net = net(board, "P");
    board.insertTraceWithoutCleaning(
        new Polyline(
            new Point[] {
              new IntPoint(3180, y),
              new IntPoint(3600, y - 420),
              new IntPoint(8000, y - 420),
              new IntPoint(8500, 5000)
            }),
        1,
        64,
        new int[] {net},
        board.rules.nets.get(net).getNetClass().getTraceClearanceClass(),
        FixedState.UNFIXED);
    trace(board, "P", 0, 8500, 5000, 9000, 5000);
    trace(board, "N", 0, 2000, 6000, 9000, 6000);
    return board;
  }

  @Test
  void genuineSplitNeckInsideViaUsesCopperChordAndKeepsBothBarrels() {
    var board = splitViaNeck(true);
    var audit = PairBranchPaths.inspectPair(board, net(board, "P"), net(board, "N"));
    assertEquals(2, audit.a().transitions());
    assertEquals(2, audit.a().viaTransitions());
    assertEquals(0, audit.a().pinTransitions());
    assertTrue(audit.a().steps().stream().anyMatch(step -> step.kind().equals("pad")));
    double expected =
        1000 + Math.hypot(180, 20) + Math.hypot(420, 420) + 4400 + Math.hypot(500, 440) + 500;
    assertEquals(expected, audit.a().planarLength(), 1e-7);
  }

  @Test
  void viaBoundingBoxCannotExcuseAnOutsideCopperShortcut() {
    var board = splitViaNeck(false);
    assertThrows(
        IllegalStateException.class,
        () -> PairBranchPaths.inspectPair(board, net(board, "P"), net(board, "N")));
  }

  @Test
  void sameNetCopperShortcutCannotCountAsLongerPhysicalPath() {
    var board = fixture(false);
    trace(board, "P", 1, 8000, 5000, 9000, 4000);
    assertThrows(IllegalStateException.class, () -> PairBranchPaths.inspect(board, model(board)));
  }
}
