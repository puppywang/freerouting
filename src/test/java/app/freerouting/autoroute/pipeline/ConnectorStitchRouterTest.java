package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.items.Trace;
import app.freerouting.board.model.items.Via;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.settings.RouterSettings;
import org.junit.jupiter.api.Test;

/** Real connector spacing: mirrored SMD and through-hole rows must not force a long local loop. */
class ConnectorStitchRouterTest {
  private static String fixture(int rotation, boolean revised, int viaDiameter) {
    int halfPad = revised ? 450 : 625;
    int holeDiameter = revised ? 580 : 600;
    int rowOffset = revised ? -1209 : -1325;
    return """
    (pcb connector (resolution um 1) (unit um)
      (structure (layer top (type signal)) (layer bottom (type signal))
        (boundary (rect pcb 0 0 20000 20000)) (via V)
        (rule (width 242) (clearance 154)))
      (placement (component C (place USB 10000 10000 front %d)))
      (library
        (image C
          (pin S A6 0 0) (pin S A7 0 500)
          (pin H B6 %d 650) (pin H B7 %d -150)
          (pin S A5 0 -500) (pin S A8 0 1000)
          (pin H B9 %d -950) (pin H B4 %d 1450))
        (padstack S (shape (rect top %d -137 %d 137)))
        (padstack H (shape (circle top %d)) (shape (circle bottom %d)))
        (padstack V (shape (circle top %d)) (shape (circle bottom %d)) (attach off)))
      (network (net P (pins USB-A6 USB-B6)) (net N (pins USB-A7 USB-B7))
        (pair USB2 (nets P N) (gap 154) (max_skew 254))))
    """
        .formatted(
            rotation,
            rowOffset,
            rowOffset,
            rowOffset,
            rowOffset,
            -halfPad,
            halfPad,
            holeDiameter,
            holeDiameter,
            viaDiameter,
            viaDiameter);
  }

  private static Pin endpoint(RoutingBoard board, int net, boolean throughHole) {
    return board.getPins().stream()
        .filter(p -> p.containsNet(net) && (p.firstLayer() != p.lastLayer()) == throughHole)
        .findFirst()
        .orElseThrow();
  }

  private static void connectsBothLegs(int rotation, boolean revised, int viaDiameter) {
    RoutingBoard board = PairJointRouterTest.board(fixture(rotation, revised, viaDiameter));
    RouterSettings settings = PairJointRouterTest.settings();
    settings.setLayerCount(board.getLayerCount());
    board.rules.setMinAllowedTraceHalfWidth(64);
    for (String name : new String[] {"P", "N"}) {
      int net = board.rules.nets.get(name, 1).netNumber;
      Pin source = endpoint(board, net, false);
      Pin target = endpoint(board, net, true);
      assertTrue(
          ConnectorStitchRouter.route(board, settings, source, target, net, 4000, () -> false),
          name + " rotation " + rotation + " revised " + revised);
      double length =
          board.getConnectableItems(net).stream()
              .filter(i -> i instanceof Trace)
              .mapToDouble(i -> ((Trace) i).getLength())
              .sum();
      assertTrue(length <= 4000, "local stitch length " + length);
    }
    assertTrue(board.getItems().stream().anyMatch(i -> i instanceof Via));
    assertEquals(0, new DesignRulesChecker(board, null).getIncompleteCount());
    assertEquals(0, new DesignRulesChecker(board, null).getAllClearanceViolations().size());
    for (var item : board.getItems()) {
      if (item instanceof Trace trace) {
        assertEquals(121, trace.getHalfWidth());
      }
    }
  }

  @Test
  void originalMirroredConnectorUsesShortStitchesAtQuarterTurns() {
    connectsBothLegs(0, false, 458);
    connectsBothLegs(90, false, 458);
  }

  @Test
  void revisedConnectorUsesItsActualLargerViaGeometry() {
    connectsBothLegs(0, true, 610);
    connectsBothLegs(90, true, 610);
  }

  @Test
  void smallerViaCannotOverlapItsOwnSmdPadWhenAttachIsOff() {
    connectsBothLegs(0, true, 458);
  }

  @Test
  void tooShortOrDisabledLayerCannotLeaveCopper() {
    RoutingBoard board = PairJointRouterTest.board(fixture(0, false, 458));
    RouterSettings settings = PairJointRouterTest.settings();
    settings.setLayerCount(board.getLayerCount());
    int net = board.rules.nets.get("P", 1).netNumber;
    Pin source = endpoint(board, net, false);
    Pin target = endpoint(board, net, true);
    int before = board.getItems().size();
    assertFalse(
        ConnectorStitchRouter.route(board, settings, source, target, net, 100, () -> false));
    assertEquals(before, board.getItems().size());
    settings.setLayerActive(0, false);
    settings.setLayerActive(1, false);
    assertFalse(
        ConnectorStitchRouter.route(board, settings, source, target, net, 4000, () -> false));
    assertEquals(before, board.getItems().size());
  }
}
