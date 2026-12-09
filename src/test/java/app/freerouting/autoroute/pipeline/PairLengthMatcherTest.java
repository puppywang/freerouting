package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.geometry.planar.Polyline;
import app.freerouting.settings.SettingsMerger;
import app.freerouting.settings.sources.DefaultSettings;
import java.util.Comparator;
import org.junit.jupiter.api.Test;

/** Real-board matching must preserve copper separation, even with an unsafe requested amplitude. */
class PairLengthMatcherTest {
  private static final String DSN =
      """
      (pcb trim (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 20000 10000)) (via V)
          (rule (width 200) (clearance 100)))
        (placement (component C (place A 2000 5000 front 0) (place B 18000 5000 front 0)))
        (library (image C (pin S 1 0 0) (pin S 2 -150 -500))
          (padstack S (shape (circle top 250)))
          (padstack V (shape (circle top 600)) (shape (circle bottom 600))))
        (network (net P (pins A-1 B-1)) (net N (pins A-2 B-2))
          (pair USB (nets P N) (gap 100) (max_skew 100))))
      """;

  private static PolylineTrace insert(
      app.freerouting.board.facade.RoutingBoard board,
      int net,
      int width,
      FixedState fixed,
      app.freerouting.geometry.planar.Point... corners) {
    return board.insertTraceWithoutCleaning(
        new Polyline(corners),
        0,
        width,
        new int[] {net},
        board.rules.nets.get(net).getNetClass().getTraceClearanceClass(),
        fixed);
  }

  @Test
  void failedLowBumpsRetryTheOriginalStraightIntervalAtAllowedFullHeight() {
    var board =
        PairJointRouterTest.board(
            """
            (pcb retry (resolution um 1) (unit um)
              (structure (layer top (type signal)) (layer bottom (type signal))
                (boundary (rect pcb 0 0 14000 10000)) (via V)
                (rule (width 240) (clearance 150)))
              (placement (component C (place C 0 0 front 0)))
              (library (image C (pin S PA 2000 2000) (pin S PB 10000 6700)
                (pin S NA 2300 1700) (pin S NB 10020 6285))
                (padstack S (shape (circle top 150)))
                (padstack V (shape (circle top 450)) (shape (circle bottom 450))))
              (network (net P (pins C-PA C-PB)) (net N (pins C-NA C-NB))
                (pair USB (nets P N) (gap 150) (max_skew 127))))
            """);
    var settings = new SettingsMerger(new DefaultSettings()).merge();
    var shortTrace =
        insert(
            board,
            1,
            120,
            FixedState.UNFIXED,
            new app.freerouting.geometry.planar.IntPoint(2000, 2000),
            new app.freerouting.geometry.planar.IntPoint(6700, 6700));
    var fixedTail =
        insert(
            board,
            1,
            120,
            FixedState.USER_FIXED,
            new app.freerouting.geometry.planar.IntPoint(6700, 6700),
            new app.freerouting.geometry.planar.IntPoint(10000, 6700));
    var originalTail = fixedTail.polyline();
    insert(
        board,
        2,
        120,
        FixedState.USER_FIXED,
        new app.freerouting.geometry.planar.IntPoint(2300, 1700),
        new app.freerouting.geometry.planar.IntPoint(6885, 6285),
        new app.freerouting.geometry.planar.IntPoint(7185, 6285),
        new app.freerouting.geometry.planar.IntPoint(7185, 5385),
        new app.freerouting.geometry.planar.IntPoint(9520, 5385),
        new app.freerouting.geometry.planar.IntPoint(9520, 6285),
        new app.freerouting.geometry.planar.IntPoint(10020, 6285));
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
    var rule = PairRules.resolve(board, settings).getFirst();
    assertTrue(Math.abs(PairBranchPaths.inspectPair(board, rule.a(), rule.b()).skew()) > 1400);
    String log = PairLengthMatcher.applyJointPair(board, settings, rule, null, () -> false);
    assertTrue(log.contains("trapezoid retry"), log);
    assertTrue(Math.abs(PairBranchPaths.inspectPair(board, rule.a(), rule.b()).skew()) <= 127, log);
    assertTrue(MeanderGeometry.copperSeparated(shortTrace.polyline().corners(), 390));
    org.junit.jupiter.api.Assertions.assertEquals(originalTail, fixedTail.polyline());
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }

  @Test
  void earlyCompensationCannotHideLengthInsideTheSameRoundPad() {
    var board =
        PairJointRouterTest.board(
            """
            (pcb pad (resolution um 1) (unit um)
              (structure (layer top (type signal)) (layer bottom (type signal))
                (boundary (rect pcb 0 0 20000 10000)) (via V)
                (rule (width 200) (clearance 100)))
              (placement (component C (place C 0 0 front 0)))
              (library (image C (pin H PA 2000 5000) (pin H PB 18000 5000)
                (pin S NA 1850 3500) (pin S NB 17850 3500))
                (padstack H (shape (circle top 2000)))
                (padstack S (shape (circle top 250)))
                (padstack V (shape (circle top 450)) (shape (circle bottom 450))))
              (network (net P (pins C-PA C-PB)) (net N (pins C-NA C-NB))
                (pair USB (nets P N) (gap 100) (max_skew 100))))
            """);
    var settings = new SettingsMerger(new DefaultSettings()).merge();
    var shorter =
        insert(
            board,
            1,
            100,
            FixedState.UNFIXED,
            new app.freerouting.geometry.planar.IntPoint(2000, 5000),
            new app.freerouting.geometry.planar.IntPoint(18000, 5000));
    insert(
        board,
        2,
        100,
        FixedState.USER_FIXED,
        new app.freerouting.geometry.planar.IntPoint(1850, 3500),
        new app.freerouting.geometry.planar.IntPoint(2350, 3000),
        new app.freerouting.geometry.planar.IntPoint(17350, 3000),
        new app.freerouting.geometry.planar.IntPoint(17850, 3500));
    var rule = PairRules.resolve(board, settings).getFirst();
    assertNotNull(PairLengthMatcher.applyJointPair(board, settings, rule, null, () -> false));
    assertTrue(Math.abs(PairBranchPaths.inspectPair(board, rule.a(), rule.b()).skew()) <= 100);
    var corners = shorter.polyline().corners();
    assertTrue(corners.length > 2);
    for (var pin : board.getPins()) {
      if (!pin.containsNet(1)) {
        continue;
      }
      for (int i = 1; i + 2 < corners.length; i++) {
        assertTrue(
            MeanderGeometry.pointSegment(
                    pin.getCenter().toFloat(), corners[i].toFloat(), corners[i + 1].toFloat())
                > 1100,
            "the added compensation must be outside the round pad plus trace half-width");
      }
    }
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }

  @Test
  void smallRequestedAmplitudeCannotCreateShuntedLength() {
    var board = PairJointRouterTest.board(DSN);
    var settings = new SettingsMerger(new DefaultSettings()).merge();
    settings.meanderMinAmplitudeMm = 0.05;
    PolylineTrace[] traces = new PolylineTrace[2];
    for (int net = 1; net <= 2; net++) {
      final int number = net;
      var pins =
          board.getPins().stream()
              .filter(pin -> pin.containsNet(number))
              .sorted(Comparator.comparingDouble(pin -> pin.getCenter().toFloat().x))
              .toList();
      var start = pins.getFirst().getCenter();
      var end = pins.getLast().getCenter();
      if (net == 2) {
        // A simple dogleg makes the second leg longer without changing either real endpoint.
        var a = start.toFloat().round();
        var b = end.toFloat().round();
        traces[net - 1] =
            board.insertTraceWithoutCleaning(
                new Polyline(
                    new app.freerouting.geometry.planar.Point[] {
                      a,
                      new app.freerouting.geometry.planar.IntPoint(a.x + 500, a.y - 500),
                      new app.freerouting.geometry.planar.IntPoint(b.x - 500, b.y - 500),
                      b
                    }),
                0,
                100,
                new int[] {net},
                1,
                FixedState.UNFIXED);
      } else {
        traces[net - 1] =
            board.insertTraceWithoutCleaning(
                new Polyline(new app.freerouting.geometry.planar.Point[] {start, end}),
                0,
                100,
                new int[] {net},
                1,
                FixedState.UNFIXED);
      }
    }
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
    assertNotNull(PairLengthMatcher.apply(board, settings));
    assertTrue(
        Math.abs(traces[0].getLength() - traces[1].getLength()) <= 100,
        "The physical trim must satisfy the declared 100 um skew");
    for (PolylineTrace trace : traces) {
      assertTrue(MeanderGeometry.copperSeparated(trace.polyline().corners(), 300));
    }
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }
}
