package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.items.Via;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.io.BoardReadResult;
import app.freerouting.io.specctra.DsnReader;
import app.freerouting.settings.RouterSettings;
import app.freerouting.settings.SettingsMerger;
import app.freerouting.settings.sources.CliSettings;
import app.freerouting.settings.sources.DefaultSettings;
import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/** Joint search uses the whole ribbon, and a failed P/N commit cannot leave a half pair. */
class PairJointRouterTest {
  private static final String DSN =
      """
      (pcb joint (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 20000 10000)) (via V)
          (rule (width 200) (clearance 100)))
        (placement (component C (place L 2000 5000 front 0) (place R 18000 5000 front 0)))
        (library (image C (pin S 1 0 250) (pin S 2 0 -250))
          (padstack S (shape (circle top 250)))
          (padstack V (shape (circle top 600)) (shape (circle bottom 600)) (attach off)))
        (network (net P (pins L-1 R-1)) (net N (pins L-2 R-2))
          (pair USB (nets P N) (gap 100) (max_skew 200))))
      """;

  static RoutingBoard board(String dsn) {
    BoardReadResult read =
        DsnReader.readBoard(
            new ByteArrayInputStream(dsn.getBytes(StandardCharsets.UTF_8)), null, null);
    assertInstanceOf(BoardReadResult.Success.class, read);
    return (RoutingBoard) ((BoardReadResult.Success) read).board();
  }

  static RouterSettings settings(String... extra) {
    List<String> args =
        new ArrayList<>(
            List.of(
                "--router.autorouter.pair_joint_route=true",
                "--router.autorouter.pair_joint_timeout_ms=10000"));
    args.addAll(List.of(extra));
    return new SettingsMerger(new DefaultSettings(), new CliSettings(args.toArray(String[]::new)))
        .merge();
  }

  private static List<PolylineTrace> traces(RoutingBoard board) {
    return board.getItems().stream()
        .filter(i -> i instanceof PolylineTrace)
        .map(i -> (PolylineTrace) i)
        .toList();
  }

  private static Pin pin(RoutingBoard b, String component, int net) {
    return b.getPins().stream()
        .filter(
            p -> p.containsNet(net) && component.equals(b.components.get(p.getComponentId()).name))
        .findFirst()
        .orElseThrow();
  }

  @Test
  void disabledByDefaultDoesNothing() {
    RoutingBoard b = board(DSN);
    int count = b.getItems().size();
    RouterSettings s =
        new SettingsMerger(new DefaultSettings(), new CliSettings(new String[0])).merge();
    assertNull(PairJointRouter.apply(b, s, new ArrayList<>()));
    assertEquals(count, b.getItems().size());
    assertTrue(traces(b).isEmpty());
  }

  @Test
  void disabledSignalLayersAreNotUsedByJointSearch() {
    RoutingBoard board = board(DSN);
    RouterSettings settings = settings();
    settings.setLayerCount(board.getLayerCount());
    settings.setLayerActive(0, false);
    settings.setLayerActive(1, false);
    String log = PairJointRouter.apply(board, settings, new ArrayList<>());
    assertTrue(log.contains("0 routed, 1 failed"), log);
    assertTrue(traces(board).isEmpty());
  }

  @Test
  void preferredTrunkLayerKeepsSourcePadEscapesEnabled() {
    RoutingBoard board = board(DSN);
    RouterSettings settings = settings();
    var rule = PairRules.resolve(board, settings).getFirst();
    var result = PairJointRouter.route(board, settings, rule, new ArrayList<>(), () -> false, 1);
    assertTrue(result.routed(), result.reason());
    assertEquals(1, result.layer());
    assertEquals(2, result.viaPairs());
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }

  @Test
  void straightPairIsOneJointSearchAndBothNetsAreConnected() {
    RoutingBoard b = board(DSN);
    List<Integer> ids = new ArrayList<>();
    String log = PairJointRouter.apply(b, settings(), ids);
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertEquals(2, traces(b).size());
    assertEquals(2, ids.size());
    assertEquals(0, new DesignRulesChecker(b, null).getIncompleteCount());
    for (PolylineTrace trace : traces(b)) {
      assertEquals(FixedState.USER_FIXED, trace.getFixedState());
      assertEquals(0, trace.clearanceViolationCount());
    }
    assertNotNull(PairJointRouter.release(b, ids));
    for (PolylineTrace trace : traces(b)) {
      assertEquals(FixedState.UNFIXED, trace.getFixedState());
    }
  }

  private static String asymmetricPair() {
    return DSN.replace(
            "(component C (place L 2000 5000 front 0) (place R 18000 5000 front 0))",
            "(component C (place L 2000 5000 front 0)) (component D (place R 17000 5000 front 0))")
        .replace("(library ", "(library (image D (pin S 1 0 250) (pin S 2 1000 -250)) ")
        .replace("(max_skew 200)", "(max_skew 127)");
  }

  @Test
  void earlyMatchingPassesActualPathsBeforeFixingThePairForLaterNets() {
    var board = board(asymmetricPair());
    var settings = settings();
    List<Integer> ids = new ArrayList<>();
    String log = PairJointRouter.apply(board, settings, ids);
    assertTrue(log.contains("1 routed, 0 failed"), log);
    var rule = PairRules.resolve(board, settings).getFirst();
    var audit = PairBranchPaths.inspectPair(board, rule.a(), rule.b());
    assertTrue(Math.abs(audit.skew()) <= rule.skewTarget(), log);
    assertTrue(audit.matchingTransitions());
    assertTrue(
        board.getItems().stream()
            .filter(item -> ids.contains(item.getId()))
            .allMatch(item -> item.getFixedState() == FixedState.USER_FIXED));
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }

  @Test
  void impossibleEarlyMatchRollsBackTheCompleteGeometricallyRoutedPair() {
    var board = board(asymmetricPair());
    var settings =
        settings("--router.meander_min_amplitude_mm=25", "--router.meander_max_amplitude_mm=25");
    List<Integer> ids = new ArrayList<>();
    int before = board.getItems().size();
    String log = PairJointRouter.apply(board, settings, ids);
    assertTrue(log.contains("0 routed, 1 failed"), log);
    assertTrue(log.contains("early physical path matching rejected"), log);
    assertEquals(before, board.getItems().size());
    assertTrue(ids.isEmpty());
    assertTrue(board.getTraces().isEmpty());
    assertTrue(board.getVias().isEmpty());
  }

  @Test
  void translatingTheWholeDesignPreservesTheJointCorridor() {
    RoutingBoard original = board(DSN);
    RoutingBoard shifted =
        board(
            DSN.replace("pcb 0 0 20000 10000", "pcb 37 61 20037 10061")
                .replace("L 2000 5000", "L 2037 5061")
                .replace("R 18000 5000", "R 18037 5061"));
    String a = PairJointRouter.apply(original, settings(), new ArrayList<>());
    String b = PairJointRouter.apply(shifted, settings(), new ArrayList<>());
    assertTrue(a.contains("1 routed, 0 failed"), a);
    assertTrue(b.contains("1 routed, 0 failed"), b);
    List<PolylineTrace> ta = traces(original);
    List<PolylineTrace> tb = traces(shifted);
    assertEquals(ta.size(), tb.size());
    for (int i = 0; i < ta.size(); i++) {
      var pa = ta.get(i).polyline().corners();
      var pb = tb.get(i).polyline().corners();
      assertEquals(pa.length, pb.length);
      for (int j = 0; j < pa.length; j++) {
        assertEquals(pa[j].toFloat().x + 37, pb[j].toFloat().x, 1e-6);
        assertEquals(pa[j].toFloat().y + 61, pb[j].toFloat().y, 1e-6);
      }
    }
    assertEquals(0, new DesignRulesChecker(shifted, null).getAllClearanceViolations().size());
  }

  @Test
  void bothLegsDetourAroundAnObstacleInTheSameSearch() {
    String obstacle =
        DSN.replace("(placement ", "(placement (component K (place X 10000 5000 front 0)) ")
            .replace(
                "(library ",
                "(library (image K (pin O 1 0 0)) "
                    + "(padstack O (shape (rect top -1000 -1200 1000 1200))) ");
    RoutingBoard b = board(obstacle);
    String log = PairJointRouter.apply(b, settings(), new ArrayList<>());
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertEquals(0, new DesignRulesChecker(b, null).getIncompleteCount());
    assertEquals(2, traces(b).size());
    for (PolylineTrace trace : traces(b)) {
      assertTrue(trace.polyline().cornerCount() > 2);
      assertEquals(0, trace.clearanceViolationCount());
    }
    assertTrue(
        PairJointRouter.separated(
            traces(b).get(0).polyline().corners(), traces(b).get(1).polyline().corners(), 299));
  }

  @Test
  void rejectedSecondLegRollsBackTheFirstLeg() {
    RoutingBoard b = board(DSN);
    RouterSettings s = settings();
    PairRules.PairRule pair = PairRules.resolve(b, s).get(0);
    Point a0 = pin(b, "L", pair.a()).getCenter();
    Point a1 = pin(b, "R", pair.a()).getCenter();
    Point b0 = pin(b, "L", pair.b()).getCenter();
    Point b1 = pin(b, "R", pair.b()).getCenter();
    final int before = b.getItems().size();
    List<Integer> ids = new ArrayList<>();
    int width = b.rules.nets.get(pair.a()).getNetClass().getTraceHalfWidth(0);
    IntPoint crossing =
        new IntPoint(
            (int) Math.round((a0.toFloat().x + a1.toFloat().x) / 2),
            (int) Math.round((a0.toFloat().y + a1.toFloat().y) / 2));
    boolean ok =
        PairJointRouter.commit(
            b, pair, 0, width, width, new Point[] {a0, a1}, new Point[] {b0, crossing, b1}, ids);
    assertFalse(ok);
    assertTrue(ids.isEmpty());
    assertEquals(before, b.getItems().size());
    assertTrue(traces(b).isEmpty());
    assertEquals(2, new DesignRulesChecker(b, null).getIncompleteCount());
  }

  private static String connectorBranchDsn() {
    return DSN.replace(
            "(component C (place L 2000 5000 front 0) (place R 18000 5000 front 0))",
            "(component D (place L 2000 5000 front 0)) (component C (place R 18000 5000 front 0))")
        .replace(
            "(library ",
            "(library (image D (pin S 1 0 250) (pin S 2 0 -250)"
                + " (pin S 3 -800 250) (pin S 4 -800 -250)) ")
        .replace("(pins L-1 R-1)", "(pins L-1 L-3 R-1)")
        .replace("(pins L-2 R-2)", "(pins L-2 L-4 R-2)");
  }

  @Test
  void duplicatedConnectorPinsUsePairedLocalBranchAndOneJointTrunk() {
    RoutingBoard b = board(connectorBranchDsn());
    String log = PairJointRouter.apply(b, settings(), new ArrayList<>());
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertTrue(log.contains("paired connector branch"), log);
    assertEquals(0, new DesignRulesChecker(b, null).getIncompleteCount());
    assertEquals(0, new DesignRulesChecker(b, null).getAllClearanceViolations().size());
  }

  @Test
  void mirroredConnectorStitchesCannotAcceptAnUnbalancedPhysicalBranch() {
    RoutingBoard b =
        board(
            connectorBranchDsn()
                .replace("3 -800 250", "3 -800 -250")
                .replace("4 -800 -250", "4 -800 250"));
    var s = settings();
    var rule = PairRules.resolve(b, s).get(0);
    List<Pin> a =
        b.getPins().stream()
            .filter(
                p ->
                    p.containsNet(rule.a())
                        && b.components.get(p.getComponentId()).name.equals("L"))
            .sorted(java.util.Comparator.comparingDouble(p -> p.getCenter().toFloat().x))
            .toList();
    List<Pin> n =
        b.getPins().stream()
            .filter(
                p ->
                    p.containsNet(rule.b())
                        && b.components.get(p.getComponentId()).name.equals("L"))
            .sorted(java.util.Comparator.comparingDouble(p -> p.getCenter().toFloat().x))
            .toList();
    var result =
        PairJointRouter.stitchConnectorPins(
            b,
            s,
            rule,
            new PairJointRouter.End(a.get(0), n.get(0)),
            new PairJointRouter.End(a.get(1), n.get(1)),
            new ArrayList<>(),
            () -> false,
            System.nanoTime() + 5_000_000_000L,
            0);
    assertFalse(result.routed(), result.reason());
    assertTrue(result.reason().contains("cannot balance"), result.reason());
    assertEquals(4, new DesignRulesChecker(b, null).getIncompleteCount());
    assertEquals(0, new DesignRulesChecker(b, null).getAllClearanceViolations().size());
    assertTrue(traces(b).isEmpty(), "a rejected asymmetric branch must roll back both legs");
  }

  @Test
  void matchingKeepsTheAuditedConnectorBranchFixedButReleasesItsTrunk() {
    RoutingBoard b = board(connectorBranchDsn());
    List<Integer> ids = new ArrayList<>();
    List<Integer> protectedIds = new ArrayList<>();
    String log = PairJointRouter.apply(b, settings(), ids, protectedIds, () -> false);
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertFalse(protectedIds.isEmpty());
    PairJointRouter.releaseForMatching(b, ids, protectedIds);
    for (var trace : traces(b)) {
      assertEquals(
          protectedIds.contains(trace.getId()) ? FixedState.USER_FIXED : FixedState.UNFIXED,
          trace.getFixedState());
    }
    PairJointRouter.release(b, ids);
    assertTrue(traces(b).stream().noneMatch(t -> t.isUserFixed()));
  }

  @Test
  void flattenedDsnStillRecognisesTheSeparatedTwoPinConnectorCluster() {
    String flat =
        connectorBranchDsn()
            .replace(
                "(component D (place L 2000 5000 front 0)) (component C (place R 18000 5000 front"
                    + " 0))",
                "(component D (place L 2000 5000 front 0))")
            .replace(
                "(pin S 4 -800 -250))",
                "(pin S 4 -800 -250)" + " (pin S 5 16000 250) (pin S 6 16000 -250))")
            .replace("L-1 L-3 R-1", "L-1 L-3 L-5")
            .replace("L-2 L-4 R-2", "L-2 L-4 L-6");
    RoutingBoard b = board(flat);
    String log = PairJointRouter.apply(b, settings(), new ArrayList<>());
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertTrue(log.contains("paired connector branch"), log);
    assertEquals(0, new DesignRulesChecker(b, null).getIncompleteCount());
    assertEquals(0, new DesignRulesChecker(b, null).getAllClearanceViolations().size());
  }

  @Test
  void connectorBranchAndTrunkRollbackTogetherWhenTheTrunkIsBlocked() {
    String wall =
        connectorBranchDsn()
            .replace("(placement ", "(placement (component K (place X 10000 5000 front 0)) ")
            .replace(
                "(library ",
                "(library (image K (pin O 1 0 0)) "
                    + "(padstack O (shape (rect top -400 -5000 400 5000))"
                    + " (shape (rect bottom -400 -5000 400 5000))) ");
    RoutingBoard b = board(wall);
    final int before = b.getItems().size();
    List<Integer> ids = new ArrayList<>();
    String log =
        PairJointRouter.apply(
            b, settings("--router.autorouter.pair_joint_max_expansions=200"), ids);
    assertTrue(log.contains("0 routed, 1 failed"), log);
    assertTrue(log.contains("connector trunk"), log);
    assertTrue(ids.isEmpty());
    assertTrue(traces(b).isEmpty());
    assertEquals(before, b.getItems().size());
    assertEquals(4, new DesignRulesChecker(b, null).getIncompleteCount());
  }

  @Test
  void probingCandidatesPreservesTheCallersUndoSnapshot() {
    RoutingBoard b = board(DSN);
    final int before = b.getItems().size();
    b.generateSnapshot();
    String log = PairJointRouter.apply(b, settings(), new ArrayList<>());
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertTrue(b.undo(null));
    assertEquals(before, b.getItems().size());
    assertTrue(traces(b).isEmpty());
  }

  @Test
  void threePinBranchIsReportedAsUnsupportedNotAsJointSuccess() {
    String multi =
        DSN.replace(
                "(place R 18000 5000 front 0)",
                "(place R 18000 5000 front 0) (place T 10000 8000 front 0)")
            .replace("(net P (pins L-1 R-1))", "(net P (pins L-1 R-1 T-1))");
    RoutingBoard b = board(multi);
    String log = PairJointRouter.apply(b, settings(), new ArrayList<>());
    assertTrue(log.contains("unsupported endpoint count"), log);
    assertTrue(log.contains("0 routed"), log);
    assertTrue(traces(b).isEmpty());
  }

  @Test
  void cancellationAndExpansionBudgetAreBoundedAndLeaveNoHalfPair() {
    RoutingBoard b = board(DSN);
    String stopped = PairJointRouter.apply(b, settings(), new ArrayList<>(), () -> true);
    assertTrue(stopped.contains("stopped before search"), stopped);
    assertTrue(traces(b).isEmpty());
    String limited =
        PairJointRouter.apply(
            b, settings("--router.autorouter.pair_joint_max_expansions=1"), new ArrayList<>());
    assertTrue(limited.contains("expansion limit"), limited);
    assertTrue(traces(b).isEmpty());
  }

  @Test
  void blockedTopLayerUsesSymmetricPairedViasAndOneBottomRibbon() {
    String wall =
        DSN.replace("(placement ", "(placement (component K (place X 10000 5000 front 0)) ")
            .replace(
                "(library ",
                "(library (image K (pin O 1 0 0)) "
                    + "(padstack O (shape (rect top -400 -5000 400 5000))) ");
    RoutingBoard b = board(wall);
    List<Integer> ids = new ArrayList<>();
    String log = PairJointRouter.apply(b, settings(), ids);
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertTrue(log.contains("2 via pairs"), log);
    List<Via> vias = b.getItems().stream().filter(i -> i instanceof Via).map(i -> (Via) i).toList();
    assertEquals(4, vias.size());
    var pair = PairRules.resolve(b, settings()).get(0);
    assertEquals(2, vias.stream().filter(v -> v.containsNet(pair.a())).count());
    assertEquals(2, vias.stream().filter(v -> v.containsNet(pair.b())).count());
    assertEquals(0, new DesignRulesChecker(b, null).getIncompleteCount());
    assertEquals(0, new DesignRulesChecker(b, null).getAllClearanceViolations().size());
  }

  @Test
  void differentPinLayersUseOneMatchedPairOfVias() {
    RoutingBoard b =
        board(DSN.replace("(place R 18000 5000 front 0)", "(place R 18000 5000 back 0)"));
    String log = PairJointRouter.apply(b, settings(), new ArrayList<>());
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertTrue(log.contains("1 via pairs"), log);
    assertEquals(2, b.getItems().stream().filter(i -> i instanceof Via).count());
    assertEquals(0, new DesignRulesChecker(b, null).getIncompleteCount());
    assertEquals(0, new DesignRulesChecker(b, null).getAllClearanceViolations().size());
  }

  @Test
  void explicitBoundedBreakoutRestoresTheFullWidthCoupledTrunk() {
    String dense =
        DSN.replace("(width 200)", "(width 400)")
            .replace("1 0 250", "1 0 150")
            .replace("2 0 -250", "2 0 -150")
            .replace("(circle top 250)", "(circle top 150)");
    RoutingBoard disabled = board(dense);
    String off = PairJointRouter.apply(disabled, settings(), new ArrayList<>());
    assertTrue(off.contains("0 routed"), off);
    assertTrue(traces(disabled).isEmpty());

    RoutingBoard b = board(dense);
    String log =
        PairJointRouter.apply(
            b,
            settings(
                "--router.autorouter.pair_joint_breakout_width_mm=0.127",
                "--router.autorouter.pair_joint_breakout_max_mm=0.8"),
            new ArrayList<>());
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertTrue(log.contains("4 breakout paths"), log);
    double perMm =
        b.communication.physicalToBoard(1, app.freerouting.board.model.structure.Unit.MM);
    long thin = 0;
    long wide = 0;
    for (PolylineTrace trace : traces(b)) {
      double widthMm = 2 * trace.getHalfWidth() / perMm;
      if (widthMm < .2) {
        thin++;
        assertTrue(widthMm >= .127 && widthMm <= .129);
        assertTrue(trace.getLength() / perMm <= .8);
      } else {
        wide++;
        assertEquals(.4, widthMm, .002);
      }
    }
    assertEquals(4, thin);
    assertEquals(2, wide);
    assertEquals(0, new DesignRulesChecker(b, null).getIncompleteCount());
    assertEquals(0, new DesignRulesChecker(b, null).getAllClearanceViolations().size());

    RoutingBoard tooShort = board(dense);
    String limited =
        PairJointRouter.apply(
            tooShort,
            settings(
                "--router.autorouter.pair_joint_breakout_width_mm=0.127",
                "--router.autorouter.pair_joint_breakout_max_mm=0.1"),
            new ArrayList<>());
    assertTrue(limited.contains("0 routed"), limited);
    assertTrue(traces(tooShort).isEmpty());
  }

  @Test
  void diagonalOffsetAndFanoutKeepTheSameEndpoints() {
    Point[] centre = {new IntPoint(0, 0), new IntPoint(2000, 2000), new IntPoint(5000, 2000)};
    Point[] left = PairJointRouter.offset(centre, 151);
    Point[] right = PairJointRouter.offset(centre, -151);
    assertEquals(PairJointRouter.offsetPoint(new IntPoint(0, 0), 1, 151), left[0]);
    assertEquals(
        PairJointRouter.offsetPoint(new IntPoint(5000, 2000), 0, 151), left[left.length - 1]);
    assertTrue(PairJointRouter.separated(left, right, 302));
    Point[] fan =
        PairJointRouter.fanout(
            new IntPoint(-1000, -1000), PairJointRouter.offsetPoint(new IntPoint(0, 0), 1, 151), 1);
    assertNotNull(fan);
    assertEquals(new IntPoint(-1000, -1000), fan[0]);
    assertEquals(left[0], fan[fan.length - 1]);
  }

  @Test
  void rotatedFortyFiveDegreePadsUseDiagonalEscapes() {
    RoutingBoard b =
        board(
            DSN.replace("(place L 2000 5000 front 0)", "(place L 4000 3000 front 45)")
                .replace("(place R 18000 5000 front 0)", "(place R 16000 7000 front 45)"));
    String log = PairJointRouter.apply(b, settings(), new ArrayList<>());
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertEquals(0, new DesignRulesChecker(b, null).getIncompleteCount());
    for (PolylineTrace trace : traces(b)) {
      assertEquals(0, trace.clearanceViolationCount());
    }
  }
}
