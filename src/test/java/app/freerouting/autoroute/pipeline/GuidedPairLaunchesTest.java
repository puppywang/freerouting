package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.board.model.items.Trace;
import app.freerouting.board.model.items.Via;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.settings.PairJointEndpointGuide;
import app.freerouting.settings.RouterSettings;
import com.google.gson.Gson;
import java.util.ArrayList;
import org.junit.jupiter.api.Test;

class GuidedPairLaunchesTest {
  private static final String DSN =
      """
      (pcb guide (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 20000 10000)) (via V)
          (rule (width 200) (clearance 100)))
        (placement (component C (place L 2000 5000 front 0) (place R 18000 5000 front 0)))
        (library (image C (pin S 1 0 400) (pin S 2 0 -400))
          (padstack S (shape (circle top 300)))
          (padstack V (shape (circle top 400)) (shape (circle bottom 400)) (attach off)))
        (network (net P (pins L-1 R-1)) (net N (pins L-2 R-2))
          (pair pair (nets P N) (gap 100) (max_skew 100))))
      """;

  private static RouterSettings settings() {
    RouterSettings settings = PairJointRouterTest.settings();
    settings.autorouter.pairJointEndpointGuides =
        new Gson()
            .fromJson(
                """
                [{"direction":0,"max_length_mm":4.0,"legs":[
                  {"net":"P","component":"L","pin":"1",
                   "segments":[{"layer":"top","points_mm":[[2,5.4],[1,5.4]]},
                     {"layer":"bottom","points_mm":[[1,5.4],[2,5.4],[2.25,5.15],[3,5.15]]}],
                   "via":{"padstack":"V","point_mm":[1,5.4]}},
                  {"net":"N","component":"L","pin":"2",
                   "segments":[{"layer":"top","points_mm":[[2,4.6],[1,4.6]]},
                     {"layer":"bottom","points_mm":[[1,4.6],[2,4.6],[2.25,4.85],[3,4.85]]}],
                   "via":{"padstack":"V","point_mm":[1,4.6]}}
                ]}]
                """,
                PairJointEndpointGuide[].class);
    return settings;
  }

  private static RouterSettings cliGuides(RouterSettings source) {
    return PairJointRouterTest.settings(
        "--router.autorouter.pair_joint_endpoint_guides_json="
            + new Gson().toJson(source.autorouter.pairJointEndpointGuides));
  }

  @Test
  void cliJsonSurvivesSettingsMergeWithNestedPointsAndInheritedReferenceViaFields() {
    final var board =
        PairJointRouterTest.board(
            DSN.replace("(image C", "(image C (pin S G 5000 -4000)")
                .replace("(network", "(network (net GND (pins L-G))"));
    final var source = settings();
    var reference = new PairJointEndpointGuide.ReferenceVia();
    reference.net = "GND";
    reference.padstack = "V";
    reference.pointMm = new double[] {1, 8};
    source.autorouter.pairJointEndpointGuides[0].referenceVias =
        new PairJointEndpointGuide.ReferenceVia[] {reference};
    var fromCli = cliGuides(source);
    assertNull(fromCli.autorouter.pairJointEndpointGuides);
    var ids = new ArrayList<Integer>();
    var protectedIds = new ArrayList<Integer>();
    String log = PairJointRouter.apply(board, fromCli, ids, protectedIds, () -> false);
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertTrue(log.contains("validated endpoint guides"), log);
    var returnVia =
        board.getItems().stream()
            .filter(
                i -> i instanceof Via && i.containsNet(board.rules.nets.get("GND", 1).netNumber))
            .map(i -> (Via) i)
            .findFirst()
            .orElseThrow();
    assertEquals("V", returnVia.getPadstack().name);
    assertEquals(
        new IntPoint(
            (int) board.communication.physicalToBoard(1, Unit.MM),
            (int) board.communication.physicalToBoard(8, Unit.MM)),
        returnVia.getCenter());
    assertTrue(ids.contains(returnVia.getId()));
    PairJointRouter.releaseForMatching(board, ids, protectedIds);
    assertTrue(returnVia.isUserFixed());
    assertEquals(5, board.getItems().stream().filter(i -> i instanceof Via).count());
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }

  @Test
  void malformedCliJsonRejectsExplicitGuideWithoutLeavingCopper() {
    for (String json : new String[] {"[{", "null", "{\"legs\":[]}", "[{direction:0}]"}) {
      final var board = PairJointRouterTest.board(DSN);
      var fromCli =
          PairJointRouterTest.settings(
              "--router.autorouter.pair_joint_endpoint_guides_json=" + json);
      int before = board.getItems().size();
      String log = PairJointRouter.apply(board, fromCli, new ArrayList<>());
      assertTrue(log.contains("0 routed, 1 failed"), log);
      assertTrue(log.contains("pair_joint_endpoint_guides_json"), log);
      assertEquals(before, board.getItems().size());
    }
  }

  @Test
  void disabledJointRouteDoesNotDecodeOrApplyCliGuides() {
    final var board = PairJointRouterTest.board(DSN);
    var fromCli =
        PairJointRouterTest.settings(
            "--router.autorouter.pair_joint_route=false",
            "--router.autorouter.pair_joint_endpoint_guides_json=[{");
    int before = board.getItems().size();
    assertNull(PairJointRouter.apply(board, fromCli, new ArrayList<>()));
    assertEquals(before, board.getItems().size());
  }

  @Test
  void ambiguousTypedAndCliGuidesCannotSilentlyOverrideEachOther() {
    final var board = PairJointRouterTest.board(DSN);
    var settings = settings();
    settings.autorouter.pairJointEndpointGuidesJson = "[]";
    int before = board.getItems().size();
    String log = PairJointRouter.apply(board, settings, new ArrayList<>());
    assertTrue(log.contains("0 routed, 1 failed"), log);
    assertTrue(log.contains("not both"), log);
    assertEquals(before, board.getItems().size());
  }

  @Test
  void equalReversingEscapesContinueAsOneJointBottomTrunkAndStayProtected() {
    final var board = PairJointRouterTest.board(DSN);
    var ids = new ArrayList<Integer>();
    var protectedIds = new ArrayList<Integer>();
    String log = PairJointRouter.apply(board, settings(), ids, protectedIds, () -> false);
    assertTrue(log.contains("1 routed, 0 failed"), log);
    assertTrue(log.contains("validated endpoint guides"), log);
    assertEquals(6, protectedIds.size());
    assertEquals(4, board.getItems().stream().filter(i -> i instanceof Via).count());
    assertEquals(0, new DesignRulesChecker(board, null).getIncompleteCount());
    assertEquals(0, new DesignRulesChecker(board, null).getAllClearanceViolations().size());
    PairJointRouter.releaseForMatching(board, ids, protectedIds);
    assertTrue(
        board.getItems().stream()
            .filter(i -> protectedIds.contains(i.getId()))
            .allMatch(i -> i.getFixedState() == FixedState.USER_FIXED));
    assertTrue(board.getItems().stream().anyMatch(i -> i instanceof Trace && !i.isUserFixed()));
  }

  @Test
  void stalePinCoordinatesRejectBothLegsInsteadOfSilentlyIgnoringTheGuide() {
    final var board = PairJointRouterTest.board(DSN);
    final var settings = settings();
    settings.autorouter.pairJointEndpointGuides[0].legs[0].segments[0].pointsMm[0][0] += .1;
    int before = board.getItems().size();
    String log = PairJointRouter.apply(board, settings, new ArrayList<>());
    assertTrue(log.contains("0 routed, 1 failed"), log);
    assertTrue(log.contains("actual pin"), log);
    assertEquals(before, board.getItems().size());
  }

  @Test
  void forbiddenViaPadOverlapCannotBeReplacedByAnUnguidedRoute() {
    final var board =
        PairJointRouterTest.board(
            DSN.replace("(placement ", "(placement (component C (place O 1000 5000 front 0)) "));
    int before = board.getItems().size();
    String log = PairJointRouter.apply(board, settings(), new ArrayList<>());
    assertTrue(log.contains("0 routed, 1 failed"), log);
    assertEquals(before, board.getItems().size());
    assertFalse(board.getItems().stream().anyMatch(i -> i instanceof Via || i instanceof Trace));
  }

  @Test
  void oneLegCannotInventSecondLayerWithoutMatchingVia() {
    final var board = PairJointRouterTest.board(DSN);
    final var settings = settings();
    settings.autorouter.pairJointEndpointGuides[0].legs[0].via = null;
    String log = PairJointRouter.apply(board, settings, new ArrayList<>());
    assertTrue(log.contains("0 routed, 1 failed"), log);
    assertTrue(log.contains("one via"), log);
    assertFalse(board.getItems().stream().anyMatch(i -> i instanceof Via || i instanceof Trace));
  }

  @Test
  void referenceViaIsPartOfTheSamePhysicalTransaction() {
    final var board =
        PairJointRouterTest.board(
            DSN.replace("(image C", "(image C (pin S G 5000 -4000)")
                .replace("(network", "(network (net GND (pins L-G))"));
    final var settings = settings();
    var reference = new PairJointEndpointGuide.ReferenceVia();
    reference.net = "GND";
    reference.padstack = "V";
    reference.pointMm = new double[] {1, 5.4};
    settings.autorouter.pairJointEndpointGuides[0].referenceVias =
        new PairJointEndpointGuide.ReferenceVia[] {reference};
    int before = board.getItems().size();
    String log = PairJointRouter.apply(board, cliGuides(settings), new ArrayList<>());
    assertTrue(log.contains("0 routed, 1 failed"), log);
    assertEquals(
        before, board.getItems().size(), "a blocked return via must roll back both signal legs");
  }
}
