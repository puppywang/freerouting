package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.autoroute.AutorouteAttemptState;
import app.freerouting.autoroute.maze.AutorouteControl;
import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.datastructures.TimeLimit;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.geometry.planar.Circle;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import org.junit.jupiter.api.Test;

class PinEscapeGuidesTest {
  private static final String DSN =
      """
      (pcb escape (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 10000 8000)) (via V)
          (rule (width 1000) (clearance 100)))
        (placement (component C (place C 0 0 front 0)))
        (library (image C (pin S A 2100 4000) (pin B Z 8500 4000)
            (pin O X 2500 3220) (pin S Y 2100 6500))
          (padstack S (shape (circle top 150)))
          (padstack B (shape (circle bottom 1200)))
          (padstack O (shape (circle bottom 400)))
          (padstack V (shape (circle top 450)) (shape (circle bottom 450)) (attach off)))
        (network (net POWER (pins C-A C-Z)) (net OTHER (pins C-X C-Y))))
      """;
  private static final String GUIDE =
      """
      {"source":{"component":"C","pin":"A","net":"POWER"},
       "segments":[
         {"layer":"top","width_mm":0.127,"points_mm":[[2.1,4],[2.5,4]]},
         {"layer":"bottom","width_mm":0.508,"points_mm":[[2.5,4],[2.9,4]]}],
       "via":{"padstack":"V","point_mm":[2.5,4]},
       "launch":{"layer":"bottom","point_mm":[2.9,4],"width_mm":1},
       "max_total_length_mm":0.8,"max_narrow_length_mm":0.8}
      """;

  private static RouterSettings settings(String json) {
    RouterSettings settings =
        PairJointRouterTest.settings(
            "--router.autorouter.pair_joint_route=false",
            "--router.autorouter.pin_escape_guides_json=" + json,
            "--router.allowed_via_types=false");
    settings.setLayerCount(2);
    return settings;
  }

  private static Pin pin(RoutingBoard board, String name) {
    return board.getPins().stream().filter(p -> name.equals(p.name())).findFirst().orElseThrow();
  }

  @Test
  void absentOrEmptyGuideIsAnExactNoOpWithJointOff() {
    RoutingBoard board = PairJointRouterTest.board(DSN);
    final int count = board.getItems().size();
    var settings = settings("[]");
    assertNull(PinEscapeGuides.apply(board, settings, new ArrayList<>(), () -> false));
    settings.autorouter.pinEscapeGuidesJson = null;
    assertNull(PinEscapeGuides.apply(board, settings, new ArrayList<>(), () -> false));
    assertEquals(count, board.getItems().size());
  }

  @Test
  void realCliJsonAndCloneKeepLocalWidthsWithoutChangingThePowerClass() {
    RoutingBoard board = PairJointRouterTest.board(DSN);
    board.rules.setMinAllowedTraceHalfWidth(64);
    var settings = settings("[" + GUIDE + "]").clone();
    assertTrue(settings.autorouter.pinEscapeGuidesJson.contains("max_narrow_length_mm"));
    List<Integer> ids = new ArrayList<>();
    String result = PinEscapeGuides.apply(board, settings, ids, () -> false);
    assertTrue(result.contains("1 committed"), result);
    assertEquals(3, ids.size());
    var copied = board.deepCopy();
    assertEquals(board.getConnectionAnchors(), copied.getConnectionAnchors());
    assertEquals(board.getSuppressedConnectionItems(), copied.getSuppressedConnectionItems());
    assertEquals(500, board.rules.nets.get("POWER", 1).getNetClass().getTraceHalfWidth(1));
    assertEquals(
        Set.of(64, 254),
        board.getTraces().stream()
            .map(t -> t.getHalfWidth())
            .collect(java.util.stream.Collectors.toSet()));
    assertTrue(
        board.getItems().stream()
            .filter(i -> ids.contains(i.getId()))
            .allMatch(i -> i.getFixedState() == FixedState.USER_FIXED));
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }

  @Test
  void mazeUsesTheReliefTraceWhenTheOriginalViaCannotLaunchAtClassWidth() {
    RoutingBoard board = PairJointRouterTest.board(DSN);
    RouterSettings settings = settings("[" + GUIDE + "]");
    List<Integer> ids = new ArrayList<>();
    PinEscapeGuides.apply(board, settings, ids, () -> false);
    int net = board.rules.nets.get("POWER", 1).netNumber;
    int clearance = board.rules.nets.get(net).getNetClass().getTraceClearanceClass();
    assertFalse(
        board.checkShape(new Circle(new IntPoint(2500, 4000), 500), 1, new int[] {net}, clearance),
        "the original via must not be a legal class-width launch");
    assertTrue(
        board.checkShape(new Circle(new IntPoint(2900, 4000), 500), 1, new int[] {net}, clearance));
    AutorouteControl control = new AutorouteControl(board, net, settings);
    control.layerActive[0] = false;
    control.viasAllowed = false;
    var engine = board.initAutoroute(net, clearance, null, new TimeLimit(3000), false);
    var result =
        engine.autorouteConnection(
            pin(board, "A").getConnectedSet(net),
            Set.of(pin(board, "Z")),
            control,
            new TreeSet<Item>(),
            null);
    board.finishAutoroute();
    assertEquals(AutorouteAttemptState.ROUTED, result.state, result.details);
    List<PolylineTrace> ordinary =
        board.getTraces().stream()
            .filter(t -> !ids.contains(t.getId()))
            .map(t -> (PolylineTrace) t)
            .toList();
    assertFalse(ordinary.isEmpty());
    assertTrue(ordinary.stream().allMatch(t -> t.getLayer() == 1 && t.getHalfWidth() == 500));
    assertTrue(
        ordinary.stream()
            .anyMatch(
                t ->
                    t.firstCorner().toFloat().distance(new IntPoint(2900, 4000).toFloat()) < 25
                        || t.lastCorner().toFloat().distance(new IntPoint(2900, 4000).toFloat())
                            < 25),
        "ordinary copper must actually join the safe relief end, not the blocked via centre");
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }

  @Test
  void laterCopperCannotReuseFormerlySafeWideLaunch() {
    RoutingBoard board = PairJointRouterTest.board(DSN);
    RouterSettings settings = settings("[" + GUIDE + "]");
    List<Integer> ids = new ArrayList<>();
    PinEscapeGuides.apply(board, settings, ids, () -> false);
    int net = board.rules.nets.get("POWER", 1).netNumber;
    int other = board.rules.nets.get("OTHER", 1).netNumber;
    var via = board.rules.nets.get(other).getNetClass().getViaRule().getVia(0);
    board.insertVia(
        via.getPadstack(),
        new IntPoint(2900, 4600),
        new int[] {other},
        via.getClearanceClassIndex(),
        FixedState.USER_FIXED,
        false);
    assertTrue(
        new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty(),
        "the existing narrow relief remains legal");
    AutorouteControl control = new AutorouteControl(board, net, settings);
    control.layerActive[0] = false;
    control.viasAllowed = false;
    var engine =
        board.initAutoroute(
            net, control.traceClearanceClassIndex, null, new TimeLimit(3000), false);
    var result =
        engine.autorouteConnection(
            pin(board, "A").getConnectedSet(net),
            Set.of(pin(board, "Z")),
            control,
            new TreeSet<Item>(),
            null);
    board.finishAutoroute();
    assertEquals(AutorouteAttemptState.FAILED, result.state);
    assertEquals(2, board.getTraces().size());
  }

  @Test
  void laterPhysicalFailureRollsBackEarlierEscapesAndDoesNotPublishIds() {
    RoutingBoard board = PairJointRouterTest.board(DSN);
    String second =
        GUIDE
            .replace("\"A\"", "\"Y\"")
            .replace("POWER", "OTHER")
            .replace("[2.1,4],[2.5,4]", "[2.1,6.5],[2.5,6.1],[2.5,4]");
    // The second escape crosses the first power escape and exceeds its bounds. Use a generous
    // explicit bound so this fails only after the first escape was inserted, at physical clearance.
    second = second.replace("0.8", "8");
    var settings = settings("[" + GUIDE + "," + second + "]");
    final int count = board.getItems().size();
    List<Integer> ids = new ArrayList<>();
    assertThrows(
        IllegalArgumentException.class,
        () -> PinEscapeGuides.apply(board, settings, ids, () -> false));
    assertEquals(count, board.getItems().size());
    assertTrue(board.getTraces().isEmpty());
    assertTrue(board.getVias().isEmpty());
    assertTrue(ids.isEmpty());
    assertTrue(board.getConnectionAnchors().isEmpty());
    assertTrue(board.getSuppressedConnectionItems().isEmpty());
  }

  @Test
  void staleIdentityNarrowFloorAndLengthViolationsAreRejectedBeforeMutation() {
    for (String broken :
        List.of(
            GUIDE.replace("\"A\"", "\"missing\""),
            GUIDE.replace("0.127", "0.1"),
            GUIDE.replace("0.8", "0.7"),
            GUIDE.replace("\"width_mm\":1}", "\"width_mm\":0.5}"))) {
      RoutingBoard board = PairJointRouterTest.board(DSN);
      board.rules.setMinAllowedTraceHalfWidth(64);
      int before = board.getItems().size();
      assertThrows(
          IllegalArgumentException.class,
          () ->
              PinEscapeGuides.apply(
                  board, settings("[" + broken + "]"), new ArrayList<>(), () -> false));
      assertEquals(before, board.getItems().size());
    }
  }

  @Test
  void differentialLegCannotBeGivenAnUnpairedPowerEscape() {
    String paired =
        DSN.replace(
            "(network ", "(network (pair bad (nets POWER OTHER) (gap 100) (max_skew 100)) ");
    RoutingBoard board = PairJointRouterTest.board(paired);
    assertThrows(
        IllegalArgumentException.class,
        () ->
            PinEscapeGuides.apply(
                board, settings("[" + GUIDE + "]"), new ArrayList<>(), () -> false));
    assertTrue(board.getTraces().isEmpty());
  }

  @Test
  void malformedJsonAndCancellationCannotLeavePartialCopper() {
    RoutingBoard board = PairJointRouterTest.board(DSN);
    for (String json : List.of("null", "{}", "[", "[null]")) {
      assertThrows(
          IllegalArgumentException.class,
          () -> PinEscapeGuides.apply(board, settings(json), new ArrayList<>(), () -> false));
    }
    assertThrows(
        IllegalArgumentException.class,
        () ->
            PinEscapeGuides.apply(
                board, settings("[" + GUIDE + "]"), new ArrayList<>(), () -> true));
    assertTrue(board.getTraces().isEmpty());
  }
}
