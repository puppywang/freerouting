package app.freerouting.autoroute.pipeline;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Item;
import app.freerouting.board.model.items.Pin;
import app.freerouting.board.model.structure.FixedState;
import app.freerouting.board.trace.PolylineTrace;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.geometry.planar.IntPoint;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Polyline;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;
import org.junit.jupiter.api.Test;

class LocalConnectionGuidesTest {
  private static final String DSN =
      """
      (pcb local (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 12000 10000)) (via V)
          (rule (width 1000) (clearance 100)))
        (placement (component C (place C 0 0 front 0)))
        (library (image C (pin S A 2000 2000) (pin S B 5000 2000)
            (pin S C 5000 5000) (pin S Y 2000 7000) (pin S Z 8000 7000))
          (padstack S (shape (circle top 600)))
          (padstack V (shape (circle top 450)) (shape (circle bottom 450)) (attach off)))
        (network (net POWER (pins C-A C-B C-C)) (net OTHER (pins C-Y C-Z))))
      """;
  private static final String GUIDE = guide("A", "B", "POWER", "[[2,2],[5,2]]", 3);

  private static String guide(
      String source, String target, String net, String points, double maxLength) {
    return """
    {"source":{"component":"C","pin":"%s","net":"%s"},
     "target":{"component":"C","pin":"%s","net":"%s"},
     "segments":[{"layer":"top","width_mm":0.254,"points_mm":%s}],
     "max_length_mm":%s}
    """
        .formatted(source, net, target, net, points, maxLength);
  }

  private static RouterSettings settings(String json) {
    RouterSettings settings =
        PairJointRouterTest.settings(
            "--router.autorouter.pair_joint_route=false",
            "--router.autorouter.local_connection_guides_json=" + json);
    settings.setLayerCount(2);
    return settings;
  }

  private static RoutingBoard board() {
    RoutingBoard board = PairJointRouterTest.board(DSN);
    board.rules.setMinAllowedTraceHalfWidth(64);
    return board;
  }

  private static Pin pin(RoutingBoard board, String name) {
    return board.getPins().stream().filter(p -> name.equals(p.name())).findFirst().orElseThrow();
  }

  private static Set<Integer> itemIds(RoutingBoard board) {
    return board.getItems().stream().map(Item::getId).collect(Collectors.toSet());
  }

  private static PolylineTrace existing(RoutingBoard board, String net, Point... path) {
    var rule = board.rules.nets.get(net, 1);
    PolylineTrace trace =
        board.insertTraceWithoutCleaning(
            new Polyline(path),
            0,
            127,
            new int[] {rule.netNumber},
            rule.getNetClass().getTraceClearanceClass(),
            FixedState.USER_FIXED);
    assertNotNull(trace);
    return trace;
  }

  @Test
  void absentAndEmptySettingsAreExactNoOpsEvenWhenCancelled() {
    RoutingBoard board = board();
    Set<Integer> before = itemIds(board);
    List<Integer> fixed = new ArrayList<>(List.of(123));
    RouterSettings settings = settings("[]");
    assertNull(LocalConnectionGuides.apply(board, null, fixed, () -> true));
    assertNull(LocalConnectionGuides.apply(board, settings, fixed, () -> true));
    settings.autorouter.localConnectionGuidesJson = null;
    assertNull(LocalConnectionGuides.apply(board, settings, fixed, () -> true));
    settings.autorouter.localConnectionGuidesJson = " ";
    assertNull(LocalConnectionGuides.apply(board, settings, fixed, () -> true));
    assertEquals(before, itemIds(board));
    assertEquals(List.of(123), fixed);
  }

  @Test
  void actualCliSettingAndCloneInsertTheDeclaredWidthAndProtectTheConnectedTrace() {
    RoutingBoard board = board();
    RouterSettings settings = settings("[" + GUIDE + "]").clone();
    assertTrue(settings.autorouter.localConnectionGuidesJson.contains("max_length_mm"));
    List<Integer> fixed = new ArrayList<>();
    String result = LocalConnectionGuides.apply(board, settings, fixed, () -> false);
    assertTrue(result.contains("1 committed atomically"), result);
    assertEquals(1, fixed.size());
    assertEquals(1, board.getTraces().size());
    assertTrue(board.getVias().isEmpty());
    var trace = board.getTraces().iterator().next();
    assertEquals(127, trace.getHalfWidth());
    assertEquals(FixedState.USER_FIXED, trace.getFixedState());
    assertEquals(trace.getId(), fixed.getFirst().intValue());
    int net = board.rules.nets.get("POWER", 1).netNumber;
    assertTrue(pin(board, "A").getConnectedSet(net).contains(pin(board, "B")));
    assertTrue(pin(board, "A").getConnectedSet(net).contains(trace));
    assertEquals(500, board.rules.nets.get(net).getNetClass().getTraceHalfWidth(0));
    assertTrue(board.getConnectionAnchors().isEmpty());
    assertTrue(board.getSuppressedConnectionItems().isEmpty());
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }

  @Test
  void aSharedSourceCanFeedTwoTargetsWithoutDeletingItsExistingCopper() {
    RoutingBoard board = board();
    PolylineTrace previous =
        existing(board, "POWER", new IntPoint(2000, 2000), new IntPoint(1000, 2000));
    Polyline oldGeometry = previous.polyline();
    int originalCount = board.getItems().size();
    String branch = guide("A", "C", "POWER", "[[2,2],[2,5],[5,5]]", 6);
    List<Integer> fixed = new ArrayList<>(List.of(previous.getId()));
    LocalConnectionGuides.apply(
        board, settings("[" + GUIDE + "," + branch + "]"), fixed, () -> false);
    assertEquals(originalCount + 2, board.getItems().size());
    assertEquals(3, fixed.size());
    assertTrue(board.getItems().contains(previous));
    assertEquals(oldGeometry, previous.polyline());
    assertEquals(127, previous.getHalfWidth());
    int net = board.rules.nets.get("POWER", 1).netNumber;
    Set<Item> connected = pin(board, "A").getConnectedSet(net);
    assertTrue(connected.containsAll(List.of(pin(board, "B"), pin(board, "C"), previous)));
    assertTrue(new DesignRulesChecker(board, null).getAllClearanceViolations().isEmpty());
  }

  @Test
  void duplicateConnectionsIncludingReverseDirectionRejectBeforeAnyMutation() {
    String reverse = guide("B", "A", "POWER", "[[5,2],[2,2]]", 3);
    for (String second : List.of(GUIDE, reverse)) {
      RoutingBoard board = board();
      Set<Integer> before = itemIds(board);
      List<Integer> fixed = new ArrayList<>(List.of(123));
      assertThrows(
          IllegalArgumentException.class,
          () ->
              LocalConnectionGuides.apply(
                  board, settings("[" + GUIDE + "," + second + "]"), fixed, () -> false));
      assertEquals(before, itemIds(board));
      assertEquals(List.of(123), fixed);
    }
  }

  @Test
  void aLaterConflictingConnectionRollsBackTheWholeBatch() {
    RoutingBoard board = board();
    Set<Integer> before = itemIds(board);
    String crossing = guide("Y", "Z", "OTHER", "[[2,7],[2,4],[3,4],[3,1],[8,1],[8,7]]", 20);
    List<Integer> fixed = new ArrayList<>(List.of(123));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            LocalConnectionGuides.apply(
                board, settings("[" + GUIDE + "," + crossing + "]"), fixed, () -> false));
    assertEquals(before, itemIds(board));
    assertTrue(board.getTraces().isEmpty());
    assertTrue(board.getVias().isEmpty());
    assertEquals(List.of(123), fixed);
  }

  @Test
  void cancellationAfterInsertionRestoresCopperAndDoesNotPublishFixedIds() {
    RoutingBoard board = board();
    Set<Integer> before = itemIds(board);
    List<Integer> fixed = new ArrayList<>(List.of(123));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            LocalConnectionGuides.apply(
                board, settings("[" + GUIDE + "]"), fixed, () -> !board.getTraces().isEmpty()));
    assertEquals(before, itemIds(board));
    assertEquals(List.of(123), fixed);
  }

  @Test
  void existingForeignTraceAndUnconnectedMechanicalPadBothBlockDeclaredCopper() {
    RoutingBoard board = board();
    existing(board, "OTHER", new IntPoint(3500, 1000), new IntPoint(3500, 3000));
    Set<Integer> before = itemIds(board);
    assertThrows(
        IllegalArgumentException.class,
        () ->
            LocalConnectionGuides.apply(
                board, settings("[" + GUIDE + "]"), new ArrayList<>(), () -> false));
    assertEquals(before, itemIds(board));

    String withHole =
        DSN.replace("(image C", "(image C (pin H H 3500 2000)")
            .replace(
                "(padstack V",
                "(padstack H (shape (circle top 600)) (shape (circle bottom 600))) (padstack V");
    RoutingBoard mechanical = PairJointRouterTest.board(withHole);
    Set<Integer> holeBefore = itemIds(mechanical);
    assertEquals(0, pin(mechanical, "H").netCount());
    assertThrows(
        IllegalArgumentException.class,
        () ->
            LocalConnectionGuides.apply(
                mechanical, settings("[" + GUIDE + "]"), new ArrayList<>(), () -> false));
    assertEquals(holeBefore, itemIds(mechanical));
    assertTrue(mechanical.getTraces().isEmpty());
  }

  @Test
  void preExistingPhysicalViolationsRemainASetBaselineInsteadOfAZeroCountRequirement() {
    RoutingBoard board = board();
    existing(board, "OTHER", new IntPoint(2000, 7000), new IntPoint(8000, 7000));
    existing(board, "POWER", new IntPoint(6000, 6000), new IntPoint(6000, 8000));
    Set<String> beforePhysical = PairJointRouter.physicalClearanceKeys(board);
    assertFalse(beforePhysical.isEmpty());
    Set<Integer> before = itemIds(board);
    LocalConnectionGuides.apply(board, settings("[" + GUIDE + "]"), new ArrayList<>(), () -> false);
    assertTrue(itemIds(board).containsAll(before));
    assertEquals(beforePhysical, PairJointRouter.physicalClearanceKeys(board));
  }

  @Test
  void staleIdentityWrongNetEndpointWidthAndLengthRejectWithoutMutating() {
    String mismatchedTarget =
        GUIDE.replace(
            "\"target\":{\"component\":\"C\",\"pin\":\"B\",\"net\":\"POWER\"}",
            "\"target\":{\"component\":\"C\",\"pin\":\"B\",\"net\":\"OTHER\"}");
    for (String broken :
        List.of(
            GUIDE.replace("\"A\"", "\"missing\""),
            GUIDE.replace("\"B\"", "\"Y\""),
            mismatchedTarget,
            GUIDE.replace("[5,2]", "[4.9,2]"),
            GUIDE.replace("0.254", "0.1"),
            GUIDE.replace("\"max_length_mm\":3.0", "\"max_length_mm\":2.9"),
            GUIDE.replace("\"max_length_mm\":3.0", "\"max_length_mm\":0"),
            GUIDE.replace("[[2,2],[5,2]]", "[[2,2],[2,2],[5,2]]"),
            GUIDE.replace("[[2,2],[5,2]]", "[[2,2],[3,2.5],[5,2]]"),
            GUIDE.replace("[[2,2],[5,2]]", "[[2,2],[1e999,2],[5,2]]"),
            GUIDE.replace("0.254", "1e999"))) {
      RoutingBoard board = board();
      Set<Integer> before = itemIds(board);
      assertThrows(
          IllegalArgumentException.class,
          () ->
              LocalConnectionGuides.apply(
                  board, settings("[" + broken + "]"), new ArrayList<>(), () -> false),
          broken);
      assertEquals(before, itemIds(board), broken);
    }
  }

  @Test
  void namedLayerSettingsAndNetClassRestrictionsAreAllEnforced() {
    for (int mode = 0; mode < 5; mode++) {
      // A power layer without a plane is read as a signal layer, so mode 4 declares a real plane.
      RoutingBoard board =
          mode == 4
              ? PairJointRouterTest.board(
                  DSN.replace("(layer top (type signal))", "(layer top (type power))")
                      .replace(
                          "(via V)",
                          "(via V) (plane OTHER (polygon top 0 10000 0 12000 0 12000 1000"
                              + " 10000 1000))"))
              : board();
      RouterSettings settings = settings("[" + GUIDE + "]");
      if (mode == 0) {
        settings.autorouter.localConnectionGuidesJson =
            "[" + GUIDE.replace("\"top\"", "\"TOP\"") + "]";
      } else if (mode == 1) {
        settings.autorouter.localConnectionGuidesJson =
            "[" + GUIDE.replace("\"top\"", "\"bottom\"") + "]";
      } else if (mode == 2) {
        settings.setLayerActive(0, false);
      } else if (mode == 3) {
        board.rules.nets.get("POWER", 1).getNetClass().setActiveRoutingLayer(0, false);
      }
      Set<Integer> before = itemIds(board);
      assertThrows(
          IllegalArgumentException.class,
          () -> LocalConnectionGuides.apply(board, settings, new ArrayList<>(), () -> false),
          "mode " + mode);
      assertEquals(before, itemIds(board), "mode " + mode);
    }
  }

  @Test
  void differentialNetsCannotUseAnUnpairedLocalConnection() {
    String paired =
        DSN.replace(
            "(network ", "(network (pair USB (nets POWER OTHER) (gap 100) (max_skew 100)) ");
    RoutingBoard board = PairJointRouterTest.board(paired);
    assertThrows(
        IllegalArgumentException.class,
        () ->
            LocalConnectionGuides.apply(
                board, settings("[" + GUIDE + "]"), new ArrayList<>(), () -> false));
    assertTrue(board.getTraces().isEmpty());
  }

  @Test
  void malformedOrMultipleLayerInputAndOutOfBoardPathsFailClosed() {
    for (String json :
        List.of("null", "{}", "[", "[null]", "[{}]", "[/* comment */" + GUIDE + "]")) {
      RoutingBoard board = board();
      Set<Integer> before = itemIds(board);
      assertThrows(
          IllegalArgumentException.class,
          () -> LocalConnectionGuides.apply(board, settings(json), new ArrayList<>(), () -> false));
      assertEquals(before, itemIds(board));
    }
    String multiple =
        GUIDE.replace(
            "\"segments\":[",
            "\"segments\":[{\"layer\":\"bottom\",\"width_mm\":0.254,\"points_mm\":[[2,2],[5,2]]},");
    String outside = guide("A", "B", "POWER", "[[2,2],[-1,2],[-1,1],[5,1],[5,2]]", 20);
    for (String broken : List.of(multiple, outside)) {
      RoutingBoard board = board();
      Set<Integer> before = itemIds(board);
      assertThrows(
          IllegalArgumentException.class,
          () ->
              LocalConnectionGuides.apply(
                  board, settings("[" + broken + "]"), new ArrayList<>(), () -> false));
      assertEquals(before, itemIds(board));
    }
  }
}
