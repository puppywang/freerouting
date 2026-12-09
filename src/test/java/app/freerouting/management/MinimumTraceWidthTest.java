package app.freerouting.management;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.autoroute.AutorouteAttemptState;
import app.freerouting.autoroute.maze.AutorouteControl;
import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.core.RoutingJob;
import app.freerouting.datastructures.TimeLimit;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.io.BoardReadResult;
import app.freerouting.io.specctra.DsnReader;
import app.freerouting.settings.RouterSettings;
import app.freerouting.settings.SettingsMerger;
import app.freerouting.settings.sources.CliSettings;
import app.freerouting.settings.sources.DefaultSettings;
import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import org.junit.jupiter.api.Test;

/** The explicit manufacturing floor includes pin neckdown on an EasyEDA-style DSN. */
class MinimumTraceWidthTest {
  private static final String DSN =
      """
      (pcb neck (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 10000 4000)) (via V)
          (rule (width 500) (clearance 50)))
        (placement (component C (place L 1000 2000 front 0) (place R 9000 2000 front 0)))
        (library (image C (pin S 1 0 0) (pin S 2 0 180) (pin S 3 0 -180))
          (padstack S (shape (circle top 80)))
          (padstack V (shape (circle top 600)) (shape (circle bottom 600)) (attach off)))
        (network (net P (pins L-1 R-1))))
      """;

  private static RouterSettings settings(String... flags) {
    return new SettingsMerger(new DefaultSettings(), new CliSettings(flags)).merge();
  }

  private static RoutingBoard board(RouterSettings settings) {
    BoardReadResult read =
        DsnReader.readBoard(
            new ByteArrayInputStream(DSN.getBytes(StandardCharsets.UTF_8)), null, null);
    assertInstanceOf(BoardReadResult.Success.class, read);
    RoutingBoard board = (RoutingBoard) ((BoardReadResult.Success) read).board();
    RoutingJob job = new RoutingJob();
    job.routerSettings = settings;
    HeadlessBoardManager manager = new HeadlessBoardManager(job);
    manager.board = board;
    manager.applyRouterSettingsForLoadedBoard();
    return board;
  }

  @Test
  void unsetFloorPreservesExistingPinNeckdown() {
    RoutingBoard b = board(settings("--router.neck_width_um=127"));
    assertEquals(0, b.rules.getMinAllowedTraceHalfWidth());
    assertTrue(b.getPins().iterator().next().getTraceNeckdownHalfwidth(0) < 63.5);
  }

  @Test
  void cliFloorRoundsUpAndSurvivesSettingsClone() {
    RouterSettings s =
        settings("--router.min_trace_width_um=127", "--router.automatic_neckdown=true");
    assertEquals(127.0, s.minTraceWidthUm, 1e-9);
    assertEquals(127.0, s.clone().minTraceWidthUm, 1e-9);
    RoutingBoard b = board(s);
    assertEquals(64, b.rules.getMinAllowedTraceHalfWidth());
    for (var pin : b.getPins()) {
      assertTrue(pin.getTraceNeckdownHalfwidth(0) >= 64);
    }
    assertEquals(64, AutorouteControl.neckHalfWidth(b, s));
  }

  @Test
  void existingLargerManufacturingFloorIsPreserved() {
    RouterSettings s = settings("--router.min_trace_width_um=127");
    RoutingBoard b = board(s);
    b.rules.setMinAllowedTraceHalfWidth(100);
    RoutingJob job = new RoutingJob();
    job.routerSettings = s;
    HeadlessBoardManager manager = new HeadlessBoardManager(job);
    manager.board = b;
    manager.applyRouterSettingsForLoadedBoard();
    assertEquals(100, b.rules.getMinAllowedTraceHalfWidth());
  }

  @Test
  void actualAutomaticPinEscapeNeverDropsBelowFiveMil() {
    RouterSettings s =
        settings(
            "--router.min_trace_width_um=127",
            "--router.automatic_neckdown=true",
            "--router.allowed_via_types=false");
    RoutingBoard b = board(s);
    var start = b.getPins().stream().filter(p -> p.netCount() > 0).findFirst().orElseThrow();
    var result = b.autoroute(start, s, 50, null, new TimeLimit(3000));
    b.finishAutoroute();
    assertEquals(AutorouteAttemptState.ROUTED, result.state, result.details);
    assertEquals(0, new DesignRulesChecker(b, null).getIncompleteCount());
    assertEquals(0, new DesignRulesChecker(b, null).getAllClearanceViolations().size());
    assertFalse(b.getTraces().isEmpty());
    double perUm = b.communication.physicalToBoard(1, Unit.UM);
    assertTrue(b.getTraces().stream().allMatch(t -> 2 * t.getHalfWidth() / perUm >= 127));
    assertTrue(b.getTraces().stream().anyMatch(t -> 2 * t.getHalfWidth() / perUm < 500));
  }
}
