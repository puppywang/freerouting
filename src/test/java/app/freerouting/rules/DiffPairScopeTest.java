package app.freerouting.rules;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

import app.freerouting.board.actions.ItemIdGenerator;
import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.structure.Unit;
import app.freerouting.board.state.BoardObserverAdaptor;
import app.freerouting.core.RoutingJob;
import app.freerouting.management.HeadlessBoardManager;
import java.io.ByteArrayInputStream;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import org.junit.jupiter.api.Test;

/**
 * free-router fork: (pair ...) in the network scope of a DSN file. Lives outside io.specctra
 * because it loads boards through the management package, which io.specctra must not depend on.
 */
class DiffPairScopeTest {

  private static final String DSN_HEAD =
      """
      (pcb paires
        (parser (string_quote ") (space_in_quoted_tokens on) (host_cad "hand") (host_version "1"))
        (resolution um 10)
        (unit um)
        (structure
          (layer Top (type signal) (property (index 0)))
          (boundary (rect pcb 0 0 20000 12000))
          (via "Via[0-0]_600:300_um")
          (rule (width 200) (clearance 200))
        )
        (placement
          (component SMD
            (place L1 3000 9000 front 0)
            (place R1 17000 9000 front 0)
            (place L2 3000 8000 front 0)
            (place R2 17000 8000 front 0)
            (place L3 3000 3000 front 0)
            (place R3 17000 3000 front 0)
            (place L4 3000 2000 front 0)
            (place R4 17000 2000 front 0)
          )
        )
        (library
          (image SMD (pin Pad 1 0 0))
          (padstack Pad (shape (rect Top -300 -300 300 300)) (attach off))
          (padstack "Via[0-0]_600:300_um" (shape (circle Top 600)) (attach off))
        )
        (network
          (net USB_DP (pins L1-1 R1-1))
          (net USB_DM (pins L2-1 R2-1))
          (net "SIG A" (pins L3-1 R3-1))
          (net SIG_B (pins L4-1 R4-1))
      """;

  private static final String DSN_TAIL =
      """
          (class kicad_default USB_DP USB_DM "SIG A" SIG_B (circuit (use_via "Via[0-0]_600:300_um")) (rule (width 200) (clearance 200)))
        )
        (wiring
        )
      )
      """;

  private static RoutingBoard load(String pairs) throws Exception {
    HeadlessBoardManager manager = new HeadlessBoardManager(new RoutingJob());
    try (InputStream in =
        new ByteArrayInputStream((DSN_HEAD + pairs + DSN_TAIL).getBytes(StandardCharsets.UTF_8))) {
      manager.loadFromSpecctraDsn(in, new BoardObserverAdaptor(), new ItemIdGenerator());
    }
    return manager.getRoutingBoard();
  }

  private static double um(RoutingBoard board, double v) {
    return board.communication.physicalToBoard(v / 1000.0, Unit.MM);
  }

  @Test
  void withoutPairScopeOnlyTheNameDetectorRegisters() throws Exception {
    RoutingBoard board = load("");
    DifferentialPair usb =
        board.rules.differentialPairs.findForNet(board.rules.nets.get("USB_DP").iterator().next());
    assertNotNull(usb);
    assertEquals(0.0, usb.coupledSpacing());
    assertEquals(0.0, usb.maxSkew());
    assertEquals(1, board.rules.differentialPairs.count());
  }

  @Test
  void declaredPairsAreRegisteredWithGapAndSkew() throws Exception {
    RoutingBoard board =
        load(
            """
                (pair USBX (nets USB_DP USB_DM) (gap 150) (max_skew 1000))
                (pair S (nets "SIG A" SIG_B) (future_option 3) (gap 120))
            """);
    assertEquals(2, board.rules.differentialPairs.count());

    DifferentialPair usb = board.rules.differentialPairs.get("USBX");
    assertNotNull(usb);
    assertEquals("USB_DP", usb.positiveNet().name);
    assertEquals("USB_DM", usb.negativeNet().name);
    assertEquals(um(board, 150), usb.coupledSpacing(), 1e-6);
    assertEquals(um(board, 1000), usb.maxSkew(), 1e-6);
    // the declared pair replaces the one the name detector would register
    assertNull(board.rules.differentialPairs.get("USB"));

    DifferentialPair s = board.rules.differentialPairs.get("S");
    assertNotNull(s);
    assertEquals("SIG A", s.positiveNet().name);
    assertEquals(um(board, 120), s.coupledSpacing(), 1e-6);
    assertEquals(0.0, s.maxSkew());
  }

  @Test
  void badPairsAreSkipped() throws Exception {
    RoutingBoard board =
        load(
            """
                (pair GONE (nets USB_DP NO_SUCH_NET) (gap 150))
                (pair ONE (nets SIG_B) (gap 150))
                (pair SELF (nets SIG_B SIG_B))
            """);
    // only the pair the name detector finds remains
    assertEquals(1, board.rules.differentialPairs.count());
    assertNotNull(board.rules.differentialPairs.get("USB"));
  }
}
