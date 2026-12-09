package app.freerouting.core.results;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import app.freerouting.board.facade.RoutingBoard;
import app.freerouting.board.model.items.Pin;
import app.freerouting.cli.CliRunner;
import app.freerouting.core.BoardFileDetails;
import app.freerouting.core.RoutingJob;
import app.freerouting.core.RoutingJobState;
import app.freerouting.drc.ClearanceIdentity;
import app.freerouting.drc.ClearanceViolation;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.geometry.planar.IntVector;
import app.freerouting.io.BoardReadResult;
import app.freerouting.io.FileFormat;
import app.freerouting.io.specctra.DsnReader;
import app.freerouting.io.specctra.SesWriter;
import app.freerouting.settings.GlobalSettings;
import app.freerouting.util.gson.GsonProvider;
import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** A count allowance must never hide a newly introduced physical clearance violation. */
class ClearanceDiffReportTest {
  private static final String DSN =
      """
      (pcb proof (resolution um 1) (unit um)
        (structure (layer top (type signal)) (layer bottom (type signal))
          (boundary (rect pcb 0 0 10000 10000)) (via V)
          (rule (width 200) (clearance 100)))
        (placement (component C (place A 3000 5000 front 0) (place B 3300 5000 front 0)))
        (library (image C (pin S 1 0 0))
          (padstack S (shape (circle top 250)))
          (padstack V (shape (circle top 600)) (shape (circle bottom 600))))
        (network (net P (pins A-1)) (net N (pins B-1))))
      """;

  private static RoutingJob job() {
    RoutingJob job = new RoutingJob();
    byte[] input = DSN.getBytes(StandardCharsets.UTF_8);
    job.input = new BoardFileDetails();
    job.input.setData(input);
    var result = DsnReader.readBoard(new ByteArrayInputStream(input), null, null);
    job.board = (RoutingBoard) ((BoardReadResult.Success) result).board();
    var violations = new DesignRulesChecker(job.board, null).getAllClearanceViolations();
    assertEquals(1, violations.size());
    ClearanceDiffReport.captureBaseline(job, violations);
    return job;
  }

  private static ClearanceViolation violation(RoutingJob job) {
    return new DesignRulesChecker(job.board, null).getAllClearanceViolations().iterator().next();
  }

  @Test
  void participantOrderDoesNotChangeTheIdentity() {
    ClearanceViolation original = violation(job());
    ClearanceViolation reverse =
        new ClearanceViolation(
            original.secondItem,
            original.firstItem,
            original.shape,
            original.layer,
            original.expectedClearance,
            original.actualClearance);
    assertEquals(
        ClearanceIdentity.capture(List.of(original)), ClearanceIdentity.capture(List.of(reverse)));
    assertEquals(1, ClearanceIdentity.capture(List.of(original, reverse)).size());
  }

  @Test
  void sameItemIdsWithChangedGeometryAreNewEvenWhenTotalsMatch() {
    RoutingJob job = job();
    ClearanceViolation original = violation(job);
    var before = ClearanceIdentity.capture(List.of(original));
    int id = original.firstItem.getId();
    ((Pin) original.firstItem).translateBy(new IntVector(1, 0));
    var after = ClearanceIdentity.capture(List.of(original));
    assertEquals(id, original.firstItem.getId());
    assertEquals(before.size(), after.size());
    assertFalse(before.containsAll(after));
    assertEquals(
        before, job.clearanceDiffBaseline.violations(), "The input snapshot must be immutable");
  }

  @Test
  void changedMeasurementsAndHoleTypeCannotReuseAnExemption() {
    ClearanceViolation original = violation(job());
    var before = ClearanceIdentity.capture(List.of(original));
    ClearanceViolation changed =
        new ClearanceViolation(
            original.firstItem,
            original.secondItem,
            original.shape,
            original.layer,
            original.expectedClearance,
            Math.nextDown(original.actualClearance));
    assertFalse(before.containsAll(ClearanceIdentity.capture(List.of(changed))));
    ClearanceViolation hole =
        new ClearanceViolation(
            original.firstItem,
            original.secondItem,
            original.shape,
            original.layer,
            original.expectedClearance,
            original.actualClearance,
            true);
    assertFalse(before.containsAll(ClearanceIdentity.capture(List.of(hole))));
  }

  @Test
  void invalidMeasurementsFailClosed() {
    ClearanceViolation original = violation(job());
    ClearanceViolation invalid =
        new ClearanceViolation(
            original.firstItem,
            original.secondItem,
            original.shape,
            original.layer,
            Double.NaN,
            original.actualClearance);
    assertThrows(IllegalArgumentException.class, () -> ClearanceIdentity.capture(List.of(invalid)));
  }

  @Test
  void cliSidecarBindsTheExactDsnAndWrittenSesBytes(@TempDir Path directory) throws Exception {
    RoutingJob job = job();
    job.output = new BoardFileDetails();
    try (ByteArrayOutputStream bytes = new ByteArrayOutputStream()) {
      SesWriter.write(job.board, bytes, "proof.dsn");
      job.output.setData(bytes.toByteArray());
    }
    job.output.format = FileFormat.SES;
    job.state = RoutingJobState.COMPLETED;
    Path destination = directory.resolve("proof.ses");
    GlobalSettings settings = new GlobalSettings();
    settings.initialOutputFile = destination.toString();
    assertTrue(CliRunner.writeCliOutputIfAvailable(settings, job));
    Path sidecar = directory.resolve("proof.ses.violations.json");
    var report =
        GsonProvider.GSON.fromJson(Files.readString(sidecar), ClearanceDiffReport.Report.class);
    assertEquals(ClearanceDiffReport.SCHEMA, report.schema());
    assertEquals(
        ClearanceIdentity.sha256(DSN.getBytes(StandardCharsets.UTF_8)), report.inputDsnSha256());
    assertEquals(
        ClearanceIdentity.sha256(Files.readAllBytes(destination)), report.outputSesSha256());
    assertEquals(report.baseline(), report.output());
    assertFalse(report.output().isEmpty());
  }

  @Test
  void changedOrMissingInputEvidenceCannotProduceProof() {
    RoutingJob job = job();
    job.input.setData((DSN + "\n").getBytes(StandardCharsets.UTF_8));
    assertThrows(IOException.class, () -> ClearanceDiffReport.create(job, new byte[] {1}));
    job.clearanceDiffBaseline = null;
    assertThrows(IOException.class, () -> ClearanceDiffReport.create(job, new byte[] {1}));
  }

  @Test
  void distinctObjectsWithIdenticalGeometryRemainDistinctViolations() {
    ClearanceViolation original = violation(job());
    var duplicate = original.firstItem.copy(original.firstItem.getId() + 10000);
    ClearanceViolation second =
        new ClearanceViolation(
            duplicate,
            original.secondItem,
            original.shape,
            original.layer,
            original.expectedClearance,
            original.actualClearance);
    assertEquals(2, ClearanceIdentity.capture(List.of(original, second)).size());
    assertNotEquals(
        ClearanceIdentity.sha256(new byte[] {1}), ClearanceIdentity.sha256(new byte[] {2}));
  }
}
