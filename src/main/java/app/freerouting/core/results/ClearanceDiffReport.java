package app.freerouting.core.results;

import app.freerouting.core.RoutingJob;
import app.freerouting.drc.ClearanceIdentity;
import app.freerouting.drc.ClearanceViolation;
import app.freerouting.drc.DesignRulesChecker;
import app.freerouting.io.FileFormat;
import app.freerouting.util.gson.GsonProvider;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.AtomicMoveNotSupportedException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.Collection;
import java.util.List;

/** Exact-input/exact-output clearance evidence for CLI import gates. */
public final class ClearanceDiffReport {
  public static final String SCHEMA = "freerouting-clearance-diff/v1";

  private ClearanceDiffReport() {}

  /** Input evidence is captured once, before routing or post-processing mutates any copper. */
  public record Baseline(String inputDsnSha256, List<ClearanceIdentity.Entry> violations) {
    /** Retains immutable strings, never references to live board items. */
    public Baseline {
      violations = List.copyOf(violations);
    }
  }

  /** Versioned external contract. Additional summary counts are intentionally unnecessary. */
  public record Report(
      String schema,
      String inputDsnSha256,
      String outputSesSha256,
      List<ClearanceIdentity.Entry> baseline,
      List<ClearanceIdentity.Entry> output) {}

  /** Captures already-computed full-board DRC; no extra scan or settings mutation is performed. */
  public static void captureBaseline(RoutingJob job, Collection<ClearanceViolation> violations) {
    if (job != null && job.input != null && job.input.format == FileFormat.DSN) {
      job.clearanceDiffBaseline =
          new Baseline(
              ClearanceIdentity.sha256(job.input.getData().readAllBytes()),
              ClearanceIdentity.capture(violations));
    }
  }

  /** Sidecars preserve the complete requested output path, including its .ses extension. */
  public static Path sidecarPath(Path outputPath) {
    return outputPath.resolveSibling(outputPath.getFileName() + ".violations.json");
  }

  /** Builds final evidence from the immutable input snapshot and the comprehensive physical DRC. */
  public static Report create(RoutingJob job, byte[] outputBytes) throws IOException {
    Baseline before = job.clearanceDiffBaseline;
    if (before == null || job.input == null || job.board == null || outputBytes.length == 0) {
      throw new IOException("Input clearance evidence or the final board is unavailable");
    }
    if (!before
        .inputDsnSha256()
        .equals(ClearanceIdentity.sha256(job.input.getData().readAllBytes()))) {
      throw new IOException("The job input changed after its clearance baseline was captured");
    }
    return new Report(
        SCHEMA,
        before.inputDsnSha256(),
        ClearanceIdentity.sha256(outputBytes),
        before.violations(),
        ClearanceIdentity.capture(
            new DesignRulesChecker(job.board, null).getAllClearanceViolations()));
  }

  /**
   * Writes a complete sidecar atomically where supported; incomplete evidence is never published.
   */
  public static Report write(RoutingJob job, Path outputPath, byte[] outputBytes)
      throws IOException {
    Report report = create(job, outputBytes);
    Path sidecar = sidecarPath(outputPath);
    Path temporary =
        Files.createTempFile(sidecar.toAbsolutePath().getParent(), "clearance-", ".tmp");
    try {
      Files.writeString(temporary, GsonProvider.GSON.toJson(report), StandardCharsets.UTF_8);
      try {
        Files.move(
            temporary,
            sidecar,
            StandardCopyOption.ATOMIC_MOVE,
            StandardCopyOption.REPLACE_EXISTING);
      } catch (AtomicMoveNotSupportedException unsupported) {
        Files.move(temporary, sidecar, StandardCopyOption.REPLACE_EXISTING);
      }
    } finally {
      Files.deleteIfExists(temporary);
    }
    return report;
  }
}
