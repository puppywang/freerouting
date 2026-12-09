package app.freerouting.autoroute.pipeline;

import app.freerouting.autoroute.events.BoardUpdatedEventListener;
import app.freerouting.autoroute.events.TaskStateChangedEventListener;
import app.freerouting.core.RoutingJob;
import app.freerouting.core.RoutingStage;
import app.freerouting.logger.FRLogger;
import app.freerouting.settings.RouterSettings;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;

/** Sequences the shared fanout, autoroute, and optimization stages for a routing job. */
public final class RoutingPipeline {

  /** Receives lifecycle callbacks between pipeline stages. */
  public interface StageListener {
    /** Invoked after fanout and autorouting have completed. */
    default void afterRouting(BatchAutorouter autorouter) {}

    /** Invoked immediately before optimization starts. */
    default void beforeOptimization(BatchOptimizer optimizer) {}

    /** Invoked after optimization has completed. */
    default void afterOptimization(BatchOptimizer optimizer) {}
  }

  private final RoutingJob job;
  private BatchAutorouter autorouter;
  private final BatchOptimizer optimizer;
  private final List<StageListener> stageListeners = new ArrayList<>();
  private final List<Integer> exitStubItems = new ArrayList<>();
  private final List<Integer> pinEscapeItems = new ArrayList<>();
  private final List<Integer> localConnectionItems = new ArrayList<>();
  private final List<Integer> jointPairItems = new ArrayList<>();
  private final List<Integer> jointProtectedItems = new ArrayList<>();
  private final List<PairBranchPaths.Model> jointBranchModels = new ArrayList<>();

  private RoutingPipeline(RoutingJob job, Function<RoutingJob, BatchOptimizer> optimizerFactory) {
    this.job = job;
    normalizeRouterAlgorithm(job);
    this.autorouter = new BatchAutorouter(job);
    this.optimizer = job.routerSettings.getRunOptimizer() ? optimizerFactory.apply(job) : null;
  }

  /** Creates the canonical routing pipeline for a routing job. */
  public static RoutingPipeline create(RoutingJob job) {
    return new RoutingPipeline(job, BatchOptimizer::create);
  }

  /** Creates a pipeline using the GUI optimizer policy. */
  public static RoutingPipeline createForGui(RoutingJob job) {
    return create(job);
  }

  /** Creates a pipeline using the headless optimizer policy. */
  public static RoutingPipeline createForHeadless(RoutingJob job) {
    return create(job);
  }

  /** Returns the shared autorouter stage. */
  public BatchAutorouter getAutorouter() {
    return this.autorouter;
  }

  /** Returns the configured optimizer stage, or {@code null} when optimization is disabled. */
  public BatchOptimizer getOptimizer() {
    return this.optimizer;
  }

  /** Registers a listener for stage transitions. */
  public void addStageListener(StageListener listener) {
    this.stageListeners.add(listener);
  }

  /** Forwards board updates from both algorithm stages to the supplied listener. */
  public void addBoardUpdatedEventListener(BoardUpdatedEventListener listener) {
    this.autorouter.addBoardUpdatedEventListener(listener);
    if (this.optimizer != null) {
      this.optimizer.addBoardUpdatedEventListener(listener);
    }
  }

  /** Forwards task-state updates from both algorithm stages to the supplied listener. */
  public void addTaskStateChangedEventListener(TaskStateChangedEventListener listener) {
    this.autorouter.addTaskStateChangedEventListener(listener);
    if (this.optimizer != null) {
      this.optimizer.addTaskStateChangedEventListener(listener);
    }
  }

  /** Runs the configured stages in order. */
  public void run() {
    if (this.job != null && this.job.board != null) {
      this.job.board.awaitPostLoad();
      String chosen = TwoLayerBga.apply(this.job.routerSettings, this.job.board);
      if (chosen != null) {
        this.job.logInfo(chosen);
      }
      String stubs = ExitStubs.apply(this.job.routerSettings, this.job.board, this.exitStubItems);
      if (stubs != null) {
        this.job.logInfo(stubs);
      }
    }
    routePinEscapes();
    routeLocalConnections();
    routeJointPairs();
    runRoutingStage();
    runOptimizationStage();
    releaseExitStubs();
    // Joint pairs have already passed physical path matching. Keep their copper fixed while
    // fallback nets are coupled/matched so those stages cannot invalidate the accepted pairs.
    removeDanglingCopper();
    postProcessPairs();
    if (this.job != null && this.job.board != null) {
      PairJointRouter.release(this.job.board, this.jointPairItems);
      PairJointRouter.release(this.job.board, this.pinEscapeItems);
      PairJointRouter.release(this.job.board, this.localConnectionItems);
      if (!this.pinEscapeItems.isEmpty()) {
        this.job.board.clearConnectionHints();
      }
      this.pinEscapeItems.clear();
      this.localConnectionItems.clear();
      this.jointPairItems.clear();
      this.jointProtectedItems.clear();
      this.jointBranchModels.clear();
    }
    this.job.stage = RoutingStage.IDLE;
  }

  /** Explicit single-pin escapes are independent of differential joint routing. */
  private void routePinEscapes() {
    if (this.job == null
        || this.job.board == null
        || this.job.routerSettings == null
        || !this.job.routerSettings.getRunRouter()) {
      return;
    }
    String line =
        PinEscapeGuides.apply(
            this.job.board,
            this.job.routerSettings,
            this.pinEscapeItems,
            () -> this.job.thread != null && this.job.thread.isStopAutoRouterRequested());
    if (line != null) {
      this.job.logInfo(line);
    }
  }

  /**
   * Preserve explicit local power/control connections before shared routing consumes their space.
   */
  private void routeLocalConnections() {
    if (this.job == null
        || this.job.board == null
        || this.job.routerSettings == null
        || !this.job.routerSettings.getRunRouter()) {
      return;
    }
    String line =
        LocalConnectionGuides.apply(
            this.job.board,
            this.job.routerSettings,
            this.localConnectionItems,
            () -> this.job.thread != null && this.job.thread.isStopAutoRouterRequested());
    if (line != null) {
      this.job.logInfo(line);
    }
  }

  /** Routes constrained differential pairs jointly before the ordinary router. */
  private void routeJointPairs() {
    if (this.job == null
        || this.job.board == null
        || this.job.routerSettings == null
        || !this.job.routerSettings.getRunRouter()) {
      return;
    }
    String line =
        PairJointRouter.apply(
            this.job.board,
            this.job.routerSettings,
            this.jointPairItems,
            this.jointProtectedItems,
            this.jointBranchModels,
            () -> this.job.thread != null && this.job.thread.isStopAutoRouterRequested());
    if (line != null) {
      this.job.logInfo(line);
    }
  }

  /**
   * free-router fork: pull the legs of each differential pair together, then meander the shorter
   * leg (both off by default). Logs the board's unrouted / violation counts afterwards, in the
   * format of the routing stage, so that callers reading the last count see the final board.
   */
  private void postProcessPairs() {
    if (this.job == null || this.job.board == null || this.job.routerSettings == null) {
      return;
    }
    boolean changed = false;
    try {
      String line = PairCoupler.apply(this.job.board, this.job.routerSettings);
      if (line != null) {
        this.job.logInfo(line);
        changed = true;
      }
    } catch (RuntimeException e) {
      this.job.logWarning("Pair coupling failed: " + e.getMessage());
    }
    try {
      String line =
          PairLengthMatcher.apply(this.job.board, this.job.routerSettings, this.jointBranchModels);
      if (line != null) {
        this.job.logInfo(line);
        changed = true;
      }
    } catch (RuntimeException e) {
      this.job.logWarning("Pair length matching failed: " + e.getMessage());
    }
    if (changed) {
      app.freerouting.core.scoring.BoardStatistics stats =
          new app.freerouting.core.scoring.BoardStatistics(this.job.board);
      this.job.logInfo(
          "Pair post-processing completed: final score "
              + FRLogger.formatScore(
                  stats.getRouterScore(this.job.routerSettings),
                  stats.connections.incompleteCount,
                  stats.clearanceViolations.totalCount)
              + ".");
    }
  }

  private void removeDanglingCopper() {
    boolean routerRan =
        this.job != null
            && this.job.routerSettings != null
            && this.job.routerSettings.getRunRouter()
            && (this.job.routerSettings.autorouter.maxPasses == null
                || this.job.routerSettings.autorouter.maxPasses > 0);
    if (routerRan && this.job.board != null) {
      String line = DanglingCopper.remove(this.job.board, "the last stage");
      if (line != null) {
        this.job.logInfo(line);
      }
    }
  }

  private void releaseExitStubs() {
    if (!this.exitStubItems.isEmpty() && this.job.board != null) {
      String stubLine = ExitStubs.release(this.job.board, this.exitStubItems);
      if (stubLine != null) {
        this.job.logInfo(stubLine);
      }
      this.exitStubItems.clear();
    }
  }

  private void runRoutingStage() {
    boolean routerEnabled =
        this.job.routerSettings.getRunRouter()
            && (this.job.routerSettings.autorouter.maxPasses == null
                || this.job.routerSettings.autorouter.maxPasses >= 0);

    if (routerEnabled || this.job.routerSettings.isFanoutEnabled()) {
      this.job.stage = RoutingStage.ROUTING;
    }

    if (routerEnabled && !this.job.thread.isStopAutoRouterRequested()) {
      List<RoutingFallback.Strategy> strategies =
          RoutingFallback.parse(
              this.job.routerSettings,
              name ->
                  this.job.logWarning(
                      "Unknown routing fallback strategy '"
                          + name
                          + "' ignored; known strategies: "
                          + knownStrategyNames()
                          + "."));
      byte[] input = null;
      if (!strategies.isEmpty() && this.job.board != null) {
        try {
          input = this.job.board.serialize(false);
        } catch (RuntimeException e) {
          this.job.logWarning(
              "Routing fallback disabled; the input board could not be saved: " + e.getMessage());
        }
      }
      this.autorouter.runBatchLoop();
      RoutingFallbackRunner fallback = new RoutingFallbackRunner(this.autorouter);
      if (input != null) {
        this.autorouter = fallback.run(this.job, this.autorouter, strategies, input);
      }
      if (RoutingSupervisor.explores(this.job.routerSettings)) {
        this.autorouter = fallback.explore(this.job, this.autorouter);
      }
    } else if (this.job.routerSettings.isFanoutEnabled()
        && !this.job.thread.isStopAutoRouterRequested()) {
      Integer originalMaxPasses = this.job.routerSettings.autorouter.maxPasses;
      try {
        this.job.routerSettings.autorouter.maxPasses = 0;
        this.autorouter.runBatchLoop();
      } finally {
        this.job.routerSettings.autorouter.maxPasses = originalMaxPasses;
      }
    }

    this.job.board.finishAutoroute();
    for (StageListener listener : this.stageListeners) {
      listener.afterRouting(this.autorouter);
    }
  }

  private void runOptimizationStage() {
    if (this.optimizer == null || this.job.thread.isStopRequested()) {
      return;
    }

    this.job.stage = RoutingStage.OPTIMIZATION;
    for (StageListener listener : this.stageListeners) {
      listener.beforeOptimization(this.optimizer);
    }
    this.optimizer.runBatchLoop();
    for (StageListener listener : this.stageListeners) {
      listener.afterOptimization(this.optimizer);
    }
  }

  private static String knownStrategyNames() {
    StringBuilder names = new StringBuilder();
    for (RoutingFallback.Strategy strategy : RoutingFallback.KNOWN) {
      if (!names.isEmpty()) {
        names.append(", ");
      }
      names.append(strategy.name);
    }
    return names.toString();
  }

  private static void normalizeRouterAlgorithm(RoutingJob job) {
    String algorithm = job.routerSettings.autorouter.algorithm;
    if (!RouterSettings.ALGORITHM_CURRENT.equals(algorithm)) {
      job.logWarning(
          "The algorithm '"
              + algorithm
              + "' is not supported. The default algorithm '"
              + RouterSettings.ALGORITHM_CURRENT
              + "' will be used instead.");
      job.routerSettings.autorouter.algorithm = RouterSettings.ALGORITHM_CURRENT;
    }
  }
}
