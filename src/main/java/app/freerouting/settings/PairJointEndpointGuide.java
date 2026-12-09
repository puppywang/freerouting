package app.freerouting.settings;

import com.google.gson.annotations.SerializedName;
import java.io.Serializable;

/** Explicit, bounded physical pin escapes whose remote connection still uses the ribbon search. */
public class PairJointEndpointGuide implements Serializable {
  /** Exactly two legs; pin identifiers are the identifiers in the input DSN. */
  public Leg[] legs;

  /** Shared outward heading: 0=east, then counterclockwise in 45-degree increments. */
  public Integer direction;

  /** Maximum physical copper length per leg, including the short handoff to the search grid. */
  @SerializedName("max_length_mm")
  public Double maxLengthMm;

  /**
   * Explicit reference-net return vias, committed with the signal pair rather than treated as input
   * copper.
   */
  @SerializedName("reference_vias")
  public ReferenceVia[] referenceVias;

  /** A return via on an explicitly named reference net. */
  public static class ReferenceVia extends Via {
    public String net;
  }

  /** A pin's complete full-width path to a coupled terminal, with at most one real via. */
  public static class Leg implements Serializable {
    public String net;
    public String component;
    public String pin;
    public Segment[] segments;
    public Via via;
  }

  /** A polyline in millimetres in the input DSN's own coordinate frame, at the net-class width. */
  public static class Segment implements Serializable {
    public String layer;

    @SerializedName("points_mm")
    public double[][] pointsMm;
  }

  /** The named padstack must be present in the net's actual via rule. */
  public static class Via implements Serializable {
    public String padstack;

    @SerializedName("point_mm")
    public double[] pointMm;
  }
}
