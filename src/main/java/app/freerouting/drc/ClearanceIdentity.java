package app.freerouting.drc;

import app.freerouting.board.model.items.DrillItem;
import app.freerouting.board.model.items.Item;
import app.freerouting.geometry.planar.Circle;
import app.freerouting.geometry.planar.Point;
import app.freerouting.geometry.planar.Shape;
import app.freerouting.geometry.planar.TileShape;
import java.math.BigInteger;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HexFormat;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/**
 * Immutable physical clearance identities for comparing an input with the final routed board. Exact
 * geometry supplements each in-run item ID, and measurement strings retain every bit.
 */
public final class ClearanceIdentity {
  private ClearanceIdentity() {}

  /** Public sidecar contract; callers compare all three fields without reserializing numbers. */
  public record Entry(String type, int layer, String identity) {}

  /** Captures a sorted, unique set before any participant can be mutated by routing. */
  public static List<Entry> capture(Collection<ClearanceViolation> violations) {
    Map<Item, String> items = new HashMap<>();
    Map<String, Entry> result = new TreeMap<>();
    for (ClearanceViolation violation : violations) {
      String first = itemIdentity(violation.firstItem, items);
      String second = itemIdentity(violation.secondItem, items);
      if (first.compareTo(second) > 0) {
        String swap = first;
        first = second;
        second = swap;
      }
      String identity =
          "v1|items="
              + first
              + ","
              + second
              + "|region="
              + sha256(shapeIdentity(violation.shape).getBytes(StandardCharsets.UTF_8))
              + "|expected="
              + exactDouble(violation.expectedClearance)
              + "|actual="
              + exactDouble(violation.actualClearance);
      Entry entry =
          new Entry(violation.holeToHole ? "hole-to-hole" : "clearance", violation.layer, identity);
      result.put(entry.type() + "|" + entry.layer() + "|" + identity, entry);
    }
    return List.copyOf(result.values());
  }

  /** SHA-256 of the exact bytes, shared by the DSN/SES sidecar writer. */
  public static String sha256(byte[] bytes) {
    try {
      return HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(bytes));
    } catch (NoSuchAlgorithmException impossible) {
      throw new IllegalStateException("SHA-256 is unavailable", impossible);
    }
  }

  private static String itemIdentity(Item item, Map<Item, String> cache) {
    if (item == null) {
      return "null";
    }
    return cache.computeIfAbsent(
        item,
        value ->
            value.getClass().getSimpleName()
                + ":"
                + value.getId()
                + ":"
                + sha256(itemGeometry(value).getBytes(StandardCharsets.UTF_8)));
  }

  private static String itemGeometry(Item item) {
    int[] nets = new int[item.netCount()];
    for (int i = 0; i < nets.length; i++) {
      nets[i] = item.getNetNumber(i);
    }
    Arrays.sort(nets);
    List<String> shapes = new ArrayList<>();
    for (int i = 0; i < item.tileShapeCount(); i++) {
      shapes.add(item.shapeLayer(i) + ":" + shapeIdentity(item.getTileShape(i)));
    }
    shapes.sort(Comparator.naturalOrder());
    StringBuilder result =
        new StringBuilder(item.getClass().getName())
            .append("|nets=")
            .append(Arrays.toString(nets))
            .append("|class=")
            .append(item.clearanceClassIndex())
            .append("|layers=")
            .append(item.firstLayer())
            .append(",")
            .append(item.lastLayer())
            .append("|tiles=")
            .append(shapes);
    if (item instanceof DrillItem drill) {
      result
          .append("|centre=")
          .append(pointIdentity(drill.getCenter()))
          .append("|hole=")
          .append(exactDouble(drill.getPadstack().getDrillRadius()))
          .append("|holeOnly=")
          .append(drill.getPadstack().holeOnly);
      for (int layer = item.firstLayer(); layer <= item.lastLayer(); layer++) {
        result
            .append("|pad")
            .append(layer)
            .append("=")
            .append(shapeIdentity(drill.getShapeOnLayer(layer)));
      }
    }
    return result.toString();
  }

  private static String shapeIdentity(Shape shape) {
    if (shape == null) {
      return "null";
    }
    if (shape instanceof Circle circle) {
      return "circle:" + pointIdentity(circle.center) + ":" + circle.radius;
    }
    if (shape instanceof TileShape tile) {
      List<String> borders = new ArrayList<>();
      for (int i = 0; i < tile.borderLineCount(); i++) {
        var line = tile.borderLine(i);
        // Directed supports retain the occupied half-plane. Sorting only removes border order.
        borders.add(pointIdentity(line.a) + ">" + pointIdentity(line.b));
      }
      borders.sort(Comparator.naturalOrder());
      return tile.getClass().getName() + ":" + borders;
    }
    List<String> pieces = new ArrayList<>();
    for (TileShape tile : shape.splitToConvex()) {
      pieces.add(shapeIdentity(tile));
    }
    pieces.sort(Comparator.naturalOrder());
    return shape.getClass().getName() + ":" + pieces;
  }

  private static String pointIdentity(Point point) {
    if (point == null) {
      return "null";
    }
    var coordinates = point.exactCoordinates();
    BigInteger gcd = coordinates.x().abs().gcd(coordinates.y().abs()).gcd(coordinates.z().abs());
    if (gcd.signum() == 0) {
      throw new IllegalArgumentException("An invalid projective point cannot be certified");
    }
    return coordinates.x().divide(gcd)
        + ","
        + coordinates.y().divide(gcd)
        + ","
        + coordinates.z().divide(gcd);
  }

  private static String exactDouble(double value) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException("A non-finite clearance cannot be certified");
    }
    return Double.toHexString(value == 0 ? 0 : value);
  }
}
