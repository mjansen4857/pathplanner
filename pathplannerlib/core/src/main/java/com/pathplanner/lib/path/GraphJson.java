package com.pathplanner.lib.path;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Objects;
import java.util.function.Function;
import java.util.regex.Pattern;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.json.simple.parser.ParseException;
import org.wpilib.math.geometry.Translation2d;

/** Common JSON readers for deployed graph files. All angles stay in their authored units here. */
public final class GraphJson {
  private GraphJson() {}

  private static final Pattern VERSION =
      Pattern.compile(
          "(0|[1-9][0-9]*)\\.(0|[1-9][0-9]*)(?:\\.(0|[1-9][0-9]*))?(?:-([a-zA-Z0-9.-]+))?(?:\\+[a-zA-Z0-9.-]+)?");

  public static <T> T read(Path file, Function<JSONObject, T> decode) throws IOException {
    try (var reader = Files.newBufferedReader(file)) {
      return decode.apply(object(new JSONParser().parse(reader), "file"));
    } catch (ParseException | IllegalArgumentException e) {
      throw new IOException("Invalid PathPlanner file " + file + ": " + e.getMessage(), e);
    }
  }

  public static void checkVersion(JSONObject json) {
    var version = string(json, "version");
    var parsed = VERSION.matcher(version);
    if (!parsed.matches()) throw new IllegalArgumentException("Invalid graph version: " + version);
    int major = Integer.parseInt(parsed.group(1));
    int minor = Integer.parseInt(parsed.group(2));
    if (major < 2027
        || (major == 2027
            && (minor < 1
                || (minor == 1
                    && (parsed.group(3) == null || parsed.group(3).equals("0"))
                    && parsed.group(4) != null)))) {
      throw new IllegalArgumentException("Expected a 2027.1 or newer graph, found " + version);
    }
  }

  public static JSONObject object(Object value, String label) {
    if (value instanceof JSONObject obj) return obj;
    throw new IllegalArgumentException("Expected object for " + label);
  }

  public static List<?> array(JSONObject obj, String key) {
    if (obj.get(key) instanceof List<?> list) return list;
    throw new IllegalArgumentException("Expected array for " + key);
  }

  /** A deploy name selects a single file in the GUI's paths or autos directory. */
  public static String deployName(String value) {
    name(value, "deployed graph");
    if (value.contains("/") || value.contains("\\") || value.equals(".") || value.equals("..")) {
      throw new IllegalArgumentException("Expected a deployed graph name: " + value);
    }
    return value;
  }

  public static List<String> names(JSONObject obj) {
    if (obj.get("events") == null) return List.of();
    return array(obj, "events").stream().map(v -> name(v, "event")).toList();
  }

  public static List<String> checkedNames(List<String> values) {
    for (String value : values) name(value, "event");
    return List.copyOf(values);
  }

  public static String name(Object value, String key) {
    if (value instanceof String s && !s.isBlank()) return s;
    throw new IllegalArgumentException("Expected nonempty name for " + key);
  }

  public static String string(JSONObject obj, String key) {
    return name(obj.get(key), key);
  }

  public static boolean bool(JSONObject obj, String key, boolean fallback) {
    Object value = obj.get(key);
    if (value == null) return fallback;
    if (value instanceof Boolean b) return b;
    throw new IllegalArgumentException("Expected boolean for " + key);
  }

  public static double number(JSONObject obj, String key) {
    if (obj.get(key) instanceof Number n && Double.isFinite(n.doubleValue()))
      return n.doubleValue();
    throw new IllegalArgumentException("Expected finite number for " + key);
  }

  public static double number(JSONObject obj, String key, double fallback) {
    return obj.get(key) == null ? fallback : number(obj, key);
  }

  public static double nonnegative(double value, String key) {
    if (!Double.isFinite(value) || value < 0) throw new IllegalArgumentException("Invalid " + key);
    return value;
  }

  public static Translation2d position(JSONObject obj, String key) {
    var p = object(obj.get(key), key);
    return new Translation2d(number(p, "x"), number(p, "y"));
  }

  public static Translation2d finitePosition(Translation2d position) {
    Objects.requireNonNull(position);
    if (!Double.isFinite(position.getX()) || !Double.isFinite(position.getY())) {
      throw new IllegalArgumentException("Position must be finite");
    }
    return position;
  }
}
