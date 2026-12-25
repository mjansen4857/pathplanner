package com.pathplanner.lib.path;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.JsonPrimitive;
import com.google.gson.Strictness;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Objects;
import java.util.function.Function;
import java.util.regex.Pattern;
import org.wpilib.math.geometry.Translation2d;

/** Common JSON readers for deployed graph files. All angles stay in their authored units here. */
public final class GraphJson {
  private static final Gson GSON = new GsonBuilder().setStrictness(Strictness.STRICT).create();

  private GraphJson() {}

  private static final Pattern VERSION =
      Pattern.compile(
          "(0|[1-9][0-9]*)\\.(0|[1-9][0-9]*)(?:\\.(0|[1-9][0-9]*))?(?:-([a-zA-Z0-9.-]+))?(?:\\+[a-zA-Z0-9.-]+)?");

  public static <T> T read(Path file, Function<JsonObject, T> decode) throws IOException {
    try (var reader = Files.newBufferedReader(file)) {
      return decode.apply(object(GSON.fromJson(reader, JsonElement.class), "file"));
    } catch (JsonParseException | IllegalArgumentException e) {
      throw new IOException("Invalid PathPlanner file " + file + ": " + e.getMessage(), e);
    }
  }

  public static void checkVersion(JsonObject json) {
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

  public static JsonObject object(JsonElement value, String label) {
    if (value instanceof JsonObject obj) return obj;
    throw new IllegalArgumentException("Expected object for " + label);
  }

  public static JsonArray array(JsonObject obj, String key) {
    if (obj.get(key) instanceof JsonArray list) return list;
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

  public static List<String> names(JsonObject obj) {
    if (absent(obj, "events")) return List.of();
    return array(obj, "events").asList().stream().map(v -> stringValue(v, "event")).toList();
  }

  public static List<String> checkedNames(List<String> values) {
    for (String value : values) name(value, "event");
    return List.copyOf(values);
  }

  public static String name(String value, String key) {
    if (value != null && !value.isBlank()) return value;
    throw new IllegalArgumentException("Expected nonempty name for " + key);
  }

  public static String string(JsonObject obj, String key) {
    return stringValue(obj.get(key), key);
  }

  private static String stringValue(JsonElement value, String key) {
    if (value instanceof JsonPrimitive p && p.isString()) return name(p.getAsString(), key);
    throw new IllegalArgumentException("Expected string for " + key);
  }

  static boolean absent(JsonObject obj, String key) {
    return !obj.has(key) || obj.get(key).isJsonNull();
  }

  public static boolean bool(JsonObject obj, String key, boolean fallback) {
    return absent(obj, key) ? fallback : bool(obj, key);
  }

  public static boolean bool(JsonObject obj, String key) {
    if (obj.get(key) instanceof JsonPrimitive p && p.isBoolean()) return p.getAsBoolean();
    throw new IllegalArgumentException("Expected boolean for " + key);
  }

  public static double number(JsonObject obj, String key) {
    if (obj.get(key) instanceof JsonPrimitive p && p.isNumber()) {
      double value = p.getAsDouble();
      if (Double.isFinite(value)) return value;
    }
    throw new IllegalArgumentException("Expected finite number for " + key);
  }

  public static double number(JsonObject obj, String key, double fallback) {
    return absent(obj, key) ? fallback : number(obj, key);
  }

  public static double nonnegative(double value, String key) {
    if (!Double.isFinite(value) || value < 0) throw new IllegalArgumentException("Invalid " + key);
    return value;
  }

  public static Translation2d position(JsonObject obj, String key) {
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
