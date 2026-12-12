package com.pathplanner.lib.controllers;

import java.util.List;
import java.util.Objects;
import java.util.function.BiConsumer;
import java.util.function.Consumer;

/** Branch marker pulses and changes to the event names held by one follower's target. */
public record PathEvents(
    Consumer<String> pulse, BiConsumer<List<String>, List<String>> changeTarget) {
  public PathEvents {
    Objects.requireNonNull(pulse);
    Objects.requireNonNull(changeTarget);
  }

  /** Reports occurrences to a listener that only needs marker and waypoint entry notifications. */
  public PathEvents(Consumer<String> onEvent) {
    this(onEvent, (previous, next) -> next.forEach(onEvent));
  }
}
