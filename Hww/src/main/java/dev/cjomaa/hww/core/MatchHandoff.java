package dev.cjomaa.hww.core;

import dev.cjomaa.hww.utilities.Pose;

import java.util.HashMap;
import java.util.Map;
import java.util.Objects;

/**
 * Simple in-memory auto-to-teleop handoff with an age limit and alliance check.
 * <p>
 * Replaces {@code MatchStateConfig}, {@code MatchStatePolicy}, and {@code HandoffDelivery} without
 * hooking into internal SDK {@code OpModeManagerImpl} lifecycle callbacks. Auto saves whatever
 * values it wants to pass along; teleop explicitly takes them during {@code onInitialize()}.
 * <pre>{@code
 * // In auto (e.g. onTick or onStop):
 * MatchHandoff.savePose(getAlliance(), robot.getPose());
 * MatchHandoff.save("lift", robot.lift.getPosition());
 *
 * // In teleop onInitialize():
 * Pose handedOff = MatchHandoff.takePose(getAlliance());
 * if (handedOff != null) {
 *     robot.setPose(handedOff);
 *     Double liftHeight = MatchHandoff.take("lift");
 *     if (liftHeight != null) robot.lift.resetPosition(liftHeight);
 * }
 * }</pre>
 */
public final class MatchHandoff {
    private static final double DEFAULT_MAX_AGE_SECONDS = 30.0;

    private static Alliance savedAlliance;
    private static Pose savedPose;
    private static final Map<String, Double> savedValues = new HashMap<>();
    private static long savedNanos;

    private MatchHandoff() {
    }

    /** Records the latest pose for {@code alliance}, refreshing the handoff timestamp. */
    public static synchronized void savePose(Alliance alliance, Pose pose) {
        if (alliance == null || pose == null) {
            return;
        }
        if (savedAlliance != alliance) {
            savedValues.clear();
        }
        savedAlliance = alliance;
        savedPose = pose;
        savedNanos = System.nanoTime();
    }

    /** Records a named numeric value (e.g. a relative lift height) for the next teleop. */
    public static synchronized void save(String key, double value) {
        Objects.requireNonNull(key, "key");
        if (!Double.isFinite(value)) {
            return;
        }
        savedValues.put(key, value);
        savedNanos = System.nanoTime();
    }

    /**
     * Returns and consumes the saved pose if it matches {@code alliance} and is within
     * {@value #DEFAULT_MAX_AGE_SECONDS} seconds old; otherwise returns {@code null}.
     */
    public static synchronized Pose takePose(Alliance alliance) {
        return takePose(alliance, DEFAULT_MAX_AGE_SECONDS);
    }

    /** Returns and consumes the saved pose if it matches {@code alliance} and is within {@code maxAgeSeconds}. */
    public static synchronized Pose takePose(Alliance alliance, double maxAgeSeconds) {
        if (savedPose == null || savedAlliance != alliance || isExpired(maxAgeSeconds)) {
            return null;
        }
        Pose pose = savedPose;
        savedPose = null;
        return pose;
    }

    /** Returns and consumes a named value if present and within {@value #DEFAULT_MAX_AGE_SECONDS} seconds old. */
    public static synchronized Double take(String key) {
        return take(key, DEFAULT_MAX_AGE_SECONDS);
    }

    /** Returns and consumes a named value if present and within {@code maxAgeSeconds}. */
    public static synchronized Double take(String key, double maxAgeSeconds) {
        if (isExpired(maxAgeSeconds)) {
            savedValues.clear();
            return null;
        }
        return savedValues.remove(key);
    }

    /** Clears all saved handoff state. */
    public static synchronized void clear() {
        savedAlliance = null;
        savedPose = null;
        savedValues.clear();
        savedNanos = 0;
    }

    private static boolean isExpired(double maxAgeSeconds) {
        if (savedNanos == 0) {
            return true;
        }
        double ageSeconds = (System.nanoTime() - savedNanos) / 1e9;
        return ageSeconds < 0 || ageSeconds > maxAgeSeconds;
    }
}
