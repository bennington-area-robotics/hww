package dev.cjomaa.hww.core;

import dev.cjomaa.hww.utilities.Pose;

import java.util.HashMap;
import java.util.Map;
import java.util.Objects;

/**
 * Opt-in in-memory auto-to-teleop handoff with alliance checking and a 30-second expiry.
 */
public final class MatchHandoff {
    private static final double DEFAULT_MAX_AGE_SECONDS = 30.0;

    private static Alliance savedAlliance;
    private static Pose savedPose;
    private static final Map<String, Double> savedValues = new HashMap<>();
    private static long savedNanos;

    private MatchHandoff() {
    }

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

    public static synchronized void save(String key, double value) {
        Objects.requireNonNull(key, "key");
        if (!Double.isFinite(value)) {
            return;
        }
        savedValues.put(key, value);
        savedNanos = System.nanoTime();
    }

    public static synchronized Pose takePose(Alliance alliance) {
        return takePose(alliance, DEFAULT_MAX_AGE_SECONDS);
    }

    public static synchronized Pose takePose(Alliance alliance, double maxAgeSeconds) {
        if (savedPose == null || savedAlliance != alliance || isExpired(maxAgeSeconds)) {
            return null;
        }
        Pose pose = savedPose;
        savedPose = null;
        return pose;
    }

    public static synchronized Double take(String key) {
        return take(key, DEFAULT_MAX_AGE_SECONDS);
    }

    public static synchronized Double take(String key, double maxAgeSeconds) {
        if (isExpired(maxAgeSeconds)) {
            savedValues.clear();
            return null;
        }
        return savedValues.remove(key);
    }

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
