package dev.cjomaa.hww.utilities;

import android.content.Context;
import android.content.SharedPreferences;
import com.google.gson.Gson;
import com.google.gson.JsonParseException;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.lang.reflect.Type;
import java.util.HashSet;
import java.util.Objects;
import java.util.Set;

/**
 * Stores values by key across opmode runs and app restarts. HWW initializes storage before
 * {@code onInitialize()}, so robot code can read and write values from its first hook.
 */
public class PersistentStorage {
    private static final String TAG = "HWW";
    private static final String PREFS_NAME = "FTC_Persistent_Storage";
    private static volatile SharedPreferences prefs;
    private static final Gson gson = new Gson();

    /**
     * Initializes storage from the application context. In an SDK opmode outside HWW, call
     * this before the first read or write.
     *
     * @param hardwareMap The HardwareMap from the OpMode, used to get application context.
     */
    public static synchronized void init(HardwareMap hardwareMap) {
        Objects.requireNonNull(hardwareMap, "hardwareMap");
        if (prefs == null) {
            Context context = hardwareMap.appContext;
            prefs = context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE);
        }
    }

    /** For tests: installs a custom {@link SharedPreferences} backing store. */
    static synchronized void initForTest(SharedPreferences preferences) {
        prefs = preferences;
    }

    /**
     * @return whether persistent storage has been initialized for the current process.
     */
    public static boolean isInitialized() {
        return prefs != null;
    }

    /**
     * Saves an integer value.
     *
     * @param key   The key for storage.
     * @param value The integer value to save.
     */
    public static void saveInt(String key, int value) {
        requirePrefs().edit().putInt(key, value).apply();
    }

    /**
     * Saves a double value.
     *
     * @param key   The key for storage.
     * @param value The double value to save.
     */
    public static void saveDouble(String key, double value) {
        requirePrefs().edit().putString(key, Double.toString(value)).apply();
    }

    /**
     * Saves a boolean value.
     *
     * @param key   The key for storage.
     * @param value The boolean value to save.
     */
    public static void saveBoolean(String key, boolean value) {
        requirePrefs().edit().putBoolean(key, value).apply();
    }

    /**
     * Saves a string value.
     *
     * @param key   The key for storage.
     * @param value The string value to save.
     */
    public static void saveString(String key, String value) {
        requirePrefs().edit().putString(key, value).apply();
    }

    /**
     * Saves a set of strings.
     *
     * @param key   The key for storage.
     * @param value The set of strings to save.
     */
    public static void saveStringSet(String key, Set<String> value) {
        Set<String> copy = value == null ? null : new HashSet<>(value);
        requirePrefs().edit().putStringSet(key, copy).apply();
    }

    /**
     * Retrieves an integer value.
     *
     * @param key          The key for retrieval.
     * @param defaultValue The default value if the key is not found.
     * @return The stored integer value or the default value.
     */
    public static int getInt(String key, int defaultValue) {
        try {
            return requirePrefs().getInt(key, defaultValue);
        } catch (ClassCastException e) {
            RobotLog.ww(TAG, e, "PersistentStorage key \"%s\" is not an int; returning default", key);
            return defaultValue;
        }
    }

    /**
     * Retrieves a double value.
     *
     * @param key          The key for retrieval.
     * @param defaultValue The default value if the key is not found.
     * @return The stored double value or the default value.
     */
    public static double getDouble(String key, double defaultValue) {
        String raw;
        try {
            raw = requirePrefs().getString(key, null);
        } catch (ClassCastException e) {
            RobotLog.ww(TAG, e, "PersistentStorage key \"%s\" is not a double; returning default", key);
            return defaultValue;
        }
        if (raw == null) {
            return defaultValue;
        }
        try {
            return Double.parseDouble(raw);
        } catch (NumberFormatException e) {
            RobotLog.ww(TAG, e, "PersistentStorage key \"%s\" has invalid double \"%s\"; returning default", key, raw);
            return defaultValue;
        }
    }

    /**
     * Retrieves a boolean value.
     *
     * @param key          The key for retrieval.
     * @param defaultValue The default value if the key is not found.
     * @return The stored boolean value or the default value.
     */
    public static boolean getBoolean(String key, boolean defaultValue) {
        try {
            return requirePrefs().getBoolean(key, defaultValue);
        } catch (ClassCastException e) {
            RobotLog.ww(TAG, e, "PersistentStorage key \"%s\" is not a boolean; returning default", key);
            return defaultValue;
        }
    }

    /**
     * Retrieves a string value.
     *
     * @param key          The key for retrieval.
     * @param defaultValue The default value if the key is not found.
     * @return The stored string value or the default value.
     */
    public static String getString(String key, String defaultValue) {
        try {
            return requirePrefs().getString(key, defaultValue);
        } catch (ClassCastException e) {
            RobotLog.ww(TAG, e, "PersistentStorage key \"%s\" is not a String; returning default", key);
            return defaultValue;
        }
    }

    /**
     * Retrieves a set of strings.
     *
     * @param key          The key for retrieval.
     * @param defaultValue The default value if the key is not found.
     * @return A mutable copy of the stored set of strings, or the default value.
     */
    public static Set<String> getStringSet(String key, Set<String> defaultValue) {
        try {
            Set<String> stored = requirePrefs().getStringSet(key, null);
            return stored == null ? defaultValue : new HashSet<>(stored);
        } catch (ClassCastException e) {
            RobotLog.ww(TAG, e, "PersistentStorage key \"%s\" is not a String set; returning default", key);
            return defaultValue;
        }
    }

    /**
     * Saves an object by converting it to JSON.
     * The object CANNOT have a circular reference tree (in a field, or field of a referenced object have a reference to a parent object).
     *
     * @param key    The key for storage.
     * @param object The object to save.
     */
    public static void saveObject(String key, Object object) {
        requirePrefs().edit().putString(key, gson.toJson(object)).apply();
    }

    /**
     * Retrieves an object of the specified class type.
     *
     * @param key       The key for retrieval.
     * @param classType The class type of the stored object.
     * @param <T>       The type of object to retrieve.
     * @return The stored object, or null if not found or unreadable.
     */
    public static <T> T getObject(String key, Class<T> classType) {
        String json = getString(key, null);
        if (json == null) {
            return null;
        }
        try {
            return gson.fromJson(json, classType);
        } catch (JsonParseException e) {
            RobotLog.ww(TAG, e, "PersistentStorage key \"%s\" couldn't be parsed as %s; returning null",
                    key, classType.getSimpleName());
            return null;
        }
    }

    /**
     * Retrieves an object with a complex type (e.g., List, Map) using TypeToken.
     *
     * @param key      The key for retrieval.
     * @param typeOfT  The Type of the stored object.
     * @param <T>      The type of object to retrieve.
     * @return The stored object, or null if not found or unreadable.
     */
    public static <T> T getObject(String key, Type typeOfT) {
        String json = getString(key, null);
        if (json == null) {
            return null;
        }
        try {
            return gson.fromJson(json, typeOfT);
        } catch (JsonParseException e) {
            RobotLog.ww(TAG, e, "PersistentStorage key \"%s\" couldn't be parsed as %s; returning null",
                    key, typeOfT);
            return null;
        }
    }

    /**
     * Removes a specific key and its associated value.
     *
     * @param key The key to remove.
     */
    public static void remove(String key) {
        requirePrefs().edit().remove(key).apply();
    }

    /**
     * Clears all stored values from the persistent storage.
     */
    public static void clear() {
        requirePrefs().edit().clear().apply();
    }

    private static SharedPreferences requirePrefs() {
        SharedPreferences current = prefs;
        if (current == null) {
            throw new IllegalStateException(
                    "PersistentStorage is not initialized. Call PersistentStorage.init(hardwareMap) first.");
        }
        return current;
    }
}
