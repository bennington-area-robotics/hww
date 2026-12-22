package dev.cjomaa.hww.core;

import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Thread-safe telemetry for the Driver Station and Panels, with logging to the Control Hub.
 * <ul>
 * <li>{@link #show} reads a supplier each loop for live values.</li>
 * <li>{@link #put} stores a value until the entry changes or is removed.</li>
 * <li>{@link #log} writes every message to the hub log. The Driver Station also shows the last
 * {@value Display#LOG_LINES_SHOWN} non-debug messages.</li>
 * </ul>
 * <pre>{@code
 * display.show("Lift", lift::getPosition, "in");
 * display.section("Shooter")
 *         .show("Speed", flywheel::getVelocity, "rpm")
 *         .show("Ready", () -> !flywheel.isBusy());
 * display.put("Intake", "jammed");                 // later: display.put("Intake", "clear")
 * display.log.info("Picked up sample");
 * display.debug("Raw ticks/s", flywheel::getRawVelocity);   // Panels only
 * }</pre>
 * Access the display through {@code display} in an opmode, {@code display()} in a robot, or
 * {@link #current()} elsewhere. Sections and entries retain insertion order. Numbers default to one decimal
 * place. If a supplier throws, the display substitutes a warning and logs the failure once. The opmode
 * continues running.
 */
public final class Display {
    static final int LOG_LINES_SHOWN = 5;
    static final int DEFAULT_DECIMALS = 1;
    private static final String LOG_TAG = "HWW";
    private static final BooleanSupplier ALWAYS = () -> true;
    private static final Display DETACHED = new Display(null, null, (level, message) -> {});
    private static volatile Display current;

    /** Where entries are mirrored for debugging: Panels, in an opmode. */
    interface Panels {
        void addData(String key, Object value);

        void addLine(String line);

        void update();
    }

    /** Where log lines are written: the Control Hub's log, in an opmode. */
    interface LogWriter {
        void write(Level level, String message);
    }

    public enum Level { DEBUG, INFO, WARN, ERROR }

    private final Object lock = new Object();
    private final Telemetry driverStation;
    private final Panels panels;
    private final LogWriter logWriter;
    private final Section root = new Section(null);
    private final List<Object> blocks = new ArrayList<>();   // root entries and sections, in order of first appearance
    private final Map<String, Section> sections = new HashMap<>();
    private final ArrayDeque<LogLine> recentLogs = new ArrayDeque<>();
    private final long startNanos = System.nanoTime();
    private boolean cachingUpdate;

    /** Writes messages to the hub log and displays recent non-debug messages. See {@link Log}. */
    public final Log log = new Log();

    Display(Telemetry driverStation, Panels panels, LogWriter logWriter) {
        this.driverStation = driverStation;
        this.panels = panels;
        this.logWriter = logWriter;
        if (driverStation != null) {
            driverStation.setAutoClear(false);
            driverStation.setDisplayFormat(Telemetry.DisplayFormat.HTML);
            driverStation.setCaptionValueSeparator("");
            driverStation.setItemSeparator("");
            // One item holding the whole screen, built when the SDK sends it.
            driverStation.addData("", this::renderDriverStation);
        }
    }

    /** @return the running opmode's display, or one that shows nothing when no opmode is running. */
    public static Display current() {
        Display running = current;
        return running != null ? running : DETACHED;
    }

    static void setCurrent(Display display) {
        current = display;
    }

    static void clearCurrent(Display display) {
        if (current == display) {
            current = null;
        }
    }

    static void writeToRobotLog(Level level, String message) {
        switch (level) {
            case DEBUG:
                RobotLog.dd(LOG_TAG, message);
                break;
            case INFO:
                RobotLog.ii(LOG_TAG, message);
                break;
            case WARN:
                RobotLog.ww(LOG_TAG, message);
                break;
            default:
                RobotLog.ee(LOG_TAG, message);
                break;
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Top-level entries
    // ---------------------------------------------------------------------------------------------

    /** Reads {@code value} each loop. Reusing a key replaces its source in place. */
    public Entry show(String key, Supplier<?> value) {
        return root.show(key, value);
    }

    /** Shows {@code value}, read every loop, followed by {@code unit}. */
    public Entry show(String key, Supplier<?> value, String unit) {
        return root.show(key, value, unit);
    }

    /**
     * Stores a fixed value under {@code key}, replacing any supplier and preserving the entry's position and
     * unit.
     */
    public Entry put(String key, Object value) {
        return root.put(key, value);
    }

    /** Shows {@code value}, followed by {@code unit}, until the key is put again. */
    public Entry put(String key, Object value, String unit) {
        return root.put(key, value, unit);
    }

    /** Reads {@code value} each loop for Panels only. */
    public Entry debug(String key, Supplier<?> value) {
        return root.debug(key, value);
    }

    /** Removes a top-level entry. */
    public void remove(String key) {
        root.remove(key);
    }

    /** @return the section titled {@code title}, created at the end the first time. */
    public Section section(String title) {
        Objects.requireNonNull(title, "title");
        synchronized (lock) {
            Section section = sections.get(title);
            if (section == null) {
                section = new Section(title);
                sections.put(title, section);
                blocks.add(section);
            }
            return section;
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Sections and entries
    // ---------------------------------------------------------------------------------------------

    /** A titled group of entries. */
    public final class Section {
        private final String title;
        private final LinkedHashMap<String, Entry> entries = new LinkedHashMap<>();
        private BooleanSupplier visible = ALWAYS;

        private Section(String title) {
            this.title = title;
        }

        public Entry show(String key, Supplier<?> value) {
            return show(key, value, null);
        }

        public Entry show(String key, Supplier<?> value, String unit) {
            Objects.requireNonNull(value, "value");
            synchronized (lock) {
                Entry entry = entry(key);
                entry.source = value;
                entry.unit = unit;
                entry.debugOnly = false;
                return entry;
            }
        }

        public Entry put(String key, Object value) {
            synchronized (lock) {
                Entry entry = entry(key);
                entry.source = null;
                entry.value = value;
                entry.debugOnly = false;
                return entry;
            }
        }

        public Entry put(String key, Object value, String unit) {
            synchronized (lock) {
                Entry entry = put(key, value);
                entry.unit = unit;
                return entry;
            }
        }

        public Entry debug(String key, Supplier<?> value) {
            synchronized (lock) {
                Entry entry = show(key, value);
                entry.debugOnly = true;
                return entry;
            }
        }

        public void remove(String key) {
            synchronized (lock) {
                Entry entry = entries.remove(key);
                if (entry != null && title == null) {
                    blocks.remove(entry);
                }
            }
        }

        /** Shows the whole section only while {@code condition} is true. */
        public Section whenever(BooleanSupplier condition) {
            synchronized (lock) {
                visible = Objects.requireNonNull(condition, "condition");
            }
            return this;
        }

        private Entry entry(String key) {
            Objects.requireNonNull(key, "key");
            Entry entry = entries.get(key);
            if (entry == null) {
                entry = new Entry(this, key);
                entries.put(key, entry);
                if (title == null) {
                    blocks.add(entry);
                }
            }
            return entry;
        }
    }

    /** One line on the display. */
    public final class Entry {
        private final Section section;
        private final String key;
        private Supplier<?> source;
        private Object value;
        private String unit;
        private int decimals = DEFAULT_DECIMALS;
        private BooleanSupplier visible = ALWAYS;
        private boolean debugOnly;
        private boolean failing;
        private boolean sampledThisUpdate;
        private Object sampledValue;

        private Entry(Section section, String key) {
            this.section = section;
            this.key = key;
        }

        /** Shows this entry only while {@code condition} is true. */
        public Entry whenever(BooleanSupplier condition) {
            synchronized (lock) {
                visible = Objects.requireNonNull(condition, "condition");
            }
            return this;
        }

        /** How many decimal places numbers show (default {@value Display#DEFAULT_DECIMALS}). */
        public Entry decimals(int places) {
            if (places < 0) {
                throw new IllegalArgumentException("places must be 0 or more");
            }
            synchronized (lock) {
                decimals = places;
            }
            return this;
        }

        public void remove() {
            section.remove(key);
        }

        /** Another entry in the same section, for chaining. */
        public Entry show(String key, Supplier<?> value) {
            return section.show(key, value);
        }

        /** Another entry in the same section, for chaining. */
        public Entry show(String key, Supplier<?> value, String unit) {
            return section.show(key, value, unit);
        }

        /** Another entry in the same section, for chaining. */
        public Entry put(String key, Object value) {
            return section.put(key, value);
        }

        /** Another entry in the same section, for chaining. */
        public Entry put(String key, Object value, String unit) {
            return section.put(key, value, unit);
        }

        /** Another Panels-only entry in the same section, for chaining. */
        public Entry debug(String key, Supplier<?> value) {
            return section.debug(key, value);
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Log
    // ---------------------------------------------------------------------------------------------

    /**
     * Writes every message to the Control Hub log under the {@code HWW} tag. The Driver Station shows the
     * latest {@value Display#LOG_LINES_SHOWN} info, warning, and error messages, newest first, with elapsed
     * time since INIT.
     */
    public final class Log {
        private Log() {
        }

        public void debug(String message) {
            add(Level.DEBUG, message);
        }

        public void info(String message) {
            add(Level.INFO, message);
        }

        public void warn(String message) {
            add(Level.WARN, message);
        }

        public void error(String message) {
            add(Level.ERROR, message);
        }

        public void debug(String format, Object... args) {
            add(Level.DEBUG, String.format(Locale.US, format, args));
        }

        public void info(String format, Object... args) {
            add(Level.INFO, String.format(Locale.US, format, args));
        }

        public void warn(String format, Object... args) {
            add(Level.WARN, String.format(Locale.US, format, args));
        }

        public void error(String format, Object... args) {
            add(Level.ERROR, String.format(Locale.US, format, args));
        }

        private void add(Level level, String message) {
            String safe = String.valueOf(message);
            logWriter.write(level, safe);
            if (level == Level.DEBUG) {
                return;
            }
            synchronized (lock) {
                recentLogs.addFirst(new LogLine(level, safe, (System.nanoTime() - startNanos) / 1e9));
                while (recentLogs.size() > LOG_LINES_SHOWN) {
                    recentLogs.removeLast();
                }
            }
        }
    }

    private static final class LogLine {
        final Level level;
        final String message;
        final double seconds;

        LogLine(Level level, String message, double seconds) {
            this.level = level;
            this.message = message;
            this.seconds = seconds;
        }

        String time() {
            int whole = (int) seconds;
            return String.format(Locale.US, "%d:%02d", whole / 60, whole % 60);
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Output
    // ---------------------------------------------------------------------------------------------

    /** Updates Panels each loop and submits telemetry to the Driver Station at the SDK's transmission rate. */
    void update() {
        synchronized (lock) {
            cachingUpdate = true;
            for (Object block : blocks) {
                if (block instanceof Entry) {
                    ((Entry) block).sampledThisUpdate = false;
                } else {
                    for (Entry entry : ((Section) block).entries.values()) {
                        entry.sampledThisUpdate = false;
                    }
                }
            }
        }
        try {
            if (driverStation != null) {
                driverStation.update();
            }
            if (panels != null) {
                synchronized (lock) {
                    for (Object block : new ArrayList<>(blocks)) {
                        if (block instanceof Entry) {
                            sendToPanels(null, (Entry) block);
                        } else {
                            Section section = (Section) block;
                            if (isTrue(section.visible)) {
                                for (Entry entry : new ArrayList<>(section.entries.values())) {
                                    sendToPanels(section.title, entry);
                                }
                            }
                        }
                    }
                    for (LogLine line : recentLogs) {
                        panels.addLine(line.time() + " " + line.level + " " + line.message);
                    }
                }
                panels.update();
            }
        } finally {
            synchronized (lock) {
                cachingUpdate = false;
            }
        }
    }

    private void sendToPanels(String title, Entry entry) {
        if (!isTrue(entry.visible)) {
            return;
        }
        String key = (title != null ? title + "/" : "") + entry.key
                + (entry.unit != null ? " (" + entry.unit + ")" : "");
        Object value = read(entry);
        panels.addData(key,
                value instanceof Number ? value : format(value, entry.decimals));   // numbers stay numbers for graphs
    }

    /** The whole Driver Station screen, as HTML. */
    String renderDriverStation() {
        synchronized (lock) {
            List<String> lines = new ArrayList<>();
            for (Object block : new ArrayList<>(blocks)) {
                if (block instanceof Entry) {
                    Entry entry = (Entry) block;
                    if (!entry.debugOnly && isTrue(entry.visible)) {
                        lines.add(line(entry));
                    }
                    continue;
                }
                Section section = (Section) block;
                if (!isTrue(section.visible)) {
                    continue;
                }
                List<String> shown = new ArrayList<>();
                for (Entry entry : new ArrayList<>(section.entries.values())) {
                    if (!entry.debugOnly && isTrue(entry.visible)) {
                        shown.add("&nbsp;&nbsp;" + line(entry));
                    }
                }
                if (!shown.isEmpty()) {
                    lines.add("<b>" + escape(section.title) + "</b>");
                    lines.addAll(shown);
                }
            }
            if (!recentLogs.isEmpty()) {
                lines.add("<b>Log</b>");
                for (LogLine log : recentLogs) {
                    String text = "&nbsp;&nbsp;" + log.time() + " " + escape(log.message);
                    String color = log.level == Level.ERROR ? "#ff5252" : log.level == Level.WARN ? "#ffb300" : null;
                    lines.add(color == null ? text : "<font color='" + color + "'>" + text + "</font>");
                }
            }
            return String.join("<br>", lines);
        }
    }

    private String line(Entry entry) {
        Object value = read(entry);
        String shown = format(value, entry.decimals);
        if (entry.unit != null && !(value instanceof Failure)) {
            shown += " " + entry.unit;
        }
        return escape(entry.key) + ": " + escape(shown);
    }

    private Object read(Entry entry) {
        if (entry.source == null) {
            return entry.value;
        }
        if (cachingUpdate && entry.sampledThisUpdate) {
            return entry.sampledValue;
        }
        Object result;
        try {
            result = entry.source.get();
            entry.failing = false;
        } catch (RuntimeException e) {
            if (!entry.failing) {
                entry.failing = true;
                log.error("\"" + entry.key + "\" couldn't be read: " + e);
            }
            result = new Failure(e);
        }
        if (cachingUpdate) {
            entry.sampledValue = result;
            entry.sampledThisUpdate = true;
        }
        return result;
    }

    private static boolean isTrue(BooleanSupplier condition) {
        try {
            return condition.getAsBoolean();
        } catch (RuntimeException e) {
            return true;   // show it rather than hide a problem
        }
    }

    static String format(Object value, int decimals) {
        if (value == null) {
            return "-";
        }
        if (value instanceof Failure) {
            return "⚠ " + ((Failure) value).error.getClass().getSimpleName();
        }
        if (value instanceof Double || value instanceof Float) {
            double number = ((Number) value).doubleValue();
            if (Double.isNaN(number)) {
                return "-";
            }
            if (Double.isInfinite(number)) {
                return number > 0 ? "∞" : "-∞";
            }
            String text = String.format(Locale.US, "%." + decimals + "f", number);
            return text.matches("-0(\\.0+)?") ? text.substring(1) : text;
        }
        return String.valueOf(value);
    }

    private static String escape(String text) {
        return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;");
    }

    /** A value that couldn't be read. */
    private static final class Failure {
        final RuntimeException error;

        Failure(RuntimeException error) {
            this.error = error;
        }
    }
}
