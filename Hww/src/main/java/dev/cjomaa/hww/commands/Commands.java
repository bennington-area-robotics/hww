package dev.cjomaa.hww.commands;

import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.LinkedHashSet;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.SortedMap;
import java.util.TreeMap;
import java.util.function.BooleanSupplier;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

/**
 * Factories for individual commands and command groups. A group reserves all of its children's requirements
 * until the group ends. {@link #parallel}, {@link #race}, and {@link #deadline} reject duplicate instances
 * and shared requirements. A {@link #sequence} can reuse the same control in multiple steps. Use
 * {@code import static dev.cjomaa.hww.commands.Commands.*;} for unqualified factory calls.
 * <pre>{@code
 * schedule(sequence(
 *         parallel(lift.moveTo(28), arm.moveTo(95)),
 *         claw::open,
 *         waitSeconds(0.3),
 *         either(() -> hasSample, score(), intake())));
 * }</pre>
 * These factories take {@link Action}s: commands, or plain code such as {@code claw::open}, which runs once.
 */
public final class Commands {
    /** For tests: the clock {@link #waitSeconds} reads. */
    static LongSupplier clock = System::nanoTime;

    private Commands() {
    }

    // ---------------------------------------------------------------------------------------------
    // Single steps
    // ---------------------------------------------------------------------------------------------

    /**
     * Makes a command that runs {@code action} once, at command start, and completes on the first update.
     * Code passed as an {@link Action} does the same, so {@code sequence(claw::open, ...)} needs no
     * {@code run}. Use this where a {@link Command} is needed: to chain onto the code, as in
     * {@code run(claw::open).requires(claw)}, or to keep it in a {@code Command} variable.
     * <p>
     * It runs the code once. To run code every loop, use {@link #repeat(Action)}. Before {@link Action} existed,
     * this method was named {@code instant}, and {@code run} was the every-loop one.
     */
    public static Command run(Runnable action) {
        return Command.build().onStart(Objects.requireNonNull(action, "action")).doneWhen(() -> true);
    }

    /**
     * Completes after the specified duration in seconds, measured from command start. Other commands
     * continue running.
     */
    public static Command waitSeconds(double seconds) {
        if (!(seconds >= 0)) {
            throw new IllegalArgumentException("seconds must be 0 or more");
        }
        long[] startNanos = new long[1];
        return Command.build()
                .onStart(() -> startNanos[0] = clock.getAsLong())
                .doneWhen(() -> clock.getAsLong() - startNanos[0] >= seconds * 1e9);
    }

    /** Checks {@code condition} on every update and finishes on the first true result. */
    public static Command waitUntil(BooleanSupplier condition) {
        return Command.build().doneWhen(Objects.requireNonNull(condition, "condition"));
    }

    // ---------------------------------------------------------------------------------------------
    // Groups. Each requires everything its parts require, for its whole run.
    // ---------------------------------------------------------------------------------------------

    /** Runs actions in order. When a step finishes, the next step starts and updates in the same loop. */
    public static Command sequence(Action... actions) {
        return new Sequence(commands(actions));
    }

    /** Starts all actions together and finishes when every one has completed. */
    public static Command parallel(Action... actions) {
        return new Parallel(commands(actions));
    }

    /** Starts all actions together and interrupts unfinished ones when any of them finishes. */
    public static Command race(Action... actions) {
        return new Race(commands(actions));
    }

    /**
     * Runs all actions concurrently. When {@code deadline} finishes, the group interrupts any remaining
     * ones.
     */
    public static Command deadline(Action deadline, Action... others) {
        return new Deadline(commands(prepend(deadline, others)));
    }

    /**
     * Runs {@code action} again and again until the command is interrupted. Each repeat starts in the loop
     * after the previous run ends. Given code, it runs the code once every loop:
     * {@code repeat(() -> turret.setTarget(angleToGoal()))}. For a set number of runs, add a count.
     */
    public static Command repeat(Action action) {
        return new Repeat(command(Objects.requireNonNull(action, "action")), Repeat.FOREVER);
    }

    /**
     * Runs {@code action} the specified number of times. Each repeat starts in the loop after the previous
     * run ends.
     */
    public static Command repeat(Action action, int times) {
        if (times < 0) {
            throw new IllegalArgumentException("times must be 0 or more");
        }
        return new Repeat(command(Objects.requireNonNull(action, "action")), times);
    }

    // ---------------------------------------------------------------------------------------------
    // Choices, made when the command starts
    // ---------------------------------------------------------------------------------------------

    /** Evaluates {@code condition} at start and runs the selected branch. Reserves both branches' requirements. */
    public static Command either(BooleanSupplier condition, Action ifTrue, Action ifFalse) {
        Objects.requireNonNull(condition, "condition");
        Command yes = command(Objects.requireNonNull(ifTrue, "ifTrue"));
        Command no = command(Objects.requireNonNull(ifFalse, "ifFalse"));
        Set<Object> requirements = new LinkedHashSet<>(yes.requirements());
        requirements.addAll(no.requirements());
        return new Deferred(() -> condition.getAsBoolean() ? yes : no, requirements);
    }

    /**
     * Reads {@code key} at start and runs the matching action. An unmapped key completes immediately. The
     * scheduler reserves the requirements of all choices.
     */
    @SuppressWarnings("unchecked")
    public static <K> Command select(Supplier<K> key, Map<K, ? extends Action> choices) {
        Objects.requireNonNull(key, "key");
        Objects.requireNonNull(choices, "choices");
        Map<K, Command> copy;
        if (choices instanceof SortedMap) {
            copy = new TreeMap<>(((SortedMap<K, ? extends Action>) choices).comparator());
        } else if (choices instanceof IdentityHashMap) {
            copy = new IdentityHashMap<>(choices.size());
        } else {
            copy = new HashMap<>(choices.size());
        }
        Set<Object> requirements = new LinkedHashSet<>();
        for (Map.Entry<K, ? extends Action> entry : choices.entrySet()) {
            Action choice = Objects.requireNonNull(entry.getValue(),
                    "select choice for key " + entry.getKey() + " is null");
            Command cmd = command(choice);
            copy.put(entry.getKey(), cmd);
            requirements.addAll(cmd.requirements());
        }
        return new Deferred(() -> copy.get(key.get()), requirements);
    }

    /**
     * Calls {@code factory} at the start of each run so the command can use current sensor readings. Declare
     * all possible requirements here. The scheduler reserves them before calling the factory.
     */
    public static Command defer(Supplier<? extends Action> factory, Object... requirements) {
        Objects.requireNonNull(factory, "factory");
        Objects.requireNonNull(requirements, "requirements");
        Set<Object> reqs = new LinkedHashSet<>();
        for (Object requirement : requirements) {
            reqs.add(Objects.requireNonNull(requirement, "requirement"));
        }
        return new Deferred(() -> command(factory.get()), reqs);
    }

    // ---------------------------------------------------------------------------------------------
    // Actions into commands
    // ---------------------------------------------------------------------------------------------

    /**
     * @return {@code action} itself if it is a command, so that it keeps its identity for cancellation, or
     * plain code wrapped as {@link #run}. Null stays null for the caller to report or ignore.
     */
    static Command command(Action action) {
        if (action == null || action instanceof Command) {
            return (Command) action;
        }
        return run(action::start);
    }

    static Command[] commands(Action[] actions) {
        Command[] commands = new Command[actions.length];
        for (int i = 0; i < actions.length; i++) {
            commands[i] = command(actions[i]);
        }
        return commands;
    }

    static Action[] prepend(Action first, Action... rest) {
        Action[] all = new Action[rest.length + 1];
        all[0] = first;
        System.arraycopy(rest, 0, all, 1, rest.length);
        return all;
    }
}
