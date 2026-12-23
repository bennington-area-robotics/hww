package dev.cjomaa.hww.commands;

import java.util.Arrays;
import java.util.Collections;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;

/**
 * An action that the scheduler advances once per loop. A command can wait for a mechanism or a timer while
 * the rest of the opmode continues to run.
 * <pre>{@code
 * schedule(sequence(
 *         lift.moveTo(28),
 *         parallel(arm.moveTo(95), waitSeconds(0.3)),
 *         claw::open));
 * }</pre>
 * Create commands with {@link #build()} or the factories in {@link Commands}. The scheduler reserves each
 * command's {@link #requirements()} until it ends. By default, a new command interrupts conflicting
 * commands. See {@link #ifBusy} and {@link #uninterruptible()} for other conflict policies.
 * <p>
 * A command is an {@link Action}, and so is plain code. Methods that run things take actions, so
 * {@code sequence(lift.moveTo(28), claw::open)} needs no wrapper around the code. A lambda is never a
 * {@code Command}, though: where one is needed, wrap the code in {@link Commands#run}.
 * <p>
 * Each run begins with {@link #start()}. The scheduler calls {@link #update()} and then checks
 * {@link #isDone()} each loop. A started command receives one {@link #end(boolean)} call on completion or
 * interruption. The same instance can run again after it ends. Use separate instances for concurrent runs.
 * <p>
 * A class that implements this interface must write {@link #start()} and {@link #isDone()}.
 * <p>
 * Keep the instance passed to {@code schedule} for cancellation. {@link #ifBusy} and
 * {@link #uninterruptible()} return wrappers. {@link #requires} also returns a wrapper unless called on a
 * {@link CommandBuilder}.
 */
public interface Command extends Action {
    /** A command that completes on its first update without performing an action. */
    Command NONE = new Command() {
        @Override
        public void start() {
        }

        @Override
        public boolean isDone() {
            return true;
        }
    };

    /** Starts building a command from lambdas: {@code Command.build().onStart(...).doneWhen(...).requires(...)}. */
    static CommandBuilder build() {
        return new CommandBuilder();
    }

    /** Called once when the command begins. */
    @Override
    void start();

    /** The scheduler calls this once per loop while the command is active, including its first loop. */
    default void update() {
    }

    /** Checked after each {@link #update()}; once true, the command ends. */
    boolean isDone();

    /**
     * Called once per started run. {@code interrupted} is false on normal completion and true on
     * cancellation or interruption.
     */
    default void end(boolean interrupted) {
    }

    /** Returns the resources this command reserves. Commands with a shared requirement cannot run concurrently. */
    default Set<Object> requirements() {
        return Collections.emptySet();
    }

    /** Returns whether a conflicting command can interrupt this scheduled command. Defaults always yield. */
    default boolean isInterruptible() {
        return true;
    }

    /** Returns the scheduling policy for conflicts with running non-default commands. */
    default IfBusy busyBehavior() {
        return IfBusy.INTERRUPT;
    }

    // ---------------------------------------------------------------------------------------------
    // Combining
    // ---------------------------------------------------------------------------------------------

    /** Returns a sequence that runs this command first, followed by {@code next} in order. */
    default Command then(Action... next) {
        return Commands.sequence(Commands.prepend(this, next));
    }

    /** Returns a parallel group that finishes when this command and all {@code others} finish. */
    default Command with(Action... others) {
        return Commands.parallel(Commands.prepend(this, others));
    }

    /** Runs the commands concurrently. The first completion interrupts any unfinished commands. */
    default Command raceWith(Action... others) {
        return Commands.race(Commands.prepend(this, others));
    }

    /** Interrupts this command if {@code condition} becomes true before the command finishes. */
    default Command until(BooleanSupplier condition) {
        return Commands.race(this, Commands.waitUntil(condition));
    }

    /** Interrupts this command if it is still running after {@code seconds} seconds. */
    default Command withTimeout(double seconds) {
        return Commands.race(this, Commands.waitSeconds(seconds));
    }

    /** Skips this command if {@code condition} is true at the start of the run. */
    default Command unless(BooleanSupplier condition) {
        return Commands.either(condition, NONE, this);
    }

    // ---------------------------------------------------------------------------------------------
    // Scheduling options
    // ---------------------------------------------------------------------------------------------

    /** Returns a wrapper that reserves the additional resources in {@code more} for the entire run. */
    default Command requires(Object... more) {
        Objects.requireNonNull(more, "more");
        return new Decorated(this, Arrays.asList(more), isInterruptible(), busyBehavior());
    }

    /**
     * Prevents other scheduled commands from interrupting this command. Conflicting commands are skipped
     * unless they specify {@link IfBusy#WAIT}. Explicit cancellation still works.
     */
    default Command uninterruptible() {
        return new Decorated(this, Collections.emptyList(), false, busyBehavior());
    }

    /** Returns a wrapper that applies {@code behavior} when a required resource is already reserved. */
    default Command ifBusy(IfBusy behavior) {
        return new Decorated(this, Collections.emptyList(), isInterruptible(),
                Objects.requireNonNull(behavior, "behavior"));
    }
}
