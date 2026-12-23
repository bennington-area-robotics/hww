package dev.cjomaa.hww.commands;

import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

/**
 * Configures a command with callbacks for each stage of its lifecycle. Each builder method modifies this
 * instance.
 * <pre>{@code
 * Command liftUp = Command.build()
 *         .onStart(() -> lift.setTarget(28))
 *         .doneWhen(() -> !lift.isBusy())
 *         .requires(lift);
 * }</pre>
 * Without {@link #doneWhen}, the command runs until interrupted.
 */
public final class CommandBuilder implements Command {
    private static final Runnable NOTHING = () -> {};

    private Runnable start = NOTHING;
    private Runnable update = NOTHING;
    private BooleanSupplier done = () -> false;
    private Consumer<Boolean> end = interrupted -> {};
    private final Set<Object> requirements = new LinkedHashSet<>();

    CommandBuilder() {
    }

    /** Sets the callback invoked once at the start of each run. */
    public CommandBuilder onStart(Runnable start) {
        this.start = Objects.requireNonNull(start, "start");
        return this;
    }

    /** Sets the callback invoked each loop before the completion test. */
    public CommandBuilder onUpdate(Runnable update) {
        this.update = Objects.requireNonNull(update, "update");
        return this;
    }

    /** Sets the completion test evaluated after each update. Returning true ends the command normally. */
    public CommandBuilder doneWhen(BooleanSupplier done) {
        this.done = Objects.requireNonNull(done, "done");
        return this;
    }

    /** Sets the callback invoked at the end of each run. Its argument is true on interruption. */
    public CommandBuilder onEnd(Consumer<Boolean> end) {
        this.end = Objects.requireNonNull(end, "end");
        return this;
    }

    /** Adds resources to the set reserved by this command and returns the same builder. */
    @Override
    public CommandBuilder requires(Object... more) {
        Objects.requireNonNull(more, "more");
        for (Object requirement : more) {
            requirements.add(Objects.requireNonNull(requirement, "requirement"));
        }
        return this;
    }

    @Override
    public void start() {
        start.run();
    }

    @Override
    public void update() {
        update.run();
    }

    @Override
    public boolean isDone() {
        return done.getAsBoolean();
    }

    @Override
    public void end(boolean interrupted) {
        end.accept(interrupted);
    }

    @Override
    public Set<Object> requirements() {
        return Collections.unmodifiableSet(requirements);
    }
}
