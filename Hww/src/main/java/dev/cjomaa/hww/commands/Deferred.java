package dev.cjomaa.hww.commands;

import java.util.Collections;
import java.util.Set;
import java.util.function.Supplier;

/** Selects a child command at start and reserves the requirements declared when the wrapper was created. */
final class Deferred implements Command {
    private final Supplier<Command> choose;
    private final Set<Object> requirements;
    private Command chosen;
    private boolean canceled;

    Deferred(Supplier<Command> choose, Set<Object> requirements) {
        this.choose = choose;
        this.requirements = Collections.unmodifiableSet(requirements);
    }

    @Override
    public void start() {
        canceled = false;
        chosen = null;
        Command picked = choose.get();
        if (canceled) {
            return;
        }
        Command selected = picked != null ? picked : Command.NONE;
        chosen = selected;
        try {
            selected.start();
        } catch (Throwable t) {
            canceled = true;
            Command active = chosen;
            chosen = null;
            if (active != null) {
                try {
                    active.end(true);
                } catch (Throwable cleanup) {
                    t.addSuppressed(cleanup);
                }
            }
            throw t;
        }
    }

    @Override
    public void update() {
        Command active = chosen;
        if (!canceled && active != null) {
            active.update();
        }
    }

    @Override
    public boolean isDone() {
        Command active = chosen;
        return canceled || active == null || active.isDone();
    }

    @Override
    public void end(boolean interrupted) {
        canceled = true;
        Command active = chosen;
        chosen = null;
        if (active != null) {
            active.end(interrupted);
        }
    }

    @Override
    public Set<Object> requirements() {
        return requirements;
    }
}
