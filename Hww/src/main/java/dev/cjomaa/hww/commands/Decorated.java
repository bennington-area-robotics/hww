package dev.cjomaa.hww.commands;

import java.util.Collection;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.Objects;
import java.util.Set;

/** Overrides requirements or scheduling options and delegates lifecycle calls to the wrapped command. */
final class Decorated implements Command {
    private final Command inner;
    private final Set<Object> requirements;
    private final boolean interruptible;
    private final IfBusy busyBehavior;

    Decorated(Command inner, Collection<Object> extraRequirements, boolean interruptible, IfBusy busyBehavior) {
        this.inner = Objects.requireNonNull(inner, "command");
        Objects.requireNonNull(extraRequirements, "requirements");
        this.busyBehavior = Objects.requireNonNull(busyBehavior, "behavior");
        Set<Object> all = new LinkedHashSet<>(inner.requirements());
        for (Object requirement : extraRequirements) {
            all.add(Objects.requireNonNull(requirement, "requirement"));
        }
        this.requirements = Collections.unmodifiableSet(all);
        this.interruptible = interruptible;
    }

    @Override
    public void start() {
        inner.start();
    }

    @Override
    public void update() {
        inner.update();
    }

    @Override
    public boolean isDone() {
        return inner.isDone();
    }

    @Override
    public void end(boolean interrupted) {
        inner.end(interrupted);
    }

    @Override
    public Set<Object> requirements() {
        return requirements;
    }

    @Override
    public boolean isInterruptible() {
        return interruptible;
    }

    @Override
    public IfBusy busyBehavior() {
        return busyBehavior;
    }
}
