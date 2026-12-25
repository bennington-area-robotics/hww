package dev.cjomaa.hww.commands;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.function.Consumer;

/**
 * Schedules commands for one opmode run. HWW updates the scheduler after {@code onInitLoop()} or
 * {@code onTick()} and before updating mechanism controls.
 * <p>
 * Each running command reserves its {@link Command#requirements() requirements}. By default, a new command
 * interrupts conflicting commands. If any conflict is {@link Command#uninterruptible() uninterruptible}, the
 * scheduler skips the new command. {@link Command#ifBusy} can instead specify {@link IfBusy#WAIT} or
 * {@link IfBusy#SKIP}.
 * <p>
 * After START, a {@linkplain #setDefault default command} starts whenever all its requirements are free. A
 * default always yields to a conflicting scheduled command and restarts from the beginning once the
 * resources are free.
 */
public final class Scheduler {
    private final List<Command> pending = new ArrayList<>();
    private final List<Command> running = new ArrayList<>();
    private final Map<Object, Command> holders = new HashMap<>();
    private final List<Command> waiting = new ArrayList<>();
    private final List<Command> defaults = new ArrayList<>();
    private final Consumer<Command> onFinished;

    public Scheduler() {
        this(command -> {});
    }

    /** Observes normal completions after end(false), preserving the scheduled command's identity. */
    public Scheduler(Consumer<Command> onFinished) {
        this.onFinished = Objects.requireNonNull(onFinished, "onFinished");
    }

    /**
     * Queues {@code action} for the next scheduler update. Actions queued from {@code onInitLoop()} or
     * {@code onTick()} are processed in the same loop. Actions queued during a scheduler update are
     * processed in the next loop. Rescheduling a running instance follows the same conflict policy as a
     * shared requirement.
     * <p>
     * A command is scheduled as it is. Use that instance for cancellation, including any wrappers returned
     * by {@link Command#ifBusy} or {@link Command#uninterruptible()}. Plain code runs once and can't be
     * canceled.
     */
    public void schedule(Action action) {
        Command command = Commands.command(Objects.requireNonNull(action, "action"));
        waiting.remove(command);
        if (!pending.contains(command)) {
            pending.add(command);
        }
    }

    private void resolve(Command command) {
        Set<Command> conflicts = new LinkedHashSet<>();
        if (running.contains(command)) {
            conflicts.add(command);
        }
        for (Object requirement : command.requirements()) {
            Command holder = holders.get(requirement);
            if (holder != null) {
                conflicts.add(holder);
            }
        }
        boolean busy = false;
        boolean protectedByUninterruptible = false;
        for (Command conflict : conflicts) {
            if (defaults.contains(conflict)) {
                continue;   // defaults always make way
            }
            busy = true;
            if (!conflict.isInterruptible()) {
                protectedByUninterruptible = true;
            }
        }
        if (busy) {
            switch (command.busyBehavior()) {
                case SKIP:
                    return;
                case WAIT:
                    waiting.add(command);
                    return;
                case INTERRUPT:
                default:
                    if (protectedByUninterruptible) {
                        return;
                    }
            }
        }
        for (Command conflict : conflicts) {
            stop(conflict, true);
        }
        begin(command);
    }

    /**
     * Interrupts a running command or removes it from the pending and waiting queues. A canceled default
     * remains registered.
     */
    public void cancel(Command command) {
        pending.remove(command);
        waiting.remove(command);
        stop(command, true);
    }

    /**
     * Interrupts all running commands and clears both queues. Registered defaults can restart on the next
     * active loop.
     */
    public void cancelAll() {
        pending.clear();
        waiting.clear();
        for (Command command : new ArrayList<>(running)) {
            stop(command, true);
        }
    }

    /** @return whether {@code command} is running, queued, or waiting to run. */
    public boolean isScheduled(Command command) {
        return running.contains(command) || pending.contains(command) || waiting.contains(command);
    }

    /** @return whether {@code command} is running. */
    public boolean isRunning(Command command) {
        return running.contains(command);
    }

    /** @return a compact summary of running, waiting, and default commands for live debugging. */
    public String diagnosticSummary() {
        return "running=" + running.size()
                + ", waiting=" + waiting.size()
                + ", pending=" + pending.size()
                + ", defaults=" + defaults.size()
                + ", held=" + holders.size();
    }

    /**
     * Registers a command to run after START whenever all its requirements are free. Replaces any default
     * that shares a requirement with it.
     * @throws IllegalArgumentException if the command has no requirements
     */
    public void setDefault(Command command) {
        Objects.requireNonNull(command, "command");
        if (command.requirements().isEmpty()) {
            throw new IllegalArgumentException("A default command needs requirements, so it knows when to run");
        }
        for (Command existing : new ArrayList<>(defaults)) {
            for (Object requirement : command.requirements()) {
                if (existing.requirements().contains(requirement)) {
                    removeDefault(existing);
                    break;
                }
            }
        }
        defaults.add(command);
    }

    /** Stops using {@code command} as a default, interrupting it if it's running. */
    public void removeDefault(Command command) {
        if (defaults.remove(command)) {
            stop(command, true);
        }
    }

    /**
     * Processes new commands, retries waiting commands, starts eligible defaults, then updates each running
     * command. Commands queued during this update are processed on the next call.
     */
    public void update() {
        update(true);
    }

    /** Steps scheduled commands during INIT. Automatic defaults begin at START. */
    public void updateDuringInit() {
        update(false);
    }

    private void update(boolean startDefaults) {
        List<Command> scheduled = new ArrayList<>(pending);
        pending.clear();
        for (Command command : scheduled) {
            resolve(command);
        }
        for (Command command : new ArrayList<>(waiting)) {
            if (waiting.contains(command) && heldOnlyByDefaults(command)) {
                waiting.remove(command);
                for (Object requirement : command.requirements()) {
                    Command holder = holders.get(requirement);
                    if (holder != null) {
                        stop(holder, true);
                    }
                }
                begin(command);
            }
        }
        if (startDefaults) {
            for (Command command : defaults) {
                if (!running.contains(command) && allFree(command)) {
                    begin(command);
                }
            }
        }
        for (Command command : new ArrayList<>(running)) {
            if (!running.contains(command)) {
                continue;   // stopped by another command this loop
            }
            command.update();
            if (running.contains(command) && command.isDone()) {
                stop(command, false);
            }
        }
    }

    private void begin(Command command) {
        running.add(command);
        for (Object requirement : command.requirements()) {
            holders.put(requirement, command);
        }
        command.start();
    }

    private void stop(Command command, boolean interrupted) {
        if (!running.remove(command)) {
            return;
        }
        for (Object requirement : command.requirements()) {
            if (holders.get(requirement) == command) {
                holders.remove(requirement);
            }
        }
        command.end(interrupted);
        if (!interrupted) {
            onFinished.accept(command);
        }
    }

    private boolean allFree(Command command) {
        for (Object requirement : command.requirements()) {
            if (holders.containsKey(requirement)) {
                return false;
            }
        }
        return true;
    }

    private boolean heldOnlyByDefaults(Command command) {
        for (Object requirement : command.requirements()) {
            Command holder = holders.get(requirement);
            if (holder != null && !defaults.contains(holder)) {
                return false;
            }
        }
        return true;
    }
}
