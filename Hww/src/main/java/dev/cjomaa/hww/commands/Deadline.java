package dev.cjomaa.hww.commands;

import java.util.Arrays;

/** Runs all children concurrently and interrupts unfinished children when the first listed command completes. */
final class Deadline extends Group {
    private final boolean[] finished;   // index 0 is the deadline itself
    private boolean active;

    Deadline(Command... parts) {
        super("deadline", parts, true);
        this.finished = new boolean[this.parts.size()];
        Arrays.fill(this.finished, true);
    }

    @Override
    public void start() {
        Arrays.fill(finished, true);
        active = !parts.isEmpty();
        for (int i = 0; i < parts.size() && active; i++) {
            finished[i] = false;
            try {
                parts.get(i).start();
            } catch (Throwable t) {
                finished[i] = true;
                endStartedQuietly(t);
                throw t;
            }
        }
    }

    @Override
    public void update() {
        if (!active || finished[0]) {
            return;
        }
        boolean[] done = new boolean[parts.size()];
        for (int i = 0; i < parts.size() && active; i++) {
            if (finished[i]) {
                continue;
            }
            Command part = parts.get(i);
            part.update();
            if (!active) {
                return;
            }
            done[i] = part.isDone();
        }
        if (!active) {
            return;
        }
        for (int i = 0; i < parts.size() && active; i++) {
            if (!finished[i] && done[i]) {
                finished[i] = true;
                parts.get(i).end(false);
            }
        }
        if (active && finished[0]) {
            active = false;
            endRemaining(1);
        }
    }

    @Override
    public boolean isDone() {
        return parts.isEmpty() || finished[0];
    }

    @Override
    public void end(boolean interrupted) {
        active = false;
        if (!interrupted) {
            return;
        }
        endRemaining(0);
    }

    private void endRemaining(int fromIndex) {
        Throwable failure = null;
        for (int i = fromIndex; i < parts.size(); i++) {
            if (!finished[i]) {
                finished[i] = true;
                try {
                    parts.get(i).end(true);
                } catch (Throwable t) {
                    if (failure == null) {
                        failure = t;
                    } else {
                        failure.addSuppressed(t);
                    }
                }
            }
        }
        if (failure != null) {
            rethrow(failure);
        }
    }

    private void endStartedQuietly(Throwable primary) {
        active = false;
        for (int i = 0; i < parts.size(); i++) {
            if (!finished[i]) {
                finished[i] = true;
                try {
                    parts.get(i).end(true);
                } catch (Throwable t) {
                    primary.addSuppressed(t);
                }
            }
        }
    }
}
