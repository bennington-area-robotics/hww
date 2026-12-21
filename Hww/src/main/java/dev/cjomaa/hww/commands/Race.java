package dev.cjomaa.hww.commands;

import java.util.Arrays;

/** Runs all children concurrently and interrupts unfinished children when any child completes. */
final class Race extends Group {
    private final boolean[] active;
    private boolean finished = true;

    Race(Command... parts) {
        super("race", parts, true);
        this.active = new boolean[this.parts.size()];
    }

    @Override
    public void start() {
        Arrays.fill(active, false);
        finished = parts.isEmpty();
        for (int i = 0; i < parts.size() && !finished; i++) {
            active[i] = true;
            try {
                parts.get(i).start();
            } catch (Throwable t) {
                active[i] = false;
                endStartedQuietly(t);
                throw t;
            }
        }
    }

    @Override
    public void update() {
        if (finished) {
            return;
        }
        boolean[] done = new boolean[parts.size()];
        boolean anyDone = false;
        for (int i = 0; i < parts.size() && !finished; i++) {
            Command part = parts.get(i);
            part.update();
            if (finished) {
                return;
            }
            done[i] = part.isDone();
            anyDone |= done[i];
        }
        if (!finished && anyDone) {
            finished = true;
            Throwable failure = null;
            for (int i = 0; i < parts.size(); i++) {
                if (active[i]) {
                    active[i] = false;
                    try {
                        parts.get(i).end(!done[i]);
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
    }

    @Override
    public boolean isDone() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        if (finished) {
            return;
        }
        finished = true;
        if (!interrupted) {
            Arrays.fill(active, false);
            return;
        }
        Throwable failure = null;
        for (int i = 0; i < parts.size(); i++) {
            if (active[i]) {
                active[i] = false;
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
        finished = true;
        for (int i = 0; i < parts.size(); i++) {
            if (active[i]) {
                active[i] = false;
                try {
                    parts.get(i).end(true);
                } catch (Throwable t) {
                    primary.addSuppressed(t);
                }
            }
        }
    }
}
