package dev.cjomaa.hww.commands;

import java.util.Arrays;

/** Runs all children concurrently until every child completes. */
final class Parallel extends Group {
    private final boolean[] finished;
    private boolean active;

    Parallel(Command... parts) {
        super("parallel", parts, true);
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
        for (int i = 0; i < parts.size() && active; i++) {
            if (finished[i]) {
                continue;
            }
            Command part = parts.get(i);
            part.update();
            if (!active) {
                return;
            }
            if (part.isDone()) {
                finished[i] = true;
                part.end(false);
            }
        }
    }

    @Override
    public boolean isDone() {
        for (boolean done : finished) {
            if (!done) {
                return false;
            }
        }
        return true;
    }

    @Override
    public void end(boolean interrupted) {
        active = false;
        if (!interrupted) {
            return;
        }
        Throwable failure = null;
        for (int i = 0; i < parts.size(); i++) {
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
