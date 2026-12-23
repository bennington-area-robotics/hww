package dev.cjomaa.hww.commands;

import java.util.Set;

/** Restarts the child in the loop after it completes, up to the requested count or until interrupted. */
final class Repeat implements Command {
    static final int FOREVER = -1;

    private final Command part;
    private final int times;
    private int count;
    private boolean running;
    private boolean partActive;
    private boolean restartNext;

    Repeat(Command part, int times) {
        this.part = part;
        this.times = times;
    }

    @Override
    public void start() {
        count = 0;
        restartNext = false;
        partActive = false;
        running = times != 0;
        if (running) {
            startPart();
        }
    }

    @Override
    public void update() {
        if (!running) {
            return;
        }
        if (restartNext) {
            restartNext = false;
            startPart();
        }
        if (!running || !partActive) {
            return;
        }
        part.update();
        if (!running || !partActive) {
            return;
        }
        if (part.isDone()) {
            partActive = false;
            count++;
            if (times == FOREVER || count < times) {
                restartNext = true;   // so something done at once still runs only once per loop
            } else {
                running = false;
            }
            part.end(false);
        }
    }

    @Override
    public boolean isDone() {
        return !running;
    }

    @Override
    public void end(boolean interrupted) {
        boolean shouldEndPart = interrupted && partActive;
        running = false;
        partActive = false;
        restartNext = false;
        if (shouldEndPart) {
            part.end(true);   // only if a run is in progress
        }
    }

    private void startPart() {
        partActive = true;
        try {
            part.start();
        } catch (Throwable t) {
            boolean shouldEndPart = partActive;
            partActive = false;
            running = false;
            restartNext = false;
            if (shouldEndPart) {
                try {
                    part.end(true);
                } catch (Throwable cleanup) {
                    t.addSuppressed(cleanup);
                }
            }
            throw t;
        }
    }

    @Override
    public Set<Object> requirements() {
        return part.requirements();
    }
}
