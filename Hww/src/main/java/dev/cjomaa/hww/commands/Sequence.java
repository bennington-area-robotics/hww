package dev.cjomaa.hww.commands;

/** Runs children in order. Each child starts in the same loop that its predecessor finishes. */
final class Sequence extends Group {
    private int index;
    private Command current;
    private boolean canceled;

    Sequence(Command... parts) {
        super("sequence", parts, false);
    }

    @Override
    public void start() {
        index = 0;
        canceled = false;
        current = null;
        if (!parts.isEmpty()) {
            Command first = parts.get(0);
            current = first;
            try {
                first.start();
            } catch (Throwable t) {
                endCurrentQuietly(t);
                throw t;
            }
        }
    }

    @Override
    public void update() {
        while (!canceled && current != null) {
            Command running = current;
            running.update();
            if (canceled || !running.isDone()) {
                return;
            }
            current = null;
            running.end(false);
            if (canceled) {
                return;
            }
            index++;
            if (index < parts.size()) {
                Command next = parts.get(index);
                current = next;
                try {
                    next.start();
                } catch (Throwable t) {
                    endCurrentQuietly(t);
                    throw t;
                }
            }
        }
    }

    @Override
    public boolean isDone() {
        return canceled || current == null;
    }

    @Override
    public void end(boolean interrupted) {
        canceled = true;
        Command running = current;
        current = null;
        if (interrupted && running != null) {
            running.end(true);   // only the running part; later ones never started
        }
    }

    private void endCurrentQuietly(Throwable primary) {
        canceled = true;
        Command running = current;
        current = null;
        if (running != null) {
            try {
                running.end(true);
            } catch (Throwable cleanup) {
                primary.addSuppressed(cleanup);
            }
        }
    }
}
