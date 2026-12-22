package dev.cjomaa.hww.utilities;

import java.util.HashSet;
import java.util.Set;
import java.util.concurrent.TimeUnit;

public class Notifier {
    private final Object lock = new Object();
    private long generation = 0;
    private boolean notified = false;
    private final Set<Thread> waitingThreads = new HashSet<>();

    /**
     * Blocks until the next {@link #notifyWaitingThreads()} call or until the current thread is interrupted.
     */
    public void await() {
        synchronized (lock) {
            long seen = generation;
            Thread current = Thread.currentThread();
            waitingThreads.add(current);
            try {
                while (generation == seen && !current.isInterrupted()) {
                    lock.wait();
                }
            } catch (InterruptedException e) {
                current.interrupt(); // Preserve interrupt flag
            } finally {
                waitingThreads.remove(current);
            }
        }
    }

    /**
     * Waits until the next {@link #notifyWaitingThreads()} call, interruption, or timeout.
     * Thread scheduling can delay the return beyond the timeout.
     * @param timeoutMs maximum requested wait in milliseconds
     */
    public void await(long timeoutMs) {
        if (timeoutMs <= 0) {
            return;
        }
        synchronized (lock) {
            long seen = generation;
            Thread current = Thread.currentThread();
            waitingThreads.add(current);
            long deadlineNanos = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(timeoutMs);
            try {
                while (generation == seen && !current.isInterrupted()) {
                    long remainingNanos = deadlineNanos - System.nanoTime();
                    if (remainingNanos <= 0) {
                        break;
                    }
                    lock.wait(remainingNanos / 1_000_000L, (int) (remainingNanos % 1_000_000L));
                }
            } catch (InterruptedException e) {
                current.interrupt();
            } finally {
                waitingThreads.remove(current);
            }
        }
    }

    public void notifyWaitingThreads() {
        synchronized (lock) {
            generation++;
            notified = true;
            lock.notifyAll();
        }
    }

    public void interruptWaitingThreads() {
        synchronized (lock) {
            for (Thread thread : waitingThreads) {
                thread.interrupt();
            }
            waitingThreads.clear();
        }
    }

    public boolean isNotified() {
        synchronized (lock) {
            return notified;
        }
    }

    public void resetNotification() {
        synchronized (lock) {
            notified = false;
        }
    }
}
