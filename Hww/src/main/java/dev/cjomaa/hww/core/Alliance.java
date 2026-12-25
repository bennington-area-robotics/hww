package dev.cjomaa.hww.core;

/** Which alliance an opmode plays for. */
public enum Alliance {
    RED,
    BLUE;

    public <T> T pick(T red, T blue) {
        return this == RED ? red : blue;
    }

    public Alliance opposite() {
        return this == RED ? BLUE : RED;
    }
}
