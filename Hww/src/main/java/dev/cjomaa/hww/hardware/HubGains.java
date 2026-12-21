package dev.cjomaa.hww.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import java.util.Arrays;
import java.util.function.DoubleSupplier;

/**
 * Gains for a hub's own motor loops, in the hub's units. Unset gains keep what the hub has (the
 * SDK's defaults for the motor type, restored at the start of every opmode). Each send is its own
 * hub request, so gains are only sent when one changes.
 */
final class HubGains {
    private static final String[] VELOCITY_NAMES = {"velocity kP", "velocity kI", "velocity kD", "velocity kF"};

    private final DoubleSupplier positionP;
    private final DoubleSupplier[] velocity;
    private final boolean hasVelocityGains;
    private final String motorName;
    private double sentPositionP = Double.NaN;
    private double[] hubVelocity;
    private final double[] nextVelocity = new double[4];
    private final double[] sentVelocity = new double[4];
    private boolean hasSentVelocity;

    /** @param velocity kP, kI, kD and kF for the speed loop; any may be null. */
    HubGains(String motorName, DoubleSupplier positionP, DoubleSupplier... velocity) {
        this.motorName = motorName;
        this.positionP = positionP;
        this.velocity = velocity;
        boolean any = false;
        for (DoubleSupplier gain : velocity) {
            any |= gain != null;
        }
        this.hasVelocityGains = any;
    }

    /** Reads the hub's default velocity gains during INIT to avoid a blocking hub read on the first active loop. */
    void prefetch(DcMotorEx motor) {
        if (hasVelocityGains && hubVelocity == null) {
            PIDFCoefficients c = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            if (c != null) {
                hubVelocity = new double[]{c.p, c.i, c.d, c.f};
            }
        }
    }

    void send(DcMotorEx motor) {
        if (positionP != null) {
            double p = read(positionP, "position kP");
            if (p != sentPositionP) {
                motor.setPositionPIDFCoefficients(p);
                sentPositionP = p;
            }
        }
        if (!hasVelocityGains) {
            return;
        }
        if (hubVelocity == null) {
            PIDFCoefficients c = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            hubVelocity = c != null ? new double[]{c.p, c.i, c.d, c.f} : new double[4];
        }
        for (int k = 0; k < 4; k++) {
            nextVelocity[k] = velocity[k] == null ? hubVelocity[k] : read(velocity[k], VELOCITY_NAMES[k]);
        }
        if (!hasSentVelocity || !Arrays.equals(nextVelocity, sentVelocity)) {
            motor.setVelocityPIDFCoefficients(nextVelocity[0], nextVelocity[1], nextVelocity[2], nextVelocity[3]);
            System.arraycopy(nextVelocity, 0, sentVelocity, 0, 4);
            hasSentVelocity = true;
        }
    }

    private double read(DoubleSupplier gain, String name) {
        double value = gain.getAsDouble();
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException(
                    motorName + ": hub " + name + " is " + value + "; gains must be numbers");
        }
        return value;
    }
}
