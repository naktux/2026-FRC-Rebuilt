package frc.robot;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Translation2d;

public class SwerveDriveInput {
    private final SlewRateLimiter magnitudeLimiter;

    public SwerveDriveInput(double rateLimit) {
        this.magnitudeLimiter = new SlewRateLimiter(rateLimit, -2 * rateLimit, 0);
    }

    public Translation2d getShapedInput(DoubleSupplier x, DoubleSupplier y) {
        double xInput = x.getAsDouble();
        double yInput = y.getAsDouble();
        double rawMagnitude = Math.sqrt(xInput * xInput + yInput * yInput);
        double deadband = 0.08;

        if (rawMagnitude < deadband) {
            magnitudeLimiter.reset(0); 
            return new Translation2d(0, 0);
        }

        // sine-squared shaping
        double remappedMagnitude = Math.min(1.0, (rawMagnitude - deadband) / (1.0 - deadband));
        double shapedMagnitude = Math.pow(Math.sin((Math.PI / 2.0) * remappedMagnitude), 2);

        // apply slew rate to the magnitude (velocity target)
        double limitedMagnitude = magnitudeLimiter.calculate(shapedMagnitude);

        // reconstruct vector to maintain direction
        double angle = Math.atan2(yInput, xInput);
        return new Translation2d(
            limitedMagnitude * Math.cos(angle),
            limitedMagnitude * Math.sin(angle)
        );
    }
}