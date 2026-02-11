package frc.AlectronaLib;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;

public class SwerveDriveInput {
    // Replace WPILib SlewRateLimiter with your custom one
    private final OPRSlewRateLimiter magnitudeLimiter;

    public SwerveDriveInput(double rateLimit, double jerkLimit) {
        // Now passing two parameters: how fast it can go, and how fast it gets there
        this.magnitudeLimiter = new OPRSlewRateLimiter(rateLimit, jerkLimit);
    }

    public Translation2d getShapedInput(DoubleSupplier x, DoubleSupplier y) {
        double xInput = x.getAsDouble();
        double yInput = y.getAsDouble();
        double rawMagnitude = Math.sqrt(xInput * xInput + yInput * yInput);

        if (rawMagnitude < Constants.driveConstants.deadband) {
            magnitudeLimiter.reset(0); 
            return new Translation2d(0, 0);
        }

        double remappedMagnitude = Math.min(1.0, (rawMagnitude - Constants.driveConstants.deadband) / (1.0 - Constants.driveConstants.deadband));
        double shapedMagnitude = Math.pow(Math.sin((Math.PI / 2.0) * remappedMagnitude), 2);

        // This now uses your J-Curve / S-Curve logic
        double limitedMagnitude = magnitudeLimiter.calculate(shapedMagnitude);

        double angle = Math.atan2(yInput, xInput);
        return new Translation2d(
            limitedMagnitude * Math.cos(angle),
            limitedMagnitude * Math.sin(angle)
        );
    }
}