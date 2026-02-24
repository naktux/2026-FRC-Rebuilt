package frc.AlectronaLib;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;

public class SwerveController {
    // Control States
    public enum DriveControlState {
        JOYSTICK,
        SNAP_CONTROL,
        STABILIZE_CONTROL,
        PATH_FOLLOWING
    }

    private final PIDController translationController;
    private final PIDController rotationController;
    private final double maxSpeed;
    private final double maxAngularRate;
    private final double invertDrive;
    private final double invertRot;
    private double distanceError = 30;

    private DriveControlState mControlState = DriveControlState.JOYSTICK;
    private double mTargetHeadingRadians = 0;
    private double mCurrentKf = 0;

    // Added Limiters
    private final OPRSlewRateLimiter translationLimiter;
    private final OPRSlewRateLimiter autonTranslationLimiter;
    
    public SwerveController(
        PIDController translationController, 
        PIDController rotationController, 
        double maxSpeed, 
        double maxAngularRate, 
        boolean invertDrive, 
        boolean invertRot,
        double driveRateLimit,   
        double driveJerkLimit,
        double autonRateLimit,
        double autonJerkLimit
    ) {
        this.rotationController = rotationController;
        this.translationController = translationController;
        this.maxSpeed = maxSpeed;
        this.maxAngularRate = maxAngularRate;
        this.invertDrive = invertDrive ? -1 : 1;
        this.invertRot = invertRot ? -1 : 1;
        this.translationLimiter = new OPRSlewRateLimiter(driveRateLimit, driveJerkLimit);
        this.autonTranslationLimiter = new OPRSlewRateLimiter(autonRateLimit, autonJerkLimit);
        
        this.translationController.calculate(Double.MAX_VALUE, 0);
        this.rotationController.calculate(Double.MAX_VALUE, 0);
        this.rotationController.setTolerance(Units.degreesToRadians(3));
        this.rotationController.enableContinuousInput(0, 2 * Math.PI);
    }

    /** Sets the robot to snap to a specific heading using Snap PID values */
    public void snapHeading(Rotation2d angle) {
        mControlState = DriveControlState.SNAP_CONTROL;
        mTargetHeadingRadians = angle.getRadians();
        // Update PID for Snapping (Higher D, Lower F)
        rotationController.setPID(10.0, 0.0, 0.6);
        mCurrentKf = 1.0;
    }

    /** Sets the robot to stabilize heading using Stabilize PID values */
    public void stabilizeHeading(Rotation2d angle) {
        mControlState = DriveControlState.STABILIZE_CONTROL;
        mTargetHeadingRadians = angle.getRadians();
        // Update PID for Stabilizing (Lower D, Higher F)
        rotationController.setPID(10.0, 0.0, 0.3);
        mCurrentKf = 2.0;
    }

    public void disableHeadingControl() {
        mControlState = DriveControlState.JOYSTICK;
    }

    public Speeds calculate(Supplier<Pose2d> currentPoseInput, Supplier<Pose2d> targetPoseInput, 
                            DoubleSupplier XTranslationInput, DoubleSupplier YTranslationInput, 
                            Supplier<Rotation2d> targetRotationInput, DoubleSupplier rightX, 
                            DoubleSupplier velocityInput, boolean clampRotation) { 
        
        double vx, vy, vr;
        Pose2d currentPose = currentPoseInput.get();
        double rawX = 0;
        double rawY = 0;

        if (YTranslationInput != null || XTranslationInput != null) {
            rawY = YTranslationInput.getAsDouble() * -1;
            rawX = XTranslationInput.getAsDouble() * -1;
            double magnitude = Math.hypot(rawX, rawY);
            if (magnitude > 1.0) {
                rawX /= magnitude;
                rawY /= magnitude;
            }   
        }

        Pose2d target = (targetPoseInput == null ? null : targetPoseInput.get());
        Rotation2d targetRotation = (targetRotationInput == null ? null : targetRotationInput.get());

        // --- ROTATION LOGIC ---
        if (target != null) {
            // Path Following / Drive to Pose logic
            mControlState = DriveControlState.PATH_FOLLOWING;
            double velocity = (velocityInput != null) ? velocityInput.getAsDouble() : (translationController.calculate(currentPose.getTranslation().getDistance(target.getTranslation()), 0) * -1);
            distanceError = (velocityInput != null) ? currentPose.getTranslation().getDistance(target.getTranslation()) : translationController.getPositionError();
            
            Rotation2d angleToTarget = target.getTranslation().minus(currentPose.getTranslation()).getAngle();
            vx = Math.cos(angleToTarget.getRadians()) * velocity * invertDrive;
            vy = Math.sin(angleToTarget.getRadians()) * velocity * invertDrive;
            
            Rotation2d rotGoal = (targetRotation != null) ? targetRotation : target.getRotation();
            vr = rotationController.calculate(currentPose.getRotation().getRadians(), rotGoal.getRadians()) * invertRot;

        } else if (mControlState == DriveControlState.SNAP_CONTROL || mControlState == DriveControlState.STABILIZE_CONTROL) {
            // Heading Control Mode (Snap or Stabilize)
            vx = rawY * maxSpeed;
            vy = rawX * maxSpeed;
            
            double pidOutput = rotationController.calculate(currentPose.getRotation().getRadians(), mTargetHeadingRadians);
            // output + (Kf * error) or just static Kf
            // Usually Kf in heading is a small constant to overcome friction.
            vr = (pidOutput + (mCurrentKf * Math.signum(pidOutput))) * invertRot;

        } else {
            // Manual Joystick Drive
            vx = rawY * maxSpeed;
            vy = rawX * maxSpeed;
            vr = (rightX != null) ? rightX.getAsDouble() * maxAngularRate * -1 : 0;
        }

        // --- TRANSLATION LIMITING ---
        double rawMag = Math.sqrt(vx * vx + vy * vy);
        if (rawMag > 1e-6) {
            double limitedMag = DriverStation.isAutonomous() ? autonTranslationLimiter.calculate(rawMag) : translationLimiter.calculate(rawMag);
            vx *= (limitedMag / rawMag);
            vy *= (limitedMag / rawMag);
        } else {
            translationLimiter.reset(0);
        }

        final double finalVx = vx;
        final double finalVy = vy;
        final double finalVr = clampRotation ? MathUtil.clamp(vr, -2 * Math.PI, 2 * Math.PI) : vr;

        return new Speeds(() -> finalVx, () -> finalVy, () -> finalVr);
    }
        public void setJoystickMode() {
        this.mControlState = DriveControlState.JOYSTICK;
    }

    public void setSnapMode(Rotation2d targetAngle) {
        this.mControlState = DriveControlState.SNAP_CONTROL;
        this.mTargetHeadingRadians = targetAngle.getRadians();
        // Reset PID to prevent integral windup from previous states
        rotationController.reset(); 
    }
    // Add this setter to fix the error
    public void setControlState(DriveControlState newState) {
        this.mControlState = newState;
    }

    public void setSnapTarget(double radians) {
        mControlState = DriveControlState.SNAP_CONTROL;
        mTargetHeadingRadians = radians;
        rotationController.setPID(10.0, 0.0, 0.6);
        mCurrentKf = 1.0; 
    }

    public void setStabilizeTarget(double radians) {
        mControlState = DriveControlState.STABILIZE_CONTROL;
        mTargetHeadingRadians = radians;
        rotationController.setPID(10.0, 0.0, 0.3);
        mCurrentKf = 2.0;
    }

    public double getDistanceError() { return Math.abs(this.distanceError); }
    public double getRotationalError() { return Math.abs(rotationController.getPositionError()); }
    public DriveControlState getControlState() { return mControlState; }

    public record Speeds(DoubleSupplier vx, DoubleSupplier vy, DoubleSupplier vr) {}
}