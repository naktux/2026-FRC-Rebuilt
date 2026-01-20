package frc.robot.subsystems.HoodShooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.Constants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class ShotCalculator {
    private static ShotCalculator instance;
    private final CommandSwerveDrivetrain drive;

    // State tracking
    private double lastHoodAngle = Double.NaN;
    private ShootParameters latestParameters = null;

    private ShotCalculator(CommandSwerveDrivetrain drive) {
        this.drive = drive;
    }

    public static ShotCalculator getInstance(CommandSwerveDrivetrain drive) {
        if (instance == null) instance = new ShotCalculator(drive);
        return instance;
    }

    public static ShotCalculator getInstance() {
        return instance; 
    }

    /**
     * Data record containing all calculated parameters for a shot.
     */
    public record ShootParameters(
        double hoodAngle,
        double targetHoodVelocity,
        double flywheelSpeed,
        double lookaheadDistance,
        double robotHeadingRadians // Field-relative angle in radians
    ) {}

    // Interpolation maps for shot lookups
    private static final InterpolatingTreeMap<Double, Rotation2d> shotHoodAngleMap = 
        new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Rotation2d::interpolate);
    private static final InterpolatingDoubleTreeMap shotFlywheelSpeedMap = new InterpolatingDoubleTreeMap();
    private static final InterpolatingDoubleTreeMap timeOfFlightMap = new InterpolatingDoubleTreeMap();

    static {

        //test Values
        shotHoodAngleMap.put(1.45, Rotation2d.fromDegrees(19.0)); // distance, angle
        shotHoodAngleMap.put(1.75, Rotation2d.fromDegrees(21.0));
        shotHoodAngleMap.put(2.15, Rotation2d.fromDegrees(22.0));
        shotHoodAngleMap.put(2.50, Rotation2d.fromDegrees(23.0));
        shotHoodAngleMap.put(2.84, Rotation2d.fromDegrees(24.0));
        shotHoodAngleMap.put(3.15, Rotation2d.fromDegrees(25.5));
        shotHoodAngleMap.put(3.58, Rotation2d.fromDegrees(26.5));
        shotHoodAngleMap.put(4.16, Rotation2d.fromDegrees(29.0));
        shotHoodAngleMap.put(4.43, Rotation2d.fromDegrees(30.5));
        shotHoodAngleMap.put(5.28, Rotation2d.fromDegrees(34.0));

        shotFlywheelSpeedMap.put(1.45, 175.0); //distance RPS
        shotFlywheelSpeedMap.put(5.28, 250.0);

        timeOfFlightMap.put(1.64227, 0.93); //distance, time
        timeOfFlightMap.put(2.859544, 1.0);
        timeOfFlightMap.put(4.27071, 1.05);
    }

    public ShootParameters getParameters() {
        if (latestParameters != null) {
            return latestParameters;
        }

        // 1. Determine Target based on Alliance
        var alliance = DriverStation.getAlliance();
        Pose2d targetPose = (alliance.isPresent() && alliance.get() == Alliance.Red) 
                            ? Constants.fieldPoses.redAllianceHub 
                            : Constants.fieldPoses.blueAllianceHub;

        // 2. Get Current Robot/Shooter Position
        Pose2d currentPose = drive.getState().Pose;
        
        // Convert Transform3d to Transform2d safely
        Pose2d shooterPosition = currentPose.transformBy(
            new Transform2d(
                Constants.robotToShooter.getTranslation().toTranslation2d(),
                Constants.robotToShooter.getRotation().toRotation2d()
            )
        );
        double shooterToTargetDistance = targetPose.getTranslation().getDistance(shooterPosition.getTranslation());

        // 3. Calculate Field-Relative Velocity of the Shooter
        ChassisSpeeds fieldSpeeds = drive.getState().Speeds;
        double robotRotation = currentPose.getRotation().getRadians();
        Translation2d shooterOffset = Constants.robotToShooter.getTranslation().toTranslation2d();

        // Account for tangential velocity due to robot rotation
        double shooterVelocityX = fieldSpeeds.vxMetersPerSecond
            + fieldSpeeds.omegaRadiansPerSecond
            * (shooterOffset.getY() * Math.cos(robotRotation) - shooterOffset.getX() * Math.sin(robotRotation));
        
        double shooterVelocityY = fieldSpeeds.vyMetersPerSecond
            + fieldSpeeds.omegaRadiansPerSecond
            * (shooterOffset.getX() * Math.cos(robotRotation) - shooterOffset.getY() * Math.sin(robotRotation));

        // 4. Lookahead Logic (Moving-while-shooting compensation)
        double timeOfFlight = timeOfFlightMap.get(shooterToTargetDistance);
        double offsetX = shooterVelocityX * timeOfFlight;
        double offsetY = shooterVelocityY * timeOfFlight;

        // Predict where the shooter will be effectively "aiming from"
        Translation2d lookaheadTranslation = shooterPosition.getTranslation().plus(new Translation2d(offsetX, offsetY));
        double lookaheadDistance = targetPose.getTranslation().getDistance(lookaheadTranslation);

        // 5. Calculate Field Relative Robot Heading
        // Angle from predicted shooter position to target
        Rotation2d targetAngle = targetPose.getTranslation().minus(lookaheadTranslation).getAngle();
        double robotHeadingRadians = targetAngle.getRadians();

        // 6. Interpolate Hood and Flywheel Values
        double hoodAngle = shotHoodAngleMap.get(lookaheadDistance).getRadians();
        double flywheelSpeed = shotFlywheelSpeedMap.get(lookaheadDistance);

        // 7. Calculate Target Hood Velocity (Rate of change)
        if (Double.isNaN(lastHoodAngle)) lastHoodAngle = hoodAngle;
        double targetHoodVelocity = (hoodAngle - lastHoodAngle) / 0.020; // 20ms loop
        lastHoodAngle = hoodAngle;

        latestParameters = new ShootParameters(
            hoodAngle,
            targetHoodVelocity,
            flywheelSpeed,
            lookaheadDistance,
            robotHeadingRadians
        );

        return latestParameters;
    }

    /**
     * Resets the cached parameters. Call this at the start of every robot loop.
     */
    public void clearShootingParameters() {
        latestParameters = null;
    }
}