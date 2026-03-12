package frc.robot.subsystems.HoodShooter;

import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Combines high-fidelity pose extrapolation with custom shot maps.
 * 9785 superiority
 */
    public class ShotCalculator extends SubsystemBase {
        private static ShotCalculator instance;
        private final CommandSwerveDrivetrain drive;

        private ShootParameters latestParameters = null;
        private double lastHoodAngle = Double.NaN;
        private final LinearFilter hoodVelocityFilter = LinearFilter.movingAverage(5);

        private static final double PHASE_DELAY_SEC = 0.03; 
        private static final double LOOP_PERIOD = 0.02;

        // --- Shot Maps (Preserved from your original code) ---
        private static final InterpolatingTreeMap<Double, Rotation2d> shotHoodAngleMap = new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Rotation2d::interpolate);
        private static final InterpolatingDoubleTreeMap shotFlywheelSpeedMap = new InterpolatingDoubleTreeMap();
        private static final InterpolatingDoubleTreeMap timeOfFlightMap = new InterpolatingDoubleTreeMap();

        private static final InterpolatingTreeMap<Double, Rotation2d> passingShotHoodAngleMap = new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Rotation2d::interpolate);
        private static final InterpolatingDoubleTreeMap passingShotFlywheelSpeedMap = new InterpolatingDoubleTreeMap();
        private static final InterpolatingDoubleTreeMap passingTimeOfFlightMap = new InterpolatingDoubleTreeMap();
        private static Pose2d targetPose;
        private static InterpolatingTreeMap<Double, Rotation2d> currentShotHoodAngleMap;
        private static InterpolatingDoubleTreeMap currentShotFlywheelSpeedMap;
        private static InterpolatingDoubleTreeMap currentTimeOfFlightMap;
                Translation2d shooterOffset = Constants.robotToShooter.getTranslation().toTranslation2d();
        StructPublisher<Pose2d> shooterPublisher = NetworkTableInstance.getDefault()
            .getStructTopic("ShooterTargetPose", Pose2d.struct).publish();


    static {
        // Shooting Maps
        if (RobotController.getTeamNumber() == 11270){
            shotHoodAngleMap.put(1.1, Rotation2d.fromDegrees(10));
            shotHoodAngleMap.put(1.6, Rotation2d.fromDegrees(12));
            shotHoodAngleMap.put(2.1, Rotation2d.fromDegrees(15));
            shotHoodAngleMap.put(2.6, Rotation2d.fromDegrees(17));
            shotHoodAngleMap.put(3.1, Rotation2d.fromDegrees(20));
            shotHoodAngleMap.put(3.6, Rotation2d.fromDegrees(25));
            shotHoodAngleMap.put(4.1, Rotation2d. fromDegrees(30));
            shotHoodAngleMap.put(4.6, Rotation2d.fromDegrees(30));
            shotHoodAngleMap.put(5.1, Rotation2d. fromDegrees(31));
            shotHoodAngleMap.put(5.6, Rotation2d. fromDegrees(32));

            shotFlywheelSpeedMap.put(1.1, 53.0);
            shotFlywheelSpeedMap.put(1.6, 55.0);
            shotFlywheelSpeedMap.put(2.1, 58.0);
            shotFlywheelSpeedMap.put(2.6, 61.0);
            shotFlywheelSpeedMap.put(3.1, 62.0);
            shotFlywheelSpeedMap.put(3.6, 63.0);
            shotFlywheelSpeedMap.put(4.1, 63.0);
            shotFlywheelSpeedMap.put(4.6, 66.0);
            shotFlywheelSpeedMap.put(5.1, 70.0);
            shotFlywheelSpeedMap.put(5.6, 71.0);

            timeOfFlightMap.put(1.5, 1.0);
            timeOfFlightMap.put(3.0, 1.15);
            timeOfFlightMap.put(5.0, 1.3);

            // Passing Maps
            passingShotHoodAngleMap.put(1.45, Rotation2d.fromDegrees(19.0));
            passingShotHoodAngleMap.put(5.0, Rotation2d.fromDegrees(35.0));

            passingShotFlywheelSpeedMap.put(1.45, 20.0);
            passingShotFlywheelSpeedMap.put(5.0, 50.0);

            passingTimeOfFlightMap.put(6.28, 1.34);
            passingTimeOfFlightMap.put(7.81, 1.51);
            passingTimeOfFlightMap.put(8.68, 1.55);
            passingTimeOfFlightMap.put(8.79, 1.52);
        } else{
            // higher shots
            // shotHoodAngleMap.put(2.6, Rotation2d.fromDegrees(18));
            // shotFlywheelSpeedMap.put(2.6, 60.0);
            // timeOfFlightMap.put(1.64, 0.93);

            // shotHoodAngleMap.put(2.02, Rotation2d.fromDegrees(15));
            // shotFlywheelSpeedMap.put(2.02, 60.0);
            
            // shotHoodAngleMap.put(3.2, Rotation2d.fromDegrees(18.5));
            // shotFlywheelSpeedMap.put(3.2, 64.0);

            // shotHoodAngleMap.put(1.8, Rotation2d.fromDegrees(13));
            // shotFlywheelSpeedMap.put(1.8, 60.0);

            // shotHoodAngleMap.put(4.6, Rotation2d.fromDegrees(24.7));
            // shotFlywheelSpeedMap.put(4.6, 69.0);
            // lower shots
            shotHoodAngleMap.put(1.0, Rotation2d.fromDegrees(14));
            shotFlywheelSpeedMap.put(1.0, 43.0);

            shotHoodAngleMap.put(1.3, Rotation2d.fromDegrees(15.67));
            shotFlywheelSpeedMap.put(1.3, 44.0);
            
            shotHoodAngleMap.put(1.6, Rotation2d.fromDegrees(17.33));
            shotFlywheelSpeedMap.put(1.6, 45.0);

            shotHoodAngleMap.put(1.9, Rotation2d.fromDegrees(19));
            shotFlywheelSpeedMap.put(1.9, 46.0);

            shotHoodAngleMap.put(2.2, Rotation2d.fromDegrees(20.67));
            shotFlywheelSpeedMap.put(2.2, 47.0);

            shotHoodAngleMap.put(2.5, Rotation2d.fromDegrees(22.33));
            shotFlywheelSpeedMap.put(2.5, 48.0);

            shotHoodAngleMap.put(2.8, Rotation2d.fromDegrees(24));
            shotFlywheelSpeedMap.put(2.8, 49.0);

            shotHoodAngleMap.put(3.1, Rotation2d.fromDegrees(25.67));
            shotFlywheelSpeedMap.put(3.1, 50.0);

            shotHoodAngleMap.put(3.4, Rotation2d.fromDegrees(27.33));
            shotFlywheelSpeedMap.put(3.4, 51.0);

            shotHoodAngleMap.put(3.7, Rotation2d.fromDegrees(29));
            shotFlywheelSpeedMap.put(3.7, 52.0);

            shotHoodAngleMap.put(4.0, Rotation2d.fromDegrees(30.67));
            shotFlywheelSpeedMap.put(4.0, 53.0);

            shotHoodAngleMap.put(4.3, Rotation2d.fromDegrees(32.33));
            shotFlywheelSpeedMap.put(4.3, 54.0);

            shotHoodAngleMap.put(4.6, Rotation2d.fromDegrees(34));
            shotFlywheelSpeedMap.put(4.6, 55.0);

            
            // timeOfFlightMap.put(2.74, 0.93); //example value
            timeOfFlightMap.put(1.5, 1.0);
            timeOfFlightMap.put(3.0, 1.15);
            timeOfFlightMap.put(5.0, 1.3);

            passingShotHoodAngleMap.put(1.58, Rotation2d.fromDegrees(23.0));
            passingShotHoodAngleMap.put(5.4, Rotation2d.fromDegrees(30.0));
            passingShotHoodAngleMap.put(6.28, Rotation2d.fromDegrees(35.0)); 
            passingShotHoodAngleMap.put(8.68, Rotation2d.fromDegrees(45.0)); 
            passingShotHoodAngleMap.put(10.52, Rotation2d.fromDegrees(45.0)); 
            passingShotHoodAngleMap.put(13.34, Rotation2d.fromDegrees(45.0)); 

            passingShotFlywheelSpeedMap.put(1.58, 40.0);
            passingShotFlywheelSpeedMap.put(5.4, 45.0);
            passingShotFlywheelSpeedMap.put(6.28, 52.0);
            passingShotFlywheelSpeedMap.put(8.68, 60.0);
            passingShotFlywheelSpeedMap.put(10.52, 60.0);
            passingShotFlywheelSpeedMap.put(13.34, 73.0);


            passingTimeOfFlightMap.put(6.28, 1.34);
            passingTimeOfFlightMap.put(7.81, 1.51);
            passingTimeOfFlightMap.put(8.68, 1.55);
            passingTimeOfFlightMap.put(8.79, 1.52);
        }
    }

    public record ShootParameters(
        double initialDistance,      // Static distance to target
        double lookaheadDistance,    // Distance to virtual "leading" target
        double hoodAngle,            // Degrees
        double flywheelSpeed,        // RPS
        double robotHeadingRadians,  // Field-relative rotation
        double hoodVelocity,         // Deg/Sec for motion profiling
        boolean isPassing,           // Whether we are in pass mode
        boolean isValid              // Safety check (is shot physically possible?)
    ) {}

    public ShotCalculator(CommandSwerveDrivetrain drive) {
        this.drive = drive;
    }

    public static ShotCalculator getInstance() {
        if (instance == null) {
            throw new RuntimeException("ShotCalculator must be initialized with a drivetrain first!");
        }
        return instance; 
    }

    public static ShotCalculator getInstance(CommandSwerveDrivetrain drive) {
        if (instance == null) instance = new ShotCalculator(drive);
        return instance;
    }

    @Override
    public void periodic() {    
        clearShootingParameters(); // Force recalculation every loop
        ShootParameters params = getParameters();
        
        // Dashboard Debugging
        SmartDashboard.putNumber("Shot Calculator/Distance", params.initialDistance);
        SmartDashboard.putNumber("Shot Calculator/Desired RPS", params.flywheelSpeed);
        SmartDashboard.putNumber("Shot Calculator/Desired HoodAngle", params.hoodAngle);
        SmartDashboard.putNumber("Shot Calculator/Desired Hood Angle", params.hoodAngle);
        SmartDashboard.putNumber("Shot Calculator/Desired Robot Heading", Units.radiansToDegrees(params.robotHeadingRadians));
        SmartDashboard.putNumber("Shot Calculator/Actual robot Heading", (drive.getState().Pose.getRotation().getDegrees()));
    }

    public ShootParameters getParameters() {
        if (latestParameters != null) return latestParameters;

        Pose2d currentPose = drive.getState().Pose;
        ChassisSpeeds fieldSpeeds = drive.getState().Speeds;

        // 1. IMPROVED EXTRAPOLATION
        // Accounts for robot rotation during the phase delay
        Pose2d extrapolatedPose = currentPose.exp(
            new Twist2d(
                fieldSpeeds.vxMetersPerSecond * PHASE_DELAY_SEC,
                fieldSpeeds.vyMetersPerSecond * PHASE_DELAY_SEC,
                fieldSpeeds.omegaRadiansPerSecond * PHASE_DELAY_SEC
            )
        );

        var alliance = DriverStation.getAlliance();
        boolean isRed = alliance.orElse(Alliance.Blue) == Alliance.Red;
        double robotX = currentPose.getX();
        boolean isPastTrench = isRed ? (robotX < 11) : (robotX > 5.5);
        boolean isLeftRight = currentPose.getY() > 4;
        boolean isPassing = false;


        if (isPastTrench && DriverStation.isTeleop()) {
            targetPose = isRed ? 
            (isLeftRight ? new Pose2d(1, 1, new Rotation2d()) : new Pose2d(1, 7, new Rotation2d())) : 
            (isLeftRight ? new Pose2d(1, 7, new Rotation2d()) : new Pose2d(1, 1, new Rotation2d()));            
            if (isRed) targetPose = FlippingUtil.flipFieldPose(targetPose);
            currentShotHoodAngleMap = passingShotHoodAngleMap;
            currentShotFlywheelSpeedMap = passingShotFlywheelSpeedMap;
            currentTimeOfFlightMap = passingTimeOfFlightMap;
            isPassing = true;
        } else {
            targetPose = isRed ? Constants.fieldPoses.redAllianceHub : Constants.fieldPoses.blueAllianceHub;
            currentShotHoodAngleMap = shotHoodAngleMap;
            currentShotFlywheelSpeedMap = shotFlywheelSpeedMap;
            currentTimeOfFlightMap = timeOfFlightMap;
        }
        shooterPublisher.set(targetPose);
        // If the robot is rotating, the shooter (being offset from center) has extra velocity
        double robotRotation = extrapolatedPose.getRotation().getRadians();
        
        double tangentVelX = -fieldSpeeds.omegaRadiansPerSecond * shooterOffset.getY();
        double tangentVelY = fieldSpeeds.omegaRadiansPerSecond * shooterOffset.getX();
        
        // Rotate tangent velocity into field coordinates
        double totalVelX = fieldSpeeds.vxMetersPerSecond + (tangentVelX * Math.cos(robotRotation) - tangentVelY * Math.sin(robotRotation));
        double totalVelY = fieldSpeeds.vyMetersPerSecond + (tangentVelX * Math.sin(robotRotation) + tangentVelY * Math.cos(robotRotation));

        Pose2d shooterPosition = extrapolatedPose.transformBy(
            new Transform2d(shooterOffset, Constants.robotToShooter.getRotation().toRotation2d())
        );

        // 4. ITERATIVE LOOKAHEAD + HUB OFFSET
        double initialDistance = targetPose.getTranslation().getDistance(shooterPosition.getTranslation()) + Constants.shooterConstants.hubOffset;
        double predictedTOF = currentTimeOfFlightMap.get(initialDistance);
        
        Translation2d virtualTarget = targetPose.getTranslation(); 
        for (int i = 0; i < 5; i++) {
            virtualTarget = targetPose.getTranslation().minus(
                new Translation2d(totalVelX * predictedTOF, totalVelY * predictedTOF)
            );
            double virtualDistance = virtualTarget.getDistance(shooterPosition.getTranslation()) + Constants.shooterConstants.hubOffset;
            predictedTOF = currentTimeOfFlightMap.get(virtualDistance);
        }

        double lookaheadDistance = virtualTarget.getDistance(shooterPosition.getTranslation()) + Constants.shooterConstants.hubOffset;

        // 5. LOOKUP & FILTERING
        double hoodAngle = currentShotHoodAngleMap.get(lookaheadDistance).getDegrees();
        double flywheelSpeed = currentShotFlywheelSpeedMap.get(lookaheadDistance);
        Rotation2d driveAngle = virtualTarget.minus(shooterPosition.getTranslation()).getAngle();

        if (Double.isNaN(lastHoodAngle)) lastHoodAngle = hoodAngle;
        double filteredHoodVel = hoodVelocityFilter.calculate((hoodAngle - lastHoodAngle) / LOOP_PERIOD);
        lastHoodAngle = hoodAngle;

        latestParameters = new ShootParameters(
            initialDistance,
            lookaheadDistance,
            hoodAngle,
            flywheelSpeed,
            driveAngle.getRadians(),
            filteredHoodVel,
            isPassing,
            lookaheadDistance > 1.0 && lookaheadDistance < 6.0
        );

        return latestParameters;
    }
    

    public void clearShootingParameters() {
        latestParameters = null;
    }
}