package frc.robot;

import java.io.IOException;
import java.net.FileNameMap;
import java.nio.file.Path;

import com.ctre.phoenix6.CANBus;
import com.fasterxml.jackson.databind.ObjectMapper;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.wpilibj.RobotController;

public class Constants {
        public static final boolean is11270 = (RobotController.getTeamNumber() == 11270);
        public static boolean disableHAL = false;
        public static void disableHAL() {
        disableHAL = true;
    }

    public class visionConstants{
        public static final boolean enablePV = true;
        public static final boolean testVision = false;
    }

    public class CANID{
        public static final int shooterLeft = 4;
        public static final int shooterMiddle = 10;
        public static final int shooterRight = 3;
        public static final int shooterFeedLeft = 1;
        public static final int shooterFeedRight = 32;
        public static final int shooterHoodPivot = 22;
        public static final int shooterBackSpin = 16;
        public static final int shooterLeft2 = 30;
        public static final int shooterRight2 = 31;

        public static final int intakePivot = 14;
        public static final int intakeRoller = 7;
        public static final int intakeCANcoder = 29;

        public static final int hopperRoller = 6;

        public static final int climber = 12;

        public static final int leftCANrange = 26;
        public static final int rightCANrange = 27;

        public static final int CANdle = 28;
    }

    public class intakeConstants{
        public static final double homeAngle = 120;
        public static final double deployedAngle = -6;
        public static final double travelAngle = 7;
        public static final double shootingAngle = 60;
        public static final double startingPosAngle = 120; 
        public static final double agitateTimer = 1.5;
        public static final double CANCoderMagnetOffset = is11270 ? (0.006591796875):(0.03056);
        public static final double intakeRollerRPS = 65; 
        public static final double autoIntakeRollerRPS = 55; 
        public static final double outtakeRollerRPS = -20;

        public static final double intakeRollerShootRPS = 5;
        public static final double retractDelay = 0; //0.4
        public static final double unjamDelay = 0;

    }

    public class shooterConstants{
        public static final double idleRPS = 15;
        public static final double spinUpRPS = 45;
        public static final double spinUpTime = 0.5;
        public static final double idleHoodAngle = 2.0;
        public static final double CANRangeProximity = 0.28;
        public static final double hubOffset = 0;

    }
    
    public class driveConstants {
        public static final double driveSlewRateLimit = 25;
        public static final double driveJerkRateLimit = 55;
        public static final double autonSlewRateLimit = 15;//acceleration
        public static final double autonJerkRateLimit = 30;
        public static final double deadband = 0.01;
        
        public static final PIDController translationController = new PIDController(4, 0, 0, 0.15);
        public static final PIDController rotationController = new PIDController(8, 0, 0.15);//0.15
        public static final double kFrontLeftEncoderOffset = is11270 ? -0.210205078125 : -0.32397+(0.101/2/Math.PI);
        public static final double kFrontRightEncoderOffset = is11270 ? 0.31982421875 : 0.44995+(0.0614/2/Math.PI);
        public static final double kBackLeftEncoderOffset = is11270 ? (-0.21875 - (0.88 / 360.0)) : -0.06885-(0.0122/2/Math.PI);
        public static final double kBackRightEncoderOffset = is11270 ? (0.26611328125 - (0.7 / 360.0)) : -0.34888-(0.0183/2/Math.PI);
    }

    public class CurrentLimits {
        public static final int driveStator = 70;
        public static final int driveSupply = 35;
        public static final int turnStator = 100;
        public static final int turnSupply = 40;

        public static final int climberStator = 80;
        public static final int climberSupply = 60;

        public static final int HopperStator = 90;
        public static final int HopperSupply = 40;

        public static final int pivotStator = 40;
        public static final int pivotSupply = 20;
        public static final int intakeStator = 120;
        public static final int intakeSupply = 60;

        public static final int flywheelStator = 60;
        public static final int flywheelSupplyUpper = 50;
        public static final int flywheelSupplyLower = 30;
        public static final int hoodStator = 50;
        public static final int hoodSupply = 40;
        public static final int feedStator = 70;
        public static final int feedSupplyLower = 40;
        public static final int feedSupplyUpper = 60;

    }

    public static final CANBus CANivore = new CANBus("CANivore");       
    public static Transform3d robotToShooter = new Transform3d(0.2286,0.0, 0.3937, Rotation3d.kZero);

    public class fieldPoses{
        public static final Pose2d blueAllianceHub = new Pose2d(
            FieldConstants.Hub.topCenterPoint.getX(),
            FieldConstants.Hub.topCenterPoint.getY(),
            new Rotation2d()
        );

        public static final Pose2d redAllianceHub = new Pose2d(
            FieldConstants.Hub.oppTopCenterPoint.getX(),
            FieldConstants.Hub.oppTopCenterPoint.getY(),
            new Rotation2d()
        );
        
    }
}
