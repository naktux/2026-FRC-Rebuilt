package frc.robot;

import java.io.IOException;
import java.net.FileNameMap;
import java.nio.file.Path;

import com.ctre.phoenix6.CANBus;
import com.fasterxml.jackson.databind.ObjectMapper;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.apriltag.AprilTagFieldLayout;

public class Constants {
        public static boolean disableHAL = false;
        public static void disableHAL() {
        disableHAL = true;
    }

    public class CANID{
        public static final int shooterLeft = 4;
        public static final int shooterMiddle = 10;
        public static final int shooterRight = 3;
        public static final int shooterFeed = 1;
        public static final int shooterHoodPivot = 22;
        public static final int shooterBackSpin = 16;

        public static final int intakePivot = 14;
        public static final int intakeRoller = 7;
        public static final int intakeCANcoder = 29;

        public static final int hopperRoller = 6;

        public static final int climber = 12;

        public static final int leftCANrange = 26;
        public static final int rightCANrange = 27;

        public static final int CANdle = 28;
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
