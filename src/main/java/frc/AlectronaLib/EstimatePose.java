package frc.AlectronaLib;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import java.util.Set;
import java.util.ArrayList;
import java.util.List;

public class EstimatePose {
    private boolean m_hasValidUpdate = false;
    private static final double kFieldLength = 16.6;
    private static final double kFieldWidth = 8.1;
    double globalAvgDist = 0;


    private static final Set<Integer> PRIORITY_TAGS = Set.of(
        8, 5, 9, 10, 4, 3, 11, 2, 18, 27, 19, 20, 26, 25, 21, 24
    );

    private static final Set<Integer> IGNORE_IF_PRIORITY_VISIBLE = Set.of(
        17, 28, 22, 23, 1, 12, 7, 6
    );

    private static final double kMaxAmbiguity = 0.7;
    private static final double kMaxDistTrusted = 6.0; 
    private static final double kMaxDistNormal = 3.0;  

    private final String m_name;
    private double m_lastTagTimestamp = 0;

    private static final InterpolatingDoubleTreeMap s_linearStdDevLUT = new InterpolatingDoubleTreeMap();
    static {
        // Distance (meters), StdDev
        s_linearStdDevLUT.put(0.0, 0.05); 
        s_linearStdDevLUT.put(1.5, 0.15);
        s_linearStdDevLUT.put(3.0, 0.40);
        s_linearStdDevLUT.put(5.0, 0.90);
        s_linearStdDevLUT.put(7.0, 1.0);
    }

    public static record RobotState(
        edu.wpi.first.math.kinematics.ChassisSpeeds Speeds,
        edu.wpi.first.math.geometry.Pose2d Pose
    ) {}

    public EstimatePose(String name) {
        this.m_name = name;
        this.m_lastTagTimestamp = Timer.getFPGATimestamp();
        LimelightHelpers.setCameraPose_RobotSpace(m_name, 0.346868, 0, 0.366091, 0, 25, 0);
        LimelightHelpers.SetIMUMode(m_name, 0); 
    }

    private boolean isPoseInField(Pose2d pose) {
        double x = pose.getX();
        double y = pose.getY();
        return x >= 0 && x <= kFieldLength && y >= 0 && y <= kFieldWidth;
    }
    

    public boolean seesValidTags() {
        return m_hasValidUpdate;
    }

    public double testDeviation(RobotState robotState, VisionUpdateConsumer visionConsumer, double STDDevInput){
        if (DriverStation.isDisabled()) {
            LimelightHelpers.PoseEstimate mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue(m_name);
            if (mt1 != null && mt1.tagCount > 0) {
                Matrix<N3, N1> stdDevs = calculateMT1StdDevs(mt1);
                if (stdDevs.get(0, 0) != Double.MAX_VALUE) {
                    if (isPoseInField(mt1.pose)) {
                        m_lastTagTimestamp = Timer.getFPGATimestamp(); 
                        visionConsumer.accept(mt1.pose, mt1.timestampSeconds, stdDevs);
                        return 0;
                    }
                }
            }
        } 
        LimelightHelpers.SetRobotOrientation(m_name, robotState.Pose.getRotation().getDegrees(), 0, 0, 0, 0, 0);
        LimelightHelpers.PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(m_name);
        if (mt2 != null && mt2.tagCount > 0) {
            visionConsumer.accept(mt2.pose, Timer.getFPGATimestamp(), VecBuilder.fill(STDDevInput,STDDevInput,Double.MAX_VALUE));
        }

        return globalAvgDist;
    }

    public void update(RobotState robotState, VisionUpdateConsumer visionConsumer) {
        if (DriverStation.isDisabled()) {
            LimelightHelpers.PoseEstimate mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue(m_name);
            if (mt1 != null && mt1.tagCount > 0) {
                Matrix<N3, N1> stdDevs = calculateMT1StdDevs(mt1);
                if (stdDevs.get(0, 0) != Double.MAX_VALUE) {
                    if (isPoseInField(mt1.pose)) {
                        m_lastTagTimestamp = Timer.getFPGATimestamp(); 
                        visionConsumer.accept(mt1.pose, mt1.timestampSeconds, stdDevs);
                        return;
                    }
                }
            }
        }
        LimelightHelpers.SetRobotOrientation(m_name, robotState.Pose.getRotation().getDegrees(), 0, 0, 0, 0, 0);
        LimelightHelpers.PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(m_name);
        if (mt2 != null && mt2.tagCount > 0) {
            double omegaDegrees = Math.abs(Units.radiansToDegrees(robotState.Speeds.omegaRadiansPerSecond));
            if (omegaDegrees < 50) { 
                Matrix<N3, N1> stdDevs = calculateMT2StdDevs(mt2, omegaDegrees);
                if (stdDevs.get(0, 0) != Double.MAX_VALUE) {
                    if (isPoseInField(mt2.pose)) {
                        m_lastTagTimestamp = Timer.getFPGATimestamp();
                        visionConsumer.accept(mt2.pose, mt2.timestampSeconds, stdDevs);
                    }
                }
            }
        }
        if (mt2 != null && mt2.tagCount > 0) {
            m_hasValidUpdate = true;
        } else {
            m_hasValidUpdate = false;
        }
    }

    private Matrix<N3, N1> calculateMT1StdDevs(LimelightHelpers.PoseEstimate estimate) {
        boolean seesPriorityTag = false;
        for (var tag : estimate.rawFiducials) {
            if (PRIORITY_TAGS.contains(tag.id)) {
                seesPriorityTag = true;
                break;
            }
        }

        double avgDist = 0;
        double avgAmbiguity = 0;
        int validTagCount = 0;

        for (var tag : estimate.rawFiducials) {
            // Filter: Ignore specific tags if priority tags are seen
            if (seesPriorityTag && IGNORE_IF_PRIORITY_VISIBLE.contains(tag.id)) continue;

            avgAmbiguity += tag.ambiguity;
            avgDist += tag.distToCamera;
            validTagCount++;
        }
        
        if (validTagCount == 0) return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);

        avgAmbiguity /= validTagCount;
        avgDist /= validTagCount;

        double maxAllowedDist = seesPriorityTag ? kMaxDistTrusted : kMaxDistNormal;
        
        if (avgAmbiguity > kMaxAmbiguity) return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
        if (validTagCount == 1 && avgDist > maxAllowedDist) return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);

        double xyStdDev = (validTagCount > 1) ? 0.3 : 0.6;
        xyStdDev *= (1 + (Math.pow(avgDist, 2) / 30.0));

        if (seesPriorityTag) xyStdDev *= 0.5; 
        
        return VecBuilder.fill(xyStdDev, xyStdDev, 0.7); 
    }

    private Matrix<N3, N1> calculateMT2StdDevs(LimelightHelpers.PoseEstimate estimate, double omegaDegrees) {
        boolean seesPriorityTag = false;
        for (var tag : estimate.rawFiducials) {
            if (PRIORITY_TAGS.contains(tag.id)) {
                seesPriorityTag = true;
                break;
            }
        }

        double localAvgDist = 0;
        int validTagCount = 0;
        double maxAmbiguity = 0;

        for (var tag : estimate.rawFiducials) {
            // Filter: Ignore non-essential tags if we have a high-priority target
            if (seesPriorityTag && IGNORE_IF_PRIORITY_VISIBLE.contains(tag.id)) continue;
            
            localAvgDist += tag.distToCamera;
            maxAmbiguity = Math.max(maxAmbiguity, tag.ambiguity);
            validTagCount++;
        }
        
        if (validTagCount == 0) return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);

        localAvgDist /= validTagCount;
        
        double xyStdDev = s_linearStdDevLUT.get(localAvgDist);

        if (validTagCount == 1) {
            xyStdDev *= 1.5; 
        } else {
            xyStdDev *= 0.8; 
        }

        if (seesPriorityTag) {
            xyStdDev *= 0.8;
        }

        if (omegaDegrees > 30) {
            double omegaPenalty = 1.0 + Math.pow((omegaDegrees - 30) / 80.0, 2);
            xyStdDev *= omegaPenalty;
        }
        
        if (omegaDegrees > 250) {
            return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
        }

        if (maxAmbiguity > 0.1) {
            xyStdDev *= (1.0 + (maxAmbiguity * 2.0));
        }
        
        globalAvgDist = localAvgDist;
        return VecBuilder.fill(xyStdDev, xyStdDev, Double.MAX_VALUE);
    }



    public double getLastTagTimestamp() { return m_lastTagTimestamp; }

    @FunctionalInterface
    public interface VisionUpdateConsumer {
        void accept(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs);
    }

    
}