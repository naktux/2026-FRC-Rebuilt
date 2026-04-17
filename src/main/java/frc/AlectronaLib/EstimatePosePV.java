package frc.AlectronaLib;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * AlectronaLib Vision System for multi-camera pose estimation.
 * Fuses PhotonVision data into the robot's coordinate system.
 */
public class EstimatePosePV {
    private boolean m_hasValidUpdate = false;
    private double m_lastTagTimestamp = 0;

    // Field Constants
    private static final double kFieldLength = 16.54; 
    private static final double kFieldWidth = 8.21;
    private static final Set<Integer> PRIORITY_TAGS = Set.of(8, 5, 9, 10, 4, 3, 11, 2, 18, 27, 19, 20, 26, 25, 21, 24);
    
    // Filtering Constants
    private static final double kMaxAmbiguity = 0.2; 
    private static final double kMaxDistNormal = 4.0;

    private final PhotonCamera m_leftCam;
    private final PhotonCamera m_rightCam;
    private final PhotonPoseEstimator m_leftEstimator;
    private final PhotonPoseEstimator m_rightEstimator;

    // Telemetry
    private final StructArrayPublisher<Pose3d> m_leftTagPub = NetworkTableInstance.getDefault()
        .getStructArrayTopic("Vision/LeftTags", Pose3d.struct).publish();
    private final StructArrayPublisher<Pose3d> m_rightTagPub = NetworkTableInstance.getDefault()
        .getStructArrayTopic("Vision/RightTags", Pose3d.struct).publish();

    private final AprilTagFieldLayout m_layout;

    public static record RobotState(
        edu.wpi.first.math.kinematics.ChassisSpeeds Speeds,
        edu.wpi.first.math.geometry.Pose2d Pose
    ) {}

    public EstimatePosePV() {
        m_leftCam = new PhotonCamera("11270_Bottom_Arducam_OV9281");
        m_rightCam = new PhotonCamera("11270_Top_Arducam_OV9281");

        m_layout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
        
        // Physical Camera Offsets
        Transform3d leftRobotToCam = new Transform3d(0.051225, 0.331, 0.248, 
            new Rotation3d(0,Math.toRadians(-25), Math.toRadians(90)));
        Transform3d rightRobotToCam = new Transform3d(0.051225, -0.331, 0.248, //-0.331
            new Rotation3d(0,Math.toRadians(-25), Math.toRadians(-90)));

        m_leftEstimator = new PhotonPoseEstimator(m_layout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, leftRobotToCam);
        m_rightEstimator = new PhotonPoseEstimator(m_layout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, rightRobotToCam);
        
        m_leftEstimator.setMultiTagFallbackStrategy(PoseStrategy.LOWEST_AMBIGUITY);
        m_rightEstimator.setMultiTagFallbackStrategy(PoseStrategy.LOWEST_AMBIGUITY);
    }

    public void update(VisionUpdateConsumer visionConsumer) {
        m_hasValidUpdate = false;

        boolean leftSuccess = processCamera(m_leftCam, m_leftEstimator, m_leftTagPub, visionConsumer);
        boolean rightSuccess = processCamera(m_rightCam, m_rightEstimator, m_rightTagPub, visionConsumer);

        m_hasValidUpdate = leftSuccess || rightSuccess;
    } 

    private boolean processCamera(PhotonCamera camera, PhotonPoseEstimator estimator, 
                                  StructArrayPublisher<Pose3d> publisher, VisionUpdateConsumer consumer) {
        var results = camera.getAllUnreadResults();
        List<Pose3d> seenTags = new ArrayList<>();
        boolean camFoundUpdate = false;

        for (PhotonPipelineResult result : results) {
            if (!result.hasTargets()) continue;

            Optional<EstimatedRobotPose> poseOpt = estimator.update(result);
            if (poseOpt.isPresent()) {
                EstimatedRobotPose estimate = poseOpt.get();
                Pose2d pose = estimate.estimatedPose.toPose2d();

                if (isPoseInField(pose)) {
                    Matrix<N3, N1> stdDevs = calculateStdDevs(result);
                    if (stdDevs.get(0, 0) != Double.MAX_VALUE) {
                        m_lastTagTimestamp = estimate.timestampSeconds;
                        consumer.accept(pose, estimate.timestampSeconds, stdDevs);
                        camFoundUpdate = true;
                    }
                }
            }

            for (PhotonTrackedTarget target : result.getTargets()) {
                m_layout.getTagPose(target.getFiducialId()).ifPresent(seenTags::add);
            }
        }
        publisher.set(seenTags.toArray(new Pose3d[0]));
        return camFoundUpdate;
    }

    private Matrix<N3, N1> calculateStdDevs(PhotonPipelineResult result) {
        int tagCount = result.getTargets().size();
        double avgDist = 0;
        boolean seesPriority = false;

        for (PhotonTrackedTarget target : result.getTargets()) {
            avgDist += target.getBestCameraToTarget().getTranslation().getNorm();
            if (PRIORITY_TAGS.contains(target.getFiducialId())) seesPriority = true;
            
            if (tagCount == 1 && target.getPoseAmbiguity() > kMaxAmbiguity) {
                return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
            }
        }
        avgDist /= tagCount;

        if (tagCount == 1 && avgDist > kMaxDistNormal) {
            return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
        }

        double xyStdDev = (tagCount > 1) ? 0.2 : 0.5;
        xyStdDev *= (1 + (Math.pow(avgDist, 2) / 20.0));
        if (seesPriority) xyStdDev *= 0.8;

        return VecBuilder.fill(xyStdDev, xyStdDev, 1.0);
    }

    private boolean isPoseInField(Pose2d pose) {
        return pose.getX() >= 0 && pose.getX() <= kFieldLength && 
               pose.getY() >= 0 && pose.getY() <= kFieldWidth;
    }

    public boolean seesValidTags() { return m_hasValidUpdate; }
    public double getLastTagTimestamp() { return m_lastTagTimestamp; }

    @FunctionalInterface
    public interface VisionUpdateConsumer {
        void accept(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs);
    }
}