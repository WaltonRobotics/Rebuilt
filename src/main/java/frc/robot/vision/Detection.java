package frc.robot.vision;

import java.util.LinkedList;
import java.util.List;
import java.util.Optional;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;

import frc.robot.Robot;
import static frc.robot.Constants.VisionK.*;
import static org.wpilib.units.Units.Rotation;


public class Detection {
    /* CLASS VARIABLES */
    // private final List<WaltCamera> m_cameras = WaltCamera.AllCameras;
    private static final WaltCamera m_camera = WaltCamera.m_intakeCam;
    private static final VisionSim m_visionSim = new VisionSim();

    private static List<PhotonTrackedTarget> m_targetList = new LinkedList<>();

    /* METHODS */
    /**
     * loops through the pipeline results and adds target data results to a list of targetData
     */
    // private void processCameraData() {
    //     List<PhotonPipelineResult> results = new LinkedList<>();
    //     for(PhotonCamera camera : m_cameras) {
    //         results.addAll(camera.getAllUnreadResults());
    //     }

    //     for (PhotonPipelineResult result : results) {
    //         if (result.hasTargets()) {
    //             Optional<PhotonTrackedTarget> bestTarget = Optional.of(result.getBestTarget());

    //             if (bestTarget.isPresent()) {
    //                 m_targetList.add(bestTarget.get()); 
    //             }
    //         }
    //     }
    // }

    public static void processCameraData() {
        
        List<PhotonPipelineResult> results = new LinkedList<>();
        
        results.addAll(m_camera.getAllUnreadResults());

        for (PhotonPipelineResult result : results) {
            if (result.hasTargets()) {
                m_targetList.clear();
                for (PhotonTrackedTarget target : result.getTargets()) {
                    m_targetList.add(target);
                }
            }
        }
    }

    /**
     * sort and find closest target
     */
    public static PhotonTrackedTarget getClosestObject() {
        PhotonTrackedTarget closestTarget = new PhotonTrackedTarget();

        if (Robot.isSimulation()) {
            m_targetList = m_visionSim.simFuelList();
        }

        if (m_targetList.size() > 0) {
            double closestArea = 0;
                    
            for (PhotonTrackedTarget target : m_targetList) {
                double area = target.getArea();

                //closer the target, the larger the area
                if (area > closestArea) {
                    closestTarget = target;
                    closestArea = area;
                }
            }
        }

        return closestTarget;
    }

    public static PhotonTrackedTarget getLargestCluster() {
        m_targetList.clear();

        //center b/c want to go to the center whenever toPose-ing, and also best place for comparison
        PhotonTrackedTarget bestClusterCenter = null;
        //weight the cluster based off area
        double maxClusterWeight = 0;
        

        if (!m_targetList.isEmpty()) {
            for (PhotonTrackedTarget primaryTarget : m_targetList) {
                double currentClusterWeight = primaryTarget.getArea();

                for (PhotonTrackedTarget secondaryTarget : m_targetList) {
                    if (primaryTarget == secondaryTarget) continue;

                    //calc the difference in targets (how far they are from each other)
                    double deltaYaw = Math.abs(primaryTarget.yaw - secondaryTarget.yaw);
                    double deltaPitch = Math.abs(primaryTarget.pitch - secondaryTarget.pitch);

                    if (deltaPitch <= kFuelClumpToleranceDeg && deltaYaw <= kFuelClumpToleranceDeg) {
                        currentClusterWeight += secondaryTarget.area;
                    }
                }

                if (currentClusterWeight > maxClusterWeight) {
                    maxClusterWeight = currentClusterWeight;
                    bestClusterCenter = primaryTarget;
                }
            }
        }

        return bestClusterCenter != null ? bestClusterCenter : new PhotonTrackedTarget();
    }

    public static double getDistanceToObject(PhotonTrackedTarget target) {
        // variables for math
        double mI = 1.69 / 1.17; // initial regression slope
        double bI = -0.324444;   // initial regression y-intercept
        double mL = 0.005646;    // left side yaw regression slope
        double bL = -0.003352;   // left side yaw regression y-intercept
        double mR = 0.008121;    // right side yaw regression slope
        double bR = -0.004117;   // right side yaw regression y-intercept
        
        // initial formula from PhotonUtils
        double distanceMeters = PhotonUtils.calculateDistanceToTargetMeters(
            kIntakeCTR.getZ(), kFuelDiameterMeters / 2.0, kIntakeCTR.getRotation().getY(), Math.toRadians(target.getPitch()));
        // linear regression to account for inaccuracy in raw distance
        distanceMeters = mI * distanceMeters + bI;
        // linear regression to account for inaccuracy in yaw - differs depending on negative or positive yaw
        double inaccuracy = (target.getYaw() > 0 ? mL * distanceMeters + bL
                                                 : mR * distanceMeters + bR) * Math.abs(target.getYaw());
        distanceMeters += inaccuracy;

        return distanceMeters;
    }

    public static Pose2d getDistanceToPose(Pose2d robotPose, PhotonTrackedTarget fuel) {
        double distance = getDistanceToObject(fuel);
        
        Translation2d cameraToTargetTranslation = PhotonUtils.estimateCameraToTargetTranslation(distance, Rotation2d.fromDegrees(fuel.yaw).unaryMinus());

        Translation2d robotToTargetTranslation = cameraToTargetTranslation.plus(kIntakeCTR.getTranslation().toTranslation2d());

        // Transform2d fieldTransform = new Transform2d(robotToTargetTranslation, Rotation2d.ZERO);

        return new Pose2d(robotToTargetTranslation.plus(robotPose.getTranslation()), Rotation2d.ZERO);
    }

    public static Pose2d distanceToCluster(Pose2d robotPose) {
        return getDistanceToPose(robotPose, getLargestCluster());
    }

    public void simAddFuel(Pose2d destination) {
        m_visionSim.getSimDebugField().getObject("fuel").setPose(destination);
    }
}
