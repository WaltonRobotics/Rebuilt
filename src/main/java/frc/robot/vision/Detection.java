package frc.robot.vision;

import java.util.LinkedList;
import java.util.List;

import org.photonvision.PhotonUtils;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;

import static frc.robot.Constants.VisionK.*;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotation;


public class Detection {
    /* CLASS VARIABLES */
    private static final WaltCamera m_camera = WaltCamera.m_intakeCam;
    // private static final VisionSim m_visionSim = new VisionSim();

    private static List<PhotonTrackedTarget> m_targetList = new LinkedList<>();

    // variables for getDistanceToObject() method linear regression formulas
    private static double mI = 1.69 / 1.17; // initial regression slope
    private static double bI = -0.324444;   // initial regression y-intercept
    private static double mL = 0.005646;    // left side yaw regression slope
    private static double bL = -0.003352;   // left side yaw regression y-intercept
    private static double mR = 0.008121;    // right side yaw regression slope
    private static double bR = -0.004117;   // right side yaw regression y-intercept

    /* METHODS */
    /**
     * Processes all pipeline results from the detection camera.
     */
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
     * Returns the closest detected object by distance.
     * @return the closest detected object
     */
    public static PhotonTrackedTarget getClosestObject() {
        PhotonTrackedTarget closestTarget = new PhotonTrackedTarget();
        // if (Robot.isSimulation()) {
        //     m_targetList = m_visionSim.simFuelList();
        // }
        if (m_targetList.size() > 0) {
            double closestArea = 0;

            for (PhotonTrackedTarget target : m_targetList) {
                double area = target.getArea();
                // closer the target, the larger the area
                if (area > closestArea) {
                    closestTarget = target;
                    closestArea = area;
                }
            }
        }
        return closestTarget;
    }

    /**
     * Calculates the distance to the object passed in.
     * @param target the object to measure distance from
     * @return the distance to the object in meters
     */
    public static double getDistanceToObject(PhotonTrackedTarget target) {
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

    /**
     * Returns the largest detected cluster.
     * @return the largest detected cluster
     */
    public static PhotonTrackedTarget getLargestCluster() {
        m_targetList.clear();

        // center b/c want to go to the center whenever toPose-ing, and also best place for comparison
        PhotonTrackedTarget bestClusterCenter = null;
        // weight the cluster based off area
        double maxClusterWeight = 0;

        if (!m_targetList.isEmpty()) {
            for (PhotonTrackedTarget primaryTarget : m_targetList) {
                double currentClusterWeight = primaryTarget.getArea();

                for (PhotonTrackedTarget secondaryTarget : m_targetList) {
                    if (primaryTarget == secondaryTarget) continue;

                    // calc the difference in targets (how far they are from each other)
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

    /**
     * Returns the pose of a passed in {@link PhotonTrackedTarget} based off the pose of the robot.
     * @param robotPose the pose of the robot
     * @param target the {@link PhotonTrackedTarget} to get the pose of
     * @return the pose of the passed in {@link PhotonTrackedTarget}
     */
    private static Pose2d getPose(Pose2d robotPose, PhotonTrackedTarget target) {
        double distance = getDistanceToObject(target);
        
        Translation2d cameraToTargetTranslation = PhotonUtils.estimateCameraToTargetTranslation(distance, Rotation2d.fromDegrees(target.yaw).unaryMinus());

        Translation2d robotToTargetTranslation = cameraToTargetTranslation.plus(kIntakeCTR.getTranslation().toTranslation2d());

        // transformation rotate about the origin
        Transform2d fieldTransform = new Transform2d(robotToTargetTranslation, Rotation2d.ZERO);

        Pose2d objectPose = robotPose.transformBy(fieldTransform);

        objectPose = objectPose.transformBy(new Transform2d(0, 0, new Rotation2d(Degrees.of(target.getYaw()).unaryMinus())));

        return objectPose;
    }

    /**
     * Returns the pose of the closest detected object.
     * @param robotPose the pose of the robot
     * @return the pose of the closest detected object
     */
    public static Pose2d getClosestObjectPose(Pose2d robotPose) {
        return getPose(robotPose, getClosestObject());
    }

    /**
     * Returns the pose of the center of the largest detected cluster.
     * @param robotPose the pose of the robot
     * @return the pose of the center of the largest detected cluster
     */
    public static Pose2d getLargestClusterPose(Pose2d robotPose) {
        return getPose(robotPose, getLargestCluster());
    }

    // public void simAddFuel(Pose2d destination) {
    //     m_visionSim.getSimDebugField().getObject("fuel").setPose(destination);
    // }
}
