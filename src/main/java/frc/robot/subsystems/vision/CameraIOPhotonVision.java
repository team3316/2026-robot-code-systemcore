package frc.robot.subsystems.vision;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import frc.robot.constants.VisionConstants;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class CameraIOPhotonVision implements CameraIO {
  protected final PhotonCamera camera;
  private final PhotonPoseEstimator photonPoseEstimator;

  public CameraIOPhotonVision(String cameraName, Transform3d robotToCamera) {
    this.camera = new PhotonCamera(cameraName);
    this.photonPoseEstimator =
        new PhotonPoseEstimator(VisionConstants.FIELD_LAYOUT, robotToCamera);
  }

  @Override
  public void addHeadingData(double timestampSeconds, Rotation2d heading) {
    photonPoseEstimator.addHeadingData(timestampSeconds, heading);
  }

  @Override
  public void updateInputs(CameraIOInputs inputs) {
    inputs.connected = camera.isConnected();

    Set<Integer> visibleTagIds = new HashSet<>();
    List<PoseObservation> observations = new ArrayList<>();

    for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
      for (PhotonTrackedTarget target : result.getTargets()) {
        visibleTagIds.add(target.getFiducialId());
      }

      Optional<EstimatedRobotPose> estimatedPose = estimatePose(result);
      if (estimatedPose.isPresent()) {
        PoseObservation observation = buildObservation(estimatedPose.get());
        if (observation != null) {
          observations.add(observation);
        }
      }
    }

    inputs.poseObservations = observations.toArray(new PoseObservation[0]);
    inputs.tagIds = visibleTagIds.stream().mapToInt(Integer::intValue).toArray();
  }

  private Optional<EstimatedRobotPose> estimatePose(PhotonPipelineResult result) {
    // 1. Prefer Coprocessor Multi-Tag PnP when >= 2 tags are visible
    Optional<EstimatedRobotPose> visionEst =
        photonPoseEstimator.estimateCoprocMultiTagPose(result);

    // 2. Fallback to Gyro-assisted Trig Solve for single-tag frames (prevents ambiguity flips)
    if (visionEst.isEmpty()) {
      visionEst = photonPoseEstimator.estimatePnpDistanceTrigSolvePose(result);
    }

    // 3. Final fallback before heading history is populated on startup
    if (visionEst.isEmpty()) {
      visionEst = photonPoseEstimator.estimateLowestAmbiguityPose(result);
    }

    return visionEst;
  }

  private static PoseObservation buildObservation(EstimatedRobotPose est) {
    int tagCount = est.targetsUsed.size();
    if (tagCount == 0) {
      return null;
    }

    double totalDistance = 0.0;
    for (PhotonTrackedTarget target : est.targetsUsed) {
      totalDistance += target.getBestCameraToTarget().getTranslation().getNorm();
    }

    double averageDistance = totalDistance / tagCount;
    double ambiguity = (tagCount == 1) ? est.targetsUsed.get(0).getPoseAmbiguity() : 0.0;

    return new PoseObservation(
        est.timestampSeconds, est.estimatedPose, ambiguity, tagCount, averageDistance);
  }

  @Override
  public String getName() {
    return camera.getName();
  }
}