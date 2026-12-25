package frc.robot.subsystems.vision;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;
import frc.robot.constants.VisionConstants;
import java.util.function.Supplier;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

public class CameraIOPhotonVisionSim extends CameraIOPhotonVision {
  private static VisionSystemSim visionSystemSim;
  private final PhotonCameraSim cameraSim;
  private final Supplier<Pose2d> poseSupplier;

  public CameraIOPhotonVisionSim(
      String cameraName,
      SimCameraProperties cameraProp,
      Transform3d robotToCamera,
      Supplier<Pose2d> poseSupplier) {
    super(cameraName, robotToCamera);
    this.poseSupplier = poseSupplier;

    if (visionSystemSim == null) {
      visionSystemSim = new VisionSystemSim("main");
      visionSystemSim.addAprilTags(VisionConstants.FIELD_LAYOUT);
    }

    this.cameraSim = new PhotonCameraSim(camera, cameraProp);
    visionSystemSim.addCamera(cameraSim, robotToCamera);
  }

  @Override
  public void updateInputs(CameraIOInputs inputs) {
    visionSystemSim.update(poseSupplier.get());
    super.updateInputs(inputs);
  }
}