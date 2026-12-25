package frc.robot.subsystems.vision;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import frc.robot.constants.VisionConstants;
import frc.robot.subsystems.vision.CameraIO.PoseObservation;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

public class Camera {
  private static final PoseObservation[] EMPTY_OBSERVATIONS = new PoseObservation[0];

  private final CameraIO io;
  private final CameraIOInputsAutoLogged inputs = new CameraIOInputsAutoLogged();
  private final LoggedNetworkBoolean isDisabled;
  private final Alert disconnectedAlert;

  public Camera(CameraIO io) {
    this.io = io;
    this.isDisabled = new LoggedNetworkBoolean("Vision/Disable/" + io.getName(), false);
    this.disconnectedAlert =
        new Alert("Vision camera '" + io.getName() + "' is disconnected.", Level.MEDIUM);
  }

  public void addHeadingData(double timestampSeconds, Rotation2d heading) {
    io.addHeadingData(timestampSeconds, heading);
  }

  public void update() {
    io.updateInputs(inputs);
    Logger.processInputs("Vision/" + io.getName(), inputs);

    disconnectedAlert.set(!inputs.connected);

    List<Pose3d> visibleTagPoses = new ArrayList<>(inputs.tagIds.length);
    for (int tagId : inputs.tagIds) {
      Pose3d tagPose = VisionConstants.TAG_ID_TO_POSE.get(tagId);
      if (tagPose != null) {
        visibleTagPoses.add(tagPose);
      }
    }
    Logger.recordOutput(
        "Vision/" + io.getName() + "/TagPoses", visibleTagPoses.toArray(new Pose3d[0]));
  }

  public PoseObservation[] getPoseObservations() {
    if (isDisabled.get()) {
      return EMPTY_OBSERVATIONS;
    }
    return inputs.poseObservations;
  }

  public boolean isConnected() {
    return inputs.connected;
  }

  public String getName() {
    return io.getName();
  }
}