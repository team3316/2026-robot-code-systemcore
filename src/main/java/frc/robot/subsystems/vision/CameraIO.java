package frc.robot.subsystems.vision;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface CameraIO {

  @AutoLog
  public static class CameraIOInputs {
    public boolean connected = false;
    public PoseObservation[] poseObservations = new PoseObservation[0];
    public int[] tagIds = new int[0];
  }

  /** Represents a single timestamped robot pose estimate from a camera frame. */
  public static record PoseObservation(
      double timestampSeconds,
      Pose3d pose,
      double ambiguity,
      int tagCount,
      double averageTagDistanceMeters) {}

  public String getName();

  public default void addHeadingData(double timestampSeconds, Rotation2d heading) {}

  public void updateInputs(CameraIOInputs inputs);
}