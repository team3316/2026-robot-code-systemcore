package frc.robot.subsystems;

import static frc.robot.constants.VisionConstants.*;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.UnitConversions;
import frc.robot.constants.DrivetrainConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.Camera;
import frc.robot.subsystems.vision.CameraIO.PoseObservation;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class PoseEstimator {
  private static final Vector<N3> STATE_STD_DEVS =
      VecBuilder.fill(STATE_XY_STD, STATE_XY_STD, STATE_THETA_STD);

  private static final Vector<N3> INITIAL_VISION_STD_DEVS =
      VecBuilder.fill(0.5, 0.5, UnitConversions.degreesToRadians(10.0));

  private final SwerveDrivePoseEstimator poseEstimator;
  private final List<Camera> cameras = new ArrayList<>();

  public PoseEstimator(Rotation2d gyroAngle) {
    SwerveModulePosition[] initialModulePositions = new SwerveModulePosition[4];
    for (int i = 0; i < initialModulePositions.length; i++) {
      initialModulePositions[i] = new SwerveModulePosition();
    }

    this.poseEstimator =
        new SwerveDrivePoseEstimator(
            DrivetrainConstants.kinematics,
            gyroAngle,
            initialModulePositions,
            new Pose2d(),
            STATE_STD_DEVS,
            INITIAL_VISION_STD_DEVS);
  }

  public void addCamera(Camera camera) {
    cameras.add(camera);
  }

  /** Feeds high-frequency swerve odometry samples into the Kalman filter. */
  public void updateFromDrivetrain(
      double timestampSeconds, Rotation2d gyroAngle, SwerveModulePosition[] wheelPositions) {
    poseEstimator.updateWithTime(timestampSeconds, gyroAngle, wheelPositions);
  }

  /** Updates all cameras, filters outliers, and fuses valid vision poses into the Kalman filter. */
  public void updateVision(double currentTimestampSeconds, double angularVelocityRadPerSec) {
    Rotation2d currentHeading = getPose().getRotation();
    for (Camera camera : cameras) {
      camera.addHeadingData(currentTimestampSeconds, currentHeading);
    }

    List<Pose3d> allPoses = new ArrayList<>();
    List<Pose3d> allAcceptedPoses = new ArrayList<>();
    List<Pose3d> allRejectedPoses = new ArrayList<>();

    for (int cameraIndex = 0; cameraIndex < cameras.size(); cameraIndex++) {
      Camera camera = cameras.get(cameraIndex);
      camera.update();

      double cameraFactor =
          cameraIndex < CAMERA_STD_DEV_FACTORS.length
              ? CAMERA_STD_DEV_FACTORS[cameraIndex].get()
              : 1.0;

      List<Pose3d> cameraPoses = new ArrayList<>();
      List<Pose3d> cameraAcceptedPoses = new ArrayList<>();
      List<Pose3d> cameraRejectedPoses = new ArrayList<>();

      for (PoseObservation observation : camera.getPoseObservations()) {
        Pose3d estimatedPose = observation.pose();
        cameraPoses.add(estimatedPose);

        if (shouldRejectObservation(observation, angularVelocityRadPerSec)) {
          cameraRejectedPoses.add(estimatedPose);
          continue;
        }

        cameraAcceptedPoses.add(estimatedPose);
        Matrix<N3, N1> stdDevs = calculateStdDevs(observation, cameraFactor);

        poseEstimator.addVisionMeasurement(
            estimatedPose.toPose2d(), observation.timestampSeconds(), stdDevs);
      }

      Logger.recordOutput("Vision/" + camera.getName() + "/RobotPoses", toArray(cameraPoses));
      Logger.recordOutput(
          "Vision/" + camera.getName() + "/RobotPosesAccepted", toArray(cameraAcceptedPoses));
      Logger.recordOutput(
          "Vision/" + camera.getName() + "/RobotPosesRejected", toArray(cameraRejectedPoses));

      allPoses.addAll(cameraPoses);
      allAcceptedPoses.addAll(cameraAcceptedPoses);
      allRejectedPoses.addAll(cameraRejectedPoses);
    }

    Logger.recordOutput("Vision/Summary/RobotPoses", toArray(allPoses));
    Logger.recordOutput("Vision/Summary/RobotPosesAccepted", toArray(allAcceptedPoses));
    Logger.recordOutput("Vision/Summary/RobotPosesRejected", toArray(allRejectedPoses));
  }

  /** Returns true if the vision observation fails any sanity or quality check. */
  private boolean shouldRejectObservation(
      PoseObservation observation, double angularVelocityRadPerSec) {
    Pose3d pose = observation.pose();
    double fieldLength = FIELD_LAYOUT.getFieldLength();
    double fieldWidth = FIELD_LAYOUT.getFieldWidth();

    // 1. Must see at least one AprilTag
    if (observation.tagCount() == 0) {
      return true;
    }

    // 2. Single-tag poses with high ambiguity can flip orientation
    if (observation.tagCount() == 1 && observation.ambiguity() > maxAmbiguity.get()) {
      return true;
    }

    // 3. Robot must be near the carpet (reject poses floating in the air or underground)
    if (Math.abs(pose.getZ()) > maxZErrorMeters.get()) {
      return true;
    }

    // 4. Robot must be inside the physical field boundaries
    if (pose.getX() < 0.0
        || pose.getX() > fieldLength
        || pose.getY() < 0.0
        || pose.getY() > fieldWidth) {
      return true;
    }

    // 5. Reject tags that are too far away (separate thresholds for single-tag vs multi-tag)
    double maxAllowedDistance =
        (observation.tagCount() > 1)
            ? maxMultiTagDistanceMeters.get()
            : maxSingleTagDistanceMeters.get();
    if (observation.averageTagDistanceMeters() > maxAllowedDistance) {
      return true;
    }

    // 6. Reject frames captured during fast rotation (motion blur distorts tag corners)
    double maxOmegaRadPerSec = UnitConversions.degreesToRadians(maxAngularVelocityDegPerSec.get());
    if (Math.abs(angularVelocityRadPerSec) > maxOmegaRadPerSec) {
      return true;
    }

    return false;
  }

  /** Computes dynamic Kalman filter standard deviations based on distance, tag count, and camera weight. */
  private Matrix<N3, N1> calculateStdDevs(PoseObservation observation, double cameraFactor) {
    double distance = observation.averageTagDistanceMeters();
    int tagCount = observation.tagCount();

    double distanceAndTagFactor = (distance * distance) / tagCount;
    double multiTagMultiplier = (tagCount > 1) ? multiTagStdDevFactor.get() : 1.0;
    double totalScale = distanceAndTagFactor * cameraFactor * multiTagMultiplier;

    double xyStdDev = linearStdDevBaseline.get() * totalScale;

    // Only allow multi-tag observations to correct robot heading; single-tag relies 100% on gyro
    double thetaStdDev =
        (tagCount > 1)
            ? angularStdDevBaseline.get() * totalScale
            : Double.POSITIVE_INFINITY;

    return VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev);
  }

  private static Pose3d[] toArray(List<Pose3d> poses) {
    return poses.toArray(new Pose3d[0]);
  }

  public void resetPose(Pose2d newPose) {
    poseEstimator.resetPose(newPose);
  }

  @AutoLogOutput
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public void resetYaw() {
    poseEstimator.resetRotation(new Rotation2d(Math.toRadians(Drive.isRedAlliance() ? 180 : 0)));
  }
}