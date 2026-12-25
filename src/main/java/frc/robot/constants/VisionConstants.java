package frc.robot.constants;

import org.wpilib.vision.apriltag.AprilTag;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.UnitConversions;
import frc.robot.util.LoggedTunableNumber;
import java.util.HashMap;
import java.util.Map;
import org.photonvision.simulation.SimCameraProperties;

public class VisionConstants {

  // --- Field Layout ---
  public static final Field FIELD_LAYOUT =
      Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

  public static final Map<Integer, Pose3d> TAG_ID_TO_POSE = new HashMap<>();

  static {
    for (AprilTag aprilTag : FIELD_LAYOUT.getTags()) {
      TAG_ID_TO_POSE.put(aprilTag.ID, aprilTag.pose);
    }
  }

  // --- Odometry Process Noise (Drivetrain trust between vision updates) ---
  public static final double STATE_XY_STD = 0.05; // meters
  public static final double STATE_THETA_STD = UnitConversions.degreesToRadians(5.0); // radians

  // --- Tunable Filtering Thresholds (Active only when Constants.tuningMode == true) ---
  public static final LoggedTunableNumber maxAmbiguity =
      new LoggedTunableNumber("Vision/MaxAmbiguity", 0.25);

  public static final LoggedTunableNumber maxZErrorMeters =
      new LoggedTunableNumber("Vision/MaxZErrorMeters", 0.5);

  public static final LoggedTunableNumber maxSingleTagDistanceMeters =
      new LoggedTunableNumber("Vision/MaxSingleTagDistanceMeters", 4.5);

  public static final LoggedTunableNumber maxMultiTagDistanceMeters =
      new LoggedTunableNumber("Vision/MaxMultiTagDistanceMeters", 6.5);

  public static final LoggedTunableNumber maxAngularVelocityDegPerSec =
      new LoggedTunableNumber("Vision/MaxAngularVelocityDegPerSec", 360.0);

  // --- Tunable Kalman Filter Weights (Lower value = MORE trust in vision) ---
  public static final LoggedTunableNumber linearStdDevBaseline =
      new LoggedTunableNumber("Vision/LinearStdDevBaseline", 0.04); // meters at 1m, 1 tag

  public static final LoggedTunableNumber angularStdDevBaseline =
      new LoggedTunableNumber("Vision/AngularStdDevBaseline", 0.08); // radians (multi-tag only)

  public static final LoggedTunableNumber multiTagStdDevFactor =
      new LoggedTunableNumber("Vision/MultiTagStdDevFactor", 0.5); // multiplier for >= 2 tags

  // Per-camera trust multipliers (1.0 = normal, >1.0 = trust less, <1.0 = trust more)
  public static final LoggedTunableNumber flCameraStdDevFactor =
      new LoggedTunableNumber("Vision/CameraFactor/SL-camera", 1.0);
  public static final LoggedTunableNumber frCameraStdDevFactor =
      new LoggedTunableNumber("Vision/CameraFactor/SR-camera", 1.0);
  public static final LoggedTunableNumber blCameraStdDevFactor =
      new LoggedTunableNumber("Vision/CameraFactor/BL-camera", 1.0);
  public static final LoggedTunableNumber brCameraStdDevFactor =
      new LoggedTunableNumber("Vision/CameraFactor/BR-camera", 1.0);

  public static final LoggedTunableNumber[] CAMERA_STD_DEV_FACTORS =
      new LoggedTunableNumber[] {
        flCameraStdDevFactor, frCameraStdDevFactor, blCameraStdDevFactor, brCameraStdDevFactor
      };

  // --- Camera Mounting Transforms (Robot Center -> Camera) ---
  public static final String BR_CAM_NAME = "BR-camera";
  public static final Translation3d BR_CAM_TRANSLATION3D = new Translation3d(-0.290, -0.255, 0.220);
  public static final Rotation3d BR_CAM_ROTATION3D =
      new Rotation3d(Math.toRadians(0), Math.toRadians(-35), Math.toRadians(170));
  public static final Transform3d ROBOT_TO_BR_CAM =
      new Transform3d(BR_CAM_TRANSLATION3D, BR_CAM_ROTATION3D);

  public static final String BL_CAM_NAME = "BL-camera";
  public static final Translation3d BL_CAM_TRANSLATION3D = new Translation3d(-0.290, 0.255, 0.220);
  public static final Rotation3d BL_CAM_ROTATION3D =
      new Rotation3d(Math.toRadians(0), Math.toRadians(-35), Math.toRadians(-170));
  public static final Transform3d ROBOT_TO_BL_CAM =
      new Transform3d(BL_CAM_TRANSLATION3D, BL_CAM_ROTATION3D);

  public static final String FR_CAM_NAME = "SR-camera";
  public static final Translation3d FR_CAM_TRANSLATION3D = new Translation3d(-0.217, -0.384, 0.359);
  public static final Rotation3d FR_CAM_ROTATION3D =
      new Rotation3d(Math.toRadians(0), Math.toRadians(-10), Math.toRadians(-90));
  public static final Transform3d ROBOT_TO_FR_CAM =
      new Transform3d(FR_CAM_TRANSLATION3D, FR_CAM_ROTATION3D);

  public static final String FL_CAM_NAME = "SL-camera";
  public static final Translation3d FL_CAM_TRANSLATION3D = new Translation3d(-0.217, 0.384, 0.359);
  public static final Rotation3d FL_CAM_ROTATION3D =
      new Rotation3d(Math.toRadians(0), Math.toRadians(-10), Math.toRadians(90));
  public static final Transform3d ROBOT_TO_FL_CAM =
      new Transform3d(FL_CAM_TRANSLATION3D, FL_CAM_ROTATION3D);

  // --- Simulation Camera Properties ---
  public static final SimCameraProperties CAM_PROP =
      new SimCameraProperties()
          .setCalibration(640, 480, Rotation2d.fromDegrees(72))
          .setCalibError(0.29, 0.08)
          .setFPS(50)
          .setAvgLatencyMs(30)
          .setLatencyStdDevMs(5);
}