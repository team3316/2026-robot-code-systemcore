// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;
import org.wpilib.hardware.hal.FRCNetComm.tInstances;
import org.wpilib.hardware.hal.FRCNetComm.tResourceType;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import frc.robot.constants.DrivetrainConstants;
import frc.robot.subsystems.PoseEstimator;
import frc.robot.subsystems.vision.Camera;
import frc.robot.subsystems.vision.CameraIO;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {

  // PathPlanner config constants

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert(
          "Disconnected gyro, using  DrivetrainConstants.kinematics as fallback.",
          Level.HIGH);

  private Rotation2d rawGyroRotation = Rotation2d.kZero;
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private PoseEstimator poseEstimator = new PoseEstimator(rawGyroRotation);

  public static final DriveTrainSimulationConfig mapleSimConfig =
      DriveTrainSimulationConfig.Default()
          .withRobotMass(Kilograms.of(20))
          .withBumperSize(Millimeters.of(446), Millimeters.of(632))
          .withSwerveModule(
              new SwerveModuleSimulationConfig(
                  DCMotor.getKrakenX60Foc(1),
                  DCMotor.getKrakenX44Foc(1),
                  DrivetrainConstants.FrontLeft.DriveMotorGearRatio,
                  26.0909090909,
                  Volts.of(DrivetrainConstants.FrontLeft.DriveFrictionVoltage),
                  Volts.of(DrivetrainConstants.FrontLeft.SteerFrictionVoltage),
                  Inches.of(2),
                  KilogramSquareMeters.of(0.03),
                  2.255))
          .withTrackLengthTrackWidth(Millimeters.of(446), Millimeters.of(632.05))
          .withGyro(COTS.ofPigeon2());

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO,
      CameraIO... cameras) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0, DrivetrainConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, DrivetrainConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, DrivetrainConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, DrivetrainConstants.BackRight);
    for (CameraIO cameraIO : cameras) {
      poseEstimator.addCamera(new Camera(cameraIO));
    }
    // Usage reporting for swerve template
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(3).per(Seconds),
                Volts.of(8),
                Seconds.of(4),
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    
    odometryLock.lock(); // Prevents odometry updates while reading data
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // Stop moving when disabled
    if (RobotState.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // Log empty setpoint states when disabled
    if (RobotState.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
    }

    // Update odometry
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distanceMeters
                    - lastModulePositions[moduleIndex].distanceMeters,
                modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      // Update gyro angle
      if (gyroInputs.connected) {
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the  DrivetrainConstants.kinematics and module deltas
        Twist2d twist = DrivetrainConstants.kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Apply update
      poseEstimator.updateFromDrivetrain(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }
    poseEstimator.updateVision(
        Timer.getTimestamp(), getChassisVelocities().omega);

    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected);
  }

  public static boolean isRedAlliance() {
    return MatchState.getAlliance().isPresent()
        && MatchState.getAlliance().get() == Alliance.RED;
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisVelocities speeds) {
    Logger.recordOutput("SwerveStates/raw speeds", speeds);

    // Calculate module setpoints
    ChassisVelocities discreteSpeeds = ChassisVelocities.discretize(speeds, 0.02);
    // if (Within.range(discreteSpeeds.vx,0,0.8)&&Within.range(discreteSpeeds.vy,0,0.8)&&Within.range(discreteSpeeds.omega,0,0.8)
    // )this.stop();
    SwerveModuleState[] setpointStates =
        DrivetrainConstants.kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(
        setpointStates, DrivetrainConstants.MAX_LINEAR_VELOCITY);

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisVelocities/Setpoints", discreteSpeeds);

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    for (int i = 0; i < modules.length; i++) {
      modules[i].stop();
    }
  }

  public void resetAllEncodersByCANcoder() {
    for (int i = 0; i < modules.length; i++) {
      modules[i].resetEncoderByCANcoder();
    }
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = DrivetrainConstants.getModuleTranslations()[i].getAngle();
    }
    DrivetrainConstants.kinematics.resetHeadings(headings);
    runVelocity(new ChassisVelocities());
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  @SuppressWarnings("unused")
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisVelocities/Measured")
  public ChassisVelocities getChassisVelocities() {
    return DrivetrainConstants.kinematics.toChassisVelocities(getModuleStates());
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getPose();
  }

  /** Returns the current odometry rotation. */
  @AutoLogOutput(key = "Odometry/Rotation")
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Resets the current odometry pose. */
  public void setPose(Pose2d pose) {
    poseEstimator.resetPose(pose);
  }

  /**
   * Returns the robot's full 3-D pose, combining the 2-D odometry position with the gyro's
   * roll, pitch, and yaw.
   *
   * <p>Log key: {@code Odometry/Robot3d}. Add this key to the AdvantageScope 3-D field widget
   * as the robot pose source to see the chassis physically tilt in the viewer as pitch and roll
   * change.
   */
  @AutoLogOutput(key = "Odometry/Robot3d")
  public Pose3d getPose3d() {
    Pose2d pose2d = getPose();
    // Rotation3d constructor order: roll, pitch, yaw (all in radians)
    Rotation3d rotation3d =
        new Rotation3d(
            gyroInputs.rollPositionRad,
            gyroInputs.pitchPositionRad,
            pose2d.getRotation().getRadians());
    return new Pose3d(pose2d.getX(), pose2d.getY(), 0.0, rotation3d);
  }

  /**
   * Returns the current gyro pitch angle in radians.
   *
   * <p>Nose-up is positive. Reads directly from the already-processed {@link GyroIOInputsAutoLogged}
   * so no extra CAN traffic is incurred.
   */
  @AutoLogOutput(key = "Drive/Gyro/PitchRad")
  public double getPitchRad() {
    return gyroInputs.pitchPositionRad;
  }

  /**
   * Returns the current gyro roll angle in radians.
   *
   * <p>Right-lean is positive. Reads directly from the already-processed {@link GyroIOInputsAutoLogged}
   * so no extra CAN traffic is incurred.
   */
  @AutoLogOutput(key = "Drive/Gyro/RollRad")
  public double getRollRad() {
    return gyroInputs.rollPositionRad;
  }


  public Command driveStopCommand(){
    return this.runOnce(() -> stop());
  }

  public void updateSuperStructureDashboard(String base) {
    org.wpilib.math.kinematics.SwerveModuleState[] states = getModuleStates();
    
    Logger.recordOutput(base + "/Drive/FLSpeedMPS", states[0].velocity);
    Logger.recordOutput(base + "/Drive/FRSpeedMPS", states[1].velocity);
    Logger.recordOutput(base + "/Drive/BLSpeedMPS", states[2].velocity);
    Logger.recordOutput(base + "/Drive/BRSpeedMPS", states[3].velocity);
    
    Logger.recordOutput(base + "/Drive/FLConnected", true);
    Logger.recordOutput(base + "/Drive/FRConnected", true);
    Logger.recordOutput(base + "/Drive/BLConnected", true);
    Logger.recordOutput(base + "/Drive/BRConnected", true);
    Logger.recordOutput(base + "/Drive/GyroConnected", gyroInputs.connected);
    Logger.recordOutput(base + "/Drive/Connected", gyroInputs.connected);

    var speeds = getChassisVelocities();
    Logger.recordOutput(base + "/Drive/VxMPS", speeds.vx);
    Logger.recordOutput(base + "/Drive/VyMPS", speeds.vy);
    Logger.recordOutput(base + "/Drive/OmegaRPS", speeds.omega);
  }
}
