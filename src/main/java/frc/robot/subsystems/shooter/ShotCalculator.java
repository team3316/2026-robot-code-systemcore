package frc.robot.subsystems.shooter;

import java.util.function.Supplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import frc.robot.constants.FieldConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlipUtil;

import static frc.robot.constants.ShooterConstants.*;

public class ShotCalculator {
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisVelocities> fieldRelativeSpeedsSupplier;

    public static enum TargetingStrategy {
        AUTO,
        HUB,
        PASS;
    }

    @AutoLogOutput
    private LoggedNetworkNumber shooterVelocityOffset = new LoggedNetworkNumber("Shooter/VelocityOffset", 0);

    private LoggedDashboardChooser<TargetingStrategy> targetChooser = new LoggedDashboardChooser<>("Shooter/TargetingStrategy");

    public ShotCalculator(Supplier<Pose2d> poseSupplier, Supplier<ChassisVelocities> fieldRelativeSpeedsSupplier) {
        this.poseSupplier = poseSupplier;
        this.fieldRelativeSpeedsSupplier = fieldRelativeSpeedsSupplier;

        targetChooser.addDefaultOption("Automatic", TargetingStrategy.AUTO);
        targetChooser.addOption("Only HUB", TargetingStrategy.HUB);
        targetChooser.addOption("Only Passing", TargetingStrategy.PASS);
    }
    
    @AutoLogOutput(key = "ShotCalculator/TargetShotParams")
    private ShotParameters currentParams = new ShotParameters();

    public void incrementVelocityOffset(double inc) {
        shooterVelocityOffset.set(shooterVelocityOffset.get() + inc);
    }
    
    public boolean shouldPass() {
        if (!insideNZ()) return false;

        final double ToF = shotTimeMap.get(passingDistance.get());

        final Pose2d currentPose = poseSupplier.get();

        final ChassisVelocities speeds = fieldRelativeSpeedsSupplier.get();

        final Transform2d rotational = new Transform2d(robotToShooter.rotateBy(Rotation2d.kCCW_90deg).times(ToF * speeds.omega), Rotation2d.kZero);
        speeds.omega = 0;

        final Transform2d shot = new Transform2d(passingDistance.get(), 0, Rotation2d.kZero);

        final Pose2d lookahead = currentPose.exp(speeds.toTwist2d(ToF)).plus(rotational).plus(shot);

        final Translation2d flipped = AllianceFlipUtil.apply(lookahead.getTranslation());

        return 0 < flipped.getX() && flipped.getX() < FieldConstants.LinesVertical.allianceZone
                || 1 < flipped.getY() && flipped.getY() < FieldConstants.fieldWidth - 1;
    }

    public double getVelocityOffset() {
        return shooterVelocityOffset.get();
    }

    @AutoLogOutput(key="ShotCalculator/IsInNZ")
    public boolean insideNZ() {
        return Drive.isRedAlliance()
            ? poseSupplier.get().getX() < FieldConstants.LinesVertical.neutralZoneFar
            : poseSupplier.get().getX() > FieldConstants.LinesVertical.neutralZoneNear;
    }

    public Translation2d getTargetPose() {
        return switch (targetChooser.get()) {
            case AUTO -> insideNZ()
                ? getBumpTarget()
                : getHubTarget();
            case HUB -> getHubTarget();
            case PASS -> getBumpTarget();
        };
    }

    public Translation2d getHubTarget() {
        return Drive.isRedAlliance()
            ? FieldConstants.ShootingTargets.redHub
            : FieldConstants.ShootingTargets.blueHub;
    }

    public Translation2d getBumpTarget() {
        return poseSupplier.get().getY() > FieldConstants.LinesHorizontal.center
            ? Drive.isRedAlliance()
                ? FieldConstants.LeftBump.behindOppCenterPoint
                : FieldConstants.LeftBump.behindCenterPoint
            : Drive.isRedAlliance()
                ? FieldConstants.RightBump.behindOppCenterPoint
                : FieldConstants.RightBump.behindCenterPoint;
    }

    public static record ShotParameters(double flywheelVelocityRPS, double feederVelocityRPS, double driveAngleRads) {
        public ShotParameters() {
            this(0, 0, 0);
        }
    }

    public void updateShotParameters() {
        final Pose2d currentPose = poseSupplier.get();
        Pose2d lookaheadPose = currentPose;
        final Translation2d targetPose = getTargetPose();

        Logger.recordOutput("ShotCalculator/TargetPose", new Pose2d(targetPose, Rotation2d.kZero));

        Logger.recordOutput("ShotCalculator/RealDistance", currentPose.getTranslation().getDistance(targetPose));

        ChassisVelocities speeds = fieldRelativeSpeedsSupplier.get();
        double omegaRadPerSec = speeds.omega;
        speeds.omega = 0;

        /*
         * Main shooting on the move calculation:
         * If the ball spends 2s in the air and the robot is moving 1m/s
         * to the right while shooting, the ball will miss its goal by 2 meters.
         * Thus we shift the target 2 meters to the right. But now, the ball's airtime
         * has changed, so we repeat the process a few times to let it converge.
         */
        for (int i = 0; i < 10; i++) {
            double distance = lookaheadPose.getTranslation().getDistance(targetPose);
            double shotTime = shotTimeMap.get(distance);

            // Movement imparted by robot's rotational velocity
            Transform2d rotationalMovement = new Transform2d(
                robotToShooter
                    .rotateBy(Rotation2d.kCCW_90deg)
                    .times(shotTime * omegaRadPerSec),
                Rotation2d.kZero);

            // Calculate future pose
            lookaheadPose = currentPose.exp(speeds.toTwist2d(shotTime)).transformBy(rotationalMovement);
        }

        double distance = lookaheadPose.getTranslation().getDistance(getTargetPose());

        Logger.recordOutput("ShotCalculator/LookaheadPose", lookaheadPose);
        Logger.recordOutput("ShotCalculator/LookaheadDistance", distance);

        currentParams = new ShotParameters(flywheelSpeedMap.get(distance) + shooterVelocityOffset.get(), feederSpeedMap.get(distance),
                targetPose.minus(lookaheadPose.getTranslation()).getAngle().plus(Rotation2d.k180deg).getRadians());
    }

    public ShotParameters getShotParams() {
        return currentParams;
    }
}
