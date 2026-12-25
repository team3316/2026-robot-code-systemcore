package frc.robot.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import frc.robot.subsystems.drive.Drive;

import static frc.robot.constants.FieldConstants.*;

public class AllianceFlipUtil {
    public static Translation2d apply(Translation2d original) {
        return Drive.isRedAlliance()
            ? new Translation2d(fieldLength - original.getX(), fieldWidth - original.getY())
            : original;
    }

    public static Rotation2d apply(Rotation2d original) {
        return Drive.isRedAlliance()
            ? original.plus(Rotation2d.kPi)
            : original;
    }

    public static Pose2d apply(Pose2d original) {
        return Drive.isRedAlliance() 
            ? new Pose2d(fieldLength - original.getX(), fieldWidth - original.getY(), original.getRotation().plus(Rotation2d.kPi))
            : original;
    }
}
