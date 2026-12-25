package frc.robot.util;


import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.shooter.Shooter;

public class SuperstructureDashboard {
    public static void publishVitals(Intake intake, Shooter shooter, Hopper hopper, Drive drive, String baseTopic) {
        String base = baseTopic + "/Vitals";
        intake.updateSuperStructureDashboard(base);
        shooter.updateSuperStructureDashboard(base);
        hopper.updateSuperStructureDashboard(base);
        drive.updateSuperStructureDashboard(base);
    }
}
