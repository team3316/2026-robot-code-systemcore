package frc.robot.autonomous;

import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;
import org.wpilib.command2.Command;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.LocalADStarAK;

public class AutoFactory extends AutoBuilder{
    
    RobotConfig config;

    public AutoFactory(Drive drivetrain) {
        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            // Handle exception as needed
            e.printStackTrace();
        }
        // Configure AutoBuilder last
        super.configure(
                drivetrain::getPose, // Robot pose supplier
                drivetrain::setPose, // Method to reset odometry (will be called if your auto has a starting pose)
                drivetrain::getChassisVelocities, // ChassisVelocities supplier. MUST BE ROBOT RELATIVE
                drivetrain::runVelocity, // Method that will drive the robot given ROBOT
                                                                        // RELATIVE ChassisVelocities. Also optionally
                                                                        // outputs individual module feedforwards
                new PPHolonomicDriveController( // PPHolonomicController is the built in path following controller for
                                                // holonomic drive trains
                        new PIDConstants(5.0, 0.0, 0.0), // Translation PID constants
                        new PIDConstants(5.0, 0.0, 0.0) // Rotation PID constants
                ),
                config, // The robot configuration
                Drive::isRedAlliance
                // Boolean supplier that controls when the path will be mirrored for the red
                // alliance
                // This will flip the path being followed to the red side of the field.
                // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

                ,
                drivetrain // Reference to this subsystem to set requirements
                );
                
                Pathfinding.setPathfinder(new LocalADStarAK());
                PathPlannerLogging.setLogActivePathCallback(
                    (activePath) -> {
                    Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new Pose2d[0]));
                    Logger.recordOutput("Auto/Active path", PathPlannerAuto.currentPathName);
                    });
                
                PathPlannerLogging.setLogTargetPoseCallback(
                    (targetPose) -> {
                    Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
                    });
                
    }

    public Command createAuto(String autoName) {
        PathPlannerAuto autoCommand = new PathPlannerAuto(autoName);

        return autoCommand;
    }

    public void updateSmartDashBoard(){
        Telemetry.log("Auto/Active path", PathPlannerAuto.currentPathName);
    }

}
