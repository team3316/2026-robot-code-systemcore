// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;
import static frc.robot.constants.VisionConstants.*;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathP

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;
import org.wpilib.util.Color;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.driverstation.XboxController;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.button.TunableTriggers;

import frc.robot.autonomous.AutoFactory;
import frc.robot.commands.*;
import frc.robot.constants.Constants;
import frc.robot.constants.DrivetrainConstants;
import frc.robot.constants.FieldConstants;
import frc.robot.constants.HopperConstants;
import frc.robot.constants.LEDConstants;
import frc.robot.constants.ShooterConstants;
import frc.robot.humanIO.CommandDualSenseController;
import frc.robot.subsystems.LED;
import frc.robot.subsystems.LED.LEDState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.hopper.HopperIO;
import frc.robot.subsystems.hopper.HopperIOSpark;
import frc.robot.subsystems.hopper.HopperIOTalon;
import frc.robot.subsystems.vision.CameraIO;
import frc.robot.subsystems.vision.CameraIOEmpty;
import frc.robot.subsystems.vision.CameraIOPhotonVision;
import frc.robot.subsystems.vision.CameraIOPhotonVisionSim;
import frc.robot.util.LoggedCommands;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.SuperstructureDashboard;
import frc.robot.util.DashboardInfo;
import frc.robot.util.Within;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIOTalon;
import frc.robot.subsystems.intake.Intake.IntakeState;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.shooter.ShooterIOTalon;
import frc.robot.subsystems.shooter.ShotCalculator;
import frc.robot.subsystems.shooter.ShotCalculator.ShotParameters;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.littletonrobotics.junction.Logger;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;
import org.wpilib.tunable.Selectable;


/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems

  private final Intake m_intake;
  private final Hopper m_hopper;
  private final Shooter shooter;
  private final Drive drive;
  private LED led = new LED();

  private SwerveDriveSimulation driveSim = null;

  private final ShotCalculator shotCalculator;

  // Controller
  private final CommandDualSenseController drive_controller = new CommandDualSenseController(0);

  // Dashboard inputs
  private final Selectable<Command> autoChooser = new Selectable<>();
  private final Field2d autoPreviewField = new Field2d();

  private final AutoFactory m_autoFactory;

  private final TunableBoolean disableAutomaticShooting = Tunables.addBoolean("Shooter/ManualMode", false);
  private final TunableBoolean disableClimbAlignment = Tunables.addBoolean("Climb/ManualMode", false);

  private final BooleanSupplier disableAccelLim = drive_controller.L1();

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        CameraIOPhotonVision BR = new CameraIOPhotonVision(BR_CAM_NAME, ROBOT_TO_BR_CAM);
        CameraIOPhotonVision BL = new CameraIOPhotonVision(BL_CAM_NAME, ROBOT_TO_BL_CAM);
        CameraIOPhotonVision FR = new CameraIOPhotonVision(FR_CAM_NAME, ROBOT_TO_FR_CAM);
        CameraIOPhotonVision FL = new CameraIOPhotonVision(FL_CAM_NAME, ROBOT_TO_FL_CAM);
        CameraIO[] cameraIOs = {FL, FR, BL, BR};
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(DrivetrainConstants.FrontLeft),
                new ModuleIOTalonFX(DrivetrainConstants.FrontRight),
                new ModuleIOTalonFX(DrivetrainConstants.BackLeft),
                new ModuleIOTalonFX(DrivetrainConstants.BackRight),
                cameraIOs);
        m_intake = new Intake(new IntakeIOTalon());
        m_hopper = new Hopper(new HopperIOTalon());
        shooter = new Shooter(new ShooterIOTalon());
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        driveSim =
            new SwerveDriveSimulation(Drive.mapleSimConfig, new Pose2d(3, 3, new Rotation2d()));
        SimulatedArena.getInstance().addDriveTrainSimulation(driveSim);
        CameraIOPhotonVisionSim simFL = new CameraIOPhotonVisionSim(FL_CAM_NAME, CAM_PROP, ROBOT_TO_FL_CAM, driveSim::getSimulatedDriveTrainPose);
        CameraIOPhotonVisionSim simFR = new CameraIOPhotonVisionSim(FR_CAM_NAME, CAM_PROP, ROBOT_TO_FR_CAM, driveSim::getSimulatedDriveTrainPose);
        CameraIOPhotonVisionSim simBL = new CameraIOPhotonVisionSim(BL_CAM_NAME, CAM_PROP, ROBOT_TO_BL_CAM, driveSim::getSimulatedDriveTrainPose);
        CameraIOPhotonVisionSim simBR = new CameraIOPhotonVisionSim(BR_CAM_NAME, CAM_PROP, ROBOT_TO_BR_CAM, driveSim::getSimulatedDriveTrainPose);
        CameraIO[] cameraIOsSim = {simFL, simFR, simBL, simBR};
        drive =
            new Drive(
                new GyroIOSim(driveSim.getGyroSimulation()),
                new ModuleIOSim(driveSim.getModules()[0]),
                new ModuleIOSim(driveSim.getModules()[1]),
                new ModuleIOSim(driveSim.getModules()[2]),
                new ModuleIOSim(driveSim.getModules()[3]),
                cameraIOsSim);
        m_hopper = new Hopper(new HopperIO() {});
        m_intake = new Intake(new IntakeIO() {});
        shooter = new Shooter(new ShooterIO() {});
        break;

      default:
        // Replayed robot, disable IO implementations
        CameraIO[] emptyCameraIOs = new CameraIO[] {
            new CameraIOEmpty(FL_CAM_NAME),
            new CameraIOEmpty(FR_CAM_NAME),
            new CameraIOEmpty(BL_CAM_NAME),
            new CameraIOEmpty(BR_CAM_NAME),
        };
        

        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                emptyCameraIOs);
        m_hopper = new Hopper(new HopperIO() {});
        m_intake = new Intake(new IntakeIO() {});
        shooter = new Shooter(new ShooterIO() {});
        
        break;
    }

    m_autoFactory = new AutoFactory(drive);

    System.out.println(FieldConstants.Tower.depth);

    shotCalculator = new ShotCalculator(drive::getPose, drive::getChassisVelocities);
    shooter.setParamsSupplier(
        () -> disableAutomaticShooting.get()
            ? new ShotParameters(ShooterConstants.flyWheelRPS.get() + shotCalculator.getVelocityOffset(), ShooterConstants.feederRPS.get(), 0)
            : shotCalculator.getShotParams());

    led.setShooterProgressSupplier(shooter::getSpinUpProgress);

    //Set up named commands
    NamedCommands.registerCommand("Open intake command", m_intake.setIntakeStateCmd(IntakeState.OPEN));
    //NamedCommands.registerCommand("Spin intake command", m_intake.spinRollerCmd());
    NamedCommands.registerCommand("Moving Shoot", autoShootCommand());
    //NamedCommands.registerCommand("Spin intake command", m_intake.spinRollerCmd());
    NamedCommands.registerCommand(("Set intake to intake(state) command"), m_intake.setIntakeStateCmd(IntakeState.INTAKE_AUTO));
    NamedCommands.registerCommand("Static shoot command", shootCommand().withTimeout(4.0));
    NamedCommands.registerCommand("Spin Up Shooter", shooter.spinUp());
    NamedCommands.registerCommand("Level robot", levelRobotCommand());
    Tunables.publish("Auto Choices", AutoBuilder.buildAutoChooser());
    Tunables.publish("Rebuilt 2026", autoPreviewField);

    TunableTriggers.tuned(autoChooser).onTrue(Commands.runOnce(() -> updateAutoPreview(autoChooser.getSelected())).ignoringDisable(true));


    // Configure the button bindings
    configureButtonBindings();

    dashBoardCommands();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * org.wpilib.driverstation.Joystick} or {@link XboxController}), and then passing it to a {@link
   * org.wpilib.command2.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.driveCmd(
            drive,
            () -> drive_controller.getLeftY(),
            () -> drive_controller.getLeftX(),
            () -> drive_controller.getRightX(),
            () -> !disableAccelLim.getAsBoolean()));

    drive_controller.options().onTrue(resetHeadingCommand());

    //Shooter and trench passer - right side buttons
    drive_controller.R1().whileTrue(driveToTrenchCommand());

    drive_controller.R2().whileTrue(Commands.either(superstructureShoot(), shootCommand(), disableAutomaticShooting));

    //Intake and eject - left side buttons
    drive_controller.L2().whileTrue(m_intake.intakeCmd());
    drive_controller.L1().whileTrue(ejectFuelCommand());

    //Intake toggle up and down - pov buttons
    drive_controller.povUp().onTrue(m_intake.setIntakeStateCmd(IntakeState.OPEN));
    drive_controller.povDown().onTrue(m_intake.setIntakeStateCmd(IntakeState.CLOSED));

    //Drive lock to a fixed pos (yona func) and stop all 
    drive_controller.circle().whileTrue(new DriveSnappedCommand(drive, drive_controller::getLeftY, drive_controller::getLeftX));
    drive_controller.triangle().onTrue(stopAllCommand());

    new Trigger(shooter::isSpinningUp).whileTrue(led.setStateCMD(LEDState.SHOOTER_SPIN_UP));
    new Trigger(shooter::isReady).whileTrue(led.setStateCMD(LEDState.SHOOTER_READY));
    new Trigger(shooter::isShooting).whileTrue(led.setStateCMD(LEDState.SHOOTER_SHOOTING));
  }

  // robot-wide shooting
  private Command superstructureShoot(BooleanSupplier driveReady) {
    return Commands.parallel(shooter.spinUp(), Commands.waitUntil(driveReady))
        .andThen(shooter.shoot().alongWith(
            Commands.waitSeconds(0.1).andThen(
                Commands.parallel(
                    m_hopper.spinFloorRollerCommand(() -> 25),
                    m_intake.feedCmd()))))
        .handleInterrupt(() -> {
          shooter.stop();
          m_hopper.stop();
        });
  }

  private Command superstructureShoot() {
      return superstructureShoot(() -> true);
      
  }

  public Command shootCommand() {
    DriveShootCommand dsc = new DriveShootCommand(
            drive,
            () -> drive_controller.getLeftY(),
            () -> drive_controller.getLeftX(),
            shotCalculator::getShotParams);
        
    return Commands.parallel(
        superstructureShoot(dsc::atSetpoint),
        dsc
    );
  }

  public Command autoShootCommand() {
    AutoDriveShootCommand dsc = new AutoDriveShootCommand(drive, shotCalculator::getShotParams);

    // Gate the shot on BOTH heading alignment (dsc.atSetpoint()) AND the robot being level.
    // LevelRobotCommand.isLevel() is a pure gyro read — no subsystem requirement conflict.
    return dsc.deadlineFor(superstructureShoot(() -> dsc.atSetpoint() && LevelRobotCommand.isLevel(drive)));
  }


  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  private void updateAutoPreview(Command auto) {
    // if (!RobotState.isEnabled()) CommandScheduler.getInstance().schedule(ledAlignmentCommand());
    
    String autoName = auto.getName();

    try {
      List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile(autoName);
      List<Pose2d> trajectoryPoses = new ArrayList<>();
      for (PathPlannerPath path : paths) {
          if (Drive.isRedAlliance()) {
              trajectoryPoses.addAll(path.flipPath().getPathPoses());
          } else {
              trajectoryPoses.addAll(path.getPathPoses());
          }
      }
      autoPreviewField.getObject("traj").setPoses(trajectoryPoses);
    } catch (Exception e) {
      System.out.println("Could not load auto preview for: " + autoName);
      e.printStackTrace();
    }
  }

  public void resetSimulation() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    drive.setPose(new Pose2d(3, 3, new Rotation2d()));
    driveSim.setSimulationWorldPose(drive.getPose());
    SimulatedArena.getInstance().resetFieldForAuto();
  }

  public void setPoseToSim() {
    if (Constants.currentMode != Constants.Mode.SIM) return;
    drive.setPose(driveSim.getSimulatedDriveTrainPose());
  }

  public void updateSimulation() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    SimulatedArena.getInstance().simulationPeriodic();

    // Log robot position and speeds
    Logger.recordOutput("FieldSimulation/RobotPosition", driveSim.getSimulatedDriveTrainPose());
    Logger.recordOutput(
        "FieldSimulation/ChassisVelocities",
        driveSim.getDriveTrainSimulatedChassisVelocitiesFieldRelative());


    // Log game pieces
    Logger.recordOutput(
        "FieldSimulation/Fuel", SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel"));
    }

    public void periodic() {
        shotCalculator.updateShotParameters();
        Logger.recordOutput("Is hub active",DashboardInfo.isHubActive());
        DashboardInfo.updateShiftTimer();
        autoPreviewField.setRobotPose(drive.getPose());
        m_autoFactory.updateSmartDashBoard();
        Tunables.publish("Active robot command", CommandScheduler.getInstance());

        Logger.recordOutput("Drive/Speed Boost", disableAccelLim.getAsBoolean());
        
        SuperstructureDashboard.publishVitals(
            m_intake, shooter, m_hopper, drive, "Superstructure"
        );
    }

    public void dashBoardCommands(){
        //LoggedCommands.register("CMD/INTAKE/Intake in", m_intake.spinRollerCmd());
        LoggedCommands.register("CMD/INTAKE/Intake eject", m_intake.IntakeRollerOnOut());
        //LoggedCommands.register("CMD/INTAKE/Intake open (command)", m_intake.openCmd());
        LoggedCommands.register("CMD/INTAKE/Intake close", m_intake.setIntakeStateCmd(IntakeState.CLOSED));
        LoggedCommands.register("CMD/INTAKE/Intake collect", m_intake.setIntakeStateCmd(IntakeState.INTAKE));
        LoggedCommands.register("CMD/INTAKE/Intake stop", m_intake.stopIntakeCmd());
        LoggedCommands.register("CMD/INTAKE/Intake feed", m_intake.feedCmd());
        LoggedCommands.register("CMD/INTAKE/Intake force close", m_intake.runPivotVoltage(3.0));
        LoggedCommands.register("CMD/INTAKE/Intake force open", m_intake.runPivotVoltage(-3.0));

        LoggedCommands.register("CMD/DRIVE/get under trench", driveToTrenchCommand());

        LoggedCommands.register("CMD/DRIVE/Level robot", new LevelRobotCommand(drive));


        LoggedCommands.register("CMD/HOPPER/Hopper in", m_hopper.spinFloorRollerCommand());
        LoggedCommands.register("CMD/HOPPER/Hopper eject", m_hopper.spinFloorRollerOutCommand());
        LoggedCommands.register("CMD/HOPPER/Hopper stop", m_hopper.stopRollersCommand());

        LoggedCommands.register("CMD/SHOOTER/Shooter spin up", shooter.spinUp());
        LoggedCommands.register("CMD/SHOOTER/Shooter spin shoot", shooter.shoot());
        LoggedCommands.register("CMD/SHOOTER/Feeder eject", shooter.feederOutCommand());
        LoggedCommands.register("CMD/SHOOTER/Flywheel eject", shooter.flywheelOutCommand());
        LoggedCommands.register("CMD/SHOOTER/Shooter stop", shooter.stopCommand());

        LoggedCommands.register("CMD/SEQ/Shoot seq", shootCommand());
        LoggedCommands.register("CMD/SEQ/Shoot seq (no drive)", superstructureShoot());
        LoggedCommands.register("CMD/SEQ/Eject seq", ejectFuelCommand());
        LoggedCommands.register("CMD/SEQ/STOP ALL ", stopAllCommand());

        LoggedCommands.register("CMD/LED/LED Idle", led.setStateCMD(LEDState.IDLE));
        LoggedCommands.register("CMD/LED/LED Shooting", led.setStateCMD(LEDState.SHOOTER_SHOOTING));
        LoggedCommands.register("CMD/LED/LED DBug Orange", led.setPatternCMD(LEDPattern.solid(LEDConstants.DBUG_ORANGE)));
        LoggedCommands.register("CMD/LED/LED Red", led.setPatternCMD(LEDPattern.solid(Color.RED)));
        LoggedCommands.register("CMD/LED/LED Green", led.setPatternCMD(LEDPattern.solid(Color.GREEN)));
        LoggedCommands.register("CMD/LED/LED Blue", led.setPatternCMD(LEDPattern.solid(Color.BLUE)));
        LoggedCommands.register("CMD/LED/LED White", led.setPatternCMD(LEDPattern.solid(Color.WHITE)));
        LoggedCommands.register("CMD/LED/LED Off", led.setPatternCMD(LEDPattern.OFF));
    }
    

    public Command resetHeadingCommand(){
        return Commands.runOnce(
                    () -> {
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.ZERO));
                    },
                    drive)
                .ignoringDisable(true);
    }

    public Command driveToTrenchCommand(){
        return DriveCommands.driveUnderTrenchCmd(
                drive, () -> drive_controller.getLeftY(), () -> drive_controller.getLeftX());
    }

    public Command ejectFuelCommand(){
        return Commands.parallel(
            m_intake.ejectCmd(),
            m_hopper.ejectFloorRollerCommand(),
            shooter.feederOutCommand()
        );
    }

    public Command stopAllCommand(){
        return Commands.parallel(
            shooter.stopCommand(),
            m_intake.stopIntakeCmd(),
            m_hopper.stopRollersCommand()
        );
    }

    public Command ledAlignmentCommand() {
        Command autoCmd = autoChooser.getSelected();
        if (autoCmd != null && autoCmd instanceof PathPlannerAuto) {
            Pose2d wantedPose = AllianceFlipUtil.apply(((PathPlannerAuto) autoCmd).getStartingPose());
            if (wantedPose != null) {
                return led.displayAlignmentCMD(wantedPose, drive::getPose);
            }
        }
        return led.setStateCMD(LEDState.IDLE);
    }

    public Command ledRobotEnableCommand() {
        return led.setStateCMD(LEDState.ROBOT_ENABLE);
    }

    public Command levelRobotCommand() {
        return new LevelRobotCommand(drive);
    }

}
