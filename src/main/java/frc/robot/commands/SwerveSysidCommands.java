package frc.robot.commands;

import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.SignalLogger;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.drive.Drive;

public class SwerveSysidCommands {
    private SysIdRoutine m_routine;

    public SwerveSysidCommands(Drive swerve){
        m_routine =  new SysIdRoutine(
                new SysIdRoutine.Config(
                    Volts.of(1.5).per(Seconds),  // Default ramp rate is acceptable
                    Volts.of(4), // Reduce dynamic voltage to 4 to prevent motor brownout
                    Seconds.of(4), // Default timeout is acceptable
                                        // Log state with Phoenix SignalLogger class
                    (state)-> Logger.recordOutput("state", state.toString())),
                new SysIdRoutine.Mechanism(
                    (volts)-> {
                        swerve.runCharacterization(volts.in(Volts));
                    },
                    null,
                    swerve));
                    
        SignalLogger.setPath("sysid");
    }


    //important!!! you need to run atleast 3 different tests - there 2 types, each type has for amd back
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return Commands.sequence(
            new InstantCommand(() -> SignalLogger.start()), 
            m_routine.quasistatic(direction),
            new InstantCommand(() -> SignalLogger.stop())
            );
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return Commands.sequence(
            new InstantCommand(() -> SignalLogger.start()), 
            m_routine.dynamic(direction),
            new InstantCommand(() -> SignalLogger.stop())
            );
    }

    /**
     * runs a full test of sysid 2 forward and 2 backward
     * @return a sequenceal command
     */
    public Command fullSysidRun(){
        return Commands.sequence(new InstantCommand(() -> SignalLogger.start()), 
            m_routine.dynamic(Direction.kForward),
            m_routine.dynamic(Direction.kReverse),
            m_routine.quasistatic(Direction.kForward),
            m_routine.quasistatic(Direction.kReverse),
            new InstantCommand(() -> SignalLogger.stop()));
    }

    
}
