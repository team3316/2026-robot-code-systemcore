package frc.robot.commands;

import java.util.function.Consumer;

import static org.wpilib.units.Units.*;

import org.wpilib.units.CurrentUnit;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Velocity;
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.sysid.SysIdRoutine;

public class TorqueCurrentSysIdRoutine extends SysIdRoutine {
    public TorqueCurrentSysIdRoutine(Config config, Mechanism mechanism) {
        super(config, mechanism);
    }

    public static class Mechanism extends SysIdRoutine.Mechanism {
        public Mechanism(Consumer<Current> drive, Consumer<SysIdRoutineLog> log, Subsystem subsystem) {
            super(v -> drive.accept(Amps.of(v.in(Volts))), log, subsystem);
        }
    }

    public static class Config extends SysIdRoutine.Config {
        public Config(Velocity<CurrentUnit> rampRate, Current stepCurrent, Time timeout, Consumer<State> recordState) {
            super(Volts.per(Second).of(rampRate.in(Amps.per(Second))), Volts.of(stepCurrent.in(Amps)), timeout, recordState);
        }

        public Config(Velocity<CurrentUnit> rampRate, Current stepCurrent, Time timeout) {
            this(rampRate, stepCurrent, timeout, null);
        }
    }
}
