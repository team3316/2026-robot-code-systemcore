package frc.robot.util;

import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import org.wpilib.command2.Command;
import org.wpilib.command2.button.Trigger;

public class LoggedCommands {
    public static void register(String key, Command command) {
        LoggedNetworkBoolean input = new LoggedNetworkBoolean(key, false);
        new Trigger(input).whileTrue(command.finallyDo(() -> input.set(false)));
    }
}
