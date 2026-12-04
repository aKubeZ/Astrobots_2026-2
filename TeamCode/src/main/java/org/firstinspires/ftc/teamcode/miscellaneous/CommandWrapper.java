package org.firstinspires.ftc.teamcode.miscellaneous;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandBase;

/**
 * Command that wraps another command, so that the inner command's
 * intialize() is run at the start of the outer command's execute.
 * Used to make initialize() run when the play button is pressed
 * in an op mode instead of when the init button is pressed.
 */
public class CommandWrapper extends CommandBase {
    private boolean initialized = false;
    private final Command command;

    public CommandWrapper(Command command) {
        this.command = command;
    }

    @Override
    public void execute() {
        if (!initialized) {
            command.initialize();
            initialized = true;
        } else command.execute();
    }

    @Override
    public void end(boolean isFinished) { command.end(isFinished); }

    @Override
    public boolean isFinished() { return command.isFinished(); }
}
