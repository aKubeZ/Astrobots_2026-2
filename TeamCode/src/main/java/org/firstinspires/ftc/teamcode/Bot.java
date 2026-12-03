package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.Robot;
import com.arcrobotics.ftclib.command.Command;

import org.firstinspires.ftc.teamcode.commands.Logger;

public class Bot extends Robot {
    public Command autoCommand = null;
    public final BotContainer container;
    public final OpMode opMode;

    public enum OpMode {
        TELEOP, AUTO, NONE
    }

    /**
     * Configs should almost be 1 to 1 with the op modes except for
     * certain configurations set via Constants (like neutral drivetrain).
     */
    public enum Config {
        TELE,
        AUTO,
        AUTO_TEST,
        WHEEL_TEST,
        LOCALIZED_TELE,
        ENCODER_TEST,
        CUSTOM,
        SPIN,
    }

    public Bot(OpMode opMode, Config config) {
        this.opMode = opMode;
        Constants.logger = new Logger(); // make a new logger
        container = new BotContainer(config);

        switch (opMode) {
            case TELEOP: {
                initTele();
            } break;
            case AUTO: {
                initAuto();
            } break;
        }
    }

    public void initTele() {
        if (autoCommand != null) autoCommand.cancel();
    }

    public void initAuto() {
        if (autoCommand == null) autoCommand = container.getAutonomousCommand();
        autoCommand.schedule();
    }
}
