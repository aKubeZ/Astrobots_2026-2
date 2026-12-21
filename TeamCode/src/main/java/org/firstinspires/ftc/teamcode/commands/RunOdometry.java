package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.BotContainer;
import org.firstinspires.ftc.teamcode.miscellaneous.Odometry;

public class RunOdometry extends CommandBase {
    private final Odometry odometry = Odometry.getInstance();

    @Override
    public void execute() {
        double timestamp = BotContainer.timestamp();
        odometry.update();
    }
}
