package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.Bot;
import org.firstinspires.ftc.teamcode.BotContainer;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.autonomous.Path;
import org.firstinspires.ftc.teamcode.autonomous.PathBuilder;
import org.firstinspires.ftc.teamcode.autonomous.Pose;

/**
 * Default autonomous command.
 */
public class AutoTest extends ParallelCommandGroup {
    private double initialTimestamp = -1;

    /**
     * Creates the auto command.
     */
    public AutoTest() {
        addCommands(new InstantCommand(() -> initialTimestamp = BotContainer.timestamp()));

        addCommands(new AutoDrive(t -> {
            return new Pose(0, 0, 1 + t);
        }));

        addCommands(
                new ShootPID(() -> {
                    double t = BotContainer.timestamp() - initialTimestamp;
                    if (t < 10) return Constants.shooterRPM;
                    else return 0;
                })
        );
    }
}
