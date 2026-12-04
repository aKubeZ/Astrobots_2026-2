package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;

import org.firstinspires.ftc.teamcode.autonomous.PathBuilder;
import org.firstinspires.ftc.teamcode.miscellaneous.CommandWrapper;
import org.firstinspires.ftc.teamcode.subsystems.Verity;

/**
 * Default autonomous command.
 */
public class AutoTest extends ParallelCommandGroup {
    private Verity verity = Verity.getInstance();

    /**
     * Creates the auto command.
     */
    public AutoTest() {
        addCommands(new CommandWrapper(new AutoDrive(new PathBuilder(0, 0, 0)
                .move(50, 0, 0, 5)
                .move(0, 0, 3.14, 1)
                .moveTo(0, 0, 0, 6)
                .build()
        )));

        addCommands(new CommandWrapper(new InstantCommand(verity::up)));

//        addCommands(
//                new ShootPID(() -> {
//                    double t = BotContainer.timestamp() - initialTimestamp;
//                    if (t < 10) return Constants.shooterRPM;
//                    else return 0;
//                })
//        );
    }
}
