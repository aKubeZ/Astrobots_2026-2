package org.firstinspires.ftc.teamcode.autonomous;

import org.firstinspires.ftc.teamcode.BotContainer;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.commands.Logger;
import org.firstinspires.ftc.teamcode.pid.PIDController;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.miscellaneous.Gyroscope;

import java.util.function.Supplier;

/**
 * Command that attempts to make the robot trace a path using PID.
 */
public class PathTracer {
    private final Drivetrain drivetrain = Drivetrain.getInstance();
    private final Logger logger = Constants.logger;
    private final Path path;
    private final Supplier<Pose> localizer;

    private final PIDController xPID = new PIDController(Constants.Drive.xyPID, false);
    private final PIDController yPID = new PIDController(Constants.Drive.xyPID, false);
    private final PIDController headingPID = new PIDController(Constants.Drive.headingPID, true);

    private double timeOffset ;
    private double previousTimestamp;

    /**
     * Create a path tracer.
     * @param localizer a supplier that constantly gives the robot pose.
     * @param path the path the tracer will follow.
     */
    public PathTracer(Supplier<Pose> localizer, Path path) {
        this.localizer = localizer;
        this.path = path;
        logger.addEntry("desX", () -> desX);
        logger.addEntry("desY", () -> desY);
        logger.addEntry("desR", () -> desR);
    }

    /**
     * Sets the tracer's time offset. This should be run
     * not in initialize but in execute once it begins running.
     */
    public void resetTimeOffset() {
        timeOffset = BotContainer.timestamp();
    }

    double desX = 0;
    double desY = 0;
    double desR = 0;
    /**
     * Traces the path!
     */
    public void trace() {
        double timestamp = BotContainer.timestamp() - timeOffset;
        Pose desiredPose = path.at(timestamp);
        desX = desiredPose.x;
        desY = desiredPose.y;
        desR = desiredPose.heading;
        double deltaT = timestamp - previousTimestamp;
        double driveX = xPID.update(desiredPose.x, localizer.get().x, deltaT);
        double driveY = yPID.update(desiredPose.y, localizer.get().y, deltaT);
//        driveX = 0;
//        driveY = 0;
        double driveRot = headingPID.update(desiredPose.heading, localizer.get().heading, deltaT);
        drivetrain.driveFieldAuto(driveX, driveY, driveRot, localizer.get().heading);

        // update previous timestamp
        previousTimestamp = timestamp;
    }
}
