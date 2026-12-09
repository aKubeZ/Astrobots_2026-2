package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.BotContainer;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.miscellaneous.HybridDriveControls;
import org.firstinspires.ftc.teamcode.pid.PIDController;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.miscellaneous.Gyroscope;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * A command that drives the robot using double suppliers
 * as inputs and like does stuff.
 */
public class HybridDrive extends CommandBase {
    private final Drivetrain drivetrain = Drivetrain.getInstance();
    private final Gyroscope gyroscope = Gyroscope.getInstance();
    private final DoubleSupplier xSupplier;
    private final DoubleSupplier ySupplier;
    private final DoubleSupplier headingSupplier;
    private final DoubleSupplier turnSupplier;
    private final Supplier<HybridDriveControls.Mode> modeSupplier;

    private Runnable updateControls = () -> {};
    private final PIDController headingPID = new PIDController(Constants.Drive.headingPID, true);
    private double previousTimestamp = -1;
    private HybridDriveControls controls;

    /**
     *
     */
    public HybridDrive(HybridDriveControls controls) {
        this(controls::x, controls::y, controls::heading, controls::turn, controls::mode);
        this.controls = controls;
        updateControls = controls::update;
    }

    /**
     * Create a stick drive command.
     * @param xSupplier supplies the input that strafes the robot
     * @param ySupplier supplies the input that moves the robot back and forth
     * @param headingSupplier supplies the value that sets the robot heading
     * @param turnSupplier directly modifies the desired heading
     * @param modeSupplier if false then the desired heading becomes the current heading
     */
    public HybridDrive(
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            DoubleSupplier headingSupplier,
            DoubleSupplier turnSupplier,
            Supplier<HybridDriveControls.Mode> modeSupplier
    ) {
        this.xSupplier = xSupplier;
        this.ySupplier = ySupplier;
        this.headingSupplier = headingSupplier;
        this.turnSupplier = turnSupplier;
        this.modeSupplier = modeSupplier;

        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        // make sure the robot doenst spin on start
        previousTimestamp = BotContainer.timestamp();
    }

    double x = 0;
    double y = 0;
    double rot = 0;
    @Override
    public void execute() {
        updateControls.run();
        double timestamp = BotContainer.timestamp();
        double deltaT = timestamp - previousTimestamp;

        // find the heading we desire
        // if both suppliers are null do nothing
        double driveRot;
        double heading = gyroscope.getHeading();
        switch (modeSupplier.get()) {
            case NONE: {
                headingPID.update(
                        heading,
                        heading,
                        deltaT
                );
                headingPID.resetIntegral();
                driveRot = 0;
            } break;
            case TURNING: {
                headingPID.update(
                        heading,
                        heading,
                        deltaT
                );
                headingPID.resetIntegral();
                driveRot = turnSupplier.getAsDouble();
            } break;
            case HEADING: {
                double desiredHeading = headingSupplier.getAsDouble();
                driveRot = headingPID.update(
                        desiredHeading,
                        heading,
                        deltaT
                );
            } break;
            default: {
                driveRot = 0;
            }
        }

        x = xSupplier.getAsDouble();
        y = ySupplier.getAsDouble();
        rot = driveRot;
        drivetrain.driveFieldCentric(
                xSupplier.getAsDouble(),
                ySupplier.getAsDouble(),
                driveRot,
                gyroscope.getHeading()
        );

        previousTimestamp = timestamp;
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.brake();
    }
}