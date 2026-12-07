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
    private final BooleanSupplier usingHPSupplier;

    private Runnable updateControls = () -> {};
    private final PIDController headingPID = new PIDController(Constants.Drive.headingPID, true);
    private double previousTimestamp = -1;
    private double desiredHeading = 0;
    private HybridDriveControls controls;

    /**
     *
     */
    public HybridDrive(HybridDriveControls controls) {
        this(controls::x, controls::y, controls::heading, controls::turn, controls::usingHP);
        this.controls = controls;
        updateControls = controls::update;
        gyroscope.setCalibrationListener(() -> setDesiredHeading(gyroscope.getHeading()));
    }

    /**
     * Create a stick drive command.
     * @param xSupplier supplies the input that strafes the robot
     * @param ySupplier supplies the input that moves the robot back and forth
     * @param headingSupplier supplies the value that sets the robot heading
     * @param turnSupplier directly modifies the desired heading
     * @param usingHPSupplier if false then the desired heading becomes the current heading
     */
    public HybridDrive(
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            DoubleSupplier headingSupplier,
            DoubleSupplier turnSupplier,
            BooleanSupplier usingHPSupplier
    ) {
        this.xSupplier = xSupplier;
        this.ySupplier = ySupplier;
        this.headingSupplier = headingSupplier;
        this.turnSupplier = turnSupplier;
        this.usingHPSupplier = usingHPSupplier;

        addRequirements(drivetrain);
    }

    public void setDesiredHeading(double heading) {
        desiredHeading = heading;
    }

    @Override
    public void initialize() {
        // make sure the robot doenst spin on start
        setDesiredHeading(gyroscope.getHeading());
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
        if (!usingHPSupplier.getAsBoolean()) {
            headingPID.update(
                    heading,
                    heading,
                    deltaT
            );
            headingPID.resetIntegral();
            driveRot = turnSupplier.getAsDouble();
        } else if (headingSupplier.getAsDouble() != 67) {
            double desiredHeading = headingSupplier.getAsDouble();
            driveRot = headingPID.update(
                    desiredHeading,
                    heading,
                    deltaT
            );
        } else {
            headingPID.update(
                    heading,
                    heading,
                    deltaT
            );
            headingPID.resetIntegral();
            driveRot = 0;
        }
//        double desiredHeading = headingSupplier.getAsDouble();
//        double desiredTurn = turnSupplier.getAsDouble();
//        boolean spinStick = Math.hypot(desiredSin, desiredCos) > 0.8;
//        boolean freeHeading = !sustainHeadingSupplier.getAsBoolean();
//
//        if (spinStick) // - PI/2 because atan2(0, 1) = 0 but like it should be -PI/2 because (0,1) is east.
//            desiredHeading = Math.atan2(desiredSin, desiredCos) - Math.PI / 2;
//        else if (desiredTurn != 0)
//            desiredHeading = Constants.boundCyclic(desiredHeading + desiredTurn, -Math.PI);
//        else if (freeHeading)
//            desiredHeading = currentHeading;
//
//        double driveRot = headingPID.update(
//                desiredHeading,
//                currentHeading,
//                deltaT
//        );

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