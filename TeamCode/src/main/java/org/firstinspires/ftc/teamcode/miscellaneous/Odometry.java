package org.firstinspires.ftc.teamcode.miscellaneous;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Constants;

/**
 * FTC PINPOINT ODOMETRY YAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
 */
public class Odometry extends SubsystemBase {
    private static Odometry instance = null;
    public static synchronized Odometry getInstance() {
        if (instance == null) instance = new Odometry();
        return instance;
    }

    private GoBildaPinpointDriver odometry;
    private Odometry() {
        odometry = Constants.hardwareMap.get(GoBildaPinpointDriver.class, "od");
        odometry.setOffsets(
                Constants.Odometry.forwardPodOffset,
                Constants.Odometry.strafePodOffset,
                DistanceUnit.INCH
        );

        odometry.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odometry.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );
    }

    public void reset() {
        odometry.resetPosAndIMU();
    }

    public void setPose(Pose2D pose) {
        odometry.setPosition(pose);
    }

    public void setHeading(double heading) {
        odometry.setHeading(heading, AngleUnit.RADIANS);
    }

    public void update() {
        odometry.update();
    }

    public Pose2D getPose() {
        return odometry.getPosition();
    }
}
