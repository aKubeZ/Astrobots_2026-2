package org.firstinspires.ftc.teamcode.autonomous;

/**
 * A path with a duration attached to it.
 */
public class TimedPath implements Path {
    private double duration;
    private final Path path;
    public TimedPath(Path path, double duration) {
        this.path = path;
        this.duration = duration;
    }

    public double getDuration() { return duration; }
    public Pose at(double t) { return path.at(t); }
}
