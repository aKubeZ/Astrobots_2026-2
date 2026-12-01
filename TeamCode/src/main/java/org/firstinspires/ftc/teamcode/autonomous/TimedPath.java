package org.firstinspires.ftc.teamcode.autonomous;

public class TimedPath implements Path {
    private double duration = 0;
    private final Path path;
    public TimedPath(Path path, double duration) {
        this.path = path;
        this.duration = duration;
    }

    public double getDuration() { return duration; }
    public Pose at(double t) { return path.at(t); }
}
