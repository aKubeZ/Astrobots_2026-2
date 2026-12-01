package org.firstinspires.ftc.teamcode.autonomous;

import org.firstinspires.ftc.teamcode.Constants;

import java.util.ArrayList;

public class PathBuilder {
    private final ArrayList<TimedPath> paths = new ArrayList<>();
    private double accumulatedDuration = 0;

    public PathBuilder(double x, double y, double heading) {
        Pose pose = new Pose(x, y, heading);
        paths.add(new TimedPath((double t) -> pose, 0));
    }

    /**
     * Append a path to the path being built, with the second path
     * starting at t = 0 when the previous paths end.
     * @param path the path to append.
     * @param duration the amount of time to run the appending path.
     * @return continue building.
     */
    public PathBuilder appendPath(Path path, double duration) {
        accumulatedDuration += duration;
        paths.add(new TimedPath(path, duration));
        return this;
    }

    private Pose finalPose() {
        TimedPath endPath = paths.get(paths.size() - 1);
        return endPath.at(endPath.getDuration());
    }

    /**
     * Stay put and wait for a certain amount of time.
     * @param duration the amount of time to wait.
     * @return continue building.
     */
    public PathBuilder stall(double duration) {
        Pose stallPose = finalPose();
        appendPath((double t) -> stallPose, duration);
        return this;
    }

    /**
     * Stay put and wait for a certain amount of time at a point.
     * @param duration the amount of time to wait.
     * @return continue building.
     */
    public PathBuilder jump(double x, double y, double heading, double duration) {
        return jump(new Pose(x, y, heading), duration);
    }

    /**
     * Stay put and wait for a certain amount of time at a point.
     * @param duration the amount of time to wait.
     * @return continue building.
     */
    public PathBuilder jump(Pose pose, double duration) {
        appendPath((double t) -> pose, duration);
        return this;
    }

    /**
     * Moves linearly
     * @param dx how much east
     * @param dy how much north
     * @param dHeading how much counter-clockwise
     * @param duration how long
     * @return continue building
     */
    public PathBuilder move(double dx, double dy, double dHeading, double duration) {
        Pose startPose = finalPose();
        appendPath(
                (double t) -> new Pose(
                        startPose.x + dx * t / duration,
                        startPose.y + dy * t / duration,
                        startPose.heading + dHeading * t / duration
                ), duration
        );

        return this;
    }

    /**
     * Moves linearly to a given pose.
     * @param x the x to move to
     * @param y the y to move to
     * @param heading the heading to turn to
     * @param duration the amount of time this movement should take
     * @return continue building.
     */
    public PathBuilder moveTo(double x, double y, double heading, double duration) {
        Pose startPose = finalPose();
        double startHeading = startPose.heading;

        // lowk this function p useful
        double xDifference = x - startPose.x;
        double yDifference = y - startPose.y;
        double headingDifference = Constants.boundCyclic(heading - startHeading, -Math.PI);

        return move(xDifference, yDifference, headingDifference, duration);
    }

    /**
     * Build the path!
     * @return the path.
     */
    public TimedPath build() {
        double duration = accumulatedDuration;
        Pose endPose = finalPose();
        // make sure the path stops forever at the ending pose
        jump(endPose, Double.POSITIVE_INFINITY);
        return new TimedPath((double t) -> {
            double pathStartTime = 0;
            for (int i = 0; i < paths.size(); i++) {
                TimedPath path = paths.get(i);
                double newPathStartTime = pathStartTime + path.getDuration();
                if (newPathStartTime > t) return path.at(t - pathStartTime);
                pathStartTime = newPathStartTime;
            }

            // this is never getting reached but
            return endPose;
        }, duration);
    }
}
