package org.firstinspires.ftc.teamcode.pedro;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Velocity;

import java.util.LinkedHashMap;
import java.util.Map;

public class ExternalPoseLocalizer implements Localizer {

    // PoseFactory handles unit conversion. This one accepts headings in DEGREES.
    private final PoseFactory poses = PoseFactory.degrees();

    // Starts at (0, 0, 0). Volatile for thread-safe external updates.
    private volatile Pose currentPose = poses.of(0, 0, 0);

    // --- Core abstract methods from Localizer (must override) ---


    public Pose getPose() {
        // Return a copy to protect internal state
        Pose p = currentPose;
        return poses.of(p.x(), p.y(), p.heading());
    }

    @Override
    public void setPose(Pose setPose) {
        // External code injects a new pose here (heading in factory's unit, here degrees)
        this.currentPose = poses.of(
                setPose.x(),
                setPose.y(),
                setPose.heading()
        );
    }

    @Override
    public void update() {
        // No-op: pose is driven entirely by setPose() / setExternalPose()
    }


    public Pose getVelocity() {
        return poses.of(0, 0, 0); // No velocity estimation
    }

    // Return null is safe if your localizer does not compute velocity.
    // If your compiler requires a Vector import, add it, but null avoids that dependency.

    public com.pedropathing.math.Vector getVelocityVector() {
        return null;
    }


    public void setStartPose(Pose setStart) {
        // Optional: ignore, or reset currentPose if desired
    }


    public double getTotalHeading() {
        // Pedro internally expects heading in radians for this method.
        return currentPose.heading();
    }

    @Override
    public void setX(double x) {
        Localizer.super.setX(x);
    }

    @Override
    public void reset() {

    }

    @Override
    public MotionState state() {
        return null;
    }

    @Override
    public Velocity velocity() {
        return Localizer.super.velocity();
    }

    @Override
    public Twist twist() {
        return Localizer.super.twist();
    }

    @Override
    public Pose pose() {
        return Localizer.super.pose();
    }

    @Override
    public void setHeading(double heading) {
        Localizer.super.setHeading(heading);
    }

    @Override
    public void setY(double y) {
        Localizer.super.setY(y);
    }

    public double getForwardMultiplier() {
        return 1.0; // Not applicable
    }


    public double getLateralMultiplier() {
        return 1.0; // Not applicable
    }


    public double getTurningMultiplier() {
        return 1.0; // Not applicable
    }


    public void resetIMU() {
        // No IMU used
    }

    // getIMU() is NOT abstract in Localizer; it has a default implementation returning null.
    // You do not need to override it.

    // --- Convenience method for your external code (no @Override here) ---

    /**
     * Inject a new pose directly from x, y, and heading (heading in DEGREES).
     * This bypasses the need to construct a Pose object yourself.
     */
    public void setExternalPose(double x, double y, double headingDegrees) {
        this.currentPose = poses.of(x, y, headingDegrees);
    }

    // --- Telemetry support (no @Override, because Localizer does not declare debug()) ---

    /**
     * Custom debug map that can be read by your OpMode for telemetry.
     * Do NOT annotate this with @Override unless your specific Pedro version
     * declares debug() in Localizer.
     */
    public Map<String, Object> debug() {
        Map<String, Object> map = new LinkedHashMap<>();
        Pose p = getPose();
        map.put("External X (in)", p.x());
        map.put("External Y (in)", p.y());
        map.put("External Heading (rad)", p.heading()); // heading() returns radians internally
        map.put("External Heading (deg)", Math.toDegrees(p.heading()));
        return map;
    }
}