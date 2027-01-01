package au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive;

import static au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Units.Degrees;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import com.acmerobotics.roadrunner.PoseVelocity2d;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;

import java.util.List;
import java.util.Optional;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.Mathf;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.control.SystemController;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Angle;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Measure;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.util.Geometry;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.vision.data.AprilTagData;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.vision.processors.AprilTag;
import dev.frozenmilk.util.modifier.Modifier;

/**
 * Drive component to additively add turning power towards a detected AprilTag.
 *
 * @author Lucas Bubner, 2027
 * @since 9.0.0
 */
public class AprilTagAlignmentControl implements Modifier<PoseVelocity2d> {
    private final AprilTag at;

    @Nullable
    private VectorF currentTargetPosition;
    private double targetBearingDeg = 0.0;
    private SystemController controller;
    private Double bearingDeg;
    private int targetTag;
    private double rToleranceDeg = 0.1;

    /**
     * Constructs a new AprilTagAlignmentControl.
     *
     * @param processor   the AprilTag processor to use for finding AprilTags to align to
     * @param rController the system controller to use in order to calculate turning force
     * @param targetTag   the tag to align to, -1 for any tag
     */
    public AprilTagAlignmentControl(@NonNull AprilTag processor, @NonNull SystemController rController, int targetTag) {
        this.targetTag = targetTag;
        at = processor;
        bearingDeg = null;
        controller = rController;
        if (!at.isAttached())
            throw new RuntimeException("Vision processor was initialised without being attached to the vision system");
    }

    @NonNull
    @Override
    public PoseVelocity2d modify(@NonNull PoseVelocity2d acc) {
        List<AprilTagData> data = at.getData();
        // TODO: this streaming operation to a single tag should be looked at in the new vision system
        Optional<AprilTagData> target = data.stream().filter(t -> targetTag == -1 || t.getId() == targetTag).findFirst();
        if (target.isEmpty() || !target.get().isInLibrary()) {
            currentTargetPosition = null;
            return acc;
        }
        assert target.get().getFtcPose().isPresent() && target.get().getMetadata().isPresent();
        bearingDeg = target.get().getFtcPose().get().bearing;
        currentTargetPosition = target.get().getMetadata().get().fieldPosition;
        return Geometry.addVel(acc, new PoseVelocity2d(
                Geometry.zeroVec(),
                -controller.calculate(bearingDeg, targetBearingDeg)
        ));
    }

    /**
     * Sets the bearing target that the robot should align to while an AprilTag is visible. By default, this bearing
     * target is 0 degrees and hence will try to square the robot up to the tag.
     * <p>
     * Adjusting this angle will attempt to rotate the robot to a specific bearing (+CCW) in relation to a tag. Note
     * this only applies when the robot can see the AprilTag and the bearing target only reasonably works for
     * offsets within your camera's FOV.
     * <p>
     * See <a href="https://ftc-docs.firstinspires.org/en/latest/_images/figure2.jpg">this image</a> for a description
     * of what bearing is in terms of aligning to an AprilTag.
     *
     * @param bearing the bearing target. Defaults to 0 degrees.
     */
    public void setBearingTarget(@NonNull Measure<Angle> bearing) {
        targetBearingDeg = bearing.in(Degrees);
    }

    /**
     * Set the controller for the rotation axis.
     *
     * @param r the controller to use
     */
    public void setRController(@NonNull SystemController r) {
        controller = r;
    }

    /**
     * Set the tag to align to on detection.
     *
     * @param targetTag the tag ID to align to. -1 for any found tag.
     */
    public void setTargetTagId(int targetTag) {
        this.targetTag = targetTag;
    }

    /**
     * Sets the rotation error tolerance for {@link #isAligned()} to return true.
     *
     * @param tolerance the rotation tolerance to be considered successfully aligned.
     */
    public void setAlignmentTolerance(@NonNull Measure<Angle> tolerance) {
        rToleranceDeg = tolerance.in(Degrees);
    }

    /**
     * Gets the status of alignment.
     *
     * @return whether the robot is aligned with the AprilTag.
     */
    public boolean isAligned() {
        return bearingDeg != null && Mathf.isNear(bearingDeg, 0, rToleranceDeg);
    }

    /**
     * Gets the currently locked target.
     *
     * @return the position of the locked target on the field. Null if no target.
     */
    @Nullable
    public VectorF getCurrentTargetPosition() {
        return currentTargetPosition;
    }

    @NonNull
    @Override
    public String toString() {
        return "AprilTag Alignment";
    }
}
