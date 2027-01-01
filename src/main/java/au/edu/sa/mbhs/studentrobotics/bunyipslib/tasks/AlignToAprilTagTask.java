package au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks;

import static au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Units.Degrees;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;

import java.util.function.Supplier;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.control.SystemController;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.control.pid.PDController;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.control.pid.PIDFController;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Angle;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Measure;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.subsystems.drive.Moveable;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.AprilTagAlignmentControl;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.GamepadSticksControl;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.PassthroughControl;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.util.Dashboard;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.vision.processors.AprilTag;

/**
 * Task to align to an AprilTag.
 *
 * @author Lucas Bubner, 2024
 * @since 1.0.0-pre
 */
public class AlignToAprilTagTask extends FieldOrientableDriveTask {
    /**
     * Tolerance for the R error to be considered at the setpoint.
     */
    public static double R_TOLERANCE = 0.1;
    /**
     * The target tag to align to. -1 for any tag.
     */
    public static int TARGET_TAG = -1;
    /**
     * Default controller to use for the rotation axis.
     */
    @NonNull
    public static PIDFController DEFAULT_CONTROLLER = new PDController(0.1, 0.0001);

    /**
     * Raw underlying {@link AprilTagAlignmentControl} object controlling the AprilTag alignment drive component.
     */
    public final AprilTagAlignmentControl aprilTagAlignment;

    private final boolean isAuto;

    /**
     * Autonomous constructor.
     *
     * @param drive     the drivetrain to use, which may be a BunyipsSubsystem that will auto-attach
     * @param at        the AprilTag processor to use
     * @param targetTag the tag to align to, -1 for any tag
     */
    public AlignToAprilTagTask(@NonNull Moveable drive, @NonNull AprilTag at, int targetTag) {
        this((Supplier<PoseVelocity2d>) null, drive, at, targetTag);
    }

    /**
     * TeleOp constructor.
     *
     * @param passthrough the pose velocity passthrough for the drivetrain
     * @param drive       the drivetrain to use, which may be a BunyipsSubsystem that will auto-attach
     * @param at          the AprilTag processor to use
     * @param targetTag   the tag to align to, -1 for any tag
     */
    public AlignToAprilTagTask(@Nullable Supplier<PoseVelocity2d> passthrough, @NonNull Moveable drive, @NonNull AprilTag at, int targetTag) {
        super(drive);
        aprilTagAlignment = new AprilTagAlignmentControl(at, DEFAULT_CONTROLLER, targetTag);
        isAuto = passthrough == null;
        if (passthrough != null) {
            addComponent(new PassthroughControl(passthrough));
            addComponent(fieldCentric, fcEnabled);
        }
        addComponent(aprilTagAlignment);
        Dashboard.enableConfig(getClass());
    }

    /**
     * Constructor for AlignToAprilTagTask using a gamepad sticks binding.
     *
     * @param driver    The gamepad to use for driving
     * @param drive     the drivetrain to use, which may be a BunyipsSubsystem that will auto-attach
     * @param at        The AprilTag processor to use
     * @param targetTag The tag to align to, -1 for any tag
     */
    public AlignToAprilTagTask(@NonNull Gamepad driver, @NonNull Moveable drive, @NonNull AprilTag at, int targetTag) {
        super(drive);
        isAuto = false;
        aprilTagAlignment = new AprilTagAlignmentControl(at, DEFAULT_CONTROLLER, targetTag);
        addComponent(new GamepadSticksControl(driver));
        addComponent(fieldCentric, fcEnabled);
        addComponent(aprilTagAlignment);
        Dashboard.enableConfig(getClass());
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
     * @return this
     */
    @NonNull
    public AlignToAprilTagTask withBearingTarget(@NonNull Measure<Angle> bearing) {
        aprilTagAlignment.setBearingTarget(bearing);
        return this;
    }

    /**
     * Set the controller for the rotation axis.
     *
     * @param r the controller to use
     * @return this
     */
    @NonNull
    public AlignToAprilTagTask withRController(@NonNull SystemController r) {
        aprilTagAlignment.setRController(r);
        return this;
    }

    @Override
    protected void periodic() {
        aprilTagAlignment.setAlignmentTolerance(Degrees.of(R_TOLERANCE));
        aprilTagAlignment.setTargetTagId(TARGET_TAG);

        super.periodic();

        Pose2d poseEstimate = drive.getPose();
        VectorF point = aprilTagAlignment.getCurrentTargetPosition();
        if (poseEstimate == null || point == null)
            return;
        dashboard.fieldOverlay().setStroke("#dd2c00")
                .strokeCircle(point.get(0), point.get(1), 2)
                .setStroke("#b89eff")
                .strokeLine(point.get(0), point.get(1), poseEstimate.position.x, poseEstimate.position.y)
                .setStroke("#ffce7a")
                .strokeLine(point.get(0), point.get(1), point.get(0), poseEstimate.position.y)
                .strokeLine(point.get(0), poseEstimate.position.y, poseEstimate.position.x, poseEstimate.position.y);
    }

    @Override
    protected boolean isTaskFinished() {
        return isAuto && aprilTagAlignment.isAligned();
    }
}
