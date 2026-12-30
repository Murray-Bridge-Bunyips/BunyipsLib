package au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.PoseVelocity2d;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.BunyipsSubsystem;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.subsystems.drive.Moveable;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.bases.Task;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.util.Geometry;
import dev.frozenmilk.util.modifier.Modifier;

/**
 * Component-based drive task to orchestrate differing control elements of a drivetrain into a single task.
 * <p>
 * This is the modern iteration of drive tasks in BunyipsLib v9.0.0, where old drive task implementations are
 * have been refactored to use this new system. Instantiating legacy classes is the same as instantiating this
 * DriveTask class and adding the relevant components.
 * <p>
 * The DriveTask will command a drivetrain to accept a reducer of inputs over several {@link PoseVelocity2d} modifiers,
 * which includes the several legacy types including standard gamepad, AprilTag, point-to-point and contour components.
 * These components can be composed together within a single DriveTask to allow multiple control schemes at the same time.
 * This also removes the need for all drive tasks to define passthrough logic for gamepads and field-centric,
 * which was dependent solely on the implementation and weak contracts. These elements all now exist as part of
 * component composition.
 *
 * @author Lucas Bubner, 2027
 * @since 9.0.0
 */
public class DriveTask extends Task {
    protected final Moveable drive;
    private final LinkedHashMap<Modifier<PoseVelocity2d>, BooleanSupplier> components = new LinkedHashMap<>();

    /**
     * Constructs a new base DriveTask.
     *
     * @param drive the drive to control, this task may be attached on this BunyipsSubsystem if applicable
     */
    public DriveTask(@NonNull Moveable drive) {
        this.drive = drive;
        if (drive instanceof BunyipsSubsystem)
            on((BunyipsSubsystem) drive, false);
        updateName();
    }

    private void updateName() {
        if (components.isEmpty()) {
            named("Driving[none]");
            return;
        }
        StringBuilder out = new StringBuilder("Driving[");
        boolean firstItem = true;
        for (Map.Entry<Modifier<PoseVelocity2d>, BooleanSupplier> component : components.entrySet()) {
            if (!firstItem) {
                out.append(", ");
            }
            out.append(component.getKey().toString());
            if (!component.getValue().getAsBoolean()) {
                out.append("(disabled)");
            }
            firstItem = false;
        }
        out.append("]");
        named(out.toString());
    }

    /**
     * Adds a velocity supplying component to this drive task, always enabled.
     * <p>
     * Components are run in order of addition and accumulate/reduce from the result of the previous component, starting
     * from the zero-velocity unit.
     *
     * @param targetVecNormalised The accumulator for Robot velocity input, magnitude [-1, 1] of max robot velocity.
     *                            This modifier should ideally override {@code toString()} to be displayed properly.
     *                            Therefore, generally integrated class instances that extend this supplier are preferred.
     * @return this
     */
    public DriveTask addComponent(@NonNull Modifier<PoseVelocity2d> targetVecNormalised) {
        return addComponent(targetVecNormalised, () -> true);
    }

    /**
     * Adds a velocity supplying component to this drive task.
     * <p>
     * Components are run in order of addition and accumulate/reduce from the result of the previous component, starting
     * from the zero-velocity unit.
     *
     * @param targetVecNormalised The accumulator for Robot velocity input, magnitude [-1, 1] of max robot velocity.
     *                            This modifier should ideally override {@code toString()} to be displayed properly.
     *                            Therefore, generally integrated class instances that implement this supplier are preferred.
     * @param enableIf            An optional boolean supplier that dictates whether output from this component should be enabled. Defaults
     *                            to always true. Useful for toggleable functionality and components such as field-centric as backwards
     *                            implemented in field-orientable tasks.
     * @return this
     */
    public DriveTask addComponent(@NonNull Modifier<PoseVelocity2d> targetVecNormalised, @NonNull BooleanSupplier enableIf) {
        components.put(targetVecNormalised, enableIf);
        updateName();
        return this;
    }

    /**
     * Removes a velocity supplying component from this drive task.
     *
     * @param targetVecNormalised a modifier component (exact instance) already in DriveTask
     * @return whether the operation succeeded
     */
    public boolean removeComponent(@NonNull Modifier<PoseVelocity2d> targetVecNormalised) {
        BooleanSupplier res = components.remove(targetVecNormalised);
        updateName();
        return res != null;
    }

    @Override
    protected void periodic() {
        PoseVelocity2d vel = Geometry.zeroVel();
        for (Map.Entry<Modifier<PoseVelocity2d>, BooleanSupplier> component : components.entrySet()) {
            if (component.getValue().getAsBoolean())
                vel = component.getKey().modify(vel);
        }
        drive.setPower(vel);
    }

    @Override
    protected void onFinish() {
        drive.setPower(Geometry.zeroVel());
    }
}
