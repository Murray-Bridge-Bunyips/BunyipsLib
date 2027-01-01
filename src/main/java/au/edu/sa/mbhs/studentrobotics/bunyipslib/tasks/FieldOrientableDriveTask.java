package au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks;

import androidx.annotation.NonNull;

import java.util.Objects;
import java.util.function.BooleanSupplier;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Angle;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Measure;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.subsystems.drive.Moveable;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.DriveTask;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.FieldOrientedControl;
import dev.frozenmilk.util.modifier.Modifier;

/**
 * Base class implemented by the various field-centric compatible drive tasks
 * to allow field-centric rotation and origin resets for driver controls.
 * <p>
 * Implementations of this class should order and add the {@link FieldOrientedControl} component after all inputs
 * or those that are the primary drive vector (but before any automated movement).
 * <p>
 * This is a construct from pre-BunyipsLib v9.0.0 refactored to use the current DriveTask
 * component system for compatibility. No future classes are to implement this base class.
 *
 * @author Lucas Bubner, 2025
 * @see AlignToPointDriveTask
 * @see HolonomicDriveTask
 * @see HolonomicVectorDriveTask
 * @since 7.0.0
 */
public abstract class FieldOrientableDriveTask extends DriveTask {
    /**
     * Raw underlying {@link FieldOrientedControl} object controlling the field-centric drive component.
     */
    public final FieldOrientedControl fieldCentric;
    protected BooleanSupplier fcEnabled = () -> false;

    /**
     * Initialises field-centric components.
     * <p>
     * Note that the underlying constructed {@link FieldOrientedControl} object is not automatically added to the
     * components list via {@link #addComponent(Modifier, BooleanSupplier)}. This <b>must</b> be done by the implementing
     * class and in an appropriate order with respect to user and automated vector inputs. The protected {@link #fcEnabled}
     * and public {@link #fieldCentric} objects are exposed to allow this.
     * 
     * @param drive the drive instance to use for pose information. Must be holonomic and have a localizer.
     */
    protected FieldOrientableDriveTask(@NonNull Moveable drive) {
        super(drive);
        fieldCentric = new FieldOrientedControl(() ->
                Objects.requireNonNull(drive.getPose(), "A non-null localizer is required for field-centric controls.").heading);
    }
    
    /**
     * Whether to activate field-centric controls.
     * <p>
     * This input rotation should be applied to suppliers that take in vector inputs as either passthrough or as the primary
     * drive vector input.
     *
     * @param enabled whether to use field-centric input control, rotating the input vector by the inverse current heading
     * @return this
     */
    @NonNull
    public FieldOrientableDriveTask withFieldCentric(@NonNull BooleanSupplier enabled) {
        fcEnabled = enabled;
        return this;
    }

    /**
     * Sets an angle to use as the origin for Field-Centric driving.
     * Only effective while field centric is active.
     *
     * @param fcOffset the offset angle (usually the current robot heading) to add to the vector heading rotation
     */
    public void setFieldCentricOffset(@NonNull Measure<Angle> fcOffset) {
        fieldCentric.setOffset(fcOffset);
    }

    /**
     * Sets the origin angle for Field-Centric driving to the current drive pose of the robot (effectively resetting the offset).
     * <p>
     * This is the most common use case for resetting the offset of FC operations.
     * Only effective while field centric is active.
     */
    public void resetFieldCentricOrigin() {
        fieldCentric.resetOrigin();
    }
}
