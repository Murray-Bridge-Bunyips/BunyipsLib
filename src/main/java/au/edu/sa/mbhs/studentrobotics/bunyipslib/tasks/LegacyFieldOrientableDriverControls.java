package au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks;

import androidx.annotation.NonNull;

import java.util.function.BooleanSupplier;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Angle;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Measure;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.FieldOrientedControl;

/**
 * Implemented by the various field-centric compatible drive tasks to allow field-centric rotation and origin resets.
 * <p>
 * This is a backported legacy construct from pre-BunyipsLib v9.0.0, refactored to use the current DriveTask component system,
 * previously named FieldOrientableDriveTask. This interface is not to be used in future implementations but is kept
 * for support purposes.
 *
 * @author Lucas Bubner, 2025
 * @see AlignToPointDriveTask
 * @see HolonomicDriveTask
 * @see HolonomicVectorDriveTask
 * @deprecated obsolete; use BunyipsLib v9.0.0 DriveTask and component system, see {@link FieldOrientedControl}
 * @since 7.0.0
 */
@Deprecated
public interface LegacyFieldOrientableDriverControls {
    /**
     * Whether to use field-centric control on the passed-through translation.
     * <p>
     * This input rotation applies to suppliers that take in vector inputs as either passthrough or as the primary
     * drive vector input.
     *
     * @param enabled whether to use field-centric input control, rotating the input vector by the inverse current heading
     * @return this
     */
    @NonNull
    LegacyFieldOrientableDriverControls withFieldCentric(@NonNull BooleanSupplier enabled);

    /**
     * Sets an angle to use as the origin for Field-Centric driving.
     * Only effective while field centric is active.
     *
     * @param fcOffset the offset angle (usually the current robot heading) to add to the vector heading rotation
     */
    void setFieldCentricOffset(@NonNull Measure<Angle> fcOffset);

    /**
     * Sets the origin angle for Field-Centric driving to the current drive pose of the robot (effectively resetting the offset).
     * <p>
     * This is the most common use case for resetting the offset of FC operations.
     * Only effective while field centric is active.
     */
    void resetFieldCentricOrigin();
}
