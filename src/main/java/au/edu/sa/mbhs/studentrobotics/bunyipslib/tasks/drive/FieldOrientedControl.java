package au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive;

import static au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Units.Radians;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;

import java.util.function.Supplier;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Angle;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Measure;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.localization.Localizer;
import dev.frozenmilk.util.modifier.Modifier;

/**
 * Drive component to rotate the commanded velocity vector by the inverse of the robot's heading, allowing field-centric
 * translation of controls.
 * <p>
 * This component will apply to the current state in the accumulator, and should be placed after any user modifiers
 * (e.g. {@link GamepadSticksControl}} but before any automated modifiers such as AprilTags.
 * <p>
 * This component <b>MUST</b> only be used on a drive instance that is able to supply heading information, such as
 * one with an appropriately tuned {@link Localizer}.
 * 
 * @author Lucas Bubner, 2027
 * @since 9.0.0
 */
public class FieldOrientedControl implements Modifier<PoseVelocity2d> {
    private final Supplier<Rotation2d> heading;
    private Rotation2d fcOffset = Rotation2d.exp(0);

    /**
     * Constructs a new FieldOrientedControl.
     * 
     * @param heading a supplier providing the current live robot heading
     */
    public FieldOrientedControl(@NonNull Supplier<Rotation2d> heading) {
        this.heading = heading;
    }

    @Override
    public PoseVelocity2d modify(PoseVelocity2d acc) {
        return heading.get().inverse().times(fcOffset).times(acc);
    }

    /**
     * Sets an angle to use as the origin for Field-Centric driving.
     * Only effective while field centric is active.
     *
     * @param fcOffset the offset angle (usually the current robot heading) to add to the vector heading rotation
     */
    public void setFieldCentricOffset(@NonNull Measure<Angle> fcOffset) {
        this.fcOffset = Rotation2d.exp(fcOffset.in(Radians));
    }

    /**
     * Sets the origin angle for Field-Centric driving to the current drive pose of the robot (effectively resetting the offset).
     * <p>
     * This is the most common use case for resetting the offset of FC operations.
     * Only effective while field centric is active.
     */
    public void resetFieldCentricOrigin() {
        fcOffset = heading.get();
    }

    @NonNull
    @Override
    public String toString() {
        return "Field-Centric";
    }
}
