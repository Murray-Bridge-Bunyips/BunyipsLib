package au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.PoseVelocity2d;

import java.util.function.Supplier;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.util.Geometry;
import dev.frozenmilk.util.modifier.Modifier;

/**
 * Converts a supplier-based velocity vector into an additive modifier for {@link DriveTask} control.
 * <p>
 * This class exists to allow transformation of previously {@link Supplier}-driven instances of {@link PoseVelocity2d}
 * to be used as passthrough control for a drive. This class allows the addition of this input to the final
 * vector under the modern component system.
 *
 * @author Lucas Bubner, 2027
 * @since 9.0.0
 */
public class PassthroughControl implements Modifier<PoseVelocity2d> {
    private final Supplier<PoseVelocity2d> vel;

    /**
     * Constructs a new PassthroughControl.
     *
     * @param vel the velocity vector (normalised from -1 to 1) command input to add to the final drive output.
     */
    public PassthroughControl(@NonNull Supplier<PoseVelocity2d> vel) {
        this.vel = vel;
    }

    @NonNull
    @Override
    public PoseVelocity2d modify(@NonNull PoseVelocity2d acc) {
        return Geometry.addVel(acc, vel.get());
    }

    @NonNull
    @Override
    public String toString() {
        return "Passthrough";
    }
}
