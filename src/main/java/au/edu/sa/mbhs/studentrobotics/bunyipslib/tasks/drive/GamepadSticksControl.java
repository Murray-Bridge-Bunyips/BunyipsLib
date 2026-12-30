package au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.hardware.Gamepad;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.transforms.Controls;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.util.Geometry;
import dev.frozenmilk.util.modifier.Modifier;

/**
 * Drive component to additively add holonomic and differential controls from a gamepad's left stick y, left stick x
 * (for holonomic drives), and right stick x. This controller component is compatible with both drives.
 * <p>
 * This component binds left stick y to forward/backward, left stick x to left/right (for holonomic drives), and
 * right stick x for +CW rotation.
 * 
 * @author Lucas Bubner, 2027
 * @since 9.0.0
 */
public class GamepadSticksControl implements Modifier<PoseVelocity2d> {
    private final Gamepad gamepad;

    /**
     * Constructs a new GamepadSticksControl.
     * 
     * @param gamepad the gamepad to use for lsx, lsy, and rsx bindings
     */
    public GamepadSticksControl(@NonNull Gamepad gamepad) {
        this.gamepad = gamepad;
    }

    @NonNull
    @Override
    public PoseVelocity2d modify(@NonNull PoseVelocity2d acc) {
        return Geometry.addVel(acc, Controls.vel(gamepad.left_stick_x, gamepad.left_stick_y, gamepad.right_stick_x));
    }
    
    @NonNull
    @Override
    public String toString() {
        return "Controller LSX+LSY+RSX";
    }
}
