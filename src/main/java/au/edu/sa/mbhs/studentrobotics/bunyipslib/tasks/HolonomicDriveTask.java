package au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Angle;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Measure;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.subsystems.drive.Moveable;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.DriveTask;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.FieldOrientedControl;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.GamepadSticksControl;
import au.edu.sa.mbhs.studentrobotics.bunyipslib.tasks.drive.PassthroughControl;

/**
 * Standard gamepad drive for all holonomic drivetrains.
 * This task is designed to be used as a default task, other tasks will override it.
 * <p>
 * This is a construct from pre-BunyipsLib v9.0.0 refactored to use the current DriveTask component system for compatibility.
 * Future programmer use should consider interfacing directly with the {@link DriveTask} and component system of BunyipsLib v9.0.0.
 *
 * @author Lucas Bubner, 2024
 * @since 1.0.0-pre
 */
public class HolonomicDriveTask extends FieldOrientableDriveTask {
    /**
     * Constructor for HolonomicDriveTask.
     *
     * @param targetVecNormalised The supplier for Robot velocity input, magnitude [-1, 1] of max robot velocity
     * @param drive               The holonomic drive to use, which you must ensure is holonomic as strafe commands will be
     *                            called unlike the differential control task. This task will be auto-attached to this BunyipsSubsystem
     *                            if possible.
     */
    public HolonomicDriveTask(@NonNull Supplier<PoseVelocity2d> targetVecNormalised, @NonNull Moveable drive) {
        super(drive);
        addComponent(new PassthroughControl(targetVecNormalised));
        addComponent(fieldCentric, fcEnabled);
    }

    /**
     * Constructor for HolonomicDriveTask using a default Mecanum binding.
     * Left stick controls translation, right stick controls rotation.
     *
     * @param driver The gamepad to use for driving in a standard configuration
     * @param drive  The holonomic drive to use, which you must ensure is holonomic as strafe commands will be
     *               called unlike the differential control task. This task will be auto-attached to this BunyipsSubsystem
     *               if possible.
     */
    public HolonomicDriveTask(@NonNull Gamepad driver, @NonNull Moveable drive) {
        super(drive);
        addComponent(new GamepadSticksControl(driver));
        addComponent(fieldCentric, fcEnabled);
    }
}
