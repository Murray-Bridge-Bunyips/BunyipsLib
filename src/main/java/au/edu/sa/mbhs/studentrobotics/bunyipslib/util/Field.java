package au.edu.sa.mbhs.studentrobotics.bunyipslib.util;

import static au.edu.sa.mbhs.studentrobotics.bunyipslib.external.units.Units.Inches;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;

import java.util.Arrays;
import java.util.List;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.transforms.Rect;

/**
 * Utilities related the FTC field and its components.
 *
 * @author Lucas Bubner, 2024
 * @since 5.1.0
 */
public final class Field {
    /**
     * A rect representing the maximum bounds of the FTC field.
     */
    public static final Rect MAX_BOUNDS = new Rect(new Vector2d(-72, -72), new Vector2d(72, 72), Inches);

    private Field() {
        throw new AssertionError("This is a utility class");
    }

    /**
     * Enum representing different season fields.
     */
    public enum Season {
        /**
         * 2026-2027 season field.
         */
        BIOBUZZ {
            @NonNull
            @Override
            public List<Rect> getRestrictedAreas() {
                return Arrays.asList(
                        // Red Hive barrier
                        new Rect(new Vector2d(20, -25), new Vector2d(-20, -23), Inches),
                        // Blue Hive barrier
                        new Rect(new Vector2d(20, 25), new Vector2d(-20, 23), Inches),
                        // Flowers travelling CW from Red Alliance wall
                        new Rect(new Vector2d(27, -72), new Vector2d(21, -67), Inches),
                        new Rect(new Vector2d(-72, -27), new Vector2d(-67, -21), Inches),
                        new Rect(new Vector2d(-27, 67), new Vector2d(-21, 72), Inches),
                        new Rect(new Vector2d(67, 21), new Vector2d(72, 27), Inches)
                );
            }

            @NonNull
            @Override
            public AprilTagLibrary getAprilTagLibrary() {
                return AprilTagGameDatabase.getBiobuzzTagLibrary();
            }
        },

        /**
         * 2025-2026 season field.
         */
        DECODE {
            @NonNull
            @Override
            public List<Rect> getRestrictedAreas() {
                return Arrays.asList(
                        // Red classifier
                        new Rect(new Vector2d(-72, 72), new Vector2d(0, 65), Inches),
                        // Blue classifier
                        new Rect(new Vector2d(0, -65), new Vector2d(-72, -72), Inches),
                        // Red and blue goal zones (square estimate)
                        new Rect(new Vector2d(-72, 65), new Vector2d(-60, 56.8), Inches),
                        new Rect(new Vector2d(-72, -65), new Vector2d(-60, -56.8), Inches)
                );
            }

            @NonNull
            @Override
            public AprilTagLibrary getAprilTagLibrary() {
                return AprilTagGameDatabase.getDecodeTagLibrary();
            }
        },

        /**
         * 2024-2025 season field.
         */
        INTO_THE_DEEP {
            @NonNull
            @Override
            public List<Rect> getRestrictedAreas() {
                return Arrays.asList(
                        // Submersible zone
                        new Rect(new Vector2d(14.75, 22.375), new Vector2d(-14.75, -22.375), Inches),
                        // Extrusions from the submersible zone
                        new Rect(new Vector2d(24, 24.5), new Vector2d(14.5, 23.5), Inches),
                        new Rect(new Vector2d(-24, 24.5), new Vector2d(-14.5, 23.5), Inches),
                        new Rect(new Vector2d(24, -24.5), new Vector2d(14.5, -23.5), Inches),
                        new Rect(new Vector2d(-24, -24.5), new Vector2d(-14.5, -23.5), Inches)
                );
            }

            @NonNull
            @Override
            public AprilTagLibrary getAprilTagLibrary() {
                return AprilTagGameDatabase.getIntoTheDeepTagLibrary();
            }
        };

        /**
         * @return areas on the field that cannot be entered via method of drivetrain localization (such as obstacles)
         */
        @NonNull
        public abstract List<Rect> getRestrictedAreas();

        /**
         * @return the AprilTag library for this season field
         */
        @NonNull
        public abstract AprilTagLibrary getAprilTagLibrary();
    }
}
