package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

public class Constants {

    public class Vision {
        private static final double distanceToFrontX = 0.132;
        private static final double distanceFromLeftY = -0.046;
        private static final double distanceFromFloorZ = 0.508;
        public static final String cameraName = "FrontApril";
        public static final AprilTagFieldLayout tagLayout =
                AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
        public static final Transform3d robotToCam = new Transform3d(distanceToFrontX, distanceFromLeftY, distanceFromFloorZ, new Rotation3d(0,0,0));
        public static final boolean useVision = true;
    }

}
