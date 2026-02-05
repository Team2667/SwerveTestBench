package frc.robot.subsystems;

import java.util.List;
import java.util.Optional;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class PhotonSubsystem extends SubsystemBase{
    private AprilTagFieldLayout fieldLayout;
    private PhotonCamera camera;
    private Transform3d cameraToRobot;
    private long loopCount = 0;
    private static double distanceToFrontX = 0.132;
    private static double distanceFromLeftY = -0.046;
    private static double distanceFromFloorZ = 0.508;

    public PhotonSubsystem(PhotonCamera camera) { 
       fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
       this.camera = camera;
       cameraToRobot = new Transform3d(distanceToFrontX, distanceFromLeftY, distanceFromFloorZ, new Rotation3d(0,0,0));
    }

    public Optional<Pose2d> robotPosFromAprilTags() {
        PhotonTrackedTarget target = getBestTarget();
        if (target == null) {
            return Optional.empty();
        }
        return fieldLayout.getTagPose(target.fiducialId).map(
            tagPos -> PhotonUtils.estimateFieldToRobotAprilTag(
                target.bestCameraToTarget,  tagPos, cameraToRobot).toPose2d()
        );
    }

    PhotonTrackedTarget getBestTarget() {
        List<PhotonPipelineResult> pipelineResults = camera.getAllUnreadResults();
        PhotonTrackedTarget result = null;
        if (!pipelineResults.isEmpty()) {
            for (int i = pipelineResults.size() - 1; i != 0; i--) {
                var tempResult = pipelineResults.get(i);
                if (tempResult.hasTargets() && 
                    tempResult.getBestTarget().getPoseAmbiguity() < .2 ){
                    SmartDashboard.putNumber("Photon Pos Ambiguity", tempResult.getBestTarget().getPoseAmbiguity());
                    result = tempResult.getBestTarget();
                }
            }
        }
        return result;
    }

    @Override
    public void periodic() {
        SmartDashboard.putString("PhotonSubsystem", "Periodic");
        var posOpt = robotPosFromAprilTags();
        posOpt.ifPresentOrElse(pos -> {
            SmartDashboard.putNumber("April Tag X Position",pos.getX());
            SmartDashboard.putNumber("April Tag Y Position",pos.getY());
        }, () -> {
            SmartDashboard.putNumber("April Tag X Position",-9999999.9);
            SmartDashboard.putNumber("April Tag Y Position", -9999999.9);
        });
    }
}
