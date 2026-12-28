package org.firstinspires.ftc.teamcode.pedroPathing;

import static org.firstinspires.ftc.teamcode.pedroPathing.FieldPoints.GeneralConstants.tileSize;
import static org.firstinspires.ftc.teamcode.pedroPathing.FieldPoints.HivePositions.spaceFromCenterToGoalsX;
import static org.firstinspires.ftc.teamcode.robot.BotDimensions.botXSize;
import static org.firstinspires.ftc.teamcode.robot.BotDimensions.botYSize;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.robot.BotDimensions;

@Configurable
public class FieldPoints {
    public static final PoseFactory poseFactory = PoseFactory.degrees();
    public static class GeneralConstants {
        public static final double tileSize = 24;
    }
    public static class HivePositions {
        public static double hiveAimAdjust = 0.0;
        public static final double spaceFromCenterToGoalsX = 25.5 / 2; // space between hives / 2
        public static final double spaceFromCenterToGoalsY = (Math.cos(Math.toRadians(30)) * (42.91 / 2)) - hiveAimAdjust;
        public static final Pose redUp = poseFactory.of((72 - spaceFromCenterToGoalsX), (72 - spaceFromCenterToGoalsY),0);
        public static final Pose redDown = poseFactory.of((72 - spaceFromCenterToGoalsX), (72 + spaceFromCenterToGoalsY),0);
        public static final Pose blueUp = poseFactory.of((72 + spaceFromCenterToGoalsX), (72 - spaceFromCenterToGoalsY),0);
        public static final Pose blueDown = poseFactory.of((72 + spaceFromCenterToGoalsX), (72 + spaceFromCenterToGoalsY),0);
    }

    public static class StartingPositions {
        public static final Pose redUp = poseFactory.of((tileSize * 2) + (12.5 / 2), (16.0 / 2.0), 90);
        public static final Pose redDown = poseFactory.of((tileSize * 2) + (botXSize / 2) + 2.8, 144 - (botYSize / 2), 270);
        public static final Pose blueUp = poseFactory.of(144 - (tileSize * 2) - (botXSize / 2), 144 - (botYSize / 2), 270);
        public static final Pose blueDown = poseFactory.of(144 - (tileSize * 2) - (botXSize / 2) - 2.8, (botYSize / 2), 90);
    }

    public static class ParkingZones {
        private static final double offset = 3;
        public static final Pose redUpPark = poseFactory.of((11 - offset + (BotDimensions.botXSize / 2)), (144 - (tileSize * 2) + offset - (botYSize / 2)) , 90);//(11 - offset), (144 - (GeneralConstants.tileSize * 2) + GeneralConstants.tileSeam + offset),180);
        public static final Pose redDownPark = poseFactory.of((11 - offset + (BotDimensions.botXSize / 2)), (144 - tileSize - offset + (botYSize / 2)),180);
        public static final Pose blueUpPark = poseFactory.of((144 - 11 + offset), ((tileSize * 2) - offset),0);
        public static final Pose blueDownPark = poseFactory.of((144 - 11 + offset - (botYSize / 2)), (tileSize + offset - (botXSize / 2)),0);
    }

    public static class FlowerIntakePose {
        public static final Pose leftFlower = poseFactory.of((botYSize + 2.25), tileSize * 2, 180);
    }

    public static class GardenIntakePose {
        public static final Pose redGarden = poseFactory.of((botXSize / 2), (botXSize / 2) + 2, -90);
    }
}
