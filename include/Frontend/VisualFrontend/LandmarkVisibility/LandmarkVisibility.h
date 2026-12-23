#pragma once

#include "AliasesEnumsTypes/CameraPose.h"
#include "MapManager/KeyframesLandmarks/Landmark.h"

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include <cstddef>
#include <memory>
#include <vector>

//LANDMARK VISIBILITY: WHICH MAP LANDMARKS PROJECT INSIDE THE IMAGE FOR A GIVEN CAMERA POSE
//PURE GEOMETRY (PINHOLE, UNDISTORTED PIXELS): NO DESCRIPTORS, NO MATCHING
//USES: DIAGNOSTICS (LANDMARKS IN VIEW vs MATCHED), PROJECTION-GUIDED MATCHING, MOTION CHECKS
class LandmarkVisibility
{
public:
    //cameraMatrix: 3x3 INTRINSICS (CV_32F OR CV_64F), imageSize: WIDTH x HEIGHT OF THE UNDISTORTED IMAGE
    //minDepth: POINTS CLOSER THAN THIS (CAMERA Z) ARE NOT VISIBLE
    //marginPx: ALSO ACCEPT PIXELS UP TO THIS FAR OUTSIDE THE IMAGE (TOLERANCE FOR AN INEXACT POSE)
    LandmarkVisibility(
        const cv::Mat& cameraMatrix,
        const cv::Size& imageSize,
        double minDepth = 1e-6,
        double marginPx = 0.0);

    //FALSE IF THE INTRINSICS OR IMAGE SIZE ARE UNUSABLE
    [[nodiscard]] bool isValid() const noexcept;

    //WORLD POINT -> PIXEL WITH A WORLD-TO-CAMERA POSE (X_c = R_cw * X_w + t_cw)
    //TRUE ONLY IF THE POINT IS IN FRONT OF THE CAMERA AND INSIDE THE IMAGE
    [[nodiscard]] bool projectToImage(
        const Eigen::Vector3d& pointWorld,
        const Eigen::Matrix3d& R_cw,
        const Eigen::Vector3d& t_cw,
        cv::Point2d& pixel) const;

    //NUMBER OF VALID LANDMARKS THAT PROJECT INSIDE THE IMAGE
    [[nodiscard]] std::size_t countLandmarksInView(
        const std::vector<std::shared_ptr<Landmark>>& landmarks,
        const Eigen::Matrix3d& R_cw,
        const Eigen::Vector3d& t_cw) const;

    //SAME, WITH A CAMERA POSE IN WORLD (CAMERA-TO-WORLD ROTATION + CAMERA CENTER). 0 IF THE POSE IS INVALID
    [[nodiscard]] std::size_t countLandmarksInView(
        const std::vector<std::shared_ptr<Landmark>>& landmarks,
        const CameraPose& pose) const;

    //INDICES (INTO landmarks) AND PIXELS OF THE VISIBLE LANDMARKS: FOR PROJECTION-GUIDED MATCHING
    void findLandmarksInView(
        const std::vector<std::shared_ptr<Landmark>>& landmarks,
        const Eigen::Matrix3d& R_cw,
        const Eigen::Vector3d& t_cw,
        std::vector<std::size_t>& visibleIndices,
        std::vector<cv::Point2d>& visiblePixels) const;

    //CAMERA POSE IN WORLD -> WORLD-TO-CAMERA TRANSFORM
    static void worldToCamera(
        const CameraPose& pose,
        Eigen::Matrix3d& R_cw,
        Eigen::Vector3d& t_cw);

private:
    double fx_{0.0};
    double fy_{0.0};
    double cx_{0.0};
    double cy_{0.0};

    int width_{0};
    int height_{0};

    double minDepth_{1e-6};
    double marginPx_{0.0};
    bool valid_{false};
};
