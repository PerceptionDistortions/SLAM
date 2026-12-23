#include "Frontend/VisualFrontend/LandmarkVisibility/LandmarkVisibility.h"

#include <cmath>

LandmarkVisibility::LandmarkVisibility(
    const cv::Mat& cameraMatrix,
    const cv::Size& imageSize,
    double minDepth,
    double marginPx)
    : width_(imageSize.width),
      height_(imageSize.height),
      minDepth_(minDepth),
      marginPx_(marginPx > 0.0 ? marginPx : 0.0)
{
    if (cameraMatrix.rows != 3 || cameraMatrix.cols != 3 ||
        width_ <= 0 || height_ <= 0)
    {
        return;
    }

    //INTRINSICS IN DOUBLE, WHATEVER THE INPUT TYPE
    cv::Mat K;
    cameraMatrix.convertTo(K, CV_64F);

    fx_ = K.at<double>(0, 0);
    fy_ = K.at<double>(1, 1);
    cx_ = K.at<double>(0, 2);
    cy_ = K.at<double>(1, 2);

    valid_ = std::isfinite(fx_) && std::isfinite(fy_) &&
             std::isfinite(cx_) && std::isfinite(cy_) &&
             fx_ > 0.0 && fy_ > 0.0;
}

bool LandmarkVisibility::isValid() const noexcept
{
    return valid_;
}

bool LandmarkVisibility::projectToImage(
    const Eigen::Vector3d& pointWorld,
    const Eigen::Matrix3d& R_cw,
    const Eigen::Vector3d& t_cw,
    cv::Point2d& pixel) const
{
    if (!valid_) return false;

    //1. WORLD -> CAMERA
    const Eigen::Vector3d pointCamera = R_cw * pointWorld + t_cw;

    //2. IN FRONT OF THE CAMERA
    const double z = pointCamera.z();
    if (!std::isfinite(z) || z <= minDepth_) return false;

    //3. PINHOLE PROJECTION (PIXELS ARE UNDISTORTED: NO DISTORTION MODEL)
    const double u = fx_ * pointCamera.x() / z + cx_;
    const double v = fy_ * pointCamera.y() / z + cy_;
    if (!std::isfinite(u) || !std::isfinite(v)) return false;

    //4. INSIDE THE IMAGE (PLUS MARGIN)
    if (u < -marginPx_ || v < -marginPx_ ||
        u >= static_cast<double>(width_) + marginPx_ ||
        v >= static_cast<double>(height_) + marginPx_)
    {
        return false;
    }

    pixel = cv::Point2d(u, v);
    return true;
}

std::size_t LandmarkVisibility::countLandmarksInView(
    const std::vector<std::shared_ptr<Landmark>>& landmarks,
    const Eigen::Matrix3d& R_cw,
    const Eigen::Vector3d& t_cw) const
{
    if (!valid_) return 0;

    std::size_t count = 0;
    cv::Point2d pixel;

    for (const auto& landmark : landmarks)
    {
        if (!landmark || !landmark->isValid()) continue;

        if (projectToImage(landmark->getPosition(), R_cw, t_cw, pixel))
            ++count;
    }

    return count;
}

std::size_t LandmarkVisibility::countLandmarksInView(
    const std::vector<std::shared_ptr<Landmark>>& landmarks,
    const CameraPose& pose) const
{
    if (!pose.valid) return 0;

    Eigen::Matrix3d R_cw;
    Eigen::Vector3d t_cw;
    worldToCamera(pose, R_cw, t_cw);

    return countLandmarksInView(landmarks, R_cw, t_cw);
}

void LandmarkVisibility::findLandmarksInView(
    const std::vector<std::shared_ptr<Landmark>>& landmarks,
    const Eigen::Matrix3d& R_cw,
    const Eigen::Vector3d& t_cw,
    std::vector<std::size_t>& visibleIndices,
    std::vector<cv::Point2d>& visiblePixels) const
{
    visibleIndices.clear();
    visiblePixels.clear();

    if (!valid_) return;

    cv::Point2d pixel;

    for (std::size_t i = 0; i < landmarks.size(); ++i)
    {
        const auto& landmark = landmarks[i];
        if (!landmark || !landmark->isValid()) continue;

        if (projectToImage(landmark->getPosition(), R_cw, t_cw, pixel))
        {
            visibleIndices.push_back(i);
            visiblePixels.push_back(pixel);
        }
    }
}

void LandmarkVisibility::worldToCamera(
    const CameraPose& pose,
    Eigen::Matrix3d& R_cw,
    Eigen::Vector3d& t_cw)
{
    //POSE STORES CAMERA-TO-WORLD ROTATION AND CAMERA CENTER: INVERT IT
    R_cw = pose.worldFromCameraRotation.transpose();
    t_cw = -R_cw * pose.positionWorld;
}
