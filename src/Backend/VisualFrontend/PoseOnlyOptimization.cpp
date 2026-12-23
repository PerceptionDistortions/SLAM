#include "Backend/VisualFrontend/PoseOnlyOptimization.h"
#include "Backend/OptimizationProblem/CeresOptimizationProblem.h"

#include <ceres/ceres.h>
#include <Eigen/Geometry>

#include <cmath>

struct PoseOnlyReprojectionError {
    Eigen::Vector3d point;
    Eigen::Vector2d measurement;
    double fx, fy, cx, cy;

    //q: CAMERA-TO-WORLD ROTATION (w, x, y, z), t: CAMERA CENTER IN WORLD
    //CAMERA POINT = q^-1 * (X - t)
    template<typename T>
    bool operator()(const T* q, const T* t, T* residual) const {
        T p[3] = {T(point.x()) - t[0], T(point.y()) - t[1], T(point.z()) - t[2]};
        const T qInv[4] = {q[0], -q[1], -q[2], -q[3]};
        T qv[3] = {qInv[1], qInv[2], qInv[3]};
        T cross1[3] = {qv[1]*p[2]-qv[2]*p[1], qv[2]*p[0]-qv[0]*p[2], qv[0]*p[1]-qv[1]*p[0]};
        T cross2[3] = {qv[1]*cross1[2]-qv[2]*cross1[1], qv[2]*cross1[0]-qv[0]*cross1[2], qv[0]*cross1[1]-qv[1]*cross1[0]};
        T pc[3] = {p[0]+T(2)*(qInv[0]*cross1[0]+cross2[0]), p[1]+T(2)*(qInv[0]*cross1[1]+cross2[1]), p[2]+T(2)*(qInv[0]*cross1[2]+cross2[2])};
        const T z = pc[2] > T(1e-6) ? pc[2] : T(1e-6);
        residual[0] = T(fx)*pc[0]/z + T(cx) - T(measurement.x());
        residual[1] = T(fy)*pc[1]/z + T(cy) - T(measurement.y());
        return true;
    }
};

namespace
{
//REPROJECTION OF ONE POINT WITH A CameraPose (SAME MODEL AS THE COST). FALSE IF NOT IN FRONT OF THE CAMERA
bool reprojectionError(const CameraPose& pose, const Eigen::Vector3d& pointWorld, const Eigen::Vector2d& measurement,
    const CameraCalibration& calibration, double minDepth, double& errorPx)
{
    const Eigen::Vector3d pointCamera =
        pose.worldFromCameraRotation.transpose() * (pointWorld - pose.positionWorld);
    if (!std::isfinite(pointCamera.z()) || pointCamera.z() <= minDepth) return false;

    const double u = calibration.fx * pointCamera.x() / pointCamera.z() + calibration.cx;
    const double v = calibration.fy * pointCamera.y() / pointCamera.z() + calibration.cy;
    errorPx = std::hypot(u - measurement.x(), v - measurement.y());
    return std::isfinite(errorPx);
}

bool isFinitePose(const CameraPose& pose)
{
    return pose.worldFromCameraRotation.allFinite() && pose.positionWorld.allFinite();
}
}

bool PoseOnlyOptimization::optimize(CameraPose& pose, const std::vector<Eigen::Vector3d>& worldPoints,
    const std::vector<Eigen::Vector2d>& measurements, const CameraCalibration& calibration,
    OptimizationSolver& solver, const PoseOnlyOptimizationOptions& options, PoseOnlyOptimizationResult* result)
{
    if (result) *result = PoseOnlyOptimizationResult{};

    if (!pose.valid || !isFinitePose(pose) ||
        calibration.fx <= 0 || calibration.fy <= 0 ||
        worldPoints.size() != measurements.size())
        return false;

    //1. KEEP ONLY POINTS IN FRONT OF THE INITIAL POSE (A CLAMPED DEPTH WOULD GIVE HUGE, MISLEADING RESIDUALS)
    std::vector<std::size_t> used;
    used.reserve(worldPoints.size());
    double initialSquaredSum = 0.0;
    for (std::size_t i = 0; i < worldPoints.size(); ++i)
    {
        if (!worldPoints[i].allFinite() || !measurements[i].allFinite()) continue;

        double errorPx = 0.0;
        if (!reprojectionError(pose, worldPoints[i], measurements[i], calibration, options.minDepth, errorPx)) continue;

        used.push_back(i);
        initialSquaredSum += errorPx * errorPx;
    }

    if (result)
    {
        result->pointsGiven = worldPoints.size();
        result->pointsUsed = used.size();
        result->initialRmsPx = used.empty() ? 0.0 : std::sqrt(initialSquaredSum / static_cast<double>(used.size()));
        result->inlierMask.assign(worldPoints.size(), 0);
    }

    //MINIMUM POINTS: 6 UNKNOWNS NEED >= 4 POINTS (8 RESIDUALS); 3 UNKNOWNS (FIXED ROTATION) NEED >= 2, USE 3 FOR MARGIN
    const std::size_t minPoints = options.fixRotation ? 3 : 4;
    if (used.size() < minPoints) return false;

    //2. BUILD AND SOLVE THE PROBLEM
    Eigen::Quaterniond q(pose.worldFromCameraRotation);
    q.normalize();
    double quaternion[4] = {q.w(), q.x(), q.y(), q.z()};
    double position[3] = {pose.positionWorld.x(), pose.positionWorld.y(), pose.positionWorld.z()};

    CeresOptimizationProblem optimizationProblem;
    auto& problem = optimizationProblem.getProblem();

    problem.AddParameterBlock(quaternion, 4, new ceres::QuaternionManifold());
    problem.AddParameterBlock(position, 3);
    if (options.fixRotation) problem.SetParameterBlockConstant(quaternion);

    const double huberDelta = options.huberDeltaPx > 0.0 ? options.huberDeltaPx : 1.0;
    for (const std::size_t i : used) {
        auto* costFunction = new ceres::AutoDiffCostFunction<PoseOnlyReprojectionError, 2, 4, 3>(
            new PoseOnlyReprojectionError{worldPoints[i], measurements[i], calibration.fx, calibration.fy, calibration.cx, calibration.cy});

        problem.AddResidualBlock(costFunction, new ceres::HuberLoss(huberDelta), quaternion, position);
    }

    if (!solver.solve(optimizationProblem)) return false;

    //3. CANDIDATE POSE: REJECT NON-FINITE RESULTS
    Eigen::Quaterniond optimizedQuaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]);
    if (!optimizedQuaternion.coeffs().allFinite() || optimizedQuaternion.norm() < 1e-12) return false;
    optimizedQuaternion.normalize();

    CameraPose optimized;
    optimized.worldFromCameraRotation = optimizedQuaternion.toRotationMatrix();
    optimized.positionWorld = Eigen::Vector3d(position[0], position[1], position[2]);
    optimized.valid = true;
    if (!isFinitePose(optimized)) return false;

    //4. QUALITY OF THE OPTIMIZED POSE (FOR GATING BY THE CALLER)
    if (result)
    {
        double finalSquaredSum = 0.0;
        double inlierSquaredSum = 0.0;
        for (const std::size_t i : used)
        {
            double errorPx = 0.0;
            if (!reprojectionError(optimized, worldPoints[i], measurements[i], calibration, options.minDepth, errorPx))
            {
                //BEHIND THE OPTIMIZED POSE: COUNTS AS A LARGE ERROR, NEVER AN INLIER
                finalSquaredSum += options.inlierThresholdPx * options.inlierThresholdPx * 100.0;
                continue;
            }

            ++result->positiveDepthCount;
            finalSquaredSum += errorPx * errorPx;
            if (errorPx <= options.inlierThresholdPx)
            {
                ++result->inlierCount;
                inlierSquaredSum += errorPx * errorPx;
                result->inlierMask[i] = 1;
            }
        }

        result->finalRmsPx = std::sqrt(finalSquaredSum / static_cast<double>(used.size()));
        result->inlierRmsPx = result->inlierCount == 0
            ? 0.0 : std::sqrt(inlierSquaredSum / static_cast<double>(result->inlierCount));
    }

    pose = optimized;
    return true;
}
