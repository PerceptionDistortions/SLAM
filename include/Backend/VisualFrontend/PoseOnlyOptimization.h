#pragma once

#include "Sensors/Calibration/DataStructures/CameraCalibration.h"
#include "Backend/Solver/OptimizationSolver.h"
#include "MapManager/KeyframesLandmarks/Keyframe.h"

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

//POSE-ONLY OPTIMIZATION (MOTION-ONLY BA): REFINE ONE CAMERA POSE AGAINST FIXED 3D LANDMARKS
//MINIMIZES PIXEL REPROJECTION ERROR (PINHOLE, UNDISTORTED PIXELS, HUBER LOSS). LANDMARKS ARE NEVER MOVED:
//WITH ONE VIEW PER LANDMARK THEY WOULD SLIDE ALONG THEIR RAYS AND THE POSE (AND SCALE) WOULD BE UNCONSTRAINED

struct PoseOnlyOptimizationOptions
{
    //KEEP THE INITIAL ROTATION, OPTIMIZE ONLY THE CAMERA POSITION (FEW CORRESPONDENCES, TRUSTED ROTATION E.G. FROM EM)
    bool fixRotation{false};

    //A CORRESPONDENCE IS AN INLIER IF ITS FINAL REPROJECTION ERROR IS AT MOST THIS (PIXELS)
    double inlierThresholdPx{3.0};

    //HUBER LOSS SCALE (PIXELS): QUADRATIC BELOW, LINEAR ABOVE
    double huberDeltaPx{1.0};

    //POINTS CLOSER THAN THIS (CAMERA Z) AT THE INITIAL POSE ARE LEFT OUT (BEHIND OR AT THE CAMERA)
    double minDepth{1e-6};
};

struct PoseOnlyOptimizationResult
{
    std::size_t pointsGiven{0};        //CORRESPONDENCES PASSED IN
    std::size_t pointsUsed{0};         //IN FRONT OF THE INITIAL POSE: ACTUALLY OPTIMIZED
    std::size_t inlierCount{0};        //USED POINTS WITHIN inlierThresholdPx AFTER OPTIMIZATION
    std::size_t positiveDepthCount{0}; //USED POINTS IN FRONT OF THE OPTIMIZED POSE
    double initialRmsPx{0.0};          //RMS REPROJECTION ERROR OF USED POINTS BEFORE / AFTER
    double finalRmsPx{0.0};
    double inlierRmsPx{0.0};           //RMS OVER INLIERS ONLY (QUALITY OF THE CONSENSUS)
    std::vector<std::uint8_t> inlierMask; //PER INPUT CORRESPONDENCE (pointsGiven): 1 = USED AND INLIER
};

class PoseOnlyOptimization {
public:
    //pose: INITIAL GUESS IN, REFINED POSE OUT (CAMERA-TO-WORLD ROTATION + CAMERA CENTER, AS CameraPose)
    //worldPoints[i] <-> measurements[i]: FIXED LANDMARK AND ITS UNDISTORTED PIXEL IN THIS FRAME
    //FALSE (POSE UNCHANGED) IF INPUTS ARE INVALID, TOO FEW POINTS ARE IN FRONT, OR THE SOLVER FAILS
    //result (OPTIONAL) IS FILLED WHENEVER THE POINTS COULD BE EVALUATED, ALSO ON SOLVER FAILURE
    bool optimize(CameraPose& pose, const std::vector<Eigen::Vector3d>& worldPoints,
        const std::vector<Eigen::Vector2d>& measurements,
        const CameraCalibration& calibration, OptimizationSolver& solver,
        const PoseOnlyOptimizationOptions& options = PoseOnlyOptimizationOptions{},
        PoseOnlyOptimizationResult* result = nullptr);
};
