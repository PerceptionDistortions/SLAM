#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include "AliasesEnumsTypes/CommonAliases.h"

class Landmark
{
public:
    Landmark(
        LandmarkId id,
        const Eigen::Vector3d& position);

    LandmarkId getId() const;

    const Eigen::Vector3d& getPosition() const;
    void setPosition(const Eigen::Vector3d& position);

    bool isValid() const;
    void setValid(bool valid);

    //REPRESENTATIVE DESCRIPTOR (1 x N ROW): USED TO MATCH LANDMARK DIRECTLY IN NEW FRAMES
    const cv::Mat& getDescriptor() const;
    void setDescriptor(const cv::Mat& descriptor);

private:
    LandmarkId id_;
    Eigen::Vector3d position_;
    bool valid_{true};

    //REQUIRED TO MATCH 2D-3D IN PNP
    cv::Mat descriptor_;
};