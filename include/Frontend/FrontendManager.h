#pragma once

#include<memory>
#include <variant>

#include"Frontend/VisualFrontend/Pipeline/VisualFrontend.h"
#include"Frontend/ImuFrontend/ImuFrontend.h"
#include"Frontend/LidarFrontend/LidarFrontend.h"
#include"Sensors/Buffers/BufferManager.h"
#include"Frontend/VisualFrontend/Pipeline/VisualData.h"

//ALL TYPES OF FRONTEND DATA GENERATED
using FrontendData = std::variant<
    MonocularFrame,
    StereoFrame,
    // MultiViewFrame,
    ImuData
>;

class FrontendManager
{

public:
    using SensorData = BufferManager::Data;

    //PROCESSING EACH FRONTEND
    FrontendManager(
        std::unique_ptr<ImuFrontend> _imuFrontend,
        std::unique_ptr<VisualFrontend> _visualFrontend,
        std::unique_ptr<LidarFrontend> _lidarFrontend);

    ~FrontendManager();

     bool init();

    //SENSOR DATA=BUFFERMANAGER DATA VARIANT=CAM, IMU, LIDAR
    std::unique_ptr<Measurement> process(const FrontendData& data);

    //GET PUBLIC ACCESS TO CURRENT VISUAL FRONTEND
    VisualFrontend* getVisualFrontend() const { return visualFrontend_.get(); }

private:
    std::unique_ptr<VisualFrontend> visualFrontend_;
    std::unique_ptr<ImuFrontend> imuFrontend_;
    std::unique_ptr<LidarFrontend> lidarFrontend_;

    std::unique_ptr<Measurement> processVisual(const VisualData& data);
    std::unique_ptr<Measurement> processIMU(const ImuData& data);
    //process LIDAR later

    bool initialized_{false};

};