#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <string>

#include "Configuration/NewConfigLoader.h"
#include "Configuration/NewConfigs/SystemConfigs.h"
#include "Factory/SLAMSystemFactory.h"
#include "SLAMSystem/SLAMSystem.h"
#include "Telemetry/Telemetry.h"

// USAGE: slam_app [config_path] [telemetry_output_dir]
// Telemetry is written only when an output directory is given.
int main(int argc, char** argv)
{
    try
    {
        const std::string configPath = argc > 1 ? argv[1] : "config/tempconfig.yaml";

        if (argc > 2)
        {
            if (!telemetry::Telemetry::instance().open(argv[2]))
            {
                std::cerr << "Failed to open telemetry output: " << argv[2] << std::endl;
                return EXIT_FAILURE;
            }
            std::cout << "Telemetry output: " << argv[2] << std::endl;
        }

        SystemConfigs config = NewConfigLoader::load(configPath);
        std::cout << "Config loaded successfully." << std::endl;

        auto slamSystem = SLAMSystemFactory::create(config);

        if (!slamSystem->init())
        {
            std::cerr << "Failed to initialize SLAM system."
                      << std::endl;

            return EXIT_FAILURE;
        }
        std::cout<< "SLAM system initialized successfully." << std::endl;
        std::cout<<"SLAM system is running..." << std::endl;
        slamSystem->run();
        std::cout << "SLAM system run completed." << std::endl;

        slamSystem->shutdown();
        telemetry::Telemetry::instance().close();

        std::cout << "\nSLAM finished." << std::endl;

        return EXIT_SUCCESS;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Fatal error: "
                  << e.what()
                  << std::endl;

        return EXIT_FAILURE;
    }
}