#include "ros/ros.h"
#include "thread"
#include "core/status.h"
#include "core/mimu.h"
#include "view/view_util.h"

// config the 'spdlog' log pattern
void ConfigSpdlog() {
    // [log type]-[thread]-[time] message
    spdlog::set_pattern("%^[%L]%$-[%t]-[%H:%M:%S.%e] %v");

    // set log level
    spdlog::set_level(spdlog::level::debug);
}


int main(int argc, char **argv) {
    ros::init(argc, argv, "mimu_prog_node");
    try {
        ConfigSpdlog();


        // obtain the path of config file
        std::string configPath;
        if (!ros::param::get("/mimu_prog_node/config_path", configPath)) {
            throw ns_mimu::Status(
                    ns_mimu::Status::Flag::CRITICAL,
                    "the configure path couldn't obtained from ros param '/mimu_prog_node/config_path'."
            );
        }
        spdlog::info("loading configuration from file '{}'...", configPath);

        // load the configure file
        auto configor = ns_mimu::Configor::Load(configPath);
        ros::param::get("/mimu_prog_node/output_path", configor->dataStream.OutputPath);
        configor->InitializeParameters();
        configor->PrintMainFields();

        // config the output path of viewer (just for debug)
        ns_mimu::ViewUtil::DataOutputPath = configor->dataStream.OutputPath;

        // create the 'MIMU'
        auto mimuer = ns_mimu::MIMU::Create(configor);

        // perform solving
        mimuer->Run();

        // save results
        mimuer->Save();

    } catch (const ns_mimu::Status &status) {
        // if error happened, print it
        switch (status.flag) {
            case ns_mimu::Status::Flag::FINE:
                // this case usually won't happen
                spdlog::info(status.what);
                break;
            case ns_mimu::Status::Flag::WARNING:
                spdlog::warn(status.what);
                break;
            case ns_mimu::Status::Flag::ERROR:
                spdlog::error(status.what);
                break;
            case ns_mimu::Status::Flag::CRITICAL:
                spdlog::critical(status.what);
                break;
        }
    } catch (const std::exception &e) {
        // an unknown exception not thrown by this program
        spdlog::critical(e.what());
    }
    ros::shutdown();
    return 0;
}
