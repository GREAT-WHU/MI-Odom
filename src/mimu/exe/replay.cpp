// Deterministic event-time driver. Uses the same calibration, initialization,
// incremental Ceres optimization, marginalization and serialization as the ROS node.
#include "core/mimu.h"
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <chrono>
#include <filesystem>
#include <iomanip>
#include <fstream>
namespace ns_mimu {
class ReplayData : public DataManager {
public:
    explicit ReplayData(const Configor::Ptr& c):DataManager(nullptr,c){}
    using DataManager::HandleIMUMessage;
};
class ReplayStates : public StateManager {
public:
    using StateManager::StateManager;
    using StateManager::PerformInitialization;
    using StateManager::IncrementalOptimization;
};
void MIMU::Replay(const Configor::Ptr& c,const std::string& path,double skip) {
    auto data=std::make_shared<ReplayData>(c);
    auto states=std::make_shared<ReplayStates>(data,c);
    this->dataMagr=data;
    this->stateMagr=states;
    this->configor=c;
    std::vector<std::string> topics;
    for(auto& kv:c->dataStream.IMUTopics) topics.push_back(kv.first);
    rosbag::Bag b(path,rosbag::bagmode::Read);
    rosbag::View complete(b);
    rosbag::View view(b,rosbag::TopicQuery(topics),complete.getBeginTime()+ros::Duration(skip));
    const auto& dir=c->dataStream.OutputPath;
    std::filesystem::create_directories(dir);
    std::ofstream timing(dir+"/timing.csv");
    timing<<"t,ms\n"<<std::setprecision(14);
    auto save=[&](std::string name){c->dataStream.CalibParam.Save(dir+"/"+name+".yaml", CerealArchiveType::Enum::YAML);};
    double start=-1, next=5;
    bool initialized=false, snapshot=false;
    std::map<std::string,int> counts;
    for(auto const& entry:view) {
        auto msg=entry.instantiate<sensor_msgs::Imu>();
        if(!msg) throw std::runtime_error("expected sensor_msgs/Imu");
        double t=entry.getTime().toSec();
        if(start<0) start=t;
        const auto topic=entry.getTopic();
        data->HandleIMUMessage(msg,topic);
        ++counts[topic];
        if(t-start+1e-7<next || counts.size()!=topics.size()) continue;
        next+=1.0/c->preference.IncrementalOptRate;
        if(!initialized) {
            initialized=states->PerformInitialization();
            if(initialized) save("init");
        } else {
            auto st=MIMUStatus::GetStatusPackSafely();
            if(MIMUStatus::IsWith(MIMUStatus::StateManager::Status::ShouldQuit,st.StateMagr)) break;
            auto tic=std::chrono::steady_clock::now();
            if(states->IncrementalOptimization(st)) {
                double elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-tic).count();
                timing<<t-start<<','<<elapsed<<'\n';
                if(!snapshot && t-start>=35){save("after30"); snapshot=true;}
            }
        }
    }
    if(!initialized) throw std::runtime_error("insufficient common samples for initialization");
    Save();
    save("mimu_output/calibration");
}
}
int main(int argc,char**argv){
    if(argc!=5){std::cerr<<"usage: mimu_replay CONFIG BAG OUTPUT SKIP_SECONDS\n";return 2;}
    ros::Time::init();
    spdlog::set_level(spdlog::level::warn);
    try{
        auto c=ns_mimu::Configor::Load(argv[1]);
        c->InitializeParameters();
        c->dataStream.OutputPath=argv[3];
        if(std::filesystem::exists(std::string(argv[3])+"/mimu_output"))
            throw std::runtime_error("use a new run directory");
        ns_mimu::MIMU replay;
        replay.Replay(c,argv[2],std::stod(argv[4]));
    }catch(const ns_mimu::Status& s){std::cerr<<s.what<<'\n';return 1;}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
