// Differential specific force on a rigid array. All terms are in reference IMU axes.
// Integrating alpha avoids differentiating gyro noise. Fit a nuisance intercept
// for accelerometer bias and use a Cauchy weight on each three-axis window.
#include "core/state_manager.h"
#include <algorithm>
#include <cmath>
namespace ns_mimu {
void StateManager::RefineLeverArms(double end) {
    using V=Eigen::Vector3d;
    using M=Eigen::Matrix3d;
    using A36=Eigen::Matrix<double,3,6>;
    auto &stream=configor->dataStream;
    const std::string &ref=stream.ReferIMU;
    const double start=std::max(0.05,end-25.0);
    auto refSamples=dataMagr->ExtractIMUDataPieceSafely(start,end-0.05,ref);
    if(refSamples.size()<100)return;
    for(const auto &k:stream.NonRefIMUTopicNames){
        const auto &R=*stream.CalibParam.SO3_IjToIr.at(k);
        double delay=*stream.CalibParam.TIME_OFFSET_IjToIr.at(k);
        auto data=dataMagr->ExtractIMUDataPieceSafely(start-0.05-delay,end-delay,k);
        if(data.size()<100)continue;
        std::vector<A36> mats;
        std::vector<V> diffs;
        auto lo=data.begin(),hi=std::next(lo);
        double begin=-1.0,last=-1.0;
        V force=V::Zero(),prev=V::Zero();
        M first=M::Zero(),prev2=M::Zero(),int2=M::Zero();
        for(const auto& sample:refSamples){
            double t=sample->GetTimestamp(), target=t-delay;
            while(hi!=data.end()&&(*hi)->GetTimestamp()<target){++lo;++hi;}
            if(hi==data.end())break;
            double delta=(*hi)->GetTimestamp()-(*lo)->GetTimestamp();
            if(!(delta>0.0 && delta<0.025) || target<(*lo)->GetTimestamp()){last=-1;continue;}
            double u=(target-(*lo)->GetTimestamp())/delta;
            V f=R*V((1-u)*(*lo)->GetAcce()+u*(*hi)->GetAcce())-sample->GetAcce();
            M W=Sophus::SO3d::hat(sample->GetGyro()-*bgs.at(ref));
            M W2=W*W;
            if(last<0 || t<=last || t-last>0.025){
                begin=t;first=W;int2.setZero();force.setZero();
            }else{
                double h=0.5*(t-last);
                int2+=h*(prev2+W2);force+=h*(prev+f);
                if(t-begin>=0.075-1e-6){
                    A36 A;
                    A.leftCols<3>()=(W-first+int2)/(t-begin);
                    A.rightCols<3>()=M::Identity();
                    mats.push_back(A); diffs.push_back(force/(t-begin));
                    begin=t; first=W; int2.setZero(); force.setZero();
                }
            }
            last=t;prev=f;prev2=W2;
        }
        if(mats.size()<30)continue;
        using X=Eigen::Matrix<double,6,1>;
        using H=Eigen::Matrix<double,6,6>;
        X x=X::Zero();
        std::vector<double> weights(mats.size(),1.0),errors(mats.size());
        bool valid=true;
        for(int step=0;step<5;++step){
            H h=H::Zero();X b=X::Zero();
            for(size_t j=0;j<mats.size();++j){
                h.noalias()+=weights[j]*mats[j].transpose()*mats[j];
                b.noalias()+=weights[j]*mats[j].transpose()*diffs[j];
            }
            Eigen::LDLT<H> ldlt(h);
            if(ldlt.info()!=Eigen::Success||ldlt.vectorD().minCoeff()<1.e-5*mats.size()){valid=false;break;}
            x=ldlt.solve(b);
            for(size_t j=0;j<mats.size();++j)errors[j]=(mats[j]*x-diffs[j]).norm();
            auto sorted=errors;
            auto mid=sorted.begin()+sorted.size()/2;
            std::nth_element(sorted.begin(),mid,sorted.end());
            const double scale=std::max(1e-4,2*(*mid));
            for(size_t j=0;j<mats.size();++j)weights[j]=1./(1.+std::pow(errors[j]/scale,2));
        }
        if(valid&&x.allFinite()) *stream.CalibParam.POS_IjInIr.at(k)=x.head<3>();
    }
}
}
