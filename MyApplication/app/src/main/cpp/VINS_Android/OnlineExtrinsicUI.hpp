#pragma once
#include "OnlineExtrinsicShadow.hpp"
#include <atomic>
#include <array>
#include <bitset>
#include <condition_variable>
#include <map>
#include <memory>
#include <Eigen/StdVector>
#include <utility>
#include <mutex>
#include <random>
#include <thread>

class OnlineExtrinsicUI {
    using V=Eigen::Vector3d; using M=Eigen::Matrix3d;
    using Tracks=std::map<int,V>;
    struct Job {
        Tracks old_image,new_image;
        M gyro,prior;
        unsigned generation=0;
    };
    std::atomic<bool> enabled_{false};
    std::atomic<unsigned> generation_{1};
    std::mutex lock_;
    std::condition_variable cv_;
    bool stop_=false,queued_=false;
    Job job_;
    std::thread worker_;
    // Only touched by the estimator thread.
    unsigned frame_generation_=0;
    double t_=-1., anchor_=-1.;
    V last_w_=V::Zero();
    M ri_=M::Identity();
    Tracks old_;
    // Guarded by lock_. snapshot(): state, accepted intervals, degrees vs prior, baseline, heldout, xyz w.
    std::array<float,9> snapshot_{};
    static M kabsch(const Eigen::Matrix3d& h) {
        Eigen::JacobiSVD<M> s(h,Eigen::ComputeFullU | Eigen::ComputeFullV);
        M d=M::Identity();
        if ((s.matrixU()*s.matrixV().transpose()).determinant()<0.) d(2,2)=-1.;
        return s.matrixU()*d*s.matrixV().transpose();
    }
public:
    // Public for deterministic host regression; does not mutate live estimator state.
    static bool visualRotation(const Tracks& a,const Tracks& b,M& r) {
        using Pair=OnlineExtrinsicShadow::Pair;
        std::vector<Pair,Eigen::aligned_allocator<Pair>> v;
        for (const auto& kv:a) {
            auto it=b.find(kv.first);
            if (it!=b.end()&&kv.second.allFinite()&&it->second.allFinite()&&kv.second.z()>.5&&it->second.z()>.5)
                v.push_back({it->second.normalized(),kv.second.normalized()});
        }
        if(v.size()<35)return false;
        std::mt19937 rand(1361);
        std::uniform_int_distribution<size_t> idx(0,v.size()-1);
        size_t best=0; M bestR=M::Identity();
        for(int n=0;n<36;++n){
            size_t i=idx(rand),j=idx(rand),k=idx(rand);
            if(i==j||j==k||i==k)continue;
            if((v[i].imu-v[j].imu).cross(v[i].imu-v[k].imu).norm()<.006)continue;
            M h=v[i].imu*v[i].camera.transpose()+v[j].imu*v[j].camera.transpose()+v[k].imu*v[k].camera.transpose();
            const M test=kabsch(h);
            size_t score=0;for(const auto& p:v)if((test*p.camera-p.imu).squaredNorm()<.0045*.0045)++score;
            if(score>best){best=score;bestR=test;}
        }
        if(best<28||best*100<v.size()*65)return false;
        M h=M::Zero();
        for(const auto& p:v)if((bestR*p.camera-p.imu).squaredNorm()<.0045*.0045)h+=p.imu*p.camera.transpose();
        const M refined=kabsch(h);
        std::bitset<16> tiles; size_t good=0;
        for(const auto& p:v)if((refined*p.camera-p.imu).squaredNorm()<.0045*.0045){
            const int x=std::min(3,std::max(0,int((p.imu.x()/p.imu.z()+.56)*4./1.12)));
            const int y=std::min(3,std::max(0,int((p.imu.y()/p.imu.z()+.74)*4./1.48)));
            tiles.set(static_cast<size_t>(x+4*y));++good;
        }
        if(tiles.count()<6||good<28||good*100<v.size()*65)return false;
        r=refined;return true;
    }
    OnlineExtrinsicUI()=default;
    ~OnlineExtrinsicUI(){
        {std::lock_guard<std::mutex> p(lock_);stop_=true;queued_=false;}
        cv_.notify_all();
        if(worker_.joinable())worker_.join();
    }
    void enable(bool on) {
        std::lock_guard<std::mutex> p(lock_);
        ++generation_;enabled_=on;snapshot_={};snapshot_[0]=on?1.f:0.f;queued_=false;
        if(on&&!worker_.joinable())worker_=std::thread(&OnlineExtrinsicUI::loop,this);
    }
    std::array<float,9> snapshot(){std::lock_guard<std::mutex> p(lock_);return snapshot_;}
    void resetIfEnabled(){if(enabled_)enable(true);}
    template<class Imu>
    void feed(double image_time,const Tracks& image,const std::vector<Imu>& imu,const M& prior,const V& bias) {
        if(!enabled_)return;
        const unsigned g=generation_;
        if(frame_generation_!=g){frame_generation_=g;t_=-1.;anchor_=-1.;old_.clear();ri_.setIdentity();}
        const V b=bias.allFinite()&&bias.norm()<.15?bias:V(V::Zero());
        for(const auto& s:imu) {
            const V w=s->gyr-b;
            if(!w.allFinite()){t_=-1.;anchor_=-1.;continue;}
            if(t_>=0.) {
                const double dt=s->header-t_;
                if(dt<0.||dt>.015){anchor_=-1.;ri_.setIdentity();}
                else if(anchor_>=0.&&dt>0.)ri_*=OnlineExtrinsicShadow::exp(.5*(last_w_+w)*dt);
            }
            t_=s->header;last_w_=w;
        }
        if(std::abs(t_-image_time)>.00001){anchor_=-1.;ri_.setIdentity();return;}
        if(anchor_<0.){anchor_=image_time;old_=image;ri_.setIdentity();return;}
        const double interval=image_time-anchor_;
        if(interval<.31)return;
        if(interval<.63&&OnlineExtrinsicShadow::angle(ri_)>=.075&&OnlineExtrinsicShadow::angle(ri_)<.70){
            {std::lock_guard<std::mutex> p(lock_);
             if(enabled_&&g==generation_&&!queued_){job_=Job{std::move(old_),image,ri_,prior,g};queued_=true;cv_.notify_one();}}
        }else if(interval<.63){
            std::lock_guard<std::mutex> p(lock_);
            if (g==generation_&&!queued_&&snapshot_[0]<3) snapshot_[0]=1;
        }
        anchor_=image_time;old_=image;ri_.setIdentity();
    }
private:
    void loop(){
        std::unique_ptr<OnlineExtrinsicShadow> core;unsigned last=0;
        while(true){
            Job q;
            {std::unique_lock<std::mutex> p(lock_);cv_.wait(p,[this]{return queued_||stop_;});
             if(stop_)return;q=std::move(job_);queued_=false;}
            if(last!=q.generation){last=q.generation;core.reset(new OnlineExtrinsicShadow(q.prior));}
            M vis;std::array<float,9> result{};
            if(!visualRotation(q.old_image,q.new_image,vis)||!core->add(vis,q.gyro)){
                result[0]=2.f;result[1]=static_cast<float>(core->count());
            } else {
                const auto r=core->solve();
                constexpr double deg=57.295779513;
                const Eigen::Quaterniond quat(r.rotation);
                result={float(r.state),float(r.count),float(r.change*deg),float(r.base*deg),float(r.error*deg),
                        float(quat.x()),float(quat.y()),float(quat.z()),float(quat.w())};
            }
            {std::lock_guard<std::mutex> p(lock_);if(enabled_&&generation_==q.generation)snapshot_=result;}
        }
    }
};
