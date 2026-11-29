#pragma once
// Read-only private Gazebo partition. No publishers, truth pose, or actuator bindings.
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/transport/Node.hh>
#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cmath>
#include <fstream>
#include <map>
#include <mutex>
#include <stdexcept>

class PoolObservations {
    using Imu=std::array<float,10>;
    std::mutex mu;
    std::condition_variable cv;
    std::map<int64_t,Imu> imu;
    std::map<int64_t,double> pressure;
    int64_t origin=-1, newest=-1, consumed=-1;
    bool invalid=false;
    std::ofstream clocks{"clock.tsv"}, imu_log{"imu.tsv"}, pressure_log{"pressure.tsv"};
    gz::transport::Node node; // destroyed first: stop callbacks before their buffers
    template<class M, class V> void push(M& buffer,const gz::msgs::Header& header,V value,bool valid) {
        const int64_t ns=int64_t(header.stamp().sec())*1000000000+header.stamp().nsec();
        const auto t=ns/1000000;
        std::lock_guard<std::mutex> l(mu);
        if(!valid || ns<0 || ns%1000000!=0 || t<=consumed || buffer.size()>=512 || !buffer.emplace(t,value).second)
            invalid=true;
        newest=std::max(newest,t); cv.notify_one();
    }
    void onImu(const gz::msgs::IMU& m) {
        const auto& q=m.orientation(); const auto& w=m.angular_velocity(); const auto& a=m.linear_acceleration();
        Imu v={float(q.w()),float(q.x()),float(q.y()),float(q.z()),float(w.x()),float(w.y()),float(w.z()),
               float(a.x()),float(a.y()),float(a.z())};
        const double norm=q.w()*q.w()+q.x()*q.x()+q.y()*q.y()+q.z()*q.z();
        push(imu,m.header(),v,std::abs(norm-1)<.001 && std::all_of(v.begin(),v.end(),[](float x){return std::isfinite(x);}));
    }
    void onPressure(const gz::msgs::FluidPressure& m) { push(pressure,m.header(),m.pressure(),m.pressure()>90000 && m.pressure()<140000); }
public:
    PoolObservations() {
        if(!node.Subscribe("/mongla_sim/board/imu",&PoolObservations::onImu,this) ||
           !node.Subscribe("/mongla_sim/board/pressure",&PoolObservations::onPressure,this))
            throw std::runtime_error("failed to subscribe to private pool sensors");
        std::unique_lock<std::mutex> l(mu);
        if(!cv.wait_for(l,std::chrono::seconds(5),[&]{return invalid || (!imu.empty() && !pressure.empty());}) || invalid)
            throw std::runtime_error("missing or invalid live IMU/pressure; board not started");
        origin=std::min(imu.begin()->first,pressure.begin()->first)-1;
        clocks<<"gz_origin_ms\t"<<origin<<"\nreorder_window_ms\t100\n";
        imu_log.precision(9); pressure_log.precision(15);
    }
    void read(unsigned ms,std::map<unsigned,Imu>& attitudes,std::map<unsigned,double>& pressures) {
        const auto t=origin+ms;
        std::unique_lock<std::mutex> l(mu);
        // Advance on actual sensor acquisition time, not fabricated wall ticks. Allow
        // cross-topic reordering; refuse a stalled clock or a sample behind committed time.
        if(!cv.wait_for(l,std::chrono::seconds(1),[&]{return invalid || newest>=t+100;}) || invalid)
            throw std::runtime_error("live sensor clock stalled, reordered past window, or invalid");
        consumed=t;
        if(auto it=imu.find(t);it!=imu.end()) {
            attitudes.emplace(ms,it->second); imu_log<<ms;
            for(float v:it->second) imu_log<<' '<<v;
            imu_log<<'\n'; imu.erase(it);
        }
        if(auto it=pressure.find(t);it!=pressure.end()) {
            pressures.emplace(ms,it->second); pressure_log<<ms<<' '<<it->second<<'\n'; pressure.erase(it);
        }
    }
};
