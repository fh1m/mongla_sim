// Deterministic two-task host board. Optional read-only loopback Gazebo sensors.
// The firmware UART is RAM-only. No physical outputs or actuator publishers.
#include "pool_observations.h"
#include <memory>
#include <netinet/in.h>
#include <sys/socket.h>
#include <cerrno>
#include <ucontext.h>
#include <array>
#include <fstream>
#include <iomanip>
#include <map>
#include <stdexcept>
#include <string>
#include "state_types.h"
#include "tasks/tasks.h"
#include "comms/params.h"
#include "control/calibration.h"
#include "drivers/bar30.h"

// Capture the actual requested axes at the mixer boundary; still execute the original mixer.
static float requested[6]{};
static bool mixed=false;
extern "C" void __real__ZN5mixer3mixEffffffPf(float,float,float,float,float,float,float*);
extern "C" void __wrap__ZN5mixer3mixEffffffPf(float r,float p,float y,float t,float f,float l,float* o) {
    requested[0]=l; requested[1]=f; requested[2]=t; requested[3]=p; requested[4]=r; requested[5]=y;
    mixed=true; __real__ZN5mixer3mixEffffffPf(r,p,y,t,f,l,o);
}
SystemState g_state;
volatile uint32_t g_stack_hw[6]{};
volatile bool g_mtune_active = false;
const char* g_reset_reason = "host simulation";
// Diagnostic registers only: this lane replays pressure after the sensor task.
// It does not exercise the MS5837 driver, device jitter detection, or BNO bus.
namespace bar30 { uint8_t healthReason() { return g_state.sensors.baro_valid ? 0 : 3; }
float jitterP2P() { return NAN; } }

struct Task { ucontext_t ctx{}; std::array<char,256*1024> stack{}; uint32_t next{}; };
static ucontext_t scheduler;
static Task mav_task, control_task;
static Task* active;
static void mav_entry() { Task_MAVLink(nullptr); std::abort(); }
static void control_entry() { Task_ControlLoop(nullptr); std::abort(); }
static void setup(Task& t, void(*entry)()) {
    if(getcontext(&t.ctx)) std::abort();
    t.ctx.uc_stack.ss_sp=t.stack.data(); t.ctx.uc_stack.ss_size=t.stack.size(); t.ctx.uc_link=&scheduler;
    makecontext(&t.ctx,entry,0);
}
void vTaskDelayUntil(TickType_t* last,TickType_t period) {
    *last+=period; active->next=*last;
    if(swapcontext(&active->ctx,&scheduler)) std::abort();
}
static void resume(Task& t) { active=&t; if(swapcontext(&scheduler,&t.ctx)) std::abort(); }

int main(int argc,char** argv) try {
    if(argc!=2) return 2;
    const std::string scenario=argv[1];
    const bool virtual_board=scenario=="virtual_board";
    const bool attached=scenario=="manager" || virtual_board;
    if(attached) { // Only a pre-connected loopback TCP socket on stdin. No device paths.
        sockaddr_in addr{}; socklen_t len=sizeof(addr);
        if(getpeername(0,(sockaddr*)&addr,&len) || addr.sin_family!=AF_INET || addr.sin_addr.s_addr!=htonl(INADDR_LOOPBACK) ||
           getsockname(0,(sockaddr*)&addr,&len) || addr.sin_family!=AF_INET || addr.sin_addr.s_addr!=htonl(INADDR_LOOPBACK)) return 2;
    }
    const std::array<std::string,9> profiles={"forward","reverse","disarmed","no_imu","stale_depth","preempt","live","manager","virtual_board"};
    if(std::find(profiles.begin(),profiles.end(),scenario)==profiles.end()) return 2;
    if(scenario=="live" || attached) {
        const char* ip=std::getenv("GZ_IP"); const char* partition=std::getenv("GZ_PARTITION");
        if(!ip || std::string(ip)!="127.0.0.1" || !partition || std::string(partition).rfind("pool-run.",0)!=0)
            throw std::runtime_error("live host board requires a private loopback pool partition");
    }
    std::ifstream rx("rx.tsv"), samples("pressure.tsv"), imus("imu.tsv");
    std::ofstream tx("tx.tsv"), state("control.csv");
    bool live = scenario=="live" || attached;
    if((attached ? bool(rx) : !rx) || (!live && (!samples || !imus)) || !tx || !state) return 2;
    std::map<unsigned,std::vector<uint8_t>> packets;
    unsigned tick; std::string hex;
    while(rx>>tick>>hex) {
        if(hex.size()%2 || hex.size()>600) return 2;
        for(size_t i=0;i<hex.size();i+=2) packets[tick].push_back(std::stoul(hex.substr(i,2),nullptr,16));
    }
    std::map<unsigned,double> pressures;
    double pa;
    while(samples>>tick>>pa) { if(!std::isfinite(pa)||pa<90000||pa>140000) return 2; pressures[tick]=pa; }
    std::map<unsigned,std::array<float,10>> attitudes;
    while(imus>>tick) { std::array<float,10> v{}; for(auto& x:v) if(!(imus>>x)||!std::isfinite(x)) return 2; attitudes[tick]=v; }
    if((!attached && packets.empty()) || (!live && (pressures.empty() || attitudes.empty()))) return 2;
    std::unique_ptr<PoolObservations> live_pool;
    if(live) live_pool=std::make_unique<PoolObservations>();
    g_state.initMutexes(); params::init(); calibration::loadFromNVS();
    if(g_params.arming_check < .5f) throw std::runtime_error("refusing disabled arming checks");
    setup(mav_task,mav_entry); setup(control_task,control_entry);
    state<<"ms,armed,mode,seq,active,done_seq,forward,depth_m,baro_stamp_ms,imu_valid";
    for(int i=0;i<NUM_THRUSTERS;++i) state<<",slot"<<i;
    state<<'\n';
    std::ofstream client_rx;
    if(attached) client_rx.open("client-rx.tsv");
    std::string interlock;
    bool drive_inhibited=false;
    for(unsigned ms=0;ms<=(virtual_board ? 300000u : attached ? 12000u : 5400u);++ms) {
        if(live_pool) live_pool->read(ms,attitudes,pressures);
        simulated_ms=ms;
        auto& s=g_state.sensors;
        auto imu=attitudes.find(ms);
        if(imu!=attitudes.end() && scenario!="no_imu") {
            // Virtual FRD body and boot-relative reference (x along initial pool +X).
            // Change both FLU bases by Rx(pi); this is NOT a measured board mounting or absolute north.
            const auto& v=imu->second; float w=v[0], x=v[1], y=-v[2], z=-v[3];
            s.quat_w=w; s.quat_x=x; s.quat_y=y; s.quat_z=z;
            s.roll=atan2f(2*(w*x+y*z),1-2*(x*x+y*y));
            s.pitch=asinf(constrain(2*(w*y-z*x),-1.f,1.f));
            s.yaw=atan2f(2*(w*z+x*y),1-2*(y*y+z*z));
            s.gyro={v[4],-v[5],-v[6]};
            // Measured specific force minus the stationary specific-force vector in this body.
            const float g=9.80665f;
            Vec3f rest={-2*g*(x*z-w*y),-2*g*(y*z+w*x),-g*(1-2*(x*x+y*y))};
            s.gravity=rest; s.lin_accel={v[7]-rest.x,-v[8]-rest.y,-v[9]-rest.z};
            s.imu_ever_valid=true; s.imu_stamp_ms=ms;
        }
        // Replay HAL policy: loss of five 100 Hz synthetic reports withdraws the observation.
        s.imu_valid=s.imu_ever_valid && ms-s.imu_stamp_ms<50;
        auto pressure=pressures.find(ms);
        if(pressure!=pressures.end() && (scenario!="stale_depth" || ms<300)) {
            s.baro_valid=true; s.baro_stamp_ms=ms; s.pressure_mbar=pressure->second/100.;
            s.depth_m=(pressure->second-101325.)/(1000.*9.80665);
        }
        if(virtual_board && ms%20==0) {
            // Operator-controlled virtual second-board observation. Absence or bad data
            // stays unknown; never present an absent interlock to the host as clear.
            std::ifstream input("virtual-interlock.txt");
            interlock.clear();
            std::string extra;
            if(!(input>>interlock) || (input>>extra)) interlock.clear();
            s.aux_valid=interlock=="clear" || interlock=="tripped";
            s.aux_stamp_ms=s.aux_valid ? ms : 0;
            s.aux_voltage=s.aux_valid ? 15.f : 0.f; // synthetic pack, not bench telemetry
            s.pm2_present=s.aux_valid && (g_params.pm2_src==1 || g_params.pm2_src==2);
            s.pm2_voltage=s.pm2_present ? s.aux_voltage : 0.f;
            s.kill_switch=interlock=="tripped" || drive_inhibited;
        }
        if(attached) {
            uint8_t buf[1024]; auto n=recv(0,buf,sizeof(buf),MSG_DONTWAIT);
            if(n==0 || (n<0 && errno==ECONNRESET)) {
                std::ofstream("disconnect.tsv") << ms << ' ' << (n==0 ? "FIN" : "RESET") << ' ' << g_state.control.armed << '\n';
                return g_state.control.armed ? 1 : 4; // transport ended; scorer must verify the disarm transaction
            }
            if(n==0 || (n<0 && errno!=EAGAIN && errno!=EWOULDBLOCK)) throw std::runtime_error("virtual client disconnected");
            if(n>0) {
                Serial.rx.insert(Serial.rx.end(),buf,buf+n);
                client_rx<<std::dec<<ms<<' '<<std::hex<<std::setfill('0');
                for(int i=0;i<n;++i) client_rx<<std::setw(2)<<int(buf[i]);
                client_rx<<'\n';
            }
        }
        auto packet=packets.find(ms);
        if(packet!=packets.end()) Serial.rx.insert(Serial.rx.end(),packet->second.begin(),packet->second.end());
        if(ms==mav_task.next) resume(mav_task);
        mixed=false;
        if(ms==control_task.next) resume(control_task);
        if((scenario=="live" || virtual_board) && std::getenv("MONGLA_AXIS_PIPE") && ms%20==0) {
            const bool permitted=virtual_board
                ? (interlock=="clear" && s.imu_valid && s.baro_valid && ms-s.baro_stamp_ms<150)
                : g_state.control.mv_active;
            // Do not resume a virtual mission when a tripped link or lost sensor comes back.
            if(virtual_board && (interlock=="tripped" || (g_state.control.armed && !permitted)))
                drive_inhibited=true;
            const bool drive=mixed && g_state.control.armed && g_state.thrusters.armed && permitted && !drive_inhibited;
            std::printf("%u %d",ms,drive);
            for(float v:requested) std::printf(" %.8g",drive?v:0.f);
            std::puts(""); std::fflush(stdout);
        }
        if(simulated_ms!=ms) throw std::runtime_error("unmodeled blocking task delay");
        if(!Serial.tx.empty()) {
            if(attached && send(0,Serial.tx.data(),Serial.tx.size(),MSG_NOSIGNAL|MSG_DONTWAIT)!=(ssize_t)Serial.tx.size())
                throw std::runtime_error("virtual client backpressure");
            tx<<std::dec<<ms<<' '<<std::hex<<std::setfill('0');
            for(auto b:Serial.tx) tx<<std::setw(2)<<int(b);
            tx<<'\n'; Serial.tx.clear();
        }
        if(live) {
            // Live input is consumed once. Retain neither a second sensor history
            // in RAM nor a stale sample that can be mistaken for a new acquisition.
            if(imu!=attitudes.end()) attitudes.erase(imu);
            if(pressure!=pressures.end()) pressures.erase(pressure);
        }
        if(ms%10==0) {
            const auto& c=g_state.control;
            state<<ms<<','<<c.armed<<','<<int(c.mode)<<','<<c.mv_seq<<','<<c.mv_active<<','<<c.mv_done_seq<<','<<c.out_forward<<','<<s.depth_m<<','<<s.baro_stamp_ms<<','<<s.imu_valid;
            for(auto v:g_state.thrusters.norm) state<<','<<v;
            state<<'\n';
        }
    }
    if(virtual_board) throw std::runtime_error("bounded virtual-board session expired");
} catch(const std::exception& e) { std::fprintf(stderr,"Host board stopped: %s\n",e.what()); return 1; }
