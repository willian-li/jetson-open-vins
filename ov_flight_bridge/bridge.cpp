#include "core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <thread>
#include <cstdlib>
#include <rmw/rmw.h>
#include <mutex>
#include <deque>
#include <iostream>
#include <iomanip>

using namespace px4_msgs::msg;
using Pose=geometry_msgs::msg::PoseWithCovarianceStamped;
using Image=sensor_msgs::msg::Image;
using namespace std::chrono_literals;
double mono(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
double wall(){return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();}
double stamp(const std_msgs::msg::Header& h){return h.stamp.sec+1e-9*h.stamp.nanosec;}

struct Feedback {
    Q q{};
    double boot=0,offset=0,status=0,att=0,local=0,flags=0;
    int state=0,xy=-1,z=-1;
    bool synced=false,reset=false,ev=false,hgt=false,heading=false,failsafe=false;
};
struct Stereo {double time=0,texture=0;};
double texture(const Image& m){
    if(m.height!=360 || m.width!=640 || m.step<640 ||
       (m.encoding!="mono8" && m.encoding!="8UC1") ||
       m.data.size()!=size_t(m.step)*360) return 0;
    int sum=0;
    for(int y=0;y<360;y+=6){
        auto row=m.data.data()+size_t(y)*m.step;
        for(int x=6;x<640;x+=6) sum+=std::abs(int(row[x])-int(row[x-6]));
    }
    return sum/(60.*106);
}

int main(int argc,char** argv){
    if(argc!=1) return 2; // reject ad-hoc topic remapping
    const bool live=std::getenv("OV_OUTPUT") && std::string(std::getenv("OV_OUTPUT"))=="reviewed-live";
    // Keep first-write transport setup off the pose/watchdog executor.
    // Do not allow XML to silently override this process-local policy.
    const char *xml=std::getenv("RMW_FASTRTPS_USE_QOS_FROM_XML");
    if ((xml && std::string(xml)=="1") ||
        setenv("RMW_FASTRTPS_PUBLICATION_MODE","ASYNCHRONOUS",1)!=0 ||
        std::string(rmw_get_implementation_identifier())!="rmw_fastrtps_cpp") {
        std::cerr<<"Cannot guarantee Fast DDS asynchronous publishing; refusing startup\n";
        return 2;
    }
    rclcpp::init(argc,argv);
    rclcpp::NodeOptions opt;
    opt.use_global_arguments(false);
    auto fc=std::make_shared<rclcpp::Node>("ov_fc_feedback",opt);
    auto n=std::make_shared<rclcpp::Node>("ov_bridge",opt);
    auto qos=rclcpp::SensorDataQoS().keep_last(1);
    std::mutex mu;
    Feedback f;
    std::deque<double> offsets;
    auto attitude=fc->create_subscription<VehicleAttitude>("/fmu/out/vehicle_attitude",qos,
      [&](VehicleAttitude::ConstSharedPtr m){
        double now=mono(), boot=m->timestamp*1e-6;
        std::lock_guard<std::mutex> guard(mu);
        if(f.att && boot<f.boot) f.reset=true;
        if(boot==f.boot) return;
        offsets.push_back(now-boot);
        if(offsets.size()>200) offsets.pop_front();
        double offset=*std::min_element(offsets.begin(),offsets.end());
        if(f.synced && std::abs(offset-f.offset)>.04) f.reset=true;
        f.synced=offsets.size()>=50;
        f.offset=offset; f.boot=boot; f.att=now;
        std::copy(m->q.begin(),m->q.end(),f.q.begin());
      });
    auto status=fc->create_subscription<VehicleStatus>("/fmu/out/vehicle_status",qos,
      [&](VehicleStatus::ConstSharedPtr m){
        std::lock_guard<std::mutex> guard(mu);
        f.state=m->arming_state; f.status=mono(); f.failsafe=m->failsafe;
      });
    auto local=fc->create_subscription<VehicleLocalPosition>("/fmu/out/vehicle_local_position",qos,
      [&](VehicleLocalPosition::ConstSharedPtr m){
        std::lock_guard<std::mutex> guard(mu);
        f.local=mono(); f.xy=m->xy_reset_counter; f.z=m->z_reset_counter;
      });
    auto flags=fc->create_subscription<EstimatorStatusFlags>("/fmu/out/estimator_status_flags",qos,
      [&](EstimatorStatusFlags::ConstSharedPtr m){
        std::lock_guard<std::mutex> guard(mu);
        f.flags=mono(); f.ev=m->cs_ev_pos; f.hgt=m->cs_ev_hgt; f.heading=m->cs_ev_yaw;
      });
    auto snapshot=[&]{std::lock_guard<std::mutex> guard(mu); return f;};
    Stereo images[2];
    Gate gate;
    auto image_cb=[&](int i,Image::ConstSharedPtr m){
        auto& im=images[i];
        if(gate.active && stamp(m->header)<im.time) gate.stop("image_clock");
        im={stamp(m->header),texture(*m)};
        if(gate.active && im.texture<1.8) gate.stop("texture");
    };
    auto left=n->create_subscription<Image>("/camera/infra1/image_rect_raw",qos,
        [&](Image::ConstSharedPtr m){image_cb(0,m);});
    auto right=n->create_subscription<Image>("/camera/infra2/image_rect_raw",qos,
        [&](Image::ConstSharedPtr m){image_cb(1,m);});
    const std::string topic=live?"/fmu/in/vehicle_visual_odometry":"/ov_bridge/preview";
    // PX4's reader requests BEST_EFFORT. Only the most recent sample is useful.
    auto pub=n->create_publisher<VehicleOdometry>(topic,rclcpp::QoS(1).best_effort().lifespan(40ms));
    size_t sent=0,rx=0;
    double last_pub=0,peak_gap=0,last_age=0,last_stamp=0,last_rx=0,wall_bias=0;
    uint64_t last_sample=0;
    std::array<uint8_t, RMW_GID_STORAGE_SIZE> source{};
    auto pose=n->create_subscription<Pose>("/openvins/poseimu",qos,
      [&](Pose::ConstSharedPtr m,const rclcpp::MessageInfo& info){
        ++rx;
        const auto& gid=info.get_rmw_message_info().publisher_gid;
        if(gate.active && !std::equal(source.begin(),source.end(),gid.data)) gate.stop("new_origin");
        std::copy_n(gid.data,source.size(),source.begin());
        auto fb=snapshot();
        double now=mono(), bias=wall()-now, ts=stamp(m->header);
        if(gate.active && std::abs(bias-wall_bias)>.02) gate.stop("wall_jump");
        wall_bias=bias;
        last_rx=now; last_stamp=ts; last_age=now+bias-ts;
        auto& p=m->pose.pose.position;
        auto& o=m->pose.pose.orientation;
        auto& c=m->pose.covariance;
        bool cov=std::all_of(c.begin(),c.end(),[](double x){return std::isfinite(x);});
        for(int i=0;i<6;i++) cov=cov && c[i*7]>=0 && c[i*7]<=.04;
        const double var=std::max({c[0],c[7],c[14]});
        const double low=std::min(images[0].texture,images[1].texture);
        const int quality=cov?std::clamp(int(std::round(95-200*std::clamp(last_age,0.,1.)-
            300*var-3*std::max(0.,8-low))),1,100):0;
        bool stereo=low>=1.8 && std::max(images[0].texture,images[1].texture)>=2.5 &&
            std::abs(images[0].time-images[1].time)<.05 &&
            std::abs(ts-images[0].time)<.09 && std::abs(ts-images[1].time)<.09;
        Sample s;
        s.now=now; s.stamp=ts-bias; s.att_age=now-fb.offset-fb.boot;
        s.p={p.x,p.y,p.z}; s.fc=unit(fb.q);
        s.vision=unit(mul(mul({0,1,0,0},{o.w,o.x,o.y,o.z}),{.5,-.5,-.5,-.5}));
        s.state=fb.state; s.reset=fb.reset;
        s.endpoints=n->count_publishers(topic)==1 && pub->get_subscription_count()==1 &&
                    n->count_publishers("/openvins/poseimu")==1;
        s.healthy=stereo && cov && var>0 && quality>=50 && m->header.frame_id=="global" &&
            fb.synced && now-fb.status<1.1 && now-fb.local<.16 && now-fb.flags<2.2 &&
            fb.boot>1 && fb.boot<1e9 && (gate.active || !fb.failsafe);
        if(!gate.accept(s)) return;
        VehicleOdometry msg{};
        V pos=frd(s.p,gate.alignment);
        Q rot=unit(mul(heading(gate.alignment),s.vision));
        std::copy(pos.begin(),pos.end(),msg.position.begin());
        std::copy(rot.begin(),rot.end(),msg.q.begin());
        msg.pose_frame=VehicleOdometry::POSE_FRAME_FRD;
        float horizontal=std::max(c[0],c[7]);
        msg.position_variance={horizontal,horizontal,float(c[14])};
        msg.orientation_variance={float(c[35]),float(c[21]),float(c[28])};
        msg.velocity.fill(NAN); msg.angular_velocity.fill(NAN); msg.velocity_variance.fill(NAN);
        msg.quality=quality;
        double emit=mono();
        if(emit-s.stamp>.12 || emit-fb.offset-fb.boot>.04){
            gate.skip("publish_stale"); return;
        }
        msg.timestamp_sample=std::llround((s.stamp-fb.offset)*1e6);
        msg.timestamp=std::llround((emit-fb.offset)*1e6);
        if(msg.timestamp_sample<=last_sample){gate.stop("boot_rollback");return;}
        if(last_pub && emit-last_pub>.16){gate.stop("publication_gap");return;}
        const double before=mono();
        pub->publish(msg);
        const double done=mono();
        if(sent<3 || done-before>.010)
            std::cerr<<std::fixed<<std::setprecision(6)<<"publish="<<sent<<" t="<<before
                <<" call_ms="<<(done-before)*1000<<" prepare_ms="<<(before-now)*1000
                <<" attitude_age_ms="<<(done-snapshot().att)*1000<<std::endl;
        last_sample=msg.timestamp_sample;
        if(last_pub) peak_gap=std::max(peak_gap,emit-last_pub);
        last_pub=emit;
        ++sent;
      });
    auto watch=n->create_wall_timer(10ms,[&]{gate.tick(mono());});
    auto report=n->create_wall_timer(1s,[&]{
        auto x=snapshot();
        std::cout<<std::fixed<<std::setprecision(6)<<"mono="<<mono()<<" rx="<<rx<<" sent="<<sent
            <<" source="<<last_stamp<<" arrived="<<last_rx<<" age="<<last_age
            <<" att_age="<<mono()-x.offset-x.boot<<" peak_gap="<<peak_gap
            <<" state="<<gate.reason<<" locked="<<gate.locked<<" arm="<<x.state
            <<" ev="<<x.ev<<x.hgt<<x.heading<<" resets="<<x.xy<<","<<x.z<<std::endl;
    });
    std::thread feedback([&]{rclcpp::spin(fc);});
    rclcpp::spin(n);
    rclcpp::shutdown();
    feedback.join();
}
