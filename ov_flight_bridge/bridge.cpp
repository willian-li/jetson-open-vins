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
    const char* reset=nullptr;
    bool synced=false,ev=false,hgt=false,heading=false,failsafe=false;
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
        if(!f.reset && f.att && boot<f.boot) f.reset="fc_boot_rollback";
        if(boot==f.boot) return;
        offsets.push_back(now-boot);
        if(offsets.size()>200) offsets.pop_front();
        double offset=*std::min_element(offsets.begin(),offsets.end());
        if(!f.reset && f.synced && std::abs(offset-f.offset)>.04) f.reset="fc_clock_step";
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
    Health health;
    SkipLog skips;
    AsyncLog log(std::cout);
    bool lock_logged=false;
    size_t sent=0,rx=0;
    double last_pub=0,peak_gap=0,last_age=0,last_stamp=0,last_rx=0,wall_bias=0;
    auto event=[&](const char* kind,double now,double age,double att_age){
        const auto& h=health;
        log.put(gate.locked,"event=%s reason=%s prior=%s mono=%.6f frame=%zu sent=%zu gap=%.4f"
            " age=%.4f att_age=%.4f status_age=%.3f local_age=%.3f flags_age=%.3f"
            " texture=%.2f,%.2f stereo_dt=%.4f image_dt=%.4f var=%.6g quality=%d"
            " endpoints=%d,%d,%d arm=%d skipped=%ld",
            kind,gate.reason,gate.locked?gate.prior:"-",now,rx,sent,last_pub?now-last_pub:0.,
            age,att_age,h.status,h.local,h.flags,h.low,h.high,h.stereo_dt,h.image_dt,h.var,h.quality,
            h.outputs,h.readers,h.sources,snapshot().state,skips.total);
    };
    auto skip_summary=[&](double now){
        const auto text=skips.summary();
        if(!text.empty()) log.put(false,"event=skip_summary mono=%.6f%s",now,text.c_str());
    };
    // Call after anything that can lock. Repeated calls while locked log nothing.
    auto log_lock=[&](double now,double age,double att_age){
        if(!gate.locked || lock_logged) return;
        lock_logged=true;
        event("lock",now,age,att_age);
        skip_summary(now);
    };
    auto log_lock_now=[&]{
        if(!gate.locked || lock_logged) return;
        const auto fb=snapshot();
        const double now=mono();
        log_lock(now,now+wall_bias-last_stamp,now-fb.offset-fb.boot);
    };
    auto log_drop=[&](double now,double age,double att_age){
        if(gate.locked) log_lock(now,age,att_age);
        else if(skips.note(gate.reason,gate.active,now)) event("skip",now,age,att_age);
    };
    auto image_cb=[&](int i,Image::ConstSharedPtr m){
        auto& im=images[i];
        if(gate.active && stamp(m->header)<im.time) gate.stop("image_clock");
        im={stamp(m->header),texture(*m)};
        if(gate.active && im.texture<1.8) gate.stop("texture_low");
        log_lock_now();
    };
    auto left=n->create_subscription<Image>("/camera/infra1/image_rect_raw",qos,
        [&](Image::ConstSharedPtr m){image_cb(0,m);});
    auto right=n->create_subscription<Image>("/camera/infra2/image_rect_raw",qos,
        [&](Image::ConstSharedPtr m){image_cb(1,m);});
    const std::string topic=live?"/fmu/in/vehicle_visual_odometry":"/ov_bridge/preview";
    // PX4's reader requests BEST_EFFORT. Only the most recent sample is useful.
    auto pub=n->create_publisher<VehicleOdometry>(topic,rclcpp::QoS(1).best_effort().lifespan(40ms));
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
        health.outputs=n->count_publishers(topic);
        health.readers=pub->get_subscription_count();
        health.sources=n->count_publishers("/openvins/poseimu");
        health.low=low; health.high=std::max(images[0].texture,images[1].texture);
        health.stereo_dt=std::abs(images[0].time-images[1].time);
        health.image_dt=std::max(std::abs(ts-images[0].time),std::abs(ts-images[1].time));
        health.cov=cov; health.var=var; health.quality=quality;
        health.frame=m->header.frame_id=="global";
        health.synced=fb.synced; health.failsafe=fb.failsafe; health.boot=fb.boot;
        health.status=now-fb.status; health.local=now-fb.local; health.flags=now-fb.flags;
        Sample s;
        s.now=now; s.stamp=ts-bias; s.att_age=now-fb.offset-fb.boot;
        s.p={p.x,p.y,p.z}; s.fc=unit(fb.q);
        s.vision=unit(mul(mul({0,1,0,0},{o.w,o.x,o.y,o.z}),{.5,-.5,-.5,-.5}));
        s.state=fb.state; s.reset=fb.reset;
        s.fault=fault(health,gate.active);
        if(!gate.accept(s)){log_drop(now,now-s.stamp,s.att_age);return;}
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
        const double emit_age=emit-s.stamp, emit_att_age=emit-fb.offset-fb.boot;
        if(gate.stale(emit_age,emit_att_age)){log_drop(emit,emit_age,emit_att_age);return;}
        msg.timestamp_sample=std::llround((s.stamp-fb.offset)*1e6);
        msg.timestamp=std::llround((emit-fb.offset)*1e6);
        if(msg.timestamp_sample<=last_sample) gate.stop("boot_rollback");
        else if(last_pub && emit-last_pub>.16) gate.stop("publication_gap");
        if(gate.locked){log_drop(emit,emit_age,emit_att_age);return;}
        const double before=mono();
        pub->publish(msg);
        const double done=mono();
        if(sent<3 || done-before>.010)
            log.put(false,"publish=%zu t=%.6f call_ms=%.6f prepare_ms=%.6f attitude_age_ms=%.6f",
                sent,before,(done-before)*1000,(before-now)*1000,(done-snapshot().att)*1000);
        last_sample=msg.timestamp_sample;
        if(last_pub) peak_gap=std::max(peak_gap,emit-last_pub);
        last_pub=emit;
        ++sent;
      });
    auto watch=n->create_wall_timer(10ms,[&]{gate.tick(mono());log_lock_now();});
    int reports=0;
    auto report=n->create_wall_timer(1s,[&]{
        auto x=snapshot();
        const double now=mono();
        log.put(false,"mono=%.6f rx=%zu sent=%zu source=%.6f arrived=%.6f age=%.6f att_age=%.6f"
            " peak_gap=%.6f state=%s locked=%d arm=%d ev=%d%d%d resets=%d,%d skipped=%ld log_dropped=%ld",
            now,rx,sent,last_stamp,last_rx,last_age,now-x.offset-x.boot,peak_gap,gate.reason,
            int(gate.locked),x.state,int(x.ev),int(x.hgt),int(x.heading),x.xy,x.z,skips.total,log.dropped);
        if(++reports%10==0) skip_summary(now);
    });
    std::thread feedback([&]{rclcpp::spin(fc);});
    rclcpp::spin(n);
    skip_summary(mono());
    rclcpp::shutdown();
    feedback.join();
}
