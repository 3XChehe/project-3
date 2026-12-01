#include "../horizontal_imu_flow_estimator.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

using namespace horizontal_imu_flow_estimator;
static const double pi = 3.14159265358979323846;
static bool near(double a, double b, double eps = 1e-9) { return std::fabs(a-b) < eps; }
static Imu imu(uint64_t t) { return Imu{t, 0, 0, 1, 0, 0, 0, 0}; }
static Flow flow(uint64_t t, double x = 0, double y = 0, bool good = true) { return Flow{t,x,y,good}; }

static void initialization_and_prediction() {
    Estimator e;
    assert(!e.status().valid && e.status().flow_age_us == UINT64_MAX);
    Imu i = imu(1000000); Flow f = flow(i.timestamp_us, 2, -1);
    Status s = e.update(i, &f);
    assert(s.valid && s.reason == Reason::acquired && near(s.vx_mps,2) && near(s.vy_mps,-1));
    assert(near(s.x_m,0) && near(s.yaw_rad,0) && s.flow_accepted == 1);
    i.timestamp_us += 10000; i.ax_g = 1;
    s = e.update(i);
    assert(s.reason == Reason::predicted && s.flow_age_us == 10000);
    assert(near(s.vx_mps,2 + kGravityMps2 * .01));
    assert(near(s.x_m,.02 + .5 * kGravityMps2 * .0001));
    assert(near(s.y_m,-.01));
    f = flow(i.timestamp_us, 3, 1);
    i.timestamp_us += 10000; i.ax_g = 0;
    const double predicted = s.vx_mps;
    s = e.update(i,&f);
    assert(s.reason == Reason::corrected && near(s.innovation_x_mps,3-predicted));
    assert(near(s.vx_mps,predicted + .1*(3-predicted)) && s.flow_age_us == 10000);
    double vx = s.vx_mps;
    i.timestamp_us += 10000; s = e.update(i,&f);
    assert(s.reason == Reason::duplicate_flow && near(s.vx_mps,vx));
    assert(s.flow_seen == 2 && s.flow_accepted == 2 && s.flow_duplicates == 1);
}
static void rotation_and_yaw() {
    Estimator e; Imu i = imu(100000); i.roll_rad = .4; i.pitch_rad = -.3;
    // A stationary gravity vector transformed from local to body.
    i.ax_g = -std::sin(i.pitch_rad);
    i.ay_g = std::cos(i.pitch_rad)*std::sin(i.roll_rad);
    i.az_g = std::cos(i.pitch_rad)*std::cos(i.roll_rad);
    Flow f = flow(i.timestamp_us, 1, 2);
    Status s = e.update(i,&f);
    assert(near(s.vx_mps,std::cos(i.pitch_rad)+std::sin(i.pitch_rad)*std::sin(i.roll_rad)*2));
    assert(near(s.vy_mps,2*std::cos(i.roll_rad)));
    i.q_rad_s = .8; i.r_rad_s = -.2; i.timestamp_us += 20000;
    const double yaw = (.8*std::sin(.4)-.2*std::cos(.4))/std::cos(-.3)*.02;
    const double vx = s.vx_mps, vy = s.vy_mps;
    s = e.update(i);
    assert(near(s.yaw_rad,yaw) && near(s.vx_mps,vx) && near(s.vy_mps,vy));
    f = flow(i.timestamp_us+1, 1, 2); i.timestamp_us += 1;
    s = e.update(i,&f);
    const double bx = std::cos(-.3)+std::sin(-.3)*std::sin(.4)*2, by = 2*std::cos(.4);
    assert(near(s.innovation_x_mps,std::cos(s.yaw_rad)*bx-std::sin(s.yaw_rad)*by-vx));
    assert(near(s.innovation_y_mps,std::sin(s.yaw_rad)*bx+std::cos(s.yaw_rad)*by-vy));
}
static void rejection_and_timeouts() {
    Estimator e; Imu i = imu(1000000); Flow f = flow(i.timestamp_us,1,0,false);
    Status s = e.update(i,&f); assert(!s.valid && s.reason == Reason::flow_quality);
    f.quality_ok = true; i.timestamp_us += 10000;
    s = e.update(i,&f); assert(!s.valid && s.flow_duplicates == 1);
    f = flow(i.timestamp_us+1,1,0); s = e.update(Imu{i.timestamp_us+1,0,0,1,0,0,0,0},&f);
    assert(s.valid && s.flow_rejected == 1);
    i.timestamp_us += 1;
    for (int n=0; n<10; ++n) { i.timestamp_us += 20000; s=e.update(i); }
    assert(s.valid && s.flow_age_us == 200000);
    i.timestamp_us += 1; s=e.update(i);
    assert(!s.valid && s.reason == Reason::flow_timeout && s.resets == 1);
    f = flow(i.timestamp_us,2,0); i.timestamp_us += 1; s=e.update(i,&f);
    assert(s.valid && s.reason == Reason::acquired && near(s.x_m,0) && near(s.vx_mps,2));
    i.timestamp_us += 20001; f = flow(i.timestamp_us,3,0); s=e.update(i,&f);
    assert(!s.valid && s.reason == Reason::imu_time && s.resets == 2);
    i.timestamp_us += 1; s=e.update(i,&f); assert(!s.valid);
    f = flow(i.timestamp_us+1,3,0); i.timestamp_us += 1; s=e.update(i,&f); assert(s.valid);
    s=e.update(i); assert(!s.valid && s.reason == Reason::imu_time);
}
static void invalids_and_freshness() {
    Estimator e; Imu i = imu(500000); Flow f = flow(299999);
    Status s=e.update(i,&f); assert(!s.valid && s.reason == Reason::flow_timestamp);
    f=flow(500001); i.timestamp_us=500000+1; f.timestamp_us=500002;
    s=e.update(i,&f); assert(s.reason == Reason::flow_timestamp);
    i.timestamp_us++; s=e.update(i,&f); assert(!s.valid && s.flow_duplicates == 1);
    f=flow(500003,std::numeric_limits<double>::quiet_NaN(),0); i.timestamp_us++;
    s=e.update(i,&f); assert(s.reason == Reason::flow_nonfinite);
    f=flow(500004,1,0); i.timestamp_us++; s=e.update(i,&f); assert(s.valid);
    i.timestamp_us++; i.pitch_rad=pi/2; s=e.update(i); assert(!s.valid && s.reason == Reason::singular_pitch);
    i.pitch_rad=0; i.ax_g=std::numeric_limits<double>::infinity(); i.timestamp_us++;
    f=flow(i.timestamp_us); s=e.update(i,&f); assert(s.reason == Reason::invalid_imu);
    i.ax_g=0; i.timestamp_us++; s=e.update(i,&f); assert(!s.valid);
    f=flow(i.timestamp_us+1); i.timestamp_us++; s=e.update(i,&f); assert(s.valid);
    e.reset(); assert(!e.status().valid && e.status().flow_seen == 0 && e.status().resets == 0);
}
int main() {
    initialization_and_prediction(); rotation_and_yaw(); rejection_and_timeouts(); invalids_and_freshness();
    std::cout << "horizontal estimator tests passed\n";
}
