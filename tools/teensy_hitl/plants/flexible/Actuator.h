#pragma once
#include "Iterator/GeneralizedAlphaIterator.h"
#include <algorithm>
#include <cstdint>
namespace tony {
struct Loop {
    TonyAircraft a;
    Stepper s;
    Input u;
    double slope;
    double stepMs=0;
    static constexpr double period=.002;
    explicit Loop(const std::string& file,double gain):a(file),s(a),u(a),slope(gain){
        require(std::isfinite(slope)&&slope>0,"Invalid thrust slope");
    }
    void observe(double* out)const{s.eq.observe(s.x,u,out,true);}
    void advance(int tick,const uint16_t* pwm){
        if(tick==s.steps-1&&tick>=0)return;
        require(tick==s.steps,"Missing or stale commit");
        auto start=Clock::now();
        constexpr double deg=3.14159265358979323846/180;
        Matrix<double,15,1> target;
        Matrix<double,5,1> thrust;
        for(int b=0;b<a.count;b++){
            auto p=pwm+5*b;
            for(int k=0;k<5;k++)require(p[k]>=1000&&p[k]<=2000,"Invalid PWM");
            int j=a.engineOrder(b);
            target[3*j]=a.trimAngle-(p[0]-1500)*(25./400)*deg;
            target[3*j+1]=a.trimAngle+(p[2]-1500)*.090909*deg;
            target[3*j+2]=a.trimAngle+(p[1]-1500)*(25./400)*deg;
            thrust[j]=std::clamp(a.trimThrust+(p[3]-1500)*slope,-a.maxThrust,a.maxThrust);
        }
        // SimLib output is the unit delay. The just-committed command changes
        // the actuator state at k+1. Dynamics over [k,k+1) use the old output.
        require(s.step(u,period),"Generalized alpha did not converge");
        const double blend=1-std::exp(-period/.02);
        u.angle+=blend*(target.head(3*a.count).cwiseMax(-30*deg).cwiseMin(30*deg)-u.angle);
        u.thrust+=blend*(thrust.head(a.count)-u.thrust);
        stepMs=ms(start);
    }
};
}
