#pragma once
#include "Iterator/GeneralizedAlphaIterator.h"
#include "../servo_dynamics.h"
#include "ElevatorServo.h"
#include <algorithm>
#include <cstdint>
namespace tony {
struct Loop {
    TonyAircraft a;
    Stepper s;
    Input u;
    double slope;
    double stepMs=0;
    static constexpr double period=COFLY_SERVO_STEP_MS*.001;
    static_assert(ElevatorServo::stepMs==COFLY_SERVO_STEP_MS, "Servo step mismatch");
    double aileron[2*5]{};
    ElevatorServo elevator[5]{};
    explicit Loop(const std::string& file,double gain):a(file),s(a),u(a),slope(gain){
        require(std::isfinite(slope)&&slope>0,"Invalid thrust slope");
    }
    void observe(double* out)const{s.eq.observe(s.x,u,out,true);}
    void advance(int tick,const double* inputs){
        if(tick==s.steps-1&&tick>=0)return;
        require(tick==s.steps,"Missing or stale commit");
        auto start=Clock::now();
        // Integrate [k,k+1) with the current angle. Advance the servo exactly
        // once after a successful step, just as in multibody's mdlUpdate.
        require(s.step(u,period),"Generalized alpha did not converge");
        const int n=a.count;
        cofly_servo_step(aileron,inputs,2*n);
        const double thrustGain=1-std::exp(-period/.02);
        for(int b=0;b<n;b++){
            const int j=a.engineOrder(b);
            // Internal order per aircraft is left aileron, elevator, right aileron.
            u.angle[3*j]  =a.trimAngle+aileron[b];
            u.angle[3*j+1]=a.trimAngle+elevator[b].step(inputs[2*n+b]);
            u.angle[3*j+2]=a.trimAngle+aileron[n+b];
            // Preserve the previous gain in N per 500 us of equivalent throttle.
            const double thrust=std::clamp(a.trimThrust+inputs[3*n+b]*500.*slope,-a.maxThrust,a.maxThrust);
            u.thrust[j]+=thrustGain*(thrust-u.thrust[j]);
        }
        stepMs=ms(start);
    }
};
}
