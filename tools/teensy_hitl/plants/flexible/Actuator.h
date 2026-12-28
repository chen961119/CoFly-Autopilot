#pragma once
#include "Iterator/GeneralizedAlphaIterator.h"
#include "AileronServo.h"
#include "ElevatorServo.h"
#include "ThrottleActuator.h"
#include <vector>
namespace tony {
struct Loop {
    TonyAircraft a;
    Stepper s;
    Input u;
    double stepMs=0;
    static constexpr double period=COFLY_SERVO_STEP_MS*.001;
    AileronServo aileron[2*5]{};
    ElevatorServo elevator[5]{};
    std::vector<ThrottleActuator> throttle;
    explicit Loop(const std::string& file):a(file),s(a),u(a),
        throttle(a.count,ThrottleActuator(a.trimThrust,a.maxThrust)){
        require(a.maxThrust>0 && a.trimThrust>=0 && a.trimThrust<=a.maxThrust,"Invalid forward thrust envelope");
    }
    void observe(double* out)const{s.eq.observe(s.x,u,out,true);}
    void advance(int tick,const double* inputs){
        if(tick==s.steps-1&&tick>=0)return;
        require(tick==s.steps,"Missing or stale commit");
        auto start=Clock::now();
        // Integrate [k,k+1) using the current angles and thrust. Only a
        // successful commit advances the individual actuator histories.
        require(s.step(u,period),"Generalized alpha did not converge");
        const int n=a.count;
        for(int b=0;b<n;b++){
            const int j=a.engineOrder(b);
            // Internal order per aircraft is left aileron, elevator, right aileron.
            u.angle[3*j]  =a.trimAngle+aileron[b].step(inputs[b]);
            u.angle[3*j+1]=a.trimAngle+elevator[b].step(inputs[2*n+b]);
            u.angle[3*j+2]=a.trimAngle+aileron[n+b].step(inputs[n+b]);
            u.thrust[j]=throttle[b].step(inputs[3*n+b]);
        }
        stepMs=ms(start);
    }
};
}
