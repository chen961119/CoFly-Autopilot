// Direct control and mixer test only. The synthetic attitude is fixed, no plant.
#include "control/roll_ibs/roll_ibs_controller.h"
#include "math/units.h"
#include <cassert>
#include <cstdio>
#include <cmath>
int main() {
  std::puts("peer,t_us,age_us,selected,valid,deltaA_deg,deltaB_deg,deltaC_deg,B_mix");
  for (int peer=0;peer<2;++peer) {
    ControlSample s{};
    RollFeedback f{};
    f.valid=true;
    s.rollAirspeed=15.f;
    s.intent.mode=STABILIZE_MODE;
    s.intent.targets.segmentedRoll[0]=s.intent.targets.segmentedRoll[1]=Units::toRadians(5.f);
    RollIbsController ctl{};
    RollIbsControlOutput out{};
    for(int k=0;k<103;++k){
      s.sampleUs=s.linkUs=(k+1)*2000;
      for(int i=0;i<2;++i) {
        auto& d=s.peers.dynamics[i];
        d.valid=true;
        if (i!=peer || k<=50 || k>=58) d.receivedUs=s.linkUs;
      }
      ctl.update(s,f,false,out);
      auto mix=mixIbsRoll(out);
      assert(out.selected);
      assert(out.valid==(k<=55 || k>=58));
      if(k==55) assert(std::fabs(mix.aircraft[1].left)>1.e-5);
      if(!out.valid)for(auto& a:mix.aircraft)assert(a.left==0 && a.right==0);
      if(k==58) for(int i=0;i<3;++i)assert(out.estimatedRad[i]==0 && out.deflectionRad[i]==0);
      if(k==100) assert(std::fabs(mix.aircraft[1].left)>1.e-5);
      std::printf("%c,%u,%u,%d,%d,%.8g,%.8g,%.8g,%.8g\n",'B'+peer,
        s.sampleUs,s.linkUs-s.peers.dynamics[peer].receivedUs,int(out.selected),int(out.valid),
        out.deflectionRad[0]*57.2957795,out.deflectionRad[1]*57.2957795,out.deflectionRad[2]*57.2957795,
        mix.aircraft[1].left);
    }
  }
}
