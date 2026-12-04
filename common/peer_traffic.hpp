#pragma once
#include "navigation.hpp"
#include <string_view>

namespace sar {
struct PeerMotion { XY position; double yaw; std::string_view state; };

class PeerTraffic {
 public:
  struct Decision { const char* state; std::array<float,3> command; };

  std::optional<Decision> step(const Navigator& nav, XY p, double yaw, bool priority,
                               const std::optional<PeerMotion>& peer, double rear, double now,
                               std::array<float,3> desired,bool hold_hysteresis=false) {
    if(!peer)return Decision{"link_wait",{}};
    const XY q=peer->position;
    const double d=distance(p,q);
    const bool peer_yields=peer->state=="yielding" || peer->state=="yield_hold" || peer->state=="yield_blocked";
    if(engaged_ && peer->state=="traffic_replan"){
      reset(now);
      return Decision{"traffic_replan",{}};
    }
    const bool stopped=peer->state=="unavailable" || peer->state=="fault" || peer->state=="team_idle";
    if(!engaged_ && !stopped && d<2.4 && d>.01 && now>=retry_at_){
      const XY axis{(q.x-p.x)/d,(q.y-p.y)/d};
      const double own_facing=std::cos(yaw)*axis.x+std::sin(yaw)*axis.y;
      const double peer_facing=std::cos(peer->yaw)*axis.x+std::sin(peer->yaw)*axis.y;
      if((own_facing>.55 && peer_facing<-.55) || (priority && peer_yields)){
        engaged_=true;
        axis_=axis;
        origin_=priority?p:q;
        tight_passage_=hold_hysteresis&&side_wall(nav,p,-1)&&side_wall(nav,p,1);
      }
    }
    if(engaged_ && stopped)engaged_=false;
    if(engaged_){
      if(priority){
        if(peer->state=="yield_blocked"){
          if(blocked_since_<0)blocked_since_=now;
          if(now-blocked_since_>=5.){
            reset(now);
            return Decision{"traffic_replan",{}};
          }
        }else blocked_since_=-1;
        if(peer->state=="yield_hold"){
          passed_=true;
          return guard(nav,p,yaw,q,desired,"passing",now);
        }
        if(!peer_yields && (passed_ || d>2.65)){
          engaged_=false;
          passed_=false;
        }else return Decision{"priority_wait",{}};
      }else{
        const double lateral=cross(axis_,{p.x-origin_.x,p.y-origin_.y});
        const double peer_along=dot(axis_,{q.x-p.x,q.y-p.y});
        if((peer_along<-.45 || (peer->state=="arrived" && peer_along<0)) && d>1.25){
          reset(now);
        }else if(std::abs(lateral)>=1.20 || (hold_hysteresis&&lateral_hold_&&std::abs(lateral)>=1.14)){
          lateral_hold_=true;
          return Decision{"yield_hold",{}};
        }else{
          lateral_hold_=false;
          if(!side_)side_=choose_side(nav,p,lateral);
          const XY side_step{-axis_.y*.23*side_,axis_.x*.23*side_};
          const XY retreat{-axis_.x*.24,-axis_.y*.24};
          if(side_ && safe(nav,p,side_step))return guard(nav,p,yaw,q,body(side_step,yaw,.16),"yielding",now);
          side_=0;
          if(safe(nav,p,retreat)){
            if(retreat_since_<0||distance(anchor_,p)>.055){
              anchor_=p;
              retreat_since_=now;
            }
            int c=nav.cell(p);
            if(!turn_retreat_ && now-retreat_since_>=2.4 && c>=0 && nav.clearance[c]>=.56)
              turn_retreat_=true;
            if(turn_retreat_){
              const double angle=wrap(std::atan2(retreat.y,retreat.x)-yaw);
              const float turn=float(std::copysign(std::clamp(std::abs(angle)*1.5,.24,.35),angle));
              if(std::abs(angle)>.19)return guard(nav,p,yaw,q,{0,0,turn},"yielding",now);
              return guard(nav,p,yaw,q,{.18f,0,float(angle*1.2)},"yielding",now);
            }
            if(rear>.57)return guard(nav,p,yaw,q,body(retreat,yaw,.18),"yielding",now);
          }
          return Decision{"yield_blocked",{}};
        }
      }
    }
    return guard(nav,p,yaw,q,desired,nullptr,now);
  }

 private:
  static double dot(XY a,XY b){return a.x*b.x+a.y*b.y;}
  static double cross(XY a,XY b){return a.x*b.y-a.y*b.x;}

  static bool safe(const Navigator& nav, XY p, XY delta){
    for(int k=1;k<=5;++k){
      const double f=k*.2;
      const int c=nav.cell({p.x+delta.x*f,p.y+delta.y*f});
      if(c<0 || nav.odds[c]>=0 || nav.clearance[c]<nav.footprint)return false;
    }
    return true;
  }

  bool side_wall(const Navigator& nav,XY p,int side) const {
    for(double range:{.45,.55,.65,.75,.85,.95}){
      const int c=nav.cell({p.x-axis_.y*range*side,p.y+axis_.x*range*side});
      if(c>=0&&nav.odds[c]>=2)return true;
    }
    return false;
  }

  int choose_side(const Navigator& nav,XY p,double lateral)const{
    int best=0;
    double best_gain=0;
    for(int side:{1,-1}){
      double reach=0.;
      for(double range:{.23,.46,.69,.92,1.15}){
        if(!safe(nav,p,{-axis_.y*range*side,axis_.x*range*side}))break;
        reach=range;
      }
      // In a positively observed corridor, a pocket at the opening does not
      // establish a bay. Keep reversing until the same side offers clearance.
      const double minimum=tight_passage_?std::clamp(1.20-lateral*side,.46,.92):.46;
      const double gain=reach+(tight_passage_?lateral*side:0.);
      if(reach>=minimum&&gain>best_gain){best_gain=gain;best=side;}
    }
    return best;
  }

  static std::array<float,3> body(XY direction,double yaw,double speed){
    const double angle=std::atan2(direction.y,direction.x)-yaw;
    return {float(speed*std::cos(angle)),float(std::clamp(speed*std::sin(angle),-.15,.15)),0};
  }

  std::optional<Decision> guard(const Navigator& nav,XY p,double yaw,XY peer,std::array<float,3> cmd,const char* state,double now){
    const double d=distance(p,peer);
    if(d<.94)return Decision{"peer_wait",{}};
    const double c=std::cos(yaw),s=std::sin(yaw);
    if(!state&&now<detour_until_&&d<1.23){
      const XY delta{1.45*(detour_[0]*c-detour_[1]*s),1.45*(detour_[0]*s+detour_[1]*c)};
      if(safe(nav,p,delta)&&distance({p.x+delta.x,p.y+delta.y},peer)>d+.012)
        return Decision{"peer_detour",detour_};
      detour_until_=0.;
    }
    const XY ahead{p.x+(cmd[0]*c-cmd[1]*s),p.y+(cmd[0]*s+cmd[1]*c)};
    if(d<1.14 && distance(ahead,peer)<d-.005){
      std::array<float,3> best{};
      double improvement=.015;
      for(const auto& trial:std::array<std::array<float,3>,4>{{{.18f,0,0},{-.18f,0,0},{0,.15f,0},{0,-.15f,0}}}){
        const XY delta{1.45*(trial[0]*c-trial[1]*s),1.45*(trial[0]*s+trial[1]*c)};
        const double clearance=distance({p.x+delta.x,p.y+delta.y},peer)-d;
        if(clearance>improvement&&safe(nav,p,delta)){
          improvement=clearance;
          best=trial;
        }
      }
      if(best[0]!=0||best[1]!=0){
        if(!state){
          detour_=best;
          detour_until_=now+1.5;
        }
        return Decision{"peer_detour",best};
      }
      return Decision{"peer_wait",{}};
    }
    if(state)return Decision{state,cmd};
    return {};
  }

  void reset(double now){
    engaged_=false;
    passed_=false;
    side_=0;
    lateral_hold_=false;
    turn_retreat_=false;
    retreat_since_=blocked_since_=-1;
    retry_at_=now+3.;
  }

  XY origin_{},axis_{},anchor_{};
  std::array<float,3> detour_{};
  double detour_until_=0.;
  double retreat_since_=-1,blocked_since_=-1,retry_at_=0;
  bool turn_retreat_=false;
  bool lateral_hold_=false;
  bool tight_passage_=false;
  bool engaged_=false,passed_=false;
  int side_=0;
};
}  // namespace sar
