#pragma once
#include "peer_traffic.hpp"
#include <string>

namespace sar {
struct FleetPeer {
  std::string id;
  PeerMotion motion;
  std::string_view opponent;
};

class FleetTraffic {
 public:
  explicit FleetTraffic(double guard_gap=.35):guard_gap_(guard_gap){}
  std::string opponent;

  std::optional<PeerTraffic::Decision> step(const Navigator& nav, XY p, double yaw, const std::string& id,
       const std::vector<FleetPeer>& peers, bool fresh, double rear, double now, std::array<float,3> desired,
       bool travel_intent=true) {
    using Decision=PeerTraffic::Decision;
    if(!fresh)return Decision{"link_wait",{}};
    const FleetPeer* other=nullptr;
    double nearest=2.85;
    for(const auto& peer:peers){
      const double d=distance(p,peer.motion.position);
      if(d<.94)return Decision{"peer_wait",{}};
      if(peer.id==opponent)other=&peer;
      if(opponent.empty()&&travel_intent&&now>=retry_at_&&d<nearest&&(head_on(p,yaw,peer.motion)||peer.opponent==id)){
        other=&peer;
        nearest=d;
      }
    }
    if(other){
      if(opponent.empty()){
        opponent=other->id;
        const XY q=other->motion.position;
        const double d=distance(p,q);
        forward_={(q.x-p.x)/d,(q.y-p.y)/d};
        const XY right{forward_.y,-forward_.x};
        lane_={p.x+.76*right.x,p.y+.76*right.y};
        const XY far{q.x+1.1*forward_.x+.76*right.x,q.y+1.1*forward_.y+.76*right.y};
        const XY other_lane{q.x-.76*right.x,q.y-.76*right.y};
        const XY other_far{p.x-1.1*forward_.x-.76*right.x,p.y-1.1*forward_.y-.76*right.y};
        flow_=now>=cooldown_&&safe(nav,p,lane_,nav.footprint)&&safe(nav,lane_,far,nav.footprint)
            &&safe(nav,other_lane,other_far,.44);
        started_=now;
        progress_at_=now;
        own_anchor_=p;
        peer_anchor_=q;
      }
      const XY q=other->motion.position;
      if(distance(p,own_anchor_)+distance(q,peer_anchor_)>.15){
        progress_at_=now;
        own_anchor_=p;
        peer_anchor_=q;
      }
      if(flow_){
        if(now-progress_at_>7.5)return replan(now);
        const double along=dot(forward_,{q.x-p.x,q.y-p.y});
        const bool acknowledged=other->opponent==id&&(other->motion.state=="flow_prepare"||other->motion.state=="flow_passing");
        if(along<-.70&&distance(p,q)>1.35){
          clear();
          // Stay on the passing lane until beyond the opposing robot.
          cooldown_=now+2.;
        }else if(!acknowledged&&now-started_>1.6&&along>0){
          flow_=false;
          cooldown_=now+5.;
        }else{
          const double advance=acknowledged||along<0?.66:.18;
          const double current=dot(forward_,{p.x-lane_.x,p.y-lane_.y});
          const XY target{lane_.x+(advance+current)*forward_.x,lane_.y+(advance+current)*forward_.y};
          auto cmd=toward(target,p,yaw,nav.wheeled?.26:.19);
          if(safe(nav,p,interpolate(p,target,.55),nav.footprint))
            return protected_command(nav,p,yaw,peers,{acknowledged?"flow_passing":"flow_prepare",cmd});
          flow_=false;
        }
      }
      if(!opponent.empty()){
        auto motion=other->motion;
        if(other->opponent!=id && is_encounter(motion.state))motion.state="tracking";
        if(auto action=fallback_.step(nav,p,yaw,id<other->id,motion,rear,now,desired,true)){
          const std::string_view state(action->state);
          if(state=="traffic_replan"||
             ((state=="passing"||state=="yield_hold")&&now-progress_at_>7.5))return replan(now);
          if(nav.wheeled&&std::abs(action->command[1])>.025){
            const double x=action->command[0],y=action->command[1];
            const XY target{p.x+x*std::cos(yaw)-y*std::sin(yaw),p.y+x*std::sin(yaw)+y*std::cos(yaw)};
            action->command=toward(target,p,yaw,.20);
          }
          return protected_command(nav,p,yaw,peers,*action);
        }
        clear();
      }
    }else if(!opponent.empty())clear();
    auto guarded=protected_command(nav,p,yaw,peers,{nullptr,desired});
    if(guarded.state&&travel_intent){
      // A brief clear reading between detours does not establish progress.
      if(now-guard_seen_>guard_gap_||distance(p,guard_anchor_)>.08){
        guard_since_=now;
        guard_anchor_=p;
      }
      guard_seen_=now;
      if(now-guard_since_>6.){
        guard_seen_=-1.;
        return replan(now);
      }
    }
    if(guarded.state)return guarded;
    return {};
  }

 private:
  static double dot(XY a, XY b){return a.x*b.x+a.y*b.y;}
  static XY interpolate(XY a, XY b, double f){return {a.x+(b.x-a.x)*f,a.y+(b.y-a.y)*f};}

  static bool is_encounter(std::string_view state){
    return state=="yielding"||state=="yield_hold"||state=="yield_blocked"||state=="priority_wait"||state=="passing"||state=="traffic_replan";
  }

  static bool head_on(XY p, double yaw, const PeerMotion& peer){
    if(peer.state=="arrived"||peer.state=="team_idle"||peer.state=="unavailable"||peer.state=="fault"
       ||peer.state=="fall_assessment"||peer.state=="self_righting"||peer.state=="gait_restart"||
         peer.state=="recovery_gait_restart"||peer.state=="operator_skill"
       ||peer.state=="confirming"||peer.state=="aligning"||peer.state=="survey"||peer.state=="recon")return false;
    const double angle=std::atan2(peer.position.y-p.y,peer.position.x-p.x);
    return std::abs(wrap(angle-yaw))<.64&&std::abs(wrap(angle+3.141592653589793-peer.yaw))<.64;
  }

  static bool safe(const Navigator& nav, XY a, XY b, double radius){
    const int samples=std::max(1,int(std::ceil(distance(a,b)/.11)));
    const int width=int(std::ceil(radius/Navigator::res));
    for(int i=0;i<=samples;++i){
      int c=nav.cell(interpolate(a,b,double(i)/samples));
      if(c<0||nav.odds[c]>=0)return false;
      for(int dy=-width;dy<=width;++dy)for(int dx=-width;dx<=width;++dx){
        if(std::hypot(dx,dy)*Navigator::res>=radius)continue;
        int x=c%Navigator::nx+dx,y=c/Navigator::nx+dy;
        if(x<0||x>=Navigator::nx||y<0||y>=Navigator::ny)return false;
        int n=y*Navigator::nx+x;
        if(nav.odds[n]>=2||(nav.wheeled&&nav.terrain[n]))return false;
      }
    }
    return true;
  }

  static std::array<float,3> toward(XY target,XY p,double yaw,double speed){
    const double angle=wrap(std::atan2(target.y-p.y,target.x-p.x)-yaw);
    return {float(speed*std::max(0.,std::cos(angle))*(std::abs(angle)<1.0)),0,
            float(std::clamp(angle*1.8,-.65,.65))};
  }

  static PeerTraffic::Decision protected_command(const Navigator& nav,XY p,double yaw,
      const std::vector<FleetPeer>& peers,PeerTraffic::Decision action){
    const double c=std::cos(yaw),s=std::sin(yaw);
    auto project=[&](const std::array<float,3>& cmd){
      return XY{p.x+1.3*(cmd[0]*c-cmd[1]*s),p.y+1.3*(cmd[0]*s+cmd[1]*c)};
    };
    const XY next=project(action.command);
    bool blocked=false;
    for(const auto& peer:peers){
      const XY q=peer.motion.position;
      const double d=distance(p,q);
      blocked|=d<1.19&&distance(next,q)<d-.008;
    }
    if(!blocked)return action;
    // Keep a negotiated lane intact. Outside it, permit a short move away
    // from stopped traffic only when all nearby teammates remain clear.
    if(action.state&&std::string_view(action.state).substr(0,5)=="flow_")return {"peer_wait",{}};
    std::array<float,3> best{};
    double improvement=.012;
    for(const auto& trial:std::array<std::array<float,3>,4>{{{.18f,0,0},{-.18f,0,0},{0,.15f,0},{0,-.15f,0}}}){
      if(nav.wheeled&&trial[1]!=0)continue;
      const XY goal=project(trial);
      if(!safe(nav,p,goal,nav.footprint))continue;
      double gain=1.;
      for(const auto& peer:peers){
        const XY q=peer.motion.position;
        if(distance(p,q)<1.45)gain=std::min(gain,distance(goal,q)-distance(p,q));
      }
      if(gain>improvement){
        improvement=gain;
        best=trial;
      }
    }
    if(best[0]!=0||best[1]!=0)return {"peer_detour",best};
    return {"peer_wait",{}};
  }

  void clear(){opponent.clear();flow_=false;fallback_=PeerTraffic{};}
  PeerTraffic::Decision replan(double now){
    retry_at_=now+3.;
    clear();
    return {"traffic_replan",{}};
  }
  PeerTraffic fallback_;
  XY forward_{},lane_{},own_anchor_{},peer_anchor_{},guard_anchor_{};
  double started_=0,cooldown_=0,progress_at_=0,retry_at_=0;
  double guard_seen_=-1.,guard_since_=0.;
  const double guard_gap_;
  bool flow_=false;
};
}
