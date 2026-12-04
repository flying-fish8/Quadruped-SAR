#pragma once
// RGB-only marker perception and online frontier search. No Webots world API.
#include "cooperative_task.hpp"
#include <numeric>
#include <sstream>
#include <string>
namespace sar {
struct Detection { XY position; int x0,y0,x1,y1,pixels; double range,bearing; };
inline std::vector<Detection> detect_markers(const unsigned char* bgra,int w,int h,double fov,XY p,double yaw,double camera_x=.24){
  std::vector<Detection> out;if(!bgra)return out;
  std::vector<bool> used(w*h,false);double f=w/(2*std::tan(fov/2));
  auto red=[&](int c){const auto* v=bgra+4*c;return v[2]>20 && v[2]>v[1]*2.1+8 && v[2]>v[0]*2.1+8;};
  for(int c=0;c<w*h;++c)if(!used[c]&&red(c)){
    std::vector<int> q{c};used[c]=true;int x0=w,x1=0,y0=h,y1=0;
    for(size_t i=0;i<q.size();++i){int k=q[i],x=k%w,y=k/w;x0=std::min(x0,x);x1=std::max(x1,x);y0=std::min(y0,y);y1=std::max(y1,y);
      for(auto d:std::array<std::array<int,2>,4>{{{{1,0}},{{-1,0}},{{0,1}},{{0,-1}}}}){int xx=x+d[0],yy=y+d[1];if(xx<0||xx>=w||yy<0||yy>=h)continue;int n=yy*w+xx;if(!used[n]&&red(n)){used[n]=true;q.push_back(n);}}
    }
    const double width=x1-x0+1,height=y1-y0+1;
    // Reject clipped silhouettes and small red robot toes; 0.4 m marker diameter.
    if(q.size()<50||width<4||height<14||height/width<1.5||height/width>7||x0<=1||x1>=w-2)continue;
    const double left=std::atan((w*.5-x0+.5)/f),right=std::atan((w*.5-x1-.5)/f);
    const double bearing=(left+right)*.5,range=.2/std::sin((left-right)*.5);
    if(range<.45||range>5.5)continue;
    XY camera{p.x+camera_x*std::cos(yaw),p.y+camera_x*std::sin(yaw)};
    out.push_back({{camera.x+range*std::cos(yaw+bearing),camera.y+range*std::sin(yaw+bearing)},x0,y0,x1,y1,int(q.size()),range,bearing});
  }
  return out;
}
struct VictimTrack {XY position;int id=0,sightings=0,reacquire_hits=0;double first=0,last=0,confirmed_at=0,hold=0,defer_until=0,confirm_started=0,aligned_at=0;bool confirmed=false,aligned=false,reacquiring=false,remote_only=false;int local_hits=0, peer_source=0;std::optional<XY> observed_from;};
class Rescue {
 public:
  std::vector<VictimTrack> victims;
  std::vector<Detection> detections;
  std::vector<int> frontiers,covered=std::vector<int>(Navigator::count,0);
  std::vector<double> costs=std::vector<double>(Navigator::count,1e9);
  std::vector<XY> visited;
  bool cooperative=false, priority=false, full_search=false;
  struct Teammate {
    XY position;
    TaskClaim claim,offer;
    bool priority=false,wheeled=false,unavailable=false,idle=false;
    std::vector<double> costs;
  };
  std::vector<Teammate> teammates;
  bool fleet=false;
  bool distance_bids=false;
  double camera_x=.24,speed=.20,footprint=.46;
  double bid(double length) const {return fleet&&!distance_bids?length*.20/speed:length;}
  bool claimed_by_peer(char kind,XY target,double cost) const {
    if(!fleet)return near_claim(peer_claim,kind,target)&&peer_wins(cost,peer_claim.cost,priority);
    return std::any_of(teammates.begin(),teammates.end(),[&](const auto& p){
      return !p.unavailable&&near_claim(p.claim,kind,target)&&peer_wins(bid(cost),p.claim.cost,p.priority);
    });
  }
  TaskClaim offered_task, peer_offer;
  const std::vector<int>* local_coverage=nullptr;
  double offer_until=0;

  void offer_task(TaskClaim task,double t){
    if(!cooperative||!full_search||task.kind=='N')return;
    offered_task=task;
    offer_until=t+45.;
    event(t,"handoff_offer",task.kind,task.target);
  }

  void route_conflict(const Navigator& nav,XY pose,double t){
    update_claim(nav);
    offer_task(claim,t);
    if(active>=0)victims[active].defer_until=t+18.;
    else if(have_goal){deferred_frontier=nav.goal;frontier_retry_at=t+18.;}
    active=-1;begin_survey(t,"traffic_retry",pose);
    locomotion=ProgressMonitor{};
  }

  void leave_task(const Navigator& nav,XY pose,double t){
    update_claim(nav);
    offer_task(claim,t);
    active=-1;have_goal=false;claim={};begin_survey(t,"unavailable",pose);
  }

  void resume_after_motion(Navigator& nav, XY pose, double t) {
    nav.path.clear();
    nav.arrived=false;
    have_goal=false;
    locomotion=ProgressMonitor{};
    if(active>=0) {
      auto& victim=victims[active];
      victim.hold=0;
      victim.aligned=false;
      victim.aligned_at=0;
      victim.confirm_started=0;
    } else {
      begin_survey(t,"motion_resume",pose);
    }
  }

  TaskClaim claim, peer_claim;
  std::vector<double> peer_costs;
  std::vector<XY> peer_confirmed;
  int claim_conflicts=0, received_map_cells=0, received_coverage_cells=0;
  int peak_map_cells=0, peak_coverage_cells=0, peer_wait_samples=0;

  bool confirmed_by_peer(XY p) const {
    return std::any_of(peer_confirmed.begin(),peer_confirmed.end(),[p](XY q){return distance(p,q)<.60;});
  }

  bool already_confirmed(XY p) const {
    return confirmed_by_peer(p)||std::any_of(victims.begin(),victims.end(),[p](const auto& v){
      return v.confirmed&&distance(v.position,p)<.65;
    });
  }

  void receive_clue(XY p,bool confirmed,int source=0,std::optional<XY> origin={}) {
    if(confirmed){
      if(!confirmed_by_peer(p))peer_confirmed.push_back(p);
      return;
    }
    if(already_confirmed(p))return;
    for(auto& v:victims)if(source>0&&v.peer_source==source){
      if(v.remote_only&&v.local_hits==0&&!v.reacquiring)v.position=p;
      if(!v.observed_from&&origin)v.observed_from=origin;
      return;
    }
    for(auto& v:victims)if(distance(p,v.position)<.60){
      if(v.remote_only&&v.peer_source==0)v.peer_source=source;
      if(!v.observed_from&&origin)v.observed_from=origin;
      return;
    }
    VictimTrack v;v.id=int(victims.size())+1;v.position=p;v.sightings=3;v.remote_only=true;v.peer_source=source;v.observed_from=origin;
    victims.push_back(v);
  }

  std::string state="survey";
  int active=-1,exploration_goals=0,reachable=0,searched=0;
  int max_reachable=0;
  double no_route_since=-1;
  XY deferred_frontier{};
  XY operator_region{};
  double operator_radius=0;
  double operator_weight(XY point) const {
    return operator_radius>0&&distance(point,operator_region)<=operator_radius?3.:1.;
  }
  double frontier_retry_at=-1;
  bool deferred_candidate=false;
  bool disaster_search=false;
  double idle_recheck_until=-1.;
  int idle_rechecks=0;
  std::vector<std::pair<XY,XY>> clue_views;
  std::optional<XY> clue_view_target;
  bool parked_after_clue=false;
  struct StalledFrontier {XY origin,target; int attempts;};
  std::vector<StalledFrontier> stalled_frontiers;
  static bool same_frontier_approach(const StalledFrontier& failure,XY pose,XY target){
    return distance(pose,failure.origin)<=.4&&distance(target,failure.target)<=.4+1e-6;
  }
  void record_frontier_stall(XY pose,XY target,double t){
    if(!disaster_search)return;
    for(auto& failure:stalled_frontiers)if(same_frontier_approach(failure,pose,target)){
      if(++failure.attempts==2)event(t,"frontier_approach_exhausted",0,target);
      return;
    }
    stalled_frontiers.push_back({pose,target,1});
  }
  bool retry_later(XY point,double t,XY pose){
    // A second physical stall from the same approach outweighs a finite A* cost.
    // The frontier is open to other robots and can be tried from a different approach.
    if(std::any_of(stalled_frontiers.begin(),stalled_frontiers.end(),[&](const auto& failure){
      return failure.attempts>=2&&same_frontier_approach(failure,pose,point);
    }))return true;
    if(t>=frontier_retry_at||distance(point,deferred_frontier)>.4)return false;
    deferred_candidate=true;
    return true;
  }
  double goal_since=0,last_select=-100,done_at=0;
  bool scanning=true,finished=false,have_goal=false;
  std::ofstream events;
  std::ofstream decisions;
  struct Candidate { int index=-1,cell=-1; double travel=1e9,score=1e9; };
  struct Look { double yaw=0,gain=0; };
  std::string survey_reason="startup";
  double survey_started=-1,look_yaw=0,look_hold=-1,last_rank=-100,last_switch=-100;
  double recon_other_yaw=0;
  double last_recon=-100,selected_travel=0;
  XY recon_position{};
  bool look_selected=false,recon=false;
  int switches=0,look_count=0;
  ProgressMonitor locomotion;
  int motion_recoveries=0,last_motion_attempts=0;
  void event(double t,const std::string& type,int id,XY p){if(events)events<<t<<','<<type<<','<<id<<','<<p.x<<','<<p.y<<std::endl;}
  bool sightline(const Navigator& nav,XY a,XY b,double endpoint_margin=.32)const{
    double d=distance(a,b);int n=std::max(1,int(d/.04));
    for(int i=1;i<n;++i){if(d*(1.-double(i)/n)<endpoint_margin)break;int c=nav.cell({a.x+(b.x-a.x)*i/n,a.y+(b.y-a.y)*i/n});if(c<0||nav.odds[c]>=2)return false;}return true;
  }
  bool matches_confirmed_projection(const Detection& detection,XY camera,double yaw) const {
    const auto matches=[&](XY previous){
      const double range=distance(camera,previous);
      if(range<.35||detection.range<range-.14||distance(previous,detection.position)>.86)return false;
      const double angle=wrap(std::atan2(previous.y-camera.y,previous.x-camera.x)-yaw);
      const double half_width=std::min(.19,std::asin(.2/range)+.026);
      return std::abs(wrap(angle-detection.bearing))<=half_width;
    };
    return std::any_of(peer_confirmed.begin(),peer_confirmed.end(),matches)||
      std::any_of(victims.begin(),victims.end(),[&](const VictimTrack& v){return v.confirmed&&matches(v.position);});
  }
  void observe(Navigator& nav,XY p,double yaw,double t,const unsigned char* image,int w,int h,double fov){
    detections=detect_markers(image,w,h,fov,p,yaw,camera_x);
    std::vector<int> assigned;
    XY camera{p.x+camera_x*std::cos(yaw),p.y+camera_x*std::sin(yaw)};
    for(const auto& d:detections){
      if(nav.measured_terrain&&matches_confirmed_projection(d,camera,yaw))continue;
      int best=-1;double near=1.;for(size_t i=0;i<victims.size();++i){if(std::find(assigned.begin(),assigned.end(),int(i))!=assigned.end())continue;double gate=victims[i].reacquiring?1.:.65;double e=distance(victims[i].position,d.position)/gate;if(e<near){near=e;best=int(i);}}
      if(best<0)for(size_t i=0;i<victims.size();++i){if(std::find(assigned.begin(),assigned.end(),int(i))!=assigned.end())continue;const auto& v=victims[i];double bearing=wrap(std::atan2(v.position.y-camera.y,v.position.x-camera.x)-yaw);if(std::abs(wrap(bearing-d.bearing))<.07&&std::abs(distance(camera,v.position)-d.range)<2.){best=int(i);break;}}
      if(best<0){VictimTrack v;v.position=d.position;v.id=int(victims.size())+1;v.first=t;victims.push_back(v);best=int(victims.size())-1;}
      assigned.push_back(best);auto& v=victims[best];double alpha=v.confirmed?0.:(v.remote_only||v.reacquiring)?.6:.18;v.position={v.position.x*(1-alpha)+d.position.x*alpha,v.position.y*(1-alpha)+d.position.y*alpha};v.last=t;++v.sightings;
      if(v.remote_only&&++v.local_hits>=3){
        v.remote_only=false;
        v.first=t-.4;
        event(t,"discovered",v.id,v.position);
      }
      if(v.reacquiring&&++v.reacquire_hits>=3)v.reacquiring=false;
      if(v.sightings==3)event(t,"discovered",v.id,v.position);
    }
    for(int c=0;c<Navigator::count;++c)if(nav.odds[c]<0){auto q=nav.centre(c);double d=distance(p,q);if(d<4.5&&std::abs(wrap(std::atan2(q.y-p.y,q.x-p.x)-yaw))<fov*.47&&sightline(nav,p,q))covered[c]=1;}
  }
  bool free(const Navigator& nav,int c)const{return c>=0&&c<Navigator::count&&nav.odds[c]<0&&nav.clearance[c]>=nav.footprint;}
  void distances(const Navigator& nav,XY p,std::vector<double>& costs)const{
    costs.assign(Navigator::count,1e9);int start=nav.cell(p);if(start<0)return;
    using Item=std::pair<double,int>;std::priority_queue<Item,std::vector<Item>,std::greater<Item>> q;costs[start]=0;q.push({0,start});
    while(!q.empty()){auto [g,c]=q.top();q.pop();if(g!=costs[c])continue;
      for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){if(!dx&&!dy)continue;int x=c%Navigator::nx+dx,y=c/Navigator::nx+dy;if(x<0||x>=Navigator::nx||y<0||y>=Navigator::ny)continue;int n=y*Navigator::nx+x;
        if(!free(nav,n)||(dx&&dy&&(!free(nav,c+dx)||!free(nav,c+dy*Navigator::nx))))continue;
        double cost=g+std::hypot(dx,dy)*Navigator::res*nav.terrain_cost(n);if(cost<costs[n]){costs[n]=cost;q.push({cost,n});}}
    }
  }
  void flood(const Navigator& nav,XY p){
    distances(nav,p,costs);
    if(fleet){
      Navigator shared=nav;
      shared.dynamic_peers.clear();
      for(bool wheels:{false,true}){
        if(!std::any_of(teammates.begin(),teammates.end(),[&](const auto& peer){
          return peer.wheeled==wheels&&!peer.unavailable;
        }))continue;
        shared.wheeled=wheels;
        shared.footprint=wheels?.24:shared.measured_terrain?.20:.46;
        shared.inflate();
        for(auto& peer:teammates)
          if(peer.wheeled==wheels&&!peer.unavailable)distances(shared,peer.position,peer.costs);
      }
    }
    if(cooperative && nav.dynamic_peer){
      // Estimate the other robot's cost on the same grid without its own safety disk.
      Navigator shared=nav;shared.dynamic_peer.reset();shared.inflate();
      distances(shared,*nav.dynamic_peer,peer_costs);
    }else peer_costs.clear();
    reachable=searched=0;for(int c=0;c<Navigator::count;++c)if(costs[c]<1e8){++reachable;searched+=covered[c]!=0;}
    max_reachable=std::max(max_reachable,reachable);
  }
  void set_goal(Navigator& nav,XY goal,double t){
    bool fresh=!have_goal||distance(nav.goal,goal)>.3;
    nav.goal=goal;nav.arrived=false;have_goal=true;goal_since=t;
    if(fresh){no_route_since=-1;locomotion=ProgressMonitor{};last_motion_attempts=0;}
  }
  int approach_candidate(const Navigator& nav,const VictimTrack& v)const{
    double best=1e9;int chosen=-1;
    for(int c=0;c<Navigator::count;++c)if(costs[c]<1e8&&free(nav,c)){
      auto q=nav.centre(c);double r=distance(q,v.position);
      // Leave room for Navigator's 0.18 m arrival tolerance before confirmation.
      if(r<.78||r>.92||!sightline(nav,q,v.position))continue;
      double score=costs[c]+std::abs(r-.85);if(score<best){best=score;chosen=c;}
    }return chosen;
  }
  bool wait_for_recheck(const Navigator& nav,double t,XY pose){
    if(!disaster_search)return false;
    if(t<idle_recheck_until)return true;
    if(idle_rechecks>=2)return false;
    double ready=std::numeric_limits<double>::infinity();
    for(const auto& v:victims){
      if(v.confirmed||v.sightings<3||already_confirmed(v.position)||t-v.last>20.||
         v.defer_until<=t||v.defer_until>t+20.)continue;
      const int cell=approach_candidate(nav,v);
      if(cell>=0&&!claimed_by_peer('V',v.position,costs[cell]))ready=std::min(ready,v.defer_until);
    }
    const int frontier=nav.cell(deferred_frontier);
    if(deferred_candidate&&searched<reachable*.94&&frontier_retry_at>t&&frontier_retry_at<=t+20.&&
       frontier>=0&&costs[frontier]<1e8&&!covered[frontier])
      ready=std::min(ready,frontier_retry_at);
    if(!std::isfinite(ready))return false;
    idle_recheck_until=ready;
    ++idle_rechecks;
    event(t,"deferred_work_recheck",0,pose);
    return true;
  }
  Candidate rank_targets(const Navigator& nav,XY p,double yaw,double t){
    Candidate best;
    for(size_t i=0;i<victims.size();++i){const auto& v=victims[i];
      if(v.confirmed||v.sightings<3||t<v.defer_until||(v.reacquiring&&t-v.last>20.))continue;
      const bool close=distance(p,v.position)<1.18&&distance(p,v.position)>.60&&sightline(nav,p,v.position);
      int c=close?nav.cell(p):approach_candidate(nav,v);if(c<0)continue;
      double travel=close?0:costs[c];auto q=nav.centre(c);
      if(cooperative&&(already_confirmed(v.position)||claimed_by_peer('V',v.position,travel)))continue;
      double score=travel+.15*std::abs(wrap(std::atan2(q.y-p.y,q.x-p.x)-yaw));
      if(decisions)decisions<<t<<",candidate,"<<v.id<<','<<p.x<<','<<p.y<<','<<distance(p,v.position)<<','<<travel<<','<<score<<std::endl;
      if(score<best.score)best={int(i),c,travel,score};
    }return best;
  }
  bool select_clue_view(Navigator& nav,double now){
    if(!disaster_search||nav.wheeled||clue_views.size()>=8)return false;
    double best=0.;
    int view=-1, target=-1;
    for(size_t i=0;i<victims.size();++i){
      const auto& clue=victims[i];
      if(clue.sightings<3||already_confirmed(clue.position)||now<clue.defer_until||
         approach_candidate(nav,clue)>=0)continue;
      const auto attempts=std::count_if(clue_views.begin(),clue_views.end(),[&](const auto& entry){
        return distance(entry.first,clue.position)<.65;
      });
      if(attempts>=(clue.observed_from?4:3))continue;
      const double origin_range=clue.observed_from?distance(clue.position,*clue.observed_from):0.;
      const double max_range=origin_range>2.?std::min(5.7,origin_range+.55):4.2;
      for(int c=0;c<Navigator::count;++c){
        if(costs[c]<.5||costs[c]>=1e8||nav.clearance[c]<nav.footprint+.025)continue;
        const XY p=nav.centre(c);
        const double range=distance(p,clue.position);
        if(range<.95||range>max_range||std::any_of(clue_views.begin(),clue_views.end(),[&](const auto& entry){
             return distance(entry.first,clue.position)<.65&&distance(entry.second,p)<.65;
           }))continue;
        if(origin_range>2.){
          // Prefer another viewpoint on the side that actually saw the clue.
          const XY bearing{(clue.position.x-clue.observed_from->x)/origin_range,
                           (clue.position.y-clue.observed_from->y)/origin_range};
          const double dx=clue.position.x-p.x,dy=clue.position.y-p.y;
          if(dx*bearing.x+dy*bearing.y<.7||std::abs(dx*bearing.y-dy*bearing.x)>.40)continue;
        }
        int discontinuities=0;
        bool visible_wall=false;
        const double dx=(clue.position.x-p.x)/range,dy=(clue.position.y-p.y)/range;
        for(double d=.20;d<range-.28;d+=.10){
          const int ray=nav.cell({p.x+d*dx,p.y+d*dy});
          if(ray<0||nav.odds[ray]>=2)++discontinuities;
          if(ray>=0&&nav.odds[ray]>=2&&nav.heights[ray]>.55){visible_wall=true;break;}
        }
        if(visible_wall||discontinuities>3||claimed_by_peer('F',p,costs[c]))continue;
        const double score=(max_range+.30-range)/(1.+.20*costs[c]+.85*discontinuities);
        if(score>best){best=score;view=c;target=int(i);}
      }
    }
    if(view<0)return false;
    const auto& clue=victims[target];
    clue_views.emplace_back(clue.position,nav.centre(view));
    set_goal(nav,nav.centre(view),now);
    clue_view_target=clue.position;
    ++exploration_goals;
    event(now,"clue_reobservation",clue.id,nav.goal);
    return true;
  }
  bool clear_observation_corridor(Navigator& nav,XY pose,double now){
    if(!disaster_search||!nav.wheeled||parked_after_clue)return false;
    const auto observer=std::find_if(victims.begin(),victims.end(),[&](const auto& clue){
      return !clue.remote_only&&clue.sightings>=4&&!already_confirmed(clue.position)&&
             distance(pose,clue.position)>2.&&approach_candidate(nav,clue)<0;
    });
    if(observer==victims.end())return false;
    const bool field_work=std::any_of(teammates.begin(),teammates.end(),[](const auto& peer){
      return !peer.unavailable&&!peer.idle;
    });
    if(field_work&&std::any_of(victims.begin(),victims.end(),[&](const auto& clue){
         return clue.sightings>=3&&distance(clue.position,observer->position)>.65&&!already_confirmed(clue.position);
       }))return false;
    const double range=distance(pose,observer->position);
    const XY heading{(observer->position.x-pose.x)/range,(observer->position.y-pose.y)/range};
    const int start=nav.cell(pose);
    const Teammate* incoming=nullptr;
    if(start>=0)for(const auto& peer:teammates){
      if(peer.unavailable||peer.wheeled||peer.costs.empty()||peer.costs[start]>=1e8)continue;
      if(!incoming||peer.costs[start]<incoming->costs[start])incoming=&peer;
    }
    std::vector<XY> access;
    if(incoming){
      Navigator estimate=nav;
      estimate.wheeled=false;
      estimate.footprint=.20;
      estimate.dynamic_peers.clear();
      estimate.dynamic_peer.reset();
      estimate.goal=pose;
      if(estimate.plan(incoming->position)){
        for(auto p=estimate.path.rbegin();p!=estimate.path.rend()&&distance(*p,pose)<2.1;++p)
          access.push_back(*p);
      }
    }
    double best=0.;
    int target=-1;
    for(int c=0;c<Navigator::count;++c){
      if(costs[c]>.0&&costs[c]<2.75&&nav.clearance[c]>=.37){
        const auto point=nav.centre(c);
        const double cross=std::abs((point.x-pose.x)*heading.y-(point.y-pose.y)*heading.x);
        if(cross<1.1||std::any_of(access.begin(),access.end(),[&](XY route){return distance(point,route)<1.40;}))continue;
        const double peer_space=std::accumulate(teammates.begin(),teammates.end(),0.,[&](double space,const auto& peer){
          return space+std::min(2.3,distance(point,peer.position));
        });
        const double score=cross+.40*peer_space+.28*nav.clearance[c]-.38*costs[c];
        if(score>best){best=score;target=c;}
      }
    }
    if(target<0)return false;
    parked_after_clue=true;
    set_goal(nav,nav.centre(target),now);
    event(now,"yield_clue_corridor",observer->id,nav.goal);
    return true;
  }
  Look useful_view(const Navigator& nav,XY p,double yaw,bool local_recon=false,double bearing=0)const{
    constexpr double pi=3.141592653589793;
    std::array<double,24> gain{};
    for(int c=0;c<Navigator::count;c+=2){
      if(covered[c]||costs[c]>=1e8)continue;
      auto q=nav.centre(c);double d=distance(p,q);
      if(d<.5||d>(local_recon?3.:4.2)||!sightline(nav,p,q))continue;
      if(local_recon&&(costs[c]>d+1.||std::abs(wrap(std::atan2(q.y-p.y,q.x-p.x)-bearing))>1.2))continue;
      double a=std::atan2(q.y-p.y,q.x-p.x);
      for(size_t b=0;b<gain.size();++b)if(std::abs(wrap(a-(-pi+b*2*pi/gain.size())))<.55)gain[b]+=1./(.5+d*d);
    }
    Look best{yaw,0};double score=0;
    for(size_t b=0;b<gain.size();++b){double a=-pi+b*2*pi/gain.size();double utility=gain[b]/(1.+.8*std::abs(wrap(a-yaw)));
      if(utility>score){score=utility;best={a,gain[b]};}}
    return best;
  }
  bool navigator_ready(const Navigator& nav)const{
    if(nav.scans<8||reachable<50)return false;
    for(int c=Navigator::nx;c<Navigator::count-Navigator::nx;++c)if(c%Navigator::nx>0&&c%Navigator::nx<Navigator::nx-1&&costs[c]>.5&&costs[c]<1e8)
      for(int delta:{-1,1,-Navigator::nx,Navigator::nx})if(nav.odds[c+delta]==0)return true;
    return false;
  }
  void begin_survey(double t,const std::string& reason,XY p){
    clue_view_target.reset();
    no_route_since=-1;scanning=true;have_goal=false;survey_reason=reason;survey_started=t;look_selected=false;look_hold=-1;look_count=0;
    recon=reason=="nearby_check"||reason=="reacquire";event(t,"survey_start",0,p);
  }
  void reacquire_target(VictimTrack& v,XY p,double yaw,double t){
    v.hold=0;v.confirm_started=0;v.aligned=false;v.aligned_at=0;v.reacquiring=true;v.reacquire_hits=0;v.defer_until=t+2;
    event(t,"target_lost",v.id,v.position);active=-1;begin_survey(t,"reacquire",p);
    double bearing=std::atan2(v.position.y-p.y,v.position.x-p.x),a=wrap(bearing-.55),b=wrap(bearing+.55);
    if(std::abs(wrap(a-yaw))>std::abs(wrap(b-yaw)))std::swap(a,b);
    look_yaw=a;recon_other_yaw=b;look_selected=true;state="recon";
  }
  void activate(const Candidate& choice,Navigator& nav,XY p,double t){
    if(active>=0&&active!=choice.index){victims[active].hold=0;++switches;event(t,"retarget",victims[choice.index].id,victims[choice.index].position);}
    active=choice.index;scanning=false;recon=false;have_goal=false;last_switch=t;no_route_since=-1.;
    auto& v=victims[active];v.aligned=false;v.aligned_at=0;selected_travel=choice.travel;
    event(t,"approach",v.id,v.position);
    if(decisions)decisions<<t<<",selected,"<<v.id<<','<<p.x<<','<<p.y<<','<<distance(p,v.position)<<','<<choice.travel<<','<<choice.score<<std::endl;
    (void)nav;
  }
  double frontier_bid(int cell,XY point) const {
    if(!cooperative)return 1.;
    if(claimed_by_peer('F',point,costs[cell]))return 0.;
    if(fleet){
      for(const auto& p:teammates)
        if(!p.unavailable&&p.claim.kind!='V'&&!p.costs.empty()&&p.costs[cell]*(p.wheeled&&!distance_bids?.20/.42:1.)+.5<bid(costs[cell]))return .35;
    }
    // When both can take a region, favor the cheaper path. Keep an alternative
    // available when the other robot is already busy or cannot reach this cell.
    if(peer_claim.kind!='V'&&!peer_costs.empty()&&peer_costs[cell]+.5<costs[cell])return .35;
    return 1.;
  }

  bool select_frontier(Navigator& nav,XY pose,double t){
    deferred_candidate=false;frontiers.clear();std::vector<int> raw;
    for(int c=Navigator::nx;c<Navigator::count-Navigator::nx;++c)if(costs[c]<1e8&&c%Navigator::nx>0&&c%Navigator::nx<Navigator::nx-1){
      bool edge=false;for(int d:{-1,1,-Navigator::nx,Navigator::nx})edge|=nav.odds[c+d]==0;
      if(edge)raw.push_back(c);
    }
    frontiers=raw;double best=-1;int selected=-1;
    // Reachable frontier viewpoints: information gain per travel effort, with revisit suppression.
    for(int c:raw){auto v=nav.centre(c);if(costs[c]<.5)continue;bool recent=false;for(auto a:visited)if(distance(a,v)<.75)recent=true;if(recent)continue;
      int gain=0;
      for(int dy=-10;dy<=10;dy+=2)for(int dx=-10;dx<=10;dx+=2){
        int x=c%Navigator::nx+dx,y=c/Navigator::nx+dy;
        if(x<0||x>=Navigator::nx||y<0||y>=Navigator::ny)continue;
        const int unknown=y*Navigator::nx+x;
        if(nav.odds[unknown]==0&&(!nav.measured_terrain||sightline(nav,v,nav.centre(unknown),0.)))++gain;
      }
      if(gain<5)continue;
      if(retry_later(v,t,pose))continue;
      double weight=frontier_bid(c,v);if(weight==0)continue;
      double score=operator_weight(v)*weight*gain/(1.5+costs[c]);if(score>best){best=score;selected=c;}}
    // Inspect reachable space missed by the forward camera even when lidar has mapped it.
    if(selected<0&&reachable>0&&double(searched)/reachable<.94){
      for(int c=0;c<Navigator::count;c+=2)if(costs[c]>.65&&costs[c]<1e8&&!covered[c]){auto v=nav.centre(c);bool recent=false;for(auto a:visited)if(distance(a,v)<.9)recent=true;if(recent||retry_later(v,t,pose))continue;double weight=frontier_bid(c,v);if(weight==0)continue;double score=operator_weight(v)*weight/(1+costs[c]);if(score>best){best=score;selected=c;}}
    }
    if(full_search&&cooperative&&peer_offer.kind=='F'){
      int c=nav.cell(peer_offer.target);
      if(c>=0&&costs[c]>.5&&costs[c]<1e8&&!covered[c]&&!retry_later(peer_offer.target,t,pose))
        selected=c;
    }
    if(fleet){
      double nearest=1e8;
      for(const auto& peer:teammates)if(peer.offer.kind=='F'){
        const int c=nav.cell(peer.offer.target);
        if(c>=0&&costs[c]>.5&&costs[c]<nearest&&!covered[c]&&!retry_later(peer.offer.target,t,pose)&&frontier_bid(c,peer.offer.target)>0){
          selected=c;
          nearest=costs[c];
        }
      }
    }
    if(selected<0)return false;
    set_goal(nav,nav.centre(selected),t);++exploration_goals;event(t,"frontier",exploration_goals,nav.goal);return true;
  }
  std::array<float,3> step(Navigator& nav,XY p,double yaw,double t,double front,double rear=9.){
    nav.known_only=true;
    nav.footprint=footprint;
    if(!have_goal)nav.goal=p;
    if(finished)return {};
    if((cooperative||full_search) && state=="team_idle" && t-last_select<=.8)return {};

    if(t-last_select>.8){nav.inflate();flood(nav,p);last_select=t;}
    if(cooperative){
      bool lost=false;
      if(active>=0){
        auto& v=victims[active];
        lost=already_confirmed(v.position) || claimed_by_peer('V',v.position,selected_travel);
        if(lost){v.hold=0;v.aligned=false;v.confirm_started=0;v.defer_until=t+2.;}
      }else if(have_goal){
        int c=nav.cell(nav.goal);
        lost=c>=0&&claimed_by_peer('F',nav.goal,costs[c]);
      }
      if(lost){
        ++claim_conflicts;
        event(t,"claim_yield",active<0?0:victims[active].id,active<0?nav.goal:victims[active].position);
        active=-1;begin_survey(t,"peer_claim",p);
        locomotion=ProgressMonitor{};
      }
    }
    if(locomotion.mode==1){
      locomotion.update(p,yaw,t,false,rear);
      if(locomotion.mode==1){state="backoff";return rear>.55?std::array<float,3>{-.16f,0,0}:std::array<float,3>{};}
    }
    Candidate choice;
    if(active<0||t-last_rank>.8){choice=rank_targets(nav,p,yaw,t);last_rank=t;}
    if(active>=0&&choice.index>=0&&choice.index!=active&&distance(p,victims[active].position)>1.6&&t-last_switch>4.){
      int current=approach_candidate(nav,victims[active]);double travel=current<0?1e9:costs[current];
      if(choice.travel+.6<travel&&choice.travel<travel*.70)activate(choice,nav,p,t);
    }
    if(active<0&&choice.index>=0&&!recon){
      const auto& v=victims[choice.index];
      auto look=useful_view(nav,p,yaw,true,std::atan2(v.position.y-p.y,v.position.x-p.x));
      if(distance(p,v.position)>2.&&(look.gain>=3.||v.sightings<12)&&(last_recon<0||(t-last_recon>15&&distance(p,recon_position)>.8))){
        begin_survey(t,"nearby_check",p);last_recon=t;recon_position=p;
        // Inspect both sides of the sighting, including image-edge silhouettes
        // that geometric free-cell coverage alone cannot rule out.
        double bearing=std::atan2(v.position.y-p.y,v.position.x-p.x);
        double a=wrap(bearing-.55),b=wrap(bearing+.55);
        if(std::abs(wrap(a-yaw))>std::abs(wrap(b-yaw)))std::swap(a,b);
        look_yaw=a;recon_other_yaw=b;look_selected=true;
      }else activate(choice,nav,p,t);
    }
    if(active<0&&scanning){
      state=recon?"recon":"survey";nav.path.clear();
      if(survey_started<0){survey_started=t;event(t,"survey_start",0,p);}
      const double elapsed=t-survey_started;
      bool end=false;
      if(survey_reason=="startup"&&elapsed>=1.2&&navigator_ready(nav))end=true;
      if(survey_reason=="nearby_check"&&recon&&choice.index>=0&&distance(p,victims[choice.index].position)<2.)end=true;
      if(!look_selected){double bearing=choice.index<0?yaw:std::atan2(victims[choice.index].position.y-p.y,victims[choice.index].position.x-p.x);
        auto look=useful_view(nav,p,yaw,recon,bearing);look_yaw=look.yaw;look_selected=look.gain>=3.;if(!look_selected)end=true;}
      if(elapsed>=(recon?8.:12.))end=true;
      if(!end){
        double angle=wrap(look_yaw-yaw);
        if(std::abs(angle)>.08)return {0,0,float(std::copysign(std::clamp(std::abs(angle)*1.8,.24,.32),angle))};
        if(look_hold<0)look_hold=t;
        if(t-look_hold<.6)return {};
        ++look_count;
        if(recon&&look_count>=2)end=true;
        else if(recon){look_yaw=recon_other_yaw;look_hold=-1;return {};}
        else {look_selected=false;look_hold=-1;return {};}
      }
      scanning=false;recon=false;have_goal=false;visited.push_back(p);event(t,"survey_end",0,p);flood(nav,p);
      choice=rank_targets(nav,p,yaw,t);if(choice.index>=0)activate(choice,nav,p,t);
    }
    if(active>=0){auto& v=victims[active];double d=distance(p,v.position),angle=wrap(std::atan2(v.position.y-p.y,v.position.x-p.x)-yaw);
      // Latch the close-range phase across small monocular range fluctuations.
      bool close=(d<1.18||(v.confirm_started>0&&d<1.35))&&d>.60&&sightline(nav,p,v.position);
      if(close){
        if(v.confirm_started==0)v.confirm_started=t;
        if(t-v.confirm_started>20.){reacquire_target(v,p,yaw,t);return {};}
        state="confirming";have_goal=false;nav.path.clear();
        // Hysteresis prevents gait yaw oscillations from repeatedly clearing a hold.
        if(std::abs(angle)>.30){v.aligned=false;v.aligned_at=0;}
        if(!v.aligned&&std::abs(angle)>.08){state="aligning";v.hold=0;return {0,0,float(std::copysign(std::clamp(std::abs(angle)*1.8,.24,.32),angle))};}
        if(!v.aligned)v.aligned_at=t;
        v.aligned=true;
        // A camera cannot see the target while the body is still aligning.
        if(t-std::max(v.last,v.aligned_at)>1.2||t-v.aligned_at>8.){reacquire_target(v,p,yaw,t);return {};}
        if(cooperative&&(v.remote_only||t-last_switch<1.))return {};
        if(t-v.last<.45){if(v.hold==0)v.hold=t;if(t-v.hold>2.0){v.confirmed=true;v.confirmed_at=t;event(t,"confirmed",v.id,v.position);active=-1;begin_survey(t,"after_confirm",p);visited.push_back(p);}}
        else v.hold=0;
        return {};
      }
      state="approaching";v.hold=0;v.aligned=false;v.aligned_at=0;v.confirm_started=0;
      if(!have_goal||nav.arrived||t-goal_since>6){
        int chosen=approach_candidate(nav,v);
        if(chosen>=0){
          const double outage=no_route_since;
          set_goal(nav,nav.centre(chosen),t);
          if(disaster_search&&outage>=0.)no_route_since=outage;
        }
        else {v.defer_until=t+12;active=-1;begin_survey(t,"unreachable",p);state="survey";return {};}
      }
    }
    if(active<0){state="exploring";
      if(have_goal&&(nav.arrived||distance(p,nav.goal)<.25||t-goal_since>35)){
        const auto cue=clue_view_target;
        begin_survey(t,"frontier",p);
        if(cue){
          look_yaw=std::atan2(cue->y-p.y,cue->x-p.x);
          look_selected=true;
        }
        return {};
      }
      if(!have_goal&&!select_frontier(nav,p,t)&&!select_clue_view(nav,t)&&!clear_observation_corridor(nav,p,t)){
        if(cooperative||full_search){
          state=wait_for_recheck(nav,t,p)?"replanning":"team_idle";
          nav.path.clear();
          return {};
        }
        finished=true;done_at=t;nav.path.clear();state=(deferred_candidate||reachable<max_reachable*.6)?"search_blocked":"search_complete";event(t,state,0,p);return {};}
    }
    nav.plan(p);auto cmd=nav.command(p,yaw,front);
    const bool missing=!nav.arrived&&nav.path.empty();
    if(missing){
      if(no_route_since<0){no_route_since=t;event(t,"route_missing",active<0?0:victims[active].id,nav.goal);}
      state="replanning";
      // Keep the existing rear-guarded recovery for a transient loss, but
      // bound the entire outage, including time spent backing off.
      if(t-no_route_since>=12.){
        if(active<0){deferred_frontier=nav.goal;frontier_retry_at=t+15.;}
        else {victims[active].defer_until=t+12.;active=-1;}
        offer_task(claim,t);
        event(t,"route_abandoned",0,nav.goal);
        begin_survey(t,"blocked",p);state="survey";return {};
      }
    }else no_route_since=-1;
    // Reuse the M1 physical progress monitor and rear-guarded backoff.
    locomotion.update(p,yaw,t,nav.arrived,rear);
    if(locomotion.attempts>last_motion_attempts){++motion_recoveries;last_motion_attempts=locomotion.attempts;event(t,"motion_recovery",active<0?0:victims[active].id,p);}
    if(locomotion.mode==1){state="backoff";return rear>.55?std::array<float,3>{-.16f,0,0}:std::array<float,3>{};}
    if((cooperative||full_search)&&locomotion.mode==2){
      offer_task(claim,t);
      event(t,"team_goal_stalled",active<0?0:victims[active].id,nav.goal);
      if(active>=0)victims[active].defer_until=t+20.;
      else {record_frontier_stall(p,nav.goal,t);deferred_frontier=nav.goal;frontier_retry_at=t+30.;}
      active=-1;locomotion=ProgressMonitor{};begin_survey(t,"blocked",p);state="survey";nav.path.clear();return {};
    }
    if(locomotion.mode==2){state="motion_blocked";finished=true;nav.path.clear();event(t,state,0,p);return {};}
    if(missing&&t-goal_since>15){
      offer_task(claim,t);
      event(t,"route_abandoned",active<0?0:victims[active].id,nav.goal);
      active=-1;begin_survey(t,"blocked",p);state="survey";
    }
    return cmd;
  }
  void update_claim(const Navigator& nav){
    if(!cooperative)return;
    claim={};
    if(active>=0){
      const auto& v=victims[active];
      claim={'V',v.position,bid(selected_travel)};
    }else if(have_goal){
      int c=nav.cell(nav.goal);
      if(c>=0)claim={'F',nav.goal,bid(costs[c])};
    }
  }

  std::string json()const{
    std::ostringstream j;j<<"{\"state\":\""<<state<<"\",\"finished\":"<<(finished?"true":"false")<<",\"active\":"<<(active<0?0:victims[active].id)<<",\"reachable\":"<<reachable<<",\"searched\":"<<searched<<",\"exploration_goals\":"<<exploration_goals<<",\"frontiers\":[";
    bool f=true;for(int c:frontiers){if(!f)j<<',';f=false;j<<c;}j<<"],\"covered\":[";f=true;for(int c=0;c<Navigator::count;++c)if(covered[c]){if(!f)j<<',';f=false;j<<c;}
    if(full_search){
      const auto& local=local_coverage?*local_coverage:covered;
      j<<"],\"local_covered\":[";
      f=true;for(int c=0;c<Navigator::count;++c)if(local[c]){if(!f)j<<',';f=false;j<<c;}
      j<<"],\"unavailable\":"<<(survey_reason=="unavailable"?"true":"false")<<",\"reachable_cells\":[";
    }
    if(cooperative||full_search){
      if(!full_search)j<<"],\"reachable_cells\":[";
      f=true;
      for(int c=0;c<Navigator::count;++c)if(costs[c]<1e8){
        if(!f)j<<',';
        f=false;
        j<<c;
      }
      j<<"],\"claim_conflicts\":"<<claim_conflicts
       <<",\"received_map_cells\":"<<received_map_cells<<",\"received_coverage_cells\":"<<received_coverage_cells
       <<",\"peak_map_cells\":"<<peak_map_cells<<",\"peak_coverage_cells\":"<<peak_coverage_cells
       <<",\"peer_wait_samples\":"<<peer_wait_samples<<",\"peer_confirmed\":[";
      f=true;for(XY q:peer_confirmed){if(!f)j<<',';f=false;j<<'['<<q.x<<','<<q.y<<']';}
    }
    j<<"],\"survey_reason\":\""<<survey_reason<<"\",\"selected_travel_m\":"<<selected_travel<<",\"target_switches\":"<<switches<<",\"motion_recoveries\":"<<motion_recoveries<<",\"victims\":[";f=true;for(const auto& v:victims)if(v.sightings>=3){if(!f)j<<',';f=false;j<<"{\"id\":"<<v.id<<",\"x\":"<<v.position.x<<",\"y\":"<<v.position.y<<",\"sightings\":"<<v.sightings<<",\"remote_only\":"<<(v.remote_only?"true":"false")<<",\"confirmed\":"<<(v.confirmed?"true":"false")<<",\"first\":"<<v.first<<",\"last_seen\":"<<v.last<<",\"reacquiring\":"<<(v.reacquiring?"true":"false")<<",\"confirm_started\":"<<v.confirm_started<<",\"hold_since\":"<<v.hold<<",\"confirmed_at\":"<<v.confirmed_at<<'}';}
    j<<"],\"detections\":[";f=true;for(const auto& d:detections){if(!f)j<<',';f=false;j<<'['<<d.x0<<','<<d.y0<<','<<d.x1<<','<<d.y1<<']';}j<<"]}";return j.str();
  }
};
}
