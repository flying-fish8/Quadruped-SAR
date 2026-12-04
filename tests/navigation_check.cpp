#include "navigation.hpp"
#include "legged_motion.hpp"
#include "fleet_traffic.hpp"
#include "near_wall_sweep.hpp"
#include "local_corridor.hpp"
#include <iostream>
#include <stdexcept>
void require(bool b,const char* s){if(!b)throw std::runtime_error(s);}
int main(){
 try{
  sar::Navigator n;n.goal={3,0};
  require(n.plan({0,0}),"Free goal must be reachable");
  for(double y=-1;y<=1;y+=.08)n.odds[n.cell({1.5,y})]=8;
  require(n.plan({0,0}),"Planner must find a detour around a sensed wall");
  bool detour=false;
  for(auto p:n.path){require(n.clearance[n.cell(p)]>=.36,"Footprint clearance");if(std::abs(p.y)>1.3)detour=true;}
  require(detour,"Obstacle cannot be ignored");
  auto c=n.command({0,0},0,.3);require(c[0]==0,"Near obstacle must stop forward motion");
  std::fill(n.odds.begin(),n.odds.end(),12);
  require(!n.plan({0,0}),"Fully blocked map must not yield a route");
  require(n.command({0,0},0,9)==std::array<float,3>{},"No route must stop all motion");
  sar::Navigator ray;ray.ray({0,0},{1,0},true);
  require(ray.odds[ray.cell({1,0})]>=2,"Sensed endpoint must be occupied");
  require(ray.odds[ray.cell({.4,0})]<0,"Ray interior must be free");
  ray.arrived=true;require(ray.command({0,0},0,9)==std::array<float,3>{},"Goal latch must hold zero command");
  sar::ProgressMonitor progress;
  progress.update({0,0},0,2,false,2);progress.update({0,0},0,8.1,false,2);
  require(progress.mode==1 && progress.attempts==1,"Stall must trigger bounded backoff when rear is clear");
  progress.update({-.2,0},0,10,false,2);require(progress.mode==0,"Backoff must end and replan");
  progress.update({-.2,0},0,16.1,false,2);
  require(progress.mode==1 && progress.attempts==2,"Second bounded retry");
  progress.update({-.4,0},0,18,false,2);progress.update({-.4,0},0,24.1,false,2);
  require(progress.mode==2 && progress.attempts==2,"Recovery retry limit must latch a stop");
  sar::ProgressMonitor unsafe;unsafe.update({0,0},0,2,false,.4);unsafe.update({0,0},0,8.1,false,.4);
  require(unsafe.mode==2,"Recovery must not reverse into a rear obstacle");
  sar::Navigator surface;
  surface.measured_terrain=true;
  const int rib=surface.cell({.05,.05});
  surface.terrain[rib]=surface.terrain[rib+1]=sar::Navigator::Raised;
  require(surface.terrain_blocked(rib),"A raised return without known shoulders must remain blocked");
  surface.terrain[rib-2*surface.nx]=surface.terrain[rib+surface.nx]=sar::Navigator::Level;
  require(surface.ridge_axis(rib)==true&&!surface.terrain_blocked(rib),
          "A narrow supported rib should admit a legged route along its axis");
  surface.wheeled=true;
  require(surface.terrain_blocked(rib),"A supported rib must still block the wheeled profile");
  sar::LeggedMotion motion;
  const std::array<float,3> slow{.05f,0,0},stop{};
  sar::MotionFeedback feedback{2,0,0,0,0,0,true,true,false};
  require(motion.apply(slow,feedback)==slow,"A slow request must be passed through before progress is measured");
  feedback.time=3.4;
  require(motion.apply(slow,feedback)[0]>.16f,"Stalled low speed should trigger a bounded gait pulse");
  feedback.translation_clear=false;
  require(motion.apply(slow,feedback)==slow,"An unverified forward path must cancel the pulse");
  require(motion.apply(stop,feedback)==stop,"An explicit stop must never become a recovery command");
  sar::Navigator aisle;
  std::fill(aisle.odds.begin(),aisle.odds.end(),-4);
  const std::vector<sar::FleetPeer> idle_peer{{"idle",{{1.12,0},0,"team_idle"},{}}};
  sar::FleetTraffic intermittent(1.0);
  bool replanned=false;
  for(int i=0;i<19;++i){
    const double t=2.+i*.4;
    const auto detour=intermittent.step(aisle,{0,0},0,"searcher",idle_peer,true,2.,t,{.18f,0,0});
    if(detour&&std::string_view(detour->state)=="traffic_replan"){replanned=true;break;}
    intermittent.step(aisle,{0,0},0,"searcher",idle_peer,true,2.,t+.1,{});
  }
  require(replanned,"Repeated interruptions without movement must release the route and replan");
  sar::NearWallSweep corner;
  corner.obstacles={{.16,.29},{.20,.29},{.23,.29}};
  require(!corner.permits({0,0},.62,{.20f,0,.31f}),
          "A close oblique obstacle must block the forward-turn sweep");
  require(corner.permits({0,0},.62,{-.20f,0,0}),
          "A guarded move away from the obstacle must stay available");
  corner.obstacles={{.12,.275},{.24,.275},{.12,-.275},{.24,-.275}};
  require(corner.permits({0,0},0,{.18f,0,0}),
          "Straight motion with support inside the corridor must remain available");
  sar::Navigator corridor;
  corridor.footprint=.20;
  std::fill(corridor.odds.begin(),corridor.odds.end(),-6);
  sar::NearWallSweep corner_entry;
  for(int i=0;i<55;++i){
    const double x=-2.21+i*.025;
    corner_entry.obstacles.push_back({x,.46});
    if(x>=-1.89)corner_entry.obstacles.push_back({x,1.07});
    corridor.path.push_back({-2.15+.10*i,.85});
  }
  const sar::XY stopped{-2.238,.8995};
  const double incoming=-.216;
  require(!corner_entry.permits(stopped,incoming,{.199f,0,.134f}),
          "The original steering arc must intersect the observed corner envelope");
  sar::LocalCorridor local;
  const auto reconnect=local.reconnect(corridor,corner_entry,stopped,incoming,1.1,1.9);
  require(reconnect&&(*reconnect)[0]>0&&corner_entry.permits(stopped,incoming,*reconnect),
          "A safe short sequence must provide an executable initial action at the corner");
  const auto from_inside=local.reconnect(corridor,corner_entry,{-1.28,.77},0,1.1,1.9);
  require(from_inside&&(*from_inside)[0]>0,
          "Retaining a global path must not pull the robot back toward its first waypoint");
  std::cout<<"PASS: footprint A*, detour, no-route stop, proximity stop, ray clearing, goal latch\n";
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
