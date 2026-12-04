#pragma once

#include "near_wall_sweep.hpp"

namespace sar {
// A short pose search around a known global path. Only the first primitive
// is issued. New observations and the normal traffic guard are checked again.
class LocalCorridor {
 public:
  using Command=std::array<float,3>;

  static bool continue_safe(const Navigator& nav,const NearWallSweep& sweep,XY p,double yaw,
                            double front,double rear,const Command& move){
    return !sweep.obstacles.empty()&&range_safe(nav,move,front,rear)&&safe(nav,sweep,{p,yaw},move);
  }
  static bool observed_corridor(const Navigator& nav,const NearWallSweep& sweep,XY p){
    if(nav.path.empty())return false;
    const size_t target=lookahead(nav.path,p);
    const auto guide=nav.path[target],before=target>0?nav.path[target-1]:p;
    return centre_in_corridor(nav,sweep,p,guide,std::atan2(guide.y-before.y,guide.x-before.x)).has_value();
  }

  std::optional<Command> reconnect(const Navigator& nav,const NearWallSweep& sweep,XY p,double yaw,
                                  double front,double rear) const {
    if(nav.path.empty()||sweep.obstacles.empty())return {};
    const int origin=nav.cell(p);
    if(origin<0)return {};
    const auto& path=nav.path;
    const size_t target=lookahead(path,p);
    XY guide=path[target];
    const XY before=target>0?path[target-1]:p;
    const double bearing=std::atan2(guide.y-before.y,guide.x-before.x);
    guide=centre_in_corridor(nav,sweep,p,guide,bearing).value_or(guide);
    constexpr double duration=.60;
    constexpr std::array<Command,13> moves{{
        {.18f,0,0},{-.18f,0,0},{0,.15f,0},{0,-.15f,0},
        {.15f,.095f,0},{.15f,-.095f,0},{.16f,0,.24f},{.16f,0,-.24f},
        {0,0,.28f},{0,0,-.28f},{0,.15f,.21f},{0,-.15f,-.21f},{-.15f,0,.21f}}};
    struct Node {NearWallSweep::Pose pose; Command first; double value;};
    std::vector<Node> beam{{{p,yaw},{},0.}};
    const double start_cost=cost(sweep,{p,yaw},guide,bearing);
    std::optional<Node> best;
    for(int depth=0;depth<6;++depth){
      std::vector<Node> next;
      for(const auto& node:beam)for(const auto& move:moves){
        if(depth==0&&!range_safe(nav,move,front,rear))continue;
        const auto advanced=NearWallSweep::advance(node.pose.position,node.pose.yaw,move,duration);
        if(!safe(nav,sweep,node.pose,move))continue;
        const double value=cost(sweep,advanced,guide,bearing)+.013*(depth+1);
        Node candidate{advanced,depth==0?move:node.first,value};
        if(!best||value<best->value)best=candidate;
        next.push_back(candidate);
      }
      std::sort(next.begin(),next.end(),[](const Node& a,const Node& b){return a.value<b.value;});
      beam.clear();
      for(const auto& candidate:next){
        if(std::any_of(beam.begin(),beam.end(),[&](const Node& accepted){
          return distance(accepted.pose.position,candidate.pose.position)<.045 &&
                 std::abs(wrap(accepted.pose.yaw-candidate.pose.yaw))<.13;
        })) continue;
        beam.push_back(candidate);
        if(beam.size()==18)break;
      }
      if(beam.empty())break;
    }
    if(!best||best->value>=start_cost-.035)return {};
    return best->first;
  }

 private:
  static bool range_safe(const Navigator& nav,const Command& move,double front,double rear){
    return !(move[0]>0&&front<nav.stop_range)&&!(move[0]<0&&rear<.55);
  }
  static std::optional<XY> centre_in_corridor(const Navigator& nav,const NearWallSweep& sweep,XY p,XY guide,double yaw){
    struct Side {double first=1.,last=0.,near=1.;};
    std::array<Side,2> side{};
    const double c=std::cos(yaw),s=std::sin(yaw);
    for(const auto point:sweep.obstacles){
      const double dx=point.x-p.x,dy=point.y-p.y;
      const double along=c*dx+s*dy,across=-s*dx+c*dy;
      if(along<.04||along>.76||std::abs(across)<.10||std::abs(across)>.65)continue;
      auto& edge=side[across>0];
      edge.first=std::min(edge.first,along);
      edge.last=std::max(edge.last,along);
      edge.near=std::min(edge.near,std::abs(across));
    }
    const double width=side[0].near+side[1].near;
    if(width<.48||width>.85||side[0].last-side[0].first<.17||side[1].last-side[1].first<.17)
      return {};
    const double across=(side[1].near-side[0].near)*.5;
    const double along=c*(guide.x-p.x)+s*(guide.y-p.y);
    const XY centre{p.x+c*along-s*across,p.y+s*along+c*across};
    const int cell=nav.cell(centre);
    return cell>=0&&nav.odds[cell]<0&&nav.clearance[cell]>=nav.footprint?std::optional(centre):std::nullopt;
  }
  static size_t lookahead(const std::vector<XY>& path,XY p){
    // The global path is retained while the clearance controller owns
    // motion. Anchor the look-ahead at the nearest point on its local prefix.
    size_t target=0;
    double nearest=distance(p,path.front()),prefix=0.;
    for(size_t i=1;i<path.size();++i){
      prefix+=distance(path[i-1],path[i]);
      if(prefix>2.5)break;
      const double gap=distance(p,path[i]);
      if(gap<nearest){nearest=gap;target=i;}
    }
    double length=nearest;
    while(target+1<path.size()&&length<.60){
      length+=distance(path[target],path[target+1]);
      ++target;
    }
    return target;
  }
  static double cost(const NearWallSweep& sweep,NearWallSweep::Pose pose,XY guide,double heading){
    const double margin=sweep.clearance(pose.position,pose.yaw);
    return distance(pose.position,guide)+.15*std::abs(wrap(pose.yaw-heading))+
           .24*std::max(0.,1.50-margin);
  }
  static bool safe(const Navigator& nav,const NearWallSweep& sweep,NearWallSweep::Pose pose,
                   const Command& move){
    if(!sweep.permits(pose.position,pose.yaw,move))return false;
    for(double elapsed:{.20,.40,.60}){
      const auto next=NearWallSweep::advance(pose.position,pose.yaw,move,elapsed);
      const int c=nav.cell(next.position);
      if(c<0||nav.odds[c]>=0||nav.clearance[c]+1e-6<nav.footprint)return false;
      for(const auto peer:nav.dynamic_peers){
        const double d=distance(next.position,peer);
        if(d<.94||(d<1.19&&d<distance(pose.position,peer)-.005))return false;
      }
    }
    return true;
  }
};
}
