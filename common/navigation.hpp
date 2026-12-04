#pragma once
// Online lidar map and footprint-aware A*. No world nodes/obstacle list are used.
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <optional>
#include <queue>
#include <vector>
namespace sar {
struct XY { double x=0,y=0; };
inline double distance(XY a,XY b){return std::hypot(a.x-b.x,a.y-b.y);}
inline double wrap(double a){return std::atan2(std::sin(a),std::cos(a));}
// Bounded recovery uses measured progress, never a scripted world route.
struct ProgressMonitor {
  XY anchor{}; double last_time=0,anchor_yaw=0,until=0; int mode=0,attempts=0;
  void update(XY p,double yaw,double t,bool arrived,double rear) {
    if(arrived){mode=0;return;}
    if(mode==2)return;
    if(mode==1){
      if(t<until)return;
      mode=0;anchor=p;anchor_yaw=yaw;last_time=t;return;
    }
    if(last_time==0 || distance(p,anchor)>.08 || std::abs(wrap(yaw-anchor_yaw))>.35){anchor=p;anchor_yaw=yaw;last_time=t;}
    if(t-last_time>6.){
      if(attempts<2 && rear>.70){++attempts;mode=1;until=t+1.6;}
      else mode=2;
    }
  }
};
class Navigator {
 public:
  static constexpr double res=.1,xmin=-6.6,ymin=-3.3;
  static constexpr int nx=136,ny=84,count=nx*ny;
  XY goal{6.05,3.35};
  std::vector<int> odds=std::vector<int>(count,0);
  std::vector<double> clearance=std::vector<double>(count,5.);
  std::vector<double> heights=std::vector<double>(count,-1.);
  std::vector<XY> path;
  std::vector<int> expanded;
  int scans=0,plans=0,blocked=0; bool arrived=false;
  double nearest=9.;
  bool known_only=false;
  double footprint=.36;
  double cruise=.20, turn_limit=.35, stop_range=.50;
  bool wheeled=false;
  bool measured_terrain=false;
  bool ridge_on_route=false;
  double ridge_lateral_error=0.;
  enum Surface { Unknown, Level, Low, Uneven, Raised };
  static Surface observed_surface(double height){
    if(height<=.017)return Level;
    if(height<=.020)return Low;
    if(height<=.060)return Uneven;
    return Raised;
  }
  std::optional<XY> dynamic_peer;
  std::vector<XY> dynamic_peers;
  std::vector<XY> recovery_peers;
  std::vector<int> terrain=std::vector<int>(count,0);
  int cell(XY p) const {int x=int(std::floor((p.x-xmin)/res)),y=int(std::floor((p.y-ymin)/res));return x<0||x>=nx||y<0||y>=ny?-1:y*nx+x;}
  XY centre(int c) const {return {xmin+(c%nx+.5)*res,ymin+(c/nx+.5)*res};}
  void ray(XY a,XY b,bool hit){
    double d=distance(a,b);int n=std::max(1,int(d/(res*.4)));
    int previous=-1;
    for(int i=0;i<=n;++i){int c=cell({a.x+(b.x-a.x)*i/n,a.y+(b.y-a.y)*i/n});
      if(c<0||c==previous)continue;
      previous=c;
      // Leave a small endpoint band to avoid clearing a wall with its adjacent beam.
      if(i<n-2)odds[c]=std::max(-6,odds[c]-1);
    }
    int c=cell(b);if(hit&&c>=0)odds[c]=std::min(12,odds[c]+4);
  }
  std::optional<bool> ridge_axis(int c) const {
    const int x=c%nx,y=c/nx;
    const auto ground=[&](int px,int py){
      if(px<0||px>=nx||py<0||py>=ny)return false;
      const int n=py*nx+px;
      return terrain[n]>=Level&&terrain[n]<=Low&&odds[n]<2;
    };
    const auto ridge=[&](int px,int py){
      return px>=0&&px<nx&&py>=0&&py<ny&&terrain[py*nx+px]==Raised;
    };
    // The wide raised surfaces are conservative obstacles. Admit a narrow rib
    // only with continuity along it and independent low returns on both sides.
    for(const bool horizontal:{true,false}){
      auto check=[&](const auto& probe,int longitudinal,int transverse){
        return horizontal?probe(x+longitudinal,y+transverse):probe(x+transverse,y+longitudinal);
      };
      if(!check(ridge,-1,0)&&!check(ridge,1,0))continue;
      bool left=false,right=false;
      for(int along=-3;along<=3;++along)for(int across:{1,2}){
        left|=check(ground,along,-across);
        right|=check(ground,along,across);
      }
      if(left&&right)return horizontal;
    }
    return {};
  }
  bool terrain_blocked(int c) const {
    if(!measured_terrain)return wheeled&&terrain[c];
    if(wheeled)return terrain[c]>=Uneven;
    return terrain[c]==Raised&&!ridge_axis(c).has_value();
  }
  double terrain_cost(int c) const {
    if(!measured_terrain)return 1.;
    return terrain[c]==Raised?1.9:terrain[c]==Uneven?1.45:terrain[c]==Low?1.15:1.;
  }
  void inflate(){
    std::fill(clearance.begin(),clearance.end(),2.);
    for(int c=0;c<count;++c)if(odds[c]>=2 || terrain_blocked(c)){
      for(int dy=-9;dy<=9;++dy)for(int dx=-9;dx<=9;++dx){
        int x=c%nx+dx,y=c/nx+dy;if(x<0||x>=nx||y<0||y>=ny)continue;
        clearance[y*nx+x]=std::min(clearance[y*nx+x],std::hypot(dx,dy)*res);
      }
    }
    if(dynamic_peer){
      for(int c=0;c<count;++c){
        const double d=distance(centre(c),*dynamic_peer);
        if(d<1.2)clearance[c]=std::min(clearance[c],std::max(0.,d-.45));
      }
    }
    for(XY peer:dynamic_peers){
      int n=cell(peer);
      if(n<0)continue;
      for(int dy=-12;dy<=12;++dy)for(int dx=-12;dx<=12;++dx){
        int x=n%nx+dx,y=n/nx+dy;
        if(x<0||x>=nx||y<0||y>=ny)continue;
        int c=y*nx+x;
        double d=distance(centre(c),peer);
        if(d<1.2)clearance[c]=std::min(clearance[c],std::max(0.,d-(wheeled?.62:.45)));
      }
    }
    for(XY peer:recovery_peers){
      const int n=cell(peer);
      if(n<0)continue;
      for(int dy=-18;dy<=18;++dy)for(int dx=-18;dx<=18;++dx){
        const int x=n%nx+dx,y=n/nx+dy;
        if(x<0||x>=nx||y<0||y>=ny)continue;
        const int c=y*nx+x;
        const double d=distance(centre(c),peer);
        if(d<1.82)clearance[c]=std::min(clearance[c],std::max(0.,d-1.44));
      }
    }
  }
  bool plan(XY p){
    ++plans;inflate();path.clear();expanded.clear();int start=cell(p),end=cell(goal);
    if(start<0||end<0)return false;
    if(clearance[end]<footprint){
      int candidate=-1;double closest=.18;
      for(int c=0;c<count;++c)if(clearance[c]>=footprint && distance(centre(c),goal)<closest){candidate=c;closest=distance(centre(c),goal);}
      if(candidate<0){++blocked;return false;}end=candidate;
    }
    const double inf=std::numeric_limits<double>::infinity();
    std::vector<double> g(count,inf);std::vector<int> parent(count,-1);
    using Item=std::pair<double,int>;std::priority_queue<Item,std::vector<Item>,std::greater<Item>> q;
    g[start]=0;q.push({0,start});std::vector<bool> closed(count,false);
    while(!q.empty()){
      int c=q.top().second;q.pop();if(closed[c])continue;closed[c]=true;expanded.push_back(c);
      if(c==end)break;
      for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
        if(!dx&&!dy)continue;
        int x=c%nx+dx,y=c/nx+dy;
        if(x<0||x>=nx||y<0||y>=ny)continue;
        int n=y*nx+x;if(clearance[n]<footprint || (known_only&&odds[n]>=0))continue;
        if(dx&&dy&&(clearance[c+dx]<footprint||clearance[c+dy*nx]<footprint || (known_only&&(odds[c+dx]>=0||odds[c+dy*nx]>=0))))continue;
        double step=std::hypot(dx,dy)*terrain_cost(n)*(1.+.12/std::max(.05,clearance[n]-.30)+(odds[n]==0?.15:0));
        if(g[c]+step<g[n]){g[n]=g[c]+step;parent[n]=c;q.push({g[n]+distance(centre(n),goal)/res,n});}
      }
    }
    if(!closed[end]){++blocked;return false;}
    for(int c=end;c!=start;c=parent[c]){if(c<0){path.clear();return false;}path.push_back(centre(c));}
    std::reverse(path.begin(),path.end());return true;
  }
  bool visible(XY a,XY b,bool observed_only=false) const {
    int n=std::max(1,int(distance(a,b)/(.04)));
    for(int i=1;i<=n;++i){int c=cell({a.x+(b.x-a.x)*i/n,a.y+(b.y-a.y)*i/n});if(c<0||clearance[c]<footprint||(observed_only&&odds[c]>=0))return false;}
    return true;
  }
  std::optional<std::array<float,3>> ridge_command(XY p,double yaw,double front) {
    if(!measured_terrain||wheeled)return {};
    for(size_t i=0;i<path.size();++i){
      const XY point=path[i];
      if(distance(p,point)>.75)break;
      const int cell_id=cell(point);
      if(cell_id<0||terrain[cell_id]!=Raised)continue;
      const auto axis=ridge_axis(cell_id);
      if(!axis)continue;
      const XY forward=path[std::min(i+4,path.size()-1)];
      const bool horizontal=*axis;
      const double advance=horizontal?forward.x-p.x:forward.y-p.y;
      const double sign=std::copysign(1.,advance);
      const int transverse=horizontal?nx:1;
      double centreline=horizontal?point.y:point.x;
      for(int side:{1,-1}){
        const int mate=cell_id+side*transverse;
        if(mate>=0&&mate<count&&terrain[mate]==Raised&&ridge_axis(mate)==axis){
          centreline+=.05*side;
          break;
        }
      }
      const double offset=(horizontal?p.y:p.x)-centreline;
      ridge_lateral_error=horizontal?sign*offset:-sign*offset;
      constexpr double pi=3.141592653589793;
      const double base=horizontal?(sign>0?0.:pi):sign*pi/2;
      const double correction=std::clamp((horizontal?-1.:1.)*sign*offset,-.13,.13);
      const double angle=wrap(base+correction-yaw);
      if(std::abs(angle)>.20)
        return std::array<float,3>{0,0,float(std::clamp(angle*1.55,-.32,.32))};
      float speed=front<stop_range?0.f:.18f;
      if(front<stop_range+.30)speed=std::min(speed,float(std::max(0.,front-stop_range)*.4));
      ridge_on_route=true;
      return std::array<float,3>{speed,0,float(std::clamp(angle*1.4,-.11,.11))};
    }
    return {};
  }
  std::array<float,3> command(XY p,double yaw,double front,bool observed_only=false){
    ridge_on_route=false;
    if(arrived||distance(p,goal)<.18){arrived=true;return {};}
    if(path.empty())return {};
    if(auto centred=ridge_command(p,yaw,front))return *centred;
    XY target=path.front();
    for(auto point:path){if(distance(p,point)>.48)break;if(visible(p,point,observed_only))target=point;}
    double angle=wrap(std::atan2(target.y-p.y,target.x-p.x)-yaw);
    float turn=float(std::clamp(angle*1.5,-turn_limit,turn_limit));
    float speed=std::abs(angle)>.65?0.f:float(cruise*std::max(0.,std::cos(angle)));
    if(front<stop_range)speed=0.;
    else if(front<stop_range+.30)speed=std::min(speed,float((front-stop_range)*.4));
    return {speed,0,turn};
  }
  void save(const std::string& folder) const {
    std::ofstream f(folder+"/occupancy.csv");f<<"x,y,log_odds,clearance,max_observed_height";
    if(measured_terrain)f<<",surface";
    f<<'\n';
    for(int c=0;c<count;++c)if(odds[c] || heights[c]>=0){
      auto p=centre(c);f<<p.x<<','<<p.y<<','<<odds[c]<<','<<clearance[c]<<','<<heights[c];
      if(measured_terrain)f<<','<<terrain[c];
      f<<'\n';
    }
  }
};
}
