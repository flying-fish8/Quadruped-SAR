#pragma once
// Read-only visualization of controller-owned sensor/map/planner state.
#include "navigation.hpp"
#include "rescue.hpp"
#include "team_radio.hpp"
#include <webots/display.h>
#include <webots/plugins/robot_window/robot_wwi.h>
#include <filesystem>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <string>
namespace sar {
struct ScanMark { double x,y; bool obstacle; };
struct VictimView {
  struct Mark {
    XY position;
    int id;
    bool confirmed, peer, remote_only=false, reacquiring=false;
  };
  std::vector<Mark> marks;
  int local_confirmed=0, team_confirmed=0;

  explicit VictimView(const Rescue& rescue) {
    // Prefer confirmed observations over pending tracks and local coordinates over radio estimates.
    const auto already_marked=[&](XY point){
      return std::any_of(marks.begin(),marks.end(),[&](const Mark& mark){
        return mark.confirmed&&distance(mark.position,point)<.60;
      });
    };
    for(const auto& v:rescue.victims)if(v.confirmed){
      ++local_confirmed;
      if(!already_marked(v.position))marks.push_back({v.position,v.id,true,false});
    }
    for(XY point:rescue.peer_confirmed)
      if(!already_marked(point))marks.push_back({point,0,true,true});
    team_confirmed=int(marks.size());
    for(const auto& v:rescue.victims)
      if(v.sightings>=3&&!v.confirmed&&!already_marked(v.position))
        marks.push_back({v.position,v.id,false,false,v.remote_only,v.reacquiring});
  }

  void write(std::ostream& out) const {
    out<<"{\"local_confirmed\":"<<local_confirmed<<",\"team_confirmed\":"<<team_confirmed<<",\"marks\":[";
    bool first=true;
    for(const auto& mark:marks){
      if(!first)out<<',';
      first=false;
      out<<"{\"id\":"<<mark.id<<",\"x\":"<<mark.position.x<<",\"y\":"<<mark.position.y
         <<",\"confirmed\":"<<(mark.confirmed?"true":"false")<<",\"peer\":"<<(mark.peer?"true":"false")
         <<",\"remote_only\":"<<(mark.remote_only?"true":"false")<<",\"reacquiring\":"<<(mark.reacquiring?"true":"false")<<'}';
    }
    out<<"]}";
  }
};
class NavigationView {
 public:
  WbDeviceTag display=0;
  const Rescue* rescue=nullptr;
  const TeamRadio* radio=nullptr;
  std::string camera_json;
  std::string skill, skill_reason;
  bool operator_enabled=false, operator_link=false, operator_skill=false;
  std::string folder;
  std::vector<XY> trail;
  std::vector<ScanMark> scan;
  XY scan_origin{};
  unsigned frames=0;
  std::ofstream log;
  bool snapshot[3]{false,false,false};
  bool found_snapshot=false,complete_snapshot=false;
  int confirmed_snapshots=0,team_confirmed_snapshots=0;
  static constexpr int width=720,height=470;
  static constexpr double left=0.,bottom=2.2,scale=100.;
  double view_left()const{return rescue?-9.48:left;}
  double view_bottom()const{return rescue?-3.3:bottom;}
  double view_scale()const{return rescue?35.1:scale;}
  int px(double x)const{return int(20+(x-view_left())*view_scale());}
  int py(double y)const{return int(420-(y-view_bottom())*view_scale());}
  bool inside(int x,int y)const{return x>=20&&x<700&&y>=125&&y<=420;}
  void init(WbDeviceTag tag,const std::string& directory){
    folder=directory;
    if(tag){
      if(wb_display_get_width(tag)>=width&&wb_display_get_height(tag)>=height){
        display=tag;
        wb_display_set_color(display,0x0f172a);
        wb_display_fill_rectangle(display,0,0,wb_display_get_width(tag),wb_display_get_height(tag));
        wb_display_set_font(display,"Arial",16,true);
        text("QUADRUPED-SAR / waiting for navigation sensors",20,16,0xe5edf5);
      }else std::cerr<<"[Navigation] Display must be at least "<<width<<'x'<<height
                    <<"; browser telemetry is still available.\n";
    }
    if(!folder.empty()){
      for(const auto& stem:{"live","view-early","view-middle","view-late"}){
        std::filesystem::remove(folder+"/"+stem+".json");
        if(std::string(stem)!="live")std::filesystem::remove(folder+"/"+stem+".png");
      }
      log.open(folder+"/visualization.csv");log<<"frame,time,state,scan_points,known_cells,expanded_cells,path_points,trail_points\n";}
  }
  void line(XY a,XY b,int color){
    if(!display)return;
    const int x1=px(a.x),y1=py(a.y),x2=px(b.x),y2=py(b.y);
    if(inside(x1,y1)&&inside(x2,y2)){wb_display_set_color(display,color);wb_display_draw_line(display,x1,y1,x2,y2);}
  }
  void text(const std::string& s,int x,int y,int color=0xcbd5e1){wb_display_set_color(display,color);wb_display_draw_text(display,s.c_str(),x,y);}
  void save_display(const std::string& path) const {
    if(!display)return;
    if(auto image=wb_display_image_copy(display,0,0,width,height)){
      wb_display_image_save(display,image,path.c_str());
      wb_display_image_delete(display,image);
    }
  }
  std::string publish(const Navigator& nav,XY pose,double z,double yaw,double t,
                      const std::array<float,3>& command,const std::string& state,int recoveries){
    ++frames;
    if(trail.empty()||distance(trail.back(),pose)>.015)trail.push_back(pose);
    if(trail.size()>4000)trail.erase(trail.begin());
    int known=0;std::string grid;grid.reserve(Navigator::count);
    for(int v:nav.odds){known+=v!=0;grid+=v>=2?'2':v<0?'1':v==0?'0':'3';}
    std::ostringstream j;j<<std::fixed<<std::setprecision(4);
    j<<"{\"schema\":1,\"frame\":"<<frames<<",\"time\":"<<t<<",\"state\":\""<<state
     <<"\",\"pose\":["<<pose.x<<','<<pose.y<<','<<z<<','<<yaw<<"],\"goal\":["<<nav.goal.x<<','<<nav.goal.y
     <<"],\"command\":["<<command[0]<<','<<command[1]<<','<<command[2]<<"],\"scans\":"<<nav.scans<<",\"plans\":"<<nav.plans
     <<",\"recoveries\":"<<recoveries<<",\"known\":"<<known<<",\"map\":{\"nx\":"<<Navigator::nx<<",\"ny\":"<<Navigator::ny
     <<",\"xmin\":"<<Navigator::xmin<<",\"ymin\":"<<Navigator::ymin<<",\"resolution\":"<<Navigator::res<<",\"grid\":\""<<grid<<"\"},\"inflated\":[";
    bool first=true;for(int c=0;c<Navigator::count;++c)if(nav.clearance[c]<nav.footprint){if(!first)j<<',';first=false;j<<c;}
    j<<"],\"expanded\":[";first=true;for(int c:nav.expanded){if(!first)j<<',';first=false;j<<c;}
    auto points=[&](const char* name,const std::vector<XY>& points){j<<"],\""<<name<<"\":[";bool f=true;for(auto p:points){if(!f)j<<',';f=false;j<<'['<<p.x<<','<<p.y<<']';}};
    points("path",nav.path);points("trajectory",trail);j<<"],\"scan_origin\":["<<scan_origin.x<<','<<scan_origin.y<<"],\"scan\":[";first=true;
    for(auto p:scan){if(!first)j<<',';first=false;j<<'['<<p.x<<','<<p.y<<','<<(p.obstacle?1:0)<<']';}
    j<<"]";
    if(!skill.empty())j<<",\"skill\":{\"state\":\""<<skill<<"\",\"reason\":\""<<skill_reason<<"\"}";
    if(operator_enabled)j<<",\"operator\":{\"type\":\""<<(nav.wheeled?"wheeled":"legged")
       <<"\",\"link\":"<<(operator_link?"true":"false")
       <<",\"paw_enabled\":"<<(operator_skill?"true":"false")<<'}';
    std::optional<VictimView> victims;
    if(rescue){
      victims.emplace(*rescue);
      j<<",\"rescue\":"<<rescue->json()<<",\"victim_view\":";
      victims->write(j);
    }
    if(nav.wheeled||(rescue&&rescue->fleet)){
      j<<",\"terrain\":[";
      bool first_terrain=true;
      for(int c=0;c<Navigator::count;++c)if(nav.terrain[c]>=(nav.measured_terrain?Navigator::Low:1)){
        if(!first_terrain)j<<',';
        first_terrain=false;j<<c;
      }
      j<<']';
    }
    if(!camera_json.empty())j<<",\"camera\":\""<<camera_json<<"\"";
    if(radio)radio->write_view(j,t,rescue);
    j<<"}";const std::string json=j.str();
    // WWWI consumers are optional: a browser or window cannot issue motion commands.
    wb_robot_wwi_send_text(json.c_str());
    if(!folder.empty()){
      std::ofstream f(folder+"/live.json.tmp");f<<json;f.close();
      std::filesystem::rename(folder+"/live.json.tmp",folder+"/live.json");
      if(log)log<<frames<<','<<t<<','<<state<<','<<scan.size()<<','<<known<<','<<nav.expanded.size()<<','<<nav.path.size()<<','<<trail.size()<<std::endl;
    }
    if(display)draw(nav,pose,yaw,t,command,state,recoveries,known,victims);
    const double times[3]{3.,15.,30.};const char* names[3]{"early","middle","late"};
    for(int i=0;i<3;++i)if(!snapshot[i]&&t>=times[i]&&!folder.empty()){
      std::ofstream(folder+"/view-"+names[i]+".json")<<json;
      save_display(folder+"/view-"+names[i]+".png");
      snapshot[i]=true;
    }
    if(victims&&!folder.empty()){
      auto save=[&](const std::string& stem){
        std::ofstream(folder+"/"+stem+".json")<<json;
        save_display(folder+"/"+stem+".png");
      };
      if(!found_snapshot&&std::any_of(rescue->victims.begin(),rescue->victims.end(),[](const auto& v){return v.sightings>=3;})){
        save("view-discovery");found_snapshot=true;
      }
      if(victims->local_confirmed>confirmed_snapshots){
        confirmed_snapshots=victims->local_confirmed;
        save("view-confirmed-"+std::to_string(confirmed_snapshots));
      }
      if(rescue->cooperative&&victims->team_confirmed>team_confirmed_snapshots){
        team_confirmed_snapshots=victims->team_confirmed;
        save("view-team-confirmed-"+std::to_string(team_confirmed_snapshots));
      }
      if(rescue->finished&&!complete_snapshot){save("view-complete");complete_snapshot=true;}
    }
    return json;
  }
  void draw(const Navigator& nav,XY p,double yaw,double t,const std::array<float,3>& cmd,const std::string& state,int retries,int known,
            const std::optional<VictimView>& victims){
    wb_display_set_color(display,0x0f172a);wb_display_fill_rectangle(display,0,0,width,height);
    wb_display_set_font(display,"Arial",16,true);
    text("QUADRUPED-SAR / LIVE NAVIGATION",20,15,0xf1f5f9);
    std::ostringstream a;a<<std::fixed<<std::setprecision(1)<<t<<" s    "<<state<<"    goal "<<distance(p,nav.goal)<<" m    retries "<<retries;text(a.str(),20,44,0x67e8f9);
    std::ostringstream b;b<<"GPS/IMU | lidar "<<nav.scans<<" | A* "<<nav.plans<<" | expanded "<<nav.expanded.size()<<" | known "<<known;text(b.str(),20,72);
    std::ostringstream c;c<<std::fixed<<std::setprecision(2)<<"x "<<p.x<<"  y "<<p.y<<"  yaw "<<yaw;
    if(skill.empty() || skill=="gait")c<<" | cmd "<<cmd[0]<<" m/s "<<cmd[2]<<" rad/s";
    else c<<" | "<<skill<<" / "<<skill_reason;
    text(c.str(),20,98);
    // Only the map rectangle is pasted, leaving text and legend untouched.
    const int mw=680,mh=295;
    std::vector<unsigned char> pixels(mw*mh*3);
    for(int y=0;y<mh;++y)for(int x=0;x<mw;++x){
      XY world{view_left()+x/view_scale(),view_bottom()+(295-y)/view_scale()};int cell=nav.cell(world);int color=0x293548;
      if(cell>=0){int v=nav.odds[cell];color=v>=2?0x050c17:v<0?0xdde7ec:0x293548;
        if(rescue&&v<0&&rescue->covered[cell])color=0xc0e5d7;
        if(nav.clearance[cell]<nav.footprint&&v<2)color=0xb88d54;}
      auto k=(y*mw+x)*3;pixels[k]=(color>>16)&255;pixels[k+1]=(color>>8)&255;pixels[k+2]=color&255;
    }
    for(int cell:nav.expanded){auto q=nav.centre(cell);int x=px(q.x)-20,y=py(q.y)-125;if(x>=0&&x<mw&&y>=0&&y<mh&&nav.odds[cell]<2&&nav.clearance[cell]>=nav.footprint){for(int oy=-4;oy<=4;++oy)for(int ox=-4;ox<=4;++ox){int xx=x+ox,yy=y+oy;if(xx<0||xx>=mw||yy<0||yy>=mh)continue;auto k=(yy*mw+xx)*3;pixels[k]=100;pixels[k+1]=165;pixels[k+2]=215;}}}
    if(auto image=wb_display_image_new(display,mw,mh,pixels.data(),WB_IMAGE_RGB)){
      wb_display_image_paste(display,image,20,125,false);
      wb_display_image_delete(display,image);
    }else text("Map texture unavailable - see browser navigation view",20,155,0xfbbf24);
    for(size_t i=0;i<scan.size();++i){auto q=scan[i];int x=px(q.x),y=py(q.y);if(!inside(x,y))continue;
      if(i%12==0)line(scan_origin,{q.x,q.y},0x3c6572);
      wb_display_set_color(display,q.obstacle?0x06b6d4:0x5b9c91);wb_display_fill_oval(display,x,y,1,1);}
    for(size_t i=1;i<trail.size();++i){line(trail[i-1],trail[i],0xfb7185);line({trail[i-1].x,trail[i-1].y+.01},{trail[i].x,trail[i].y+.01},0xfb7185);}
    for(size_t i=1;i<nav.path.size();++i){line({nav.path[i-1].x,nav.path[i-1].y-.01},{nav.path[i].x,nav.path[i].y-.01},0x72500b);line(nav.path[i-1],nav.path[i],0xfacc15);line({nav.path[i-1].x,nav.path[i-1].y+.01},{nav.path[i].x,nav.path[i].y+.01},0xfacc15);}
    int gx=px(nav.goal.x),gy=py(nav.goal.y);wb_display_set_color(display,0x34d399);wb_display_draw_oval(display,gx,gy,10,10);wb_display_draw_line(display,gx-13,gy,gx+13,gy);wb_display_draw_line(display,gx,gy-13,gx,gy+13);
    if(victims){
      for(int c:rescue->frontiers){auto q=nav.centre(c);int xx=px(q.x),yy=py(q.y);if(inside(xx,yy)){wb_display_set_color(display,0xa78bfa);wb_display_fill_rectangle(display,xx-2,yy-2,4,4);}}
      for(const auto& mark:victims->marks){
        int x=px(mark.position.x),y=py(mark.position.y);
        if(!inside(x,y))continue;
        wb_display_set_color(display,mark.confirmed?0x73e0bc:0xf5b65e);
        wb_display_fill_oval(display,x,y,mark.confirmed?14:8,mark.confirmed?14:8);
        if(mark.confirmed){
          wb_display_set_color(display,0x172a38);
          wb_display_draw_line(display,x-3,y,x-1,y+3);
          wb_display_draw_line(display,x-1,y+3,x+4,y-3);
        }
        text(mark.peer?"R":"V"+std::to_string(mark.id),x+9,y-8);
      }
    }
    int x=px(p.x),y=py(p.y);wb_display_set_color(display,0xffffff);wb_display_fill_oval(display,x,y,6,6);line(p,{p.x+.24*std::cos(yaw),p.y+.24*std::sin(yaw)},0xffffff);
    wb_display_set_font(display,"Arial",12,true);
    if(victims){
      text("SEARCH "+rescue->state+" | coverage "+std::to_string(rescue->searched)+"/"+std::to_string(rescue->reachable)
           +" | AMBER: found   MINT: confirmed   R: radio",20,430);
      std::string count="Local confirmed: "+std::to_string(victims->local_confirmed);
      if(rescue->cooperative)count+="   |   Team confirmed (known here): "+std::to_string(victims->team_confirmed);
      text(count,20,450,0xa4f0d5);
    }else{
      text("UNKNOWN  FREE  OCCUPIED  AMBER: inflation | BLUE: A* search",20,430);
      text("CYAN: lidar   YELLOW: planned path   PINK: trail   GREEN: goal",20,450);
    }
  }
};
}
