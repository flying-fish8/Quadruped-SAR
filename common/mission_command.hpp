#pragma once
// Optional operator task source. All actuator output still goes through navigation,
// cooperative clearance, traffic and the existing skill owner.
#include "adaptive_recovery.hpp"
#include "rescue.hpp"
#include <chrono>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <unordered_set>
#include <utility>

namespace sar {
class MissionCommand {
 public:
  explicit MissionCommand(std::string folder) : folder_(std::move(folder)) {
    if(!folder_.empty()){
      std::filesystem::create_directories(folder_);
      lease_file_=std::filesystem::path(folder_).parent_path()/"lease";
    }
  }

  bool active() const { return !id_.empty(); }
  bool skill_active() const { return active() && action_=="skill"; }
  bool interrupt_skill() { return std::exchange(abort_skill_,false); }

  // Called after the controller has applied its own occupancy and terrain fusion.
  bool poll(Navigator& nav, Rescue& rescue, XY p, double t, bool healthy,
            bool link, bool can_skill, bool safe_skill) {
    if(folder_.empty())return false;
    const bool leased=lease_valid();
    bool changed=false;
    if((active()||!priority_id_.empty())&&!leased){
      if(active())finish(nav,rescue,p,t,"expired","command_link_lost");
      clear_priority(rescue,p,t,"expired","command_link_lost");
      changed=true;
    }
    if(active()&&(!healthy||!link)){
      finish(nav,rescue,p,t,"failed",healthy?"peer_radio_stale":"controller_unavailable");
      changed=true;
    }
    std::ifstream file(folder_+"/request");
    std::string id, action, reference, extra;
    XY target;
    double radius, expires;
    if(!(file>>id>>action>>target.x>>target.y>>radius>>reference>>expires) || file>>extra ||
       !valid_id(id) || seen_.count(id))return changed;
    seen_.insert(id);
    if(!leased){receipt(id,"rejected","command_link_lost",p,t);return changed;}
    const double now=wall_time();
    if(!std::isfinite(expires)||expires<now||expires>now+6.){
      receipt(id,"expired","request_deadline",p,t);return changed;
    }
    if(action=="cancel"||action=="resume"){
      const bool resume=action=="resume";
      if(resume&&(!healthy||!link||skill_stage_>0)){
        receipt(id,"rejected",skill_stage_>0?"skill_in_progress":!healthy?"controller_unavailable":"peer_radio_stale",p,t);
        return changed;
      }
      const bool stop_task=active()&&(resume||id_==reference);
      const bool stop_priority=!priority_id_.empty()&&(resume||priority_id_==reference);
      if(!resume&&!stop_task&&!stop_priority){
        receipt(id,"rejected","task_not_active",p,t);return changed;
      }
      const bool stopped_skill=stop_task&&skill_stage_>0;
      if(stop_task)finish(nav,rescue,p,t,"cancelled",resume?"autonomy_requested":
                          stopped_skill?"operator_cancel_skill_emergency":"operator_cancel");
      if(stop_priority)clear_priority(rescue,p,t,"cancelled",resume?"autonomy_requested":"operator_cancel");
      if(resume&&!stop_task&&!rescue.finished&&!abort_skill_)rescue.resume_after_motion(nav,p,t);
      receipt(id,"succeeded",resume?"autonomy_requested":"cancel_acknowledged",p,t);
      return true;
    }
    auto reject=[&](const char* reason){receipt(id,"rejected",reason,p,t);return changed;};
    if(!healthy||!link)return reject(healthy?"peer_radio_stale":"controller_unavailable");
    if(action!="navigate"&&action!="search"&&action!="prioritize"&&action!="skill")return reject("unknown_action");
    if(active())return reject("robot_busy");
    rescue.update_claim(nav);
    const auto previous_claim=rescue.claim;
    if(action=="skill"){
      if(!can_skill||reference!="paw")return reject("skill_unavailable");
      if(!safe_skill)return reject("skill_clearance");
    }else{
      if(!std::isfinite(target.x)||!std::isfinite(target.y)||!std::isfinite(radius)||
         radius<.4||radius>2.5||nav.cell(target)<0)return reject("invalid_target");
      Navigator candidate=nav;
      candidate.goal=target;
      if(!plan(candidate,rescue,p))return reject("no_observed_route");
      if(action=="search"&&!recovery_space(candidate,target,nav.wheeled?.32:.50))return reject("search_turn_clearance");
      if(action=="prioritize"){
        clear_priority(rescue,p,t,"cancelled","priority_replaced");
        priority_id_=id;
        rescue.operator_region=target;rescue.operator_radius=radius;
        priority_until_=t+60.;
        receipt(id,"running","frontier_weight_set",p,t);
        rescue.event(t,"operator_priority",0,target);
        return changed;
      }
      nav.goal=target;nav.footprint=candidate.footprint;
      nav.path=std::move(candidate.path);nav.expanded=std::move(candidate.expanded);
      nav.clearance=std::move(candidate.clearance);
      rescue.distances(nav,p,rescue.costs);
      ++nav.plans;
    }
    rescue.offer_task(previous_claim,t);
    if(rescue.active>=0)rescue.victims[rescue.active].hold=0;
    rescue.active=-1;rescue.claim={};
    if(action=="skill")nav.path.clear();
    nav.arrived=false;rescue.have_goal=action!="skill";
    id_=id;action_=action;start_=t;last_motion_=t;anchor_=p;
    plan_at_=t;lost_at_=-1;settled_at_=-1;sweep_=0.;last_yaw_=0.;
    skill_stage_=0;
    receipt(id_,"running","controller_accepted",p,t);
    rescue.event(t,"operator_"+action,0,p);
    return changed;
  }

  void priority_tick(Rescue& rescue,XY p,double t){
    if(!priority_id_.empty()&&t>=priority_until_)clear_priority(rescue,p,t,"succeeded","priority_window_complete");
  }

  Command step(Navigator& nav,Rescue& rescue,XY p,double yaw,double t,double front,bool allowed){
    if(!active()||skill_active())return {};
    if(t-start_>100. || t-last_motion_>18.){
      finish(nav,rescue,p,t,"failed","motion_timeout");
      return {};
    }
    const double turned=wrap(yaw-last_yaw_);
    last_yaw_=yaw;
    if(distance(p,anchor_)>.06||std::abs(turned)>.018){anchor_=p;last_motion_=t;}
    if(!allowed)return {};
    if(distance(p,nav.goal)<.18){
      nav.path.clear();
      if(settled_at_<0){settled_at_=t;return {};}
      if(action_=="navigate"){
        if(t-settled_at_>=.6)finish(nav,rescue,p,t,"succeeded","arrived_and_held");
        return {};
      }
      if(t-settled_at_<.6)return {};
      nav.inflate();
      if(!recovery_space(nav,p,nav.wheeled?.32:.50)){
        finish(nav,rescue,p,t,"failed","search_turn_clearance");
        return {};
      }
      sweep_=std::max(0.,sweep_+turned);
      if(sweep_>=6.15){
        finish(nav,rescue,p,t,"succeeded","camera_sweep_complete");
        return {};
      }
      return {0,0,.32f};
    }
    settled_at_=-1;
    if(t-plan_at_>=.45){
      plan_at_=t;
      if(plan(nav,rescue,p)){
        lost_at_=-1;
      }else if(lost_at_<0)lost_at_=t;
      if(lost_at_>=0&&t-lost_at_>5.){
        finish(nav,rescue,p,t,"failed","observed_route_lost");
        return {};
      }
    }
    return nav.command(p,yaw,front,true);
  }

  SkillAction skill_request(Navigator& nav,Rescue& rescue,const SkillFeedback& f,
                            const LeggedSkills& motion,bool clearance){
    const XY p{f.x,f.y};
    if(!skill_active())return SkillAction::None;
    if(!clearance||!f.upright(.35)||f.time-start_>12.){
      finish(nav,rescue,p,f.time,"failed",clearance?"skill_timeout_or_tilt":"skill_clearance_lost");
      return interrupt_skill()?SkillAction::Stop:SkillAction::None;
    }
    if(skill_stage_==0 && f.still() && f.feet==15 && motion.gait()){
      skill_stage_=1;
      return SkillAction::Paw;
    }
    if(skill_stage_==1 && motion.owner_name()=="posture"){
      const bool completed=motion.outcome()=="complete";
      if(!completed||!f.still()||f.feet!=15){
        finish(nav,rescue,p,f.time,"failed","skill_support");
        return interrupt_skill()?SkillAction::Stop:SkillAction::None;
      }
      skill_stage_=2;
      return SkillAction::Walk;
    }
    if(skill_stage_==2&&motion.gait()){
      skill_stage_=0;
      finish(nav,rescue,p,f.time,"succeeded","skill_and_gait_complete");
    }
    return SkillAction::None;
  }

  void interrupted(Navigator& nav,Rescue& rescue,XY p,double t,const char* reason){
    if(active())finish(nav,rescue,p,t,"failed",reason);
    clear_priority(rescue,p,t,"cancelled",reason);
  }

  const char* state() const {
    if(skill_active())return "operator_skill";
    if(!active())return "";
    return action_=="search"?"operator_search":"operator_navigation";
  }

 private:
  std::string folder_,id_,action_,priority_id_;
  std::filesystem::path lease_file_;
  std::unordered_set<std::string> seen_;
  XY anchor_;
  double start_=0,last_motion_=0,plan_at_=0,lost_at_=-1,settled_at_=-1,sweep_=0,last_yaw_=0;
  double priority_until_=0;
  int skill_stage_=0;
  bool abort_skill_=false;

  static bool valid_id(const std::string& id){
    return id.size()==24&&std::all_of(id.begin(),id.end(),[](unsigned char c){return std::isxdigit(c);});
  }
  bool lease_valid() const{
    double expires=0;
    std::ifstream(lease_file_)>>expires;
    const double now=wall_time();
    return expires>=now&&expires<=now+4.;
  }
  static double wall_time(){
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  }
  static bool plan(Navigator& nav,Rescue& rescue,XY p){
    nav.known_only=true;nav.footprint=rescue.footprint;nav.arrived=false;
    nav.inflate();
    if(!rescue.free(nav,nav.cell(nav.goal))){nav.path.clear();return false;}
    return nav.plan(p);
  }
  void receipt(const std::string& id,const char* state,const char* reason,XY p,double t) const{
    const std::string path=folder_+"/"+id+".json";
    std::ofstream out(path+".tmp");
    if(!out)return;
    out<<"{\"id\":\""<<id<<"\",\"state\":\""<<state<<"\",\"reason\":\""<<reason
       <<"\",\"time\":"<<t<<",\"pose\":["<<p.x<<','<<p.y<<"]}\n";
    out.close();
    std::error_code ignored;
    std::filesystem::rename(path+".tmp",path,ignored);
    std::ofstream log(folder_+"/events.csv",std::ios::app);
    log<<t<<','<<id<<','<<state<<','<<reason<<','<<p.x<<','<<p.y<<'\n';
  }
  void finish(Navigator& nav,Rescue& rescue,XY p,double t,const char* state,const char* reason){
    receipt(id_,state,reason,p,t);
    rescue.event(t,std::string("operator_")+reason,0,p);
    abort_skill_=abort_skill_||(skill_active()&&skill_stage_>0);
    id_.clear();skill_stage_=0;
    rescue.claim={};
    rescue.resume_after_motion(nav,p,t);
  }
  void clear_priority(Rescue& rescue,XY p,double t,const char* state,const char* reason){
    if(priority_id_.empty())return;
    receipt(priority_id_,state,reason,p,t);
    priority_id_.clear();rescue.operator_radius=0;
  }
};
}
