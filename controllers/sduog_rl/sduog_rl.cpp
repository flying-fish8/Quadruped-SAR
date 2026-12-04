#include "rl_policy.hpp"
#include "legged_motion.hpp"
#include "navigation.hpp"
#include "navigation_view.hpp"
#include "cooperative_clearance.hpp"
#include "local_corridor.hpp"
#include "peer_traffic.hpp"
#include "fleet_traffic.hpp"
#include "rosbot_drive.hpp"
#include "skill_interface.hpp"
#include "low_gait_policy.hpp"
#include "low_passage.hpp"
#include "active_step.hpp"
#include "rear_balance.hpp"
#include "adaptive_recovery.hpp"
#include "mission_command.hpp"
#include "traverse_lookahead.hpp"
#include <webots/distance_sensor.h>
#include <webots/lidar.h>
#include <webots/device.h>
#include <webots/nodes.h>
#include <webots/robot.h>
#include <webots/keyboard.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/inertial_unit.h>
#include <webots/gyro.h>
#include <webots/gps.h>
#include <webots/camera.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

namespace {
struct Phase { double end; std::string name; sar::Command command; };
std::vector<Phase> load_sequence(const std::filesystem::path& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot open " + path.string());
  std::string line;
  std::getline(file, line);
  std::vector<Phase> phases;
  double previous = 0;
  while (std::getline(file, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream stream(line);
    Phase p;
    if (!(stream >> p.end >> p.name >> p.command[0] >> p.command[1] >> p.command[2]) ||
        !std::isfinite(p.end) || p.end <= previous)
      throw std::runtime_error("Invalid M0 sequence");
    for (float v : p.command)
      if (!std::isfinite(v)) throw std::runtime_error("Nonfinite M0 command");
    previous = p.end;
    phases.push_back(p);
  }
  if (phases.empty()) throw std::runtime_error("Empty M0 sequence");
  return phases;
}
WbDeviceTag required(const std::string& name) {
  auto tag = wb_robot_get_device(name.c_str());
  if (!tag) throw std::runtime_error("Missing device: " + name);
  return tag;
}
std::string base64_file(const std::string& path){
  std::ifstream f(path,std::ios::binary);std::string raw((std::istreambuf_iterator<char>(f)),{}),out;
  const char* alphabet="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  for(size_t i=0;i<raw.size();i+=3){unsigned v=unsigned((unsigned char)raw[i])<<16;if(i+1<raw.size())v|=unsigned((unsigned char)raw[i+1])<<8;if(i+2<raw.size())v|=(unsigned char)raw[i+2];out+=alphabet[(v>>18)&63];out+=alphabet[(v>>12)&63];out+=i+1<raw.size()?alphabet[(v>>6)&63]:'=';out+=i+2<raw.size()?alphabet[v&63]:'=';}
  return out.empty()?"":"data:image/jpeg;base64,"+out;
}
}

int main(int argc, char** argv) {
  wb_robot_init();
  std::array<WbDeviceTag, 12> motors{}, sensors{};
  bool devices_ready = false;
  sar::RosbotDrive wheel_drive;
  bool wheels_ready=false;
  try {
    const auto directory = std::filesystem::canonical("/proc/self/exe").parent_path();
    const auto root = directory.parent_path().parent_path();
    const auto* mode = std::getenv("QUADRUPED_MODE");
    std::string probe_kind;
    double probe_goal=0,probe_speed=0,probe_yaw=0;
    if(const char* probe=std::getenv("QUADRUPED_PROBE")){
      std::istringstream specification(probe);
      if(!(specification>>probe_kind>>probe_goal>>probe_speed>>probe_yaw)||
         !std::isfinite(probe_goal)||!std::isfinite(probe_speed)||!std::isfinite(probe_yaw))
        throw std::runtime_error("Invalid mobility trial");
    }
    const bool probe=!probe_kind.empty();
    const bool wheeled=std::string(wb_robot_get_model())=="ROSbot";
    const bool measured_terrain=std::getenv("QUADRUPED_SURFACES")!=nullptr;
    const bool terrain_motion=!wheeled&&std::getenv("QUADRUPED_MOBILITY");
    sar::LeggedMotion motion;
    std::vector<std::string> roster;
    if(const char* members=std::getenv("QUADRUPED_ROSTER")){
      std::istringstream input(members);
      for(std::string id;input>>id;)roster.push_back(id);
    }
    const bool fleet=roster.size()>1;
    const bool cooperative = mode && std::string(mode) == "coop";
    const bool team_mode = cooperative || (mode && std::string(mode) == "team");
    const bool full_search = std::getenv("QUADRUPED_FULL_SEARCH") != nullptr;
    const auto* encounter_case=std::getenv("QUADRUPED_ENCOUNTER");
    const bool encounter=encounter_case!=nullptr;
    const bool step_probe=encounter&&std::string_view(encounter_case)=="step-probe";
    const bool traffic = team_mode && (full_search || encounter);
    const bool guarded_search = cooperative || full_search;
    const bool search_mode = team_mode || (mode && std::string(mode) == "rescue");
    bool autonomous = search_mode || (std::getenv("QUADRUPED_MODE") && std::string(std::getenv("QUADRUPED_MODE")) == "autonomous");
    const bool adaptive=autonomous&&!wheeled&&std::getenv("QUADRUPED_ADAPTIVE_SKILLS");
    const bool disaster=autonomous&&std::getenv("QUADRUPED_DISASTER_SKILLS");
    const char* fleet_case=std::getenv("QUADRUPED_FLEET_CASE");
    const bool showcase=fleet_case&&std::string_view(fleet_case)=="disaster-showcase";
    const char* treatment=disaster?std::getenv("QUADRUPED_BENCHMARK_ABLATION"):nullptr;
    const std::string_view ablation=treatment?treatment:"";
    const bool local_search=disaster&&ablation!="no-local-search";
    const bool directional_recovery=disaster||std::getenv("QUADRUPED_DIRECTIONAL_RECOVERY");
    const bool traverse_probe=probe&&!wheeled&&std::getenv("QUADRUPED_TRAVERSE_PROBE");
    const char* passage_model=std::getenv("QUADRUPED_LOW_PASSAGE");
    const char* step_model=std::getenv("QUADRUPED_ACTIVE_STEP");
    const bool wheel_step_scan=step_model&&wheeled&&autonomous&&measured_terrain;
    std::optional<sar::LowPassage> low_passage;
    if(passage_model&&(traverse_probe||adaptive))low_passage.emplace(passage_model);
    std::optional<sar::ActiveStep> active_step;
    if(step_model&&(traverse_probe||adaptive)){
      active_step.emplace(step_model,traverse_probe,disaster);
    }
    const auto passage_engaged=[&]{return low_passage&&(low_passage->busy()||low_passage->unavailable());};
    const auto step_engaged=[&]{return active_step&&(active_step->busy()||active_step->unavailable());};
    const auto terrain_engaged=[&]{
      return passage_engaged()||step_engaged();
    };
    sar::TerrainTraversal terrain_traversal;
    sar::TraverseObservation terrain_observation;
    sar::StepObservation step_observation;
    sar::SupportPlane step_support;
    std::vector<sar::FootVector> step_points;
    double terrain_scan_at=-100.;
    double traverse_length=0.;
    WbDeviceTag terrain_lidar=0, roof_fore=0, roof_aft=0;
    std::ofstream terrain_log,step_log;
    sar::AdaptiveRecovery self_righting;
    double upright_map_at=-100.;
    bool overhead_before_fall=false;
    sar::Navigator navigator;
    sar::Rescue rescue;
    rescue.full_search=full_search;
    rescue.disaster_search=disaster;
    rescue.fleet=fleet;
    rescue.distance_bids=ablation=="distance-bids";
    navigator.measured_terrain=measured_terrain;
    if(measured_terrain)navigator.footprint=rescue.footprint=.20;
    if(wheeled){
      navigator.wheeled=true;
      navigator.cruise=rescue.speed=.42;
      navigator.turn_limit=.72;
      navigator.stop_range=.31;
      navigator.footprint=rescue.footprint=.24;
      rescue.camera_x=.135;
    }
    WbDeviceTag camera=0;
    if(search_mode){camera=required("search camera");wb_camera_enable(camera,200);navigator.known_only=true;}
    if (autonomous && !search_mode) {
      std::ifstream mission(root / "common/m1_goal.csv"); std::string line;
      std::getline(mission,line); std::getline(mission,line); std::replace(line.begin(),line.end(),',',' ');
      std::istringstream input(line);
      if(!(input>>navigator.goal.x>>navigator.goal.y) || !std::isfinite(navigator.goal.x) || !std::isfinite(navigator.goal.y) || navigator.cell(navigator.goal)<0)
        throw std::runtime_error("Invalid M1 mission goal");
    }
    double lidar_fault_at=std::numeric_limits<double>::infinity();
    if(autonomous && std::getenv("QUADRUPED_TEST_LIDAR_FAULT_AT")) {
      lidar_fault_at=std::stod(std::getenv("QUADRUPED_TEST_LIDAR_FAULT_AT"));
      if(!std::isfinite(lidar_fault_at) || lidar_fault_at<0)throw std::runtime_error("Invalid sensor fault injection time");
    }
    sar::ProgressMonitor progress;
    WbDeviceTag lidar = 0;
    if (autonomous) { lidar=required("navigation lidar"); wb_lidar_enable(lidar,100); wb_lidar_enable_point_cloud(lidar); }
    std::ofstream navlog;
    std::string result_folder;
    const std::string robot_id = wb_robot_get_name();
    double stopped_at=std::numeric_limits<double>::infinity();
    if(robot_id=="sduog-a" && std::getenv("QUADRUPED_STOP_A"))stopped_at=std::stod(std::getenv("QUADRUPED_STOP_A"));
    double mute_start=-1,mute_end=-1;
    if(const auto* interval=std::getenv("QUADRUPED_RADIO_OUTAGE")){
      std::istringstream input(interval);
      input>>mute_start>>mute_end;
    }
    sar::XY encounter_goal{robot_id=="sduog-a"?3.40:-3.40,0};
    if(encounter&&std::getenv("QUADRUPED_FLEET_CASE")){
      const std::string key="QUADRUPED_GOAL_"+std::to_string(std::find(roster.begin(),roster.end(),robot_id)-roster.begin());
      if(const char* input=std::getenv(key.c_str())){
        std::istringstream goal(input);
        goal>>encounter_goal.x>>encounter_goal.y;
      }
    }
    bool was_unavailable=false,injected_stop=false,recovery_waiting=false;
    sar::PeerTraffic traffic_control;
    sar::FleetTraffic fleet_traffic(disaster?1.0:.35);
    std::string traffic_state;
    sar::TaskClaim accepted_offer;
    if (team_mode && ((fleet&&std::find(roster.begin(),roster.end(),robot_id)==roster.end()) ||
        (!fleet&&robot_id!="sduog-a"&&robot_id!="sduog-b")))
      throw std::runtime_error("Unexpected team robot identity: " + robot_id);
    if (autonomous && std::getenv("QUADRUPED_RESULTS")) {
      auto folder = std::filesystem::path(std::getenv("QUADRUPED_RESULTS"));
      if (team_mode) {
        folder /= robot_id;
        if (!std::filesystem::create_directory(folder))
          throw std::runtime_error("Team identity already owns a results folder: " + robot_id);
      }
      result_folder = folder.string();
      navlog.open(folder / "navigation.csv");
      navlog << "t,x,y,yaw,goal_distance,front_range,path_points,scans,plans,recovery_attempts,state\n";
    }
    if (search_mode && !result_folder.empty()) {
      rescue.events.open(result_folder+"/rescue-events.csv");
      rescue.events << "time,event,id,x,y\n";
      rescue.decisions.open(result_folder+"/rescue-decisions.csv");
      rescue.decisions << "time,event,id,robot_x,robot_y,range_m,travel_m,score\n";
    }
    const bool operator_enabled=search_mode&&!encounter&&!result_folder.empty()&&std::getenv("QUADRUPED_AI");
    const auto operator_folder=std::filesystem::path(std::getenv("QUADRUPED_RESULTS")?
        std::getenv("QUADRUPED_RESULTS"):"")/"ai"/(team_mode?robot_id:"solo");
    sar::MissionCommand operator_task(operator_enabled?operator_folder.string():"");
    std::optional<sar::TeamRadio> radio;
    if (team_mode)
      radio.emplace(robot_id, required("team tx"), required("team rx"), result_folder, cooperative, traffic, fleet?roster:std::vector<std::string>{},wheeled,measured_terrain);
    const auto peer_clear_for_skill = [&](sar::XY pose, double time) {
      if (!radio) return true;
      if (!fleet) {
        const auto* peer=radio->peer(time);
        return peer && sar::distance(pose,{peer->x,peer->y})>=1.40;
      }
      return radio->all_fresh(time) &&
          std::none_of(radio->packets().begin(),radio->packets().end(),[&](const auto& pair) {
            const auto& peer=pair.second;
            return time-peer.time<=sar::TeamRadio::expiry && sar::distance(pose,{peer.x,peer.y})<1.40;
          });
    };
    std::vector<int> local_odds,local_coverage;
    std::vector<int> local_terrain(sar::Navigator::count,0);
    std::vector<int> terrain_votes(sar::Navigator::count,0),terrain_seen(sar::Navigator::count,-1);
    std::vector<int> surface_scan(sar::Navigator::count), surface_candidate(sar::Navigator::count);
    struct CloseSurface {int hits=0,surface=0;bool wall=false;};
    std::map<int,CloseSurface> close_scan;
    std::map<int,int> close_votes, verified_surface;
    if(fleet)radio->set_local_terrain(local_terrain);
    sar::CooperativeClearance wall_clearance;
    sar::NearWallSweep near_wall;
    sar::LocalCorridor local_corridor;
    std::ofstream local_motion_log;
    double local_motion_log_at=-1.;
    if(disaster&&!wheeled&&!result_folder.empty()){
      local_motion_log.open(result_folder+"/local-motion.csv");
      local_motion_log<<"t,x,y,yaw,front,rear,vx,vy,wz,path,returns\n";
    }
    sar::XY wall_anchor,wall_sweep_origin;
    double wall_progress_at=-1, wall_started=-1, wall_last_seen=-10;
    bool wall_sweep_retreat=false;
    bool wall_rejoining=false;
    bool wall_lane_owner=false;
    sar::Command wall_rejoin_command{};
    double wall_rejoin_until=-1.,wall_rejoin_seen=-1.;
    bool wall_axis_retry=false;
    if(cooperative){
      local_odds=navigator.odds;
      local_coverage=rescue.covered;
      rescue.cooperative=true;
      rescue.priority=robot_id=="sduog-a";
      radio->set_local_grid(local_odds,local_coverage);
      rescue.local_coverage=&local_coverage;
    }
    sar::NavigationView view;
    view.operator_enabled=operator_enabled;
    view.operator_skill=adaptive;
    if(search_mode)view.rescue=&rescue;
    if(radio)view.radio=&*radio;
    const bool visualize=autonomous && std::getenv("QUADRUPED_VISUALIZE") && std::string(std::getenv("QUADRUPED_VISUALIZE"))=="1";
    if(visualize){
      WbDeviceTag screen=0;
      for(int i=0;i<wb_robot_get_number_of_devices();++i){
        const auto device=wb_robot_get_device_by_index(i);
        if(wb_device_get_node_type(device)==WB_NODE_DISPLAY&&
           std::string_view(wb_device_get_name(device))=="navigation display")
          screen=device;
      }
      view.init(screen,result_folder);
    }
    bool demo = std::getenv("QUADRUPED_MODE") &&
                std::string(std::getenv("QUADRUPED_MODE")) == "demo";
    bool skill_mode = false;
    for (int i = 1; i < argc; ++i) {
      if (std::string(argv[i]) == "--demo") demo = true;
      else if (std::string(argv[i]) == "--skills") skill_mode = true;
      else throw std::runtime_error("Unknown argument: " + std::string(argv[i]));
    }
    if (skill_mode && (wheeled || autonomous || demo || probe))
      throw std::runtime_error("Skills require an independent SDUog session");
    if (std::abs(wb_robot_get_basic_time_step() - sar::kStepMs) > 1e-6)
      throw std::runtime_error("This policy controller requires basicTimeStep 2 ms");
    std::optional<sar::Policy> policy;
    if(wheeled){
      wheel_drive.start({required("fl_wheel_joint"),required("fr_wheel_joint"),required("rl_wheel_joint"),required("rr_wheel_joint")});
      wheels_ready=true;
    }else policy.emplace((directory / "models/policy.onnx").string());
    const auto phases = load_sequence(root / "common/m0_sequence.csv");
    const std::array<std::string, 4> legs{"FL", "FR", "RL", "RR"};
    const std::array<std::string, 3> joints{"hip", "thigh", "calf"};
    for (int i = 0; !wheeled && i < 12; ++i) {
      auto name = legs[i / 3] + "_" + joints[i % 3] + "_joint";
      motors[i] = required(name);
      sensors[i] = required(name + "_sensor");
      wb_position_sensor_enable(sensors[i], sar::kStepMs);
    }
    devices_ready = !wheeled;
    const auto imu = required("inertial unit"), gyro = required("gyro"), gps = required("gps");
    wb_inertial_unit_enable(imu, sar::kStepMs);
    wb_gyro_enable(gyro, sar::kStepMs);
    wb_gps_enable(gps, sar::kStepMs);
    wb_keyboard_enable(sar::kStepMs);
    std::optional<sar::SkillInterface> skills;
    if (skill_mode) skills.emplace();
    std::optional<sar::LowGaitTrial> low_gait;
    std::optional<sar::RearBalance> rear_balance;
    if (skill_mode) {
      if (const auto* model=std::getenv("QUADRUPED_LOW_GAIT"))
        low_gait.emplace(model,std::getenv("QUADRUPED_LOW_GAIT_SPEED"),std::getenv("QUADRUPED_LOW_GAIT_LOG"));
      if(const auto* model=std::getenv("QUADRUPED_REAR_POLICY")){
        if(low_gait)throw std::runtime_error("Select one learned demonstration policy at a time");
        rear_balance.emplace(model,std::getenv("QUADRUPED_REAR_LOG"));
      }
    }
    if (adaptive) skills.emplace(result_folder.empty() ? "" : result_folder+"/skills.csv", false);
    if(traverse_probe||low_passage||active_step||wheel_step_scan){
      terrain_lidar=required("skill range");
      wb_lidar_enable(terrain_lidar,100);
      wb_lidar_enable_point_cloud(terrain_lidar);
    }
    if (traverse_probe||low_passage||active_step) {
      const std::string folder=result_folder.empty()?std::getenv("QUADRUPED_RESULTS"):result_folder;
      if(traverse_probe)skills.emplace(folder+"/skills.csv",false);
      if(active_step){
        step_log.open(folder+"/step-skill.csv");
        step_log<<"t,state,reason,edge,rise,wall,rough,x,y,z,yaw,feet,support_spread,ground,level_ahead,raised_end\n";
      }
      if(low_passage||(traverse_probe&&!active_step)){
        roof_fore=required("roof fore");
        roof_aft=required("roof aft");
        wb_distance_sensor_enable(roof_fore,20);
        wb_distance_sensor_enable(roof_aft,20);
        terrain_log.open(folder+"/terrain-skill.csv");
        terrain_log<<"t,state,reason,step_edge,rise,roof_edge,overhead,wall,roof_detected";
        if(low_passage)terrain_log<<",fore,aft,x,y,z,yaw";
        terrain_log<<'\n';
      }
    }
    if (wb_robot_step(sar::kStepMs) == -1) { wb_robot_cleanup(); return 0; }
    sar::Joints q{}, previous{}, initial{}, dq{}, skill_dq{}, targets = sar::kNeutral;
    sar::Joints previous_virtual{},compact_targets{};
    bool previous_virtual_valid=false;
    for (int i = 0; !wheeled && i < 12; ++i)
      q[i] = initial[i] = previous[i] = wb_position_sensor_get_value(sensors[i]);
    std::ofstream telemetry;
    const auto* telemetry_env = std::getenv("QUADRUPED_TELEMETRY");
    const std::string telemetry_path = probe&&std::getenv("QUADRUPED_RESULTS")?
            std::string(std::getenv("QUADRUPED_RESULTS"))+"/"+robot_id+"-command.csv":
            team_mode ? (result_folder.empty() ? "" : result_folder+"/controller.csv")
                                                 : telemetry_env ? telemetry_env : "";
    if (!telemetry_path.empty()) {
      telemetry.open(telemetry_path);
      if (!telemetry) throw std::runtime_error("Cannot open telemetry file");
      telemetry << "time_s,phase,x,y,z,roll,pitch,yaw,vx_command,vy_command,wz_command,max_torque";
      if(probe||terrain_motion)telemetry << ",vx_request,vy_request,wz_request,motion_skill";
      telemetry << '\n';
    }
    std::cout << (wheeled?"[ROSbot] velocity control; mode=":"[SDUog] RL 50 Hz / torque PD 500 Hz; mode=") << (search_mode ? "rescue" : autonomous ? "autonomous" : demo ? "demo" : "keyboard")
              << "; W/S forward/back, A/D lateral, Q/E turn, SPACE stop; release stops.\n";
    int tick = 0;
    bool fault = false,probe_arrived=false,probe_stopped=false;
    double probe_stable_since=-1.;
    sar::ProgressMonitor probe_progress;
    sar::Command autonomous_command{};
    const double probe_start=probe?wb_gps_get_values(gps)[0]:0.;
    const double probe_lane=probe?wb_gps_get_values(gps)[1]:0.;
    std::string last_phase;
    do {
      const double t = wb_robot_get_time();
      const double* rpy = wb_inertial_unit_get_roll_pitch_yaw(imu);
      const double* angular = wb_gyro_get_values(gyro);
      const double* position = wb_gps_get_values(gps);
      for (int i = 0; i < 3; ++i)
        if (!std::isfinite(rpy[i]) || !std::isfinite(angular[i]) || !std::isfinite(position[i]))
          throw std::runtime_error("Invalid IMU, gyro or GPS sample");
      for (int i = 0; !wheeled && i < 12; ++i) {
        q[i] = wb_position_sensor_get_value(sensors[i]);
        dq[i] = (q[i] - previous[i]) / .002f;
        previous[i] = q[i];
        if (!std::isfinite(q[i]) || !std::isfinite(dq[i]))
          throw std::runtime_error("Invalid joint sample");
        if (skills) skill_dq[i] += .18f*(dq[i]-skill_dq[i]);
      }
      std::optional<sar::SkillFeedback> skill_feedback;
      if (skills) skill_feedback=skills->observe(t,position,rpy,angular,q);
      if(active_step)step_support=sar::measured_support(*skill_feedback);
      if(terrain_lidar && tick%50==0 && t>1.){
        sar::TraverseLookahead lookahead;
        const bool scan_deck=active_step.has_value()||wheel_step_scan;
        const double floor=wheel_step_scan?position[2]:step_support.measured?step_support.median:
                           active_step?active_step->ground():0.;
        sar::StepLookahead step_scan(floor,active_step?active_step->entry_ground():std::nullopt);
        step_points.clear();
        close_scan.clear();
        const bool reobserve=disaster&&!wheeled&&!rescue.clue_views.empty()&&
            !terrain_engaged()&&skill_feedback->upright(.18);
        const auto* cloud=wb_lidar_get_point_cloud(terrain_lidar);
        const int points=wb_lidar_get_number_of_points(terrain_lidar);
        const double cr=std::cos(rpy[0]),sr=std::sin(rpy[0]),cp=std::cos(rpy[1]),sp=std::sin(rpy[1]);
        const double cy=std::cos(rpy[2]),sy=std::sin(rpy[2]);
        int fresh_points=0;
        for(int i=0;cloud && i<points;++i){
          const double x=cloud[i].x+.177,y=cloud[i].y,z=cloud[i].z+(wheel_step_scan?.14:-.073);
          if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z))continue;
          ++fresh_points;
          const double world_z=position[2]-sp*x+cp*sr*y+cp*cr*z;
          if(scan_deck){
            const double forward=cp*x+sp*(sr*y+cr*z),lateral=cr*y-sr*z,height=world_z-floor;
            step_scan.add(forward,lateral,world_z);
            if(autonomous&&std::abs(lateral)<=.25&&forward>.23&&forward<1.55&&height>.012&&height<.061)
              step_points.push_back({forward,lateral,height});
            if(reobserve&&std::abs(lateral)<.54&&forward>.25&&forward<1.55&&world_z>=-.023&&world_z<.64){
              const sar::XY endpoint{position[0]+forward*cy-lateral*sy,position[1]+forward*sy+lateral*cy};
              const int cell=navigator.cell(endpoint);
              if(cell>=0){
                auto& sample=close_scan[cell];
                const auto center=navigator.centre(cell);
                if(world_z>.116)sample.wall=true;
                else if(std::abs(center.x-endpoint.x)<.032&&std::abs(center.y-endpoint.y)<.032){
                  ++sample.hits;
                  sample.surface=std::max(sample.surface,int(sar::Navigator::observed_surface(world_z)));
                }
              }
            }
          }
          if(low_passage||!scan_deck)lookahead.add(x,y,world_z);
        }
        if(scan_deck)step_observation=step_scan.describe();
        if(low_passage||!scan_deck)terrain_observation=lookahead.describe();
        if(fresh_points>=16)terrain_scan_at=t;
      }
      // Latched fall stop; world reset is required after a fall.
      if (!skills && t > 1 && (std::abs(rpy[0]) > 1.0 || std::abs(rpy[1]) > 1.0)) {
        if (!fault) std::cerr << "[SDUog] Fall detected; latched damping mode. Reset world to recover.\n";
        fault = true;
      }
      sar::Command command{};
      std::string phase = "keyboard";
      if (demo) {
        phase = "complete";
        for (const auto& p : phases) if (t < p.end) {
          phase = p.name;
          command = p.command;
          break;
        }
      }
      if(radio && tick%50==0 && (t<=2. || !autonomous))
        radio->exchange(t,{position[0],position[1]},rpy[2],t<=2.?"initializing":fault?"fault":"manual_stop",rescue);
      if(visualize && autonomous && t<=2. && tick%100==0)view.publish(navigator,{position[0],position[1]},position[2],rpy[2],t,{},"initializing",(progress.attempts+(search_mode?rescue.motion_recoveries:0)));
      if(autonomous && tick%50==0 && t>2.) {
        sar::XY p{position[0],position[1]};
        std::optional<sar::PeerMotion> peer_motion;
        std::vector<sar::FleetPeer> peers;
        if(fleet){
          radio->poll(t);
          navigator.dynamic_peers.clear();
          navigator.recovery_peers.clear();
          if(rescue.teammates.empty())rescue.teammates.resize(roster.size());
          for(const auto& [id,peer]:radio->packets()){
            const auto index=std::find(roster.begin(),roster.end(),id)-roster.begin();
            auto& teammate=rescue.teammates[index];
            const bool fresh=t-peer.time<=sar::TeamRadio::expiry;
            teammate.position={peer.x,peer.y};
            teammate.wheeled=peer.wheeled;
            teammate.idle=fresh&&peer.state=="team_idle";
            const bool recovering=directional_recovery&&(peer.state=="fall_assessment"||peer.state=="self_righting"||
                                              peer.state=="recovery_gait_restart");
            teammate.unavailable=!fresh||recovering||peer.state=="unavailable"||peer.state=="fault";
            teammate.priority=robot_id<id;
            teammate.claim=fresh?peer.claim:sar::TaskClaim{};
            teammate.offer=fresh?peer.offer:sar::TaskClaim{};
            if(!fresh)continue;
            navigator.dynamic_peers.push_back(teammate.position);
            if(recovering)navigator.recovery_peers.push_back(teammate.position);
            peers.push_back({id,{teammate.position,peer.yaw,peer.state},peer.opponent});
            if(peer.offer.kind=='V')rescue.receive_clue(peer.offer.target,false);
            for(const auto& clue:peer.clues){
              const auto origin=disaster&&peer.time-clue.seen_at<.65?std::optional(teammate.position):std::nullopt;
              rescue.receive_clue({clue.x,clue.y},clue.confirmed,int((index+1)*10000)+clue.id,origin);
            }
          }
          for(size_t i=0;i<roster.size();++i)
            if(!radio->packets().count(roster[i]))rescue.teammates[i].unavailable=true;
        }
        if(traffic&&!fleet){
          radio->set_muted(t>=mute_start&&t<mute_end);
          radio->poll(t);
          navigator.dynamic_peer.reset();
          if(const auto* peer=radio->peer(t)){
            navigator.dynamic_peer=sar::XY{peer->x,peer->y};
            peer_motion=sar::PeerMotion{*navigator.dynamic_peer,peer->yaw,peer->state};
          }
        }
        if(cooperative){
          radio->poll(t);
          navigator.odds=local_odds;
          rescue.covered=local_coverage;
          rescue.peer_claim={};
          rescue.peer_offer={};
          navigator.dynamic_peer.reset();
          if(const auto* peer=radio->peer(t)){
            navigator.dynamic_peer=sar::XY{peer->x,peer->y};
            rescue.peer_claim=peer->claim;
            rescue.peer_offer=peer->offer;
            if(peer->offer.kind=='V')rescue.receive_clue(peer->offer.target,false);
            for(const auto& clue:peer->clues)rescue.receive_clue({clue.x,clue.y},clue.confirmed,clue.id);
          }
        }
        const bool terrain_busy=terrain_engaged();
        if(adaptive&&!terrain_busy&&(self_righting.busy()||!skill_feedback->upright(.55))){
          operator_task.interrupted(navigator,rescue,p,t,"autonomous_fall_recovery");
          view.operator_link=false;
          const std::string state(self_righting.state_name());
          const bool awaiting_detection=!self_righting.busy();
          const std::string visible_state=awaiting_detection?"fall_assessment":
              directional_recovery&&self_righting.state()==sar::AdaptiveRecovery::State::Warming?"recovery_gait_restart":state;
          if(self_righting.unavailable()&&!was_unavailable&&search_mode){
            rescue.leave_task(navigator,p,t);
            was_unavailable=true;
          }
          if(radio)radio->exchange(t,p,rpy[2],visible_state,rescue);
          if(search_mode&&tick%100==0&&!result_folder.empty()){
            if(directional_recovery)rescue.state=visible_state;
            std::ofstream file(result_folder+"/rescue.json.tmp");file<<rescue.json();file.close();
            std::filesystem::rename(result_folder+"/rescue.json.tmp",result_folder+"/rescue.json");
          }
          navigator.path.clear();
          view.scan.clear();
          if(visualize&&tick%100==0)view.publish(navigator,p,position[2],rpy[2],t,{},visible_state,rescue.motion_recoveries);
          if(navlog)navlog<<t<<','<<p.x<<','<<p.y<<','<<rpy[2]<<','<<sar::distance(p,navigator.goal)<<",0,0,"
                          <<navigator.scans<<','<<navigator.plans<<','<<rescue.motion_recoveries<<','<<visible_state<<std::endl;
          autonomous_command={};
        }else{
        if(visualize)view.scan.clear();
        const auto* cloud=t>=lidar_fault_at?nullptr:wb_lidar_get_point_cloud(lidar);
        const int points=wb_lidar_get_number_of_points(lidar);
        double front=9.,rear=9.; int finite=0;
        near_wall.obstacles.clear();
        if(measured_terrain)std::fill(surface_scan.begin(),surface_scan.end(),0);
        const double obstacle_height=measured_terrain?.116:.065;
        const double beam_half_width=measured_terrain?(wheeled?.16:.22):.28;
        // The fixed lidar uses Webots FLU sensor axes (X forward, Y left, Z up).
        const double cr=std::cos(rpy[0]),sr=std::sin(rpy[0]),cp=std::cos(rpy[1]),sp=std::sin(rpy[1]),cy=std::cos(rpy[2]),sy=std::sin(rpy[2]);
        const double mount_x=wheeled?.02:0.,mount_z=wheeled?.26:.16;
        const sar::XY scan_origin{p.x+cy*cp*mount_x+(cy*sp*cr+sy*sr)*mount_z,
                                  p.y+sy*cp*mount_x+(sy*sp*cr-cy*sr)*mount_z};
        if(visualize)view.scan_origin=scan_origin;
        for(int i=0;cloud && i<points;++i) {
          double x=cloud[i].x+mount_x,y=cloud[i].y,z=cloud[i].z+mount_z;
          if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z))continue;
          const double d=std::hypot(x,y);
          if(d>(wheeled?6.01:6.))continue;
          double wx=cy*cp*x+(cy*sp*sr-sy*cr)*y+(cy*sp*cr+sy*sr)*z;
          double wy=sy*cp*x+(sy*sp*sr+cy*cr)*y+(sy*sp*cr-cy*sr)*z;
          double wz=position[2]-sp*x+cp*sr*y+cp*cr*z;
          if(disaster&&!wheeled&&d>.17&&d<.78&&wz>position[2]+.212&&wz<position[2]+.38)
            near_wall.obstacles.push_back({p.x+wx,p.y+wy});
          if(wz>.116&&wz<.68){
            const auto observed=close_scan.find(navigator.cell({p.x+wx,p.y+wy}));
            if(observed!=close_scan.end())observed->second.wall=true;
          }
          if(d<(wheeled?.18:.45))continue;
          ++finite;
          int height_cell=navigator.cell({p.x+wx,p.y+wy});
          if(height_cell>=0 && wz>=-.05 && wz<1.4)navigator.heights[height_cell]=std::max(navigator.heights[height_cell],wz);
          // Floor and the commissioned <=3 cm steps are traversable; higher
          // returns (including low debris) are conservatively inflated obstacles.
          bool hit=wz>obstacle_height && wz<1.4;
          if(visualize && wz>=-.1 && wz<1.4)view.scan.push_back({p.x+wx,p.y+wy,hit});
          if(hit && x>0 && std::abs(y)<beam_half_width) front=std::min(front,d);
          if(hit && x<0 && std::abs(y)<beam_half_width) rear=std::min(rear,d);
          // Treat the teammate as a transient obstacle, not a permanent wall.
          const sar::XY endpoint{p.x+wx,p.y+wy};
          const bool teammate_return=hit&&
              std::any_of(navigator.dynamic_peers.begin(),navigator.dynamic_peers.end(),[&](sar::XY q){
                return sar::distance(endpoint,q)<.48;
              });
          if(teammate_return || (hit && navigator.dynamic_peer && sar::distance(endpoint,*navigator.dynamic_peer)<.48)){
            if(traffic){
              // The return still proves free space between the two bodies.
              const double scale=std::max(0.,1.-.50/std::hypot(wx,wy));
              navigator.ray(p,{p.x+scale*wx,p.y+scale*wy},false);
            }
            continue;
          }
          if(measured_terrain&&height_cell>=0&&wz>=-.027&&wz<=obstacle_height&&
             std::none_of(navigator.dynamic_peers.begin(),navigator.dynamic_peers.end(),[&](sar::XY q){
               return sar::distance(endpoint,q)<.58;
             })){
            surface_scan[height_cell]=std::max(surface_scan[height_cell],int(sar::Navigator::observed_surface(wz)));
          }
          if(!measured_terrain&&(fleet||wheeled)&&wz>.017&&wz<.06&&height_cell>=0&&terrain_seen[height_cell]!=tick
             && std::abs(rpy[0])<.10&&std::abs(rpy[1])<.10&&d>(wheeled?.32:1.0)
             && std::none_of(navigator.dynamic_peers.begin(),navigator.dynamic_peers.end(),[&](sar::XY q){
               return sar::distance(endpoint,q)<.66;
             })){
            terrain_seen[height_cell]=tick;
            if(!local_terrain[height_cell]&&++terrain_votes[height_cell]>=3)local_terrain[height_cell]=1;
          }
          if(hit)navigator.ray(p,endpoint,true);
          else if(search_mode&&wz>=-.05&&wz<=obstacle_height)navigator.ray(p,endpoint,false);
        }
        if(measured_terrain){
          // The dense low scan fills cells that the navigation lidar's lowest
          // ray can miss. Use only returns supporting the measured deck band.
          if(!step_observation.rough&&step_observation.rise>=.016&&step_observation.rise<=.046&&
             step_observation.wall>step_observation.edge+.09){
            for(const auto& point:step_points){
              if(point[0]<step_observation.edge-.09||std::abs(point[2]-step_observation.rise)>.009)continue;
              const sar::XY endpoint{p.x+cy*point[0]-sy*point[1],p.y+sy*point[0]+cy*point[1]};
              if(std::any_of(navigator.dynamic_peers.begin(),navigator.dynamic_peers.end(),
                             [&](sar::XY q){return sar::distance(endpoint,q)<.58;}))continue;
              const int cell=navigator.cell(endpoint);
              if(cell>=0)surface_scan[cell]=std::max(surface_scan[cell],int(sar::Navigator::Uneven));
            }
          }
          for(int c=0;c<sar::Navigator::count;++c){
            if(!surface_scan[c])continue;
            if(surface_candidate[c]!=surface_scan[c]){
              surface_candidate[c]=surface_scan[c];
              terrain_votes[c]=0;
            }
            if(terrain_votes[c]<3&&++terrain_votes[c]==3){
              local_terrain[c]=std::max(local_terrain[c],surface_candidate[c]);
              if(navigator.odds[c]<2)navigator.odds[c]=std::min(-1,navigator.odds[c]);
            }
          }
          std::map<int,int> next_votes;
          for(const auto& [c,sample]:close_scan){
            if(sample.wall){verified_surface.erase(c);continue;}
            if(sample.hits<2)continue;
            const int votes=next_votes[c]=std::min(3,close_votes[c]+1);
            if(votes<3)continue;
            if(navigator.odds[c]>=2)rescue.event(t,"surface_reobserved",0,navigator.centre(c));
            navigator.odds[c]=-4;
            local_terrain[c]=sample.surface;
            verified_surface[c]=tick;
          }
          close_votes.swap(next_votes);
        }
        if(finite>10){++navigator.scans;if(!search_mode)navigator.plan(p);}
        // A supported body physically occupies this cell. Record that
        // evidence only in an unknown local cell, keeping occupied cells intact.
        if(disaster&&!terrain_busy&&std::abs(rpy[0])<.20&&std::abs(rpy[1])<.20&&
           (wheeled||(skill_feedback->feet&(skill_feedback->feet-1))!=0)){
          const int occupied=navigator.cell(p);
          if(occupied>=0&&navigator.odds[occupied]==0)navigator.odds[occupied]=-1;
        }
        if(adaptive&&finite>10&&skill_feedback->upright(.28)){
          upright_map_at=t;
          if(disaster&&low_passage)
            overhead_before_fall=terrain_observation.roof_edge<.60||
                wb_distance_sensor_get_value(roof_fore)<.27||wb_distance_sensor_get_value(roof_aft)<.27;
        }
        if(search_mode && !encounter && tick%100==0){
          rescue.observe(navigator,p,rpy[2],t,wb_camera_get_image(camera),wb_camera_get_width(camera),wb_camera_get_height(camera),wb_camera_get_fov(camera));
          if(visualize&&!result_folder.empty()){
            wb_camera_save_image(camera,(result_folder+"/camera.jpg").c_str(),85);
            view.camera_json=base64_file(result_folder+"/camera.jpg");
          }
        }
        if(wheeled||fleet)navigator.terrain=local_terrain;
        if(cooperative){
          local_odds=navigator.odds;
          local_coverage=rescue.covered;
          rescue.received_map_cells=0;
          rescue.received_coverage_cells=0;
          if(fleet){
            for(int c=0;c<sar::Navigator::count;++c){
              int remote=0;
              for(const auto& [id,peer]:radio->packets()){
                const int code=peer.grid[c]&3;
                if(code==2||(code==1&&remote!=2))remote=code;
                rescue.covered[c]|=(peer.grid[c]&4)!=0;
                navigator.terrain[c]=std::max(navigator.terrain[c],peer.terrain[c]);
              }
              navigator.odds[c]=sar::fuse_cell(local_odds[c],remote);
              rescue.received_map_cells+=local_odds[c]==0&&navigator.odds[c]!=0;
              rescue.received_coverage_cells+=!local_coverage[c]&&rescue.covered[c];
            }
            for(auto entry=verified_surface.begin();entry!=verified_surface.end();){
              const auto [c,last]=*entry;
              if(tick-last>1500||local_odds[c]>=2)entry=verified_surface.erase(entry);
              else {navigator.terrain[c]=local_terrain[c];++entry;}
            }
          }else if(const auto* peer=radio->peer(t))
            for(int c=0;c<sar::Navigator::count;++c){
              navigator.odds[c]=sar::fuse_cell(local_odds[c],peer->grid[c]&3);
              rescue.covered[c]=local_coverage[c]||(peer->grid[c]&4);
              rescue.received_map_cells+=local_odds[c]==0&&navigator.odds[c]!=0;
              rescue.received_coverage_cells+=!local_coverage[c]&&rescue.covered[c];
            }
        }
        if(t>=stopped_at && rescue.active>=0 && rescue.claim.kind=='V')injected_stop=true;
        const bool operator_emergency=operator_enabled&&adaptive&&skills->motion.owner_name()=="emergency";
        const bool unavailable=injected_stop || operator_emergency || (low_passage&&low_passage->unavailable()) ||
            (active_step&&active_step->unavailable()) ||
            (full_search&&(fault||finite<=10));
        if(unavailable&&!was_unavailable)rescue.leave_task(navigator,p,t);
        was_unavailable=unavailable;
        const bool hold_for_peer=cooperative&&!traffic&&(!navigator.dynamic_peer||sar::distance(p,*navigator.dynamic_peer)<.94);
        const bool fresh=fleet?radio->all_fresh(t):peer_motion.has_value();
        const bool traffic_paused=traffic && (!fresh ||
          (!traffic_state.empty()&&traffic_state!="passing"&&traffic_state!="peer_detour"
           &&traffic_state!="flow_prepare"&&traffic_state!="flow_passing"));
        sar::Command cmd{};
        const bool can_drive=!terrain_busy&&finite>10&&!unavailable&&!hold_for_peer&&!wall_clearance.active()&&!traffic_paused;
        bool operator_transition=false;
        if(operator_enabled){
          view.operator_link=!radio||(fleet?fresh:radio->peer(t)!=nullptr);
          const bool skill_safe=adaptive&&skills->motion.gait()&&!self_righting.busy()&&
              skill_feedback->upright(.24)&&peer_clear_for_skill(p,t)&&
              t-upright_map_at<.4&&sar::recovery_space(navigator,p,.86);
          operator_transition=operator_task.poll(navigator,rescue,p,t,!terrain_busy&&finite>10&&!unavailable&&!fault&&
              (!adaptive||skills->motion.gait()||operator_task.skill_active()),view.operator_link,adaptive,skill_safe);
          operator_task.priority_tick(rescue,p,t);
        }
        if(operator_task.active()){
          if(operator_task.skill_active())navigator.inflate();
          cmd=operator_task.step(navigator,rescue,p,rpy[2],t,front,can_drive&&!operator_transition);
        }else if(can_drive&&!operator_transition){
          if(encounter){
            navigator.footprint=rescue.footprint;
            navigator.goal=encounter_goal;
            if(!navigator.arrived && !navigator.plan(p)){
              // Advance toward the requested destination through observed space
              // while the far endpoint is still occluded by the other robot.
              const double d=sar::distance(p,encounter_goal);
              if(d>.28){
                for(double look:{1.25,.85,.48}){
                  if(look>=d)continue;
                  const auto goal=sar::XY{p.x+(encounter_goal.x-p.x)*look/d,p.y+(encounter_goal.y-p.y)*look/d};
                  navigator.goal=goal;
                  if(navigator.plan(p))break;
                }
              }
            }
            if(step_probe){
              navigator.arrived=p.x>=encounter_goal.x;
              const auto angle=sar::wrap(.343-rpy[2]);
              if(!navigator.arrived&&t<=24.)
                cmd={.18f,0,float(std::clamp(angle*1.8,-.32,.32))};
            }else cmd=navigator.command(p,rpy[2],front);
          }else if(search_mode)cmd=rescue.step(navigator,p,rpy[2],t,front,rear);
          else cmd=navigator.command(p,rpy[2],front);
        }
        // Hold between sensor samples, exactly in simulation time.
        if(finite>10&&!search_mode)progress.update(p,rpy[2],t,navigator.arrived,rear);
        if(progress.mode==1)cmd=rear>.55?sar::Command{-.16f,0,0}:sar::Command{};
        if(progress.mode==2 || finite<=10)cmd={};
        if(fault)cmd={};
        navigator.nearest=front;
        bool peer_wait=false;
        bool wall_wait=false;
        if(!terrain_busy&&!wheeled&&guarded_search&&finite>10&&!hold_for_peer&&!fault&&!unavailable&&!encounter&&!traffic_paused){
          const bool swept_wall=disaster&&!near_wall.permits(p,rpy[2],cmd);
          wall_sweep_retreat&=wall_clearance.active();
          if(wall_sweep_retreat&&near_wall.clearance(p,rpy[2])>=1.25&&sar::distance(p,wall_sweep_origin)>.17){
            wall_clearance.cancel();
            wall_sweep_retreat=false;
          }
          if(wall_clearance.active()||std::abs(cmd[2])>=.12||swept_wall){
            navigator.inflate();
            const bool shallow_arc=wall_clearance.shallow_arc(navigator,p,rpy[2],front,cmd);
            if(shallow_arc)rescue.event(t,"wall_shallow_arc",0,p);
            const bool began=swept_wall&&!wall_clearance.active();
            if(swept_wall&&!wall_sweep_retreat){
              wall_sweep_retreat=true;
              wall_sweep_origin=p;
              sar::XY obstacle{};
              near_wall.clearance(p,rpy[2],&obstacle);
              rescue.event(t,"wall_sweep_return",0,obstacle);
            }
            if(began)wall_clearance.require_retreat();
            if(began||(!shallow_arc&&wall_clearance.engage(navigator,p,cmd[2]))){
              if(t-wall_last_seen>2.){
                wall_anchor=p;
                wall_progress_at=wall_started=t;
                wall_axis_retry=false;
              }
              rescue.event(t,swept_wall?"wall_sweep_guard":"wall_clearance",0,p);
            }
            if(wall_clearance.active()){
              wall_wait=true;
              wall_last_seen=t;
              cmd=wall_sweep_retreat?wall_clearance.axis_command(navigator,p,rpy[2],&near_wall):
                  wall_clearance.command(navigator,p,rpy[2]);
              if(full_search&&wall_clearance.active()){
                if(sar::distance(p,wall_anchor)>.07){wall_anchor=p;wall_progress_at=t;}
                if(!wall_axis_retry&&t-wall_progress_at>=2.4){
                  wall_axis_retry=true;
                  rescue.event(t,"wall_axis_retry",0,p);
                }
                if(wall_axis_retry)cmd=wall_clearance.axis_command(navigator,p,rpy[2],disaster?&near_wall:nullptr);
                const bool corridor=local_search&&local_corridor.observed_corridor(navigator,near_wall,p);
                if(local_search&&(wall_sweep_retreat||corridor||wall_lane_owner)&&(wall_lane_owner||cmd==sar::Command{})&&
                   (rescue.have_goal||operator_task.active())){
                  std::optional<sar::Command> local;
                  if(wall_lane_owner&&t<wall_rejoin_until&&
                     local_corridor.continue_safe(navigator,near_wall,p,rpy[2],front,rear,wall_rejoin_command))
                    local=wall_rejoin_command;
                  else if((local=local_corridor.reconnect(navigator,near_wall,p,rpy[2],front,rear))){
                    wall_rejoin_command=*local;
                    wall_rejoin_until=t+.32;
                  }
                  if(local){
                    cmd=*local;
                    if(!wall_rejoining)rescue.event(t,"wall_local_rejoin",0,p);
                    wall_rejoining=true;
                    wall_lane_owner|=corridor;
                    wall_rejoin_seen=t;
                  }else if(wall_lane_owner&&t-wall_rejoin_seen<.65){
                    cmd={};
                  }else{
                    wall_rejoining=false;
                    wall_lane_owner=false;
                  }
                  if(local_motion_log&&t-local_motion_log_at>=1.){
                    local_motion_log_at=t;
                    local_motion_log<<t<<','<<p.x<<','<<p.y<<','<<rpy[2]<<','<<front<<','<<rear<<','
                                    <<cmd[0]<<','<<cmd[1]<<','<<cmd[2]<<',';
                    for(size_t k=0;k<std::min<size_t>(12,navigator.path.size());++k)
                      local_motion_log<<navigator.path[k].x<<' '<<navigator.path[k].y<<' ';
                    local_motion_log<<',';
                    for(const auto point:near_wall.obstacles)local_motion_log<<point.x<<' '<<point.y<<' ';
                    local_motion_log<<std::endl;
                  }
                }
                if(wall_lane_owner||corridor){
                  navigator.ridge_on_route=false;
                  if(const auto ridge=navigator.ridge_command(p,rpy[2],front);ridge&&navigator.ridge_on_route&&
                       (*ridge)[0]>.0f&&local_corridor.continue_safe(navigator,near_wall,p,rpy[2],front,rear,*ridge)){
                    cmd=*ridge;
                    wall_clearance.cancel();
                    wall_wait=false;
                    rescue.event(t,"wall_ridge_handoff",0,p);
                  }else navigator.ridge_on_route=false;
                }
                if(wall_clearance.active()&&t-wall_started>12.&&wall_lane_owner&&
                   t-wall_progress_at<1.&&navigator.plan(p)){
                  wall_started=t;
                  rescue.event(t,"wall_local_replan",0,p);
                }
                if(wall_clearance.active()&&(t-wall_progress_at>7. || t-wall_started>12.)){
                  rescue.event(t,"wall_route_abandoned",0,p);
                  if(!operator_task.active())rescue.route_conflict(navigator,p,t);
                  wall_clearance.cancel();
                  wall_rejoining=false;
                  wall_lane_owner=false;
                  wall_last_seen=-10;
                  cmd={};
                }
              }
              rescue.locomotion.anchor=p;
              rescue.locomotion.last_time=t;
              if(rescue.active>=0)rescue.victims[rescue.active].hold=0;
            }
          }
          if(!wall_clearance.active()){wall_rejoining=false;wall_lane_owner=false;}
        }
        if(cooperative){
          rescue.update_claim(navigator);
          rescue.peak_map_cells=std::max(rescue.peak_map_cells,rescue.received_map_cells);
          rescue.peak_coverage_cells=std::max(rescue.peak_coverage_cells,rescue.received_coverage_cells);
          if(!traffic){
            if(hold_for_peer)peer_wait=true;
            else {
            const double d=sar::distance(p,*navigator.dynamic_peer);
            const double c=std::cos(rpy[2]), s=std::sin(rpy[2]);
            sar::XY projected{p.x+cmd[0]*c-cmd[1]*s,p.y+cmd[0]*s+cmd[1]*c};
            peer_wait=d<1.06 && sar::distance(projected,*navigator.dynamic_peer)<d-.005;
          }
          if(peer_wait){
            ++rescue.peer_wait_samples;
            cmd={};
            if(rescue.active>=0)rescue.victims[rescue.active].hold=0;
            rescue.locomotion.anchor=p;
            rescue.locomotion.last_time=t;
          }
          }
        }
        std::string new_traffic_state;
        if(traffic&&!unavailable&&!terrain_busy){
          if(traffic_paused||encounter)navigator.inflate();
          const bool travel_intent=encounter?!navigator.arrived:rescue.have_goal;
          auto decision=fleet?fleet_traffic.step(navigator,p,rpy[2],robot_id,peers,fresh,rear,t,cmd,travel_intent)
              :traffic_control.step(navigator,p,rpy[2],robot_id=="sduog-a",peer_motion,rear,t,cmd);
          if(decision){
            cmd=decision->command;
            new_traffic_state=decision->state;
            if(new_traffic_state=="traffic_replan"&&!encounter&&!operator_task.active())
              rescue.route_conflict(navigator,p,t);
            if(new_traffic_state!="passing"){
              rescue.locomotion.anchor=p;
              rescue.locomotion.last_time=t;
              if(rescue.have_goal)rescue.goal_since+=.1;
              if(rescue.active>=0)rescue.victims[rescue.active].hold=0;
            }
          }
          if(new_traffic_state!=traffic_state)
            rescue.event(t,new_traffic_state.empty()?"traffic_clear":new_traffic_state,0,p);
          traffic_state=new_traffic_state;
          if(fleet){
            const auto handoff=std::find_if(rescue.teammates.begin(),rescue.teammates.end(),[&](const auto& peer){
              return peer.offer.kind!='N'&&sar::near_claim(rescue.claim,peer.offer.kind,peer.offer.target);
            });
            if(handoff==rescue.teammates.end())accepted_offer={};
            else if(!sar::near_claim(accepted_offer,handoff->offer.kind,handoff->offer.target)){
              accepted_offer=handoff->offer;
              rescue.event(t,"handoff_accept",accepted_offer.kind,accepted_offer.target);
            }
          }
          if(!fleet&&cooperative&&rescue.peer_offer.kind!='N'&&
             sar::near_claim(rescue.claim,rescue.peer_offer.kind,rescue.peer_offer.target)&&
             !sar::near_claim(accepted_offer,rescue.peer_offer.kind,rescue.peer_offer.target)){
            accepted_offer=rescue.peer_offer;
            rescue.event(t,"handoff_accept",accepted_offer.kind,accepted_offer.target);
          }else if(!fleet&&rescue.peer_offer.kind=='N')accepted_offer={};
        }
        bool recovery_wait=false;
        if(!terrain_busy&&!navigator.recovery_peers.empty()){
          const sar::XY next{p.x+.2*(cmd[0]*cy-cmd[1]*sy),p.y+.2*(cmd[0]*sy+cmd[1]*cy)};
          for(const auto peer:navigator.recovery_peers){
            const double d=sar::distance(p,peer);
            recovery_wait|=d<1.73&&sar::distance(next,peer)<d-.001;
          }
          if(recovery_wait){
            cmd={};
            rescue.locomotion.anchor=p;
            rescue.locomotion.last_time=t;
            if(rescue.active>=0)rescue.victims[rescue.active].hold=0;
          }
        }
        if(recovery_wait&&!recovery_waiting)rescue.event(t,"recovery_envelope_wait",0,p);
        recovery_waiting=recovery_wait;
        if(unavailable||terrain_busy||(disaster&&!wheeled&&!near_wall.permits(p,rpy[2],cmd)))cmd={};
        const std::string nav_state=unavailable?"unavailable":terrain_busy?std::string(passage_engaged()?low_passage->state():active_step->state()):fault?"fault":finite<=10?"sensor_stop":recovery_wait?"recovery_envelope_wait":encounter&&navigator.arrived?"arrived":!traffic_state.empty()?traffic_state:encounter?"tracking":peer_wait?"peer_wait":wall_wait?"wall_clearance":operator_task.active()?operator_task.state():search_mode?rescue.state:progress.mode==2?"stalled":progress.mode==1?"backoff":navigator.arrived?"arrived":navigator.path.empty()?"blocked":"tracking";
        if(radio)radio->exchange(t,p,rpy[2],nav_state,rescue,unavailable?std::string{}:fleet_traffic.opponent);
        if(search_mode && tick%100==0 && !result_folder.empty()){
          if(disaster&&terrain_busy)rescue.state=nav_state;
          std::ofstream f(result_folder+"/rescue.json.tmp");f<<rescue.json();f.close();std::filesystem::rename(result_folder+"/rescue.json.tmp",result_folder+"/rescue.json");
          for(const auto& v:rescue.victims)if(v.confirmed){
            const auto image_path=result_folder+"/victim-"+std::to_string(v.id)+"-camera.jpg";
            if(!std::filesystem::exists(image_path))wb_camera_save_image(camera,image_path.c_str(),95);
          }
        }
        if(visualize && tick%100==0)view.publish(navigator,p,position[2],rpy[2],t,cmd,nav_state,(progress.attempts+(search_mode?rescue.motion_recoveries:0)));
        if(navlog)navlog<<t<<','<<p.x<<','<<p.y<<','<<rpy[2]<<','<<sar::distance(p,navigator.goal)<<','<<front<<','<<navigator.path.size()<<','<<navigator.scans<<','<<navigator.plans<<','<<(progress.attempts+(search_mode?rescue.motion_recoveries:0))<<','<<nav_state<<std::endl;
        if(!result_folder.empty() && tick%500==0)navigator.save(result_folder);
        autonomous_command=cmd;
        }
      }
      if(probe&&!probe_stopped){
        phase=t<2.?"probe_ready":"probe_drive";
        if(t>=2.&&!probe_arrived){
          if(probe_kind=="turn"){
            const double error=sar::wrap(probe_yaw-rpy[2]);
            if(terrain_motion){
              if(std::abs(error)<.065){
                if(std::abs(angular[2])>=.17)probe_stable_since=-1.;
                else{
                  if(probe_stable_since<0)probe_stable_since=t;
                  if(t-probe_stable_since>=1.50)probe_arrived=true;
                }
              }else{
                probe_stable_since=-1.;
                command[2]=float(std::copysign(std::clamp(std::abs(error)*1.4,.21,.30),error));
              }
            }else if(std::abs(error)<.035)probe_arrived=true;
            else command[2]=float(std::copysign(std::clamp(std::abs(error)*1.4,.20,.30),error));
          }else if(terrain_motion&&probe_kind=="flat"&&
                   position[0]>=probe_goal-(probe_stable_since<0?.01:.041)){
            if(probe_stable_since<0)probe_stable_since=t;
            if(t-probe_stable_since>=1.50)probe_arrived=true;
          }else if(position[0]>=probe_goal)probe_arrived=true;
          else{
            probe_stable_since=-1.;
            const double heading=terrain_motion&&probe_kind!="ridge"?
                std::clamp(-1.1*(position[1]-probe_lane),-.26,.26):0.;
            command={float(probe_speed),0,float(std::clamp(1.8*sar::wrap(heading-rpy[2]),-.32,.32))};
            if(terrain_motion&&probe_kind=="ridge"){
              // The controlled lane has a clear approach. Reverse a short
              // distance on motion failure, as the range-guarded mission does.
              const double run_in=position[0]-probe_start;
              probe_progress.update({position[0],position[1]},rpy[2],t,false,run_in>.45?2.:.55);
              if(probe_progress.mode==1)command[0]=run_in>.12?-.18f:0.f;
              if(probe_progress.mode==2)command={};
            }
          }
        }
        if(probe_arrived)phase="probe_hold";
      }
      if(autonomous){ command=autonomous_command; phase=search_mode?rescue.state:navigator.arrived?"arrived":"autonomous"; }
      bool stop = false;
      sar::SkillAction skill_request = sar::SkillAction::None;
      for (int key = wb_keyboard_get_key(); key != -1; key = wb_keyboard_get_key()) {
        if (skills) {
          const auto action = sar::skill_key(key);
          if (action != sar::SkillAction::None && skill_request != sar::SkillAction::Stop)
            skill_request = action;
        } else if (key == ' ') stop = true;
        if (!demo && !autonomous) switch (key) {
          case 'W': command[0] += .2f; break;
          case 'S': command[0] -= .2f; break;
          case 'A': command[1] += .15f; break;
          case 'D': command[1] -= .15f; break;
          case 'Q': command[2] += .35f; break;
          case 'E': command[2] -= .35f; break;
        }
      }
      if (stop) {
        operator_task.interrupted(navigator,rescue,{position[0],position[1]},t,"manual_stop");
        demo = false; autonomous=false; probe_stopped=true; if(visualize)view.scan.clear();
      }
      if (skills) {
        skill_request = skills->input(t,skill_request,command);
        if(skill_request==sar::SkillAction::Stop)
          operator_task.interrupted(navigator,rescue,{position[0],position[1]},t,"manual_stop");
        if(traverse_probe && !low_passage && !active_step && skill_request!=sar::SkillAction::Stop){
          const auto before=terrain_traversal.state_name();
          const bool beneath=wb_distance_sensor_get_value(roof_fore)<.24 ||
                             wb_distance_sensor_get_value(roof_aft)<.24;
          const auto request=terrain_traversal.step(*skill_feedback,skills->motion,terrain_observation,
              t>2. && command[0]>.08f && std::abs(command[2])<.17f,true,beneath,traverse_length);
          skill_request=request.action;
          if(terrain_traversal.busy()||terrain_traversal.unavailable()||terrain_observation.wall<.44)
            command={};
          if(before!=terrain_traversal.state_name())
            std::cout<<"[Terrain skill] t="<<t<<" "<<terrain_traversal.state_name()<<" "<<terrain_traversal.reason()<<std::endl;
          if(tick%50==0)terrain_log<<t<<','<<terrain_traversal.state_name()<<','<<terrain_traversal.reason()<<','
                                  <<terrain_observation.step_edge<<','<<terrain_observation.rise<<','
                                  <<terrain_observation.roof_edge<<','<<terrain_observation.overhead<<','
                                  <<terrain_observation.wall<<','<<beneath<<'\n';
        }
        if(adaptive&&!terrain_engaged()){
          if(skill_request!=sar::SkillAction::Stop)skill_request=sar::SkillAction::None;
          const sar::XY pose{position[0],position[1]};
          const auto before=self_righting.state();
          sar::RecoveryEvidence evidence;
          if(self_righting.busy()){
            evidence.map_recent=t-upright_map_at<4.75;
            evidence.peers_clear=peer_clear_for_skill(pose,t);
            if(skill_feedback->still() &&
               (self_righting.state()==sar::AdaptiveRecovery::State::Assessing ||
                (self_righting.state()==sar::AdaptiveRecovery::State::Righting &&
                 (skills->motion.owner_name()=="fallen"||skills->motion.owner_name()=="posture"))))
              evidence.open_ground=directional_recovery?
                  !overhead_before_fall&&sar::directional_recovery_space(navigator,pose,*skill_feedback):
                  sar::recovery_space(navigator,pose,.86);
          }
          const auto request=self_righting.step(*skill_feedback,skills->motion,evidence,ablation!="stop-on-fall");
          if(skill_request!=sar::SkillAction::Stop)skill_request=request.action;
          view.skill=self_righting.state_name();
          view.skill_reason=self_righting.reason();
          if(before!=self_righting.state()){
            rescue.event(t,"skill_"+std::string(self_righting.state_name()),0,pose);
            if(directional_recovery&&self_righting.state()==sar::AdaptiveRecovery::State::Righting)
              rescue.event(t,sar::side_recovery_pose(*skill_feedback)?"skill_side_sweep":"skill_full_sweep",0,pose);
            if(directional_recovery&&self_righting.unavailable()&&sar::side_recovery_pose(*skill_feedback)&&
               self_righting.reason()=="insufficient_clearance")
              rescue.event(t,"skill_side_sweep_blocked",0,pose);
            std::cout<<"[Adaptive] "<<robot_id<<" t="<<t<<" "<<view.skill<<" "<<view.skill_reason<<std::endl;
            if(!self_righting.busy()){
              wall_clearance.cancel();
              progress={};
              if(search_mode)rescue.resume_after_motion(navigator,pose,t);
              else{navigator.path.clear();navigator.arrived=false;}
              autonomous_command={};
              command={};
            }
          }
          if(self_righting.busy())command={};
          if(operator_task.interrupt_skill())skill_request=sar::SkillAction::Stop;
          if(operator_task.skill_active()&&skill_request==sar::SkillAction::None){
            const bool clearance=autonomous&&!self_righting.busy()&&peer_clear_for_skill(pose,t)&&
                t-upright_map_at<.4&&sar::recovery_space(navigator,pose,.86);
            skill_request=operator_task.skill_request(navigator,rescue,*skill_feedback,skills->motion,clearance);
            command={};
          }
        }
        if(low_passage&&!step_engaged()){
          const sar::XY pose{position[0],position[1]};
          const auto* velocity=wb_gps_get_speed_vector(gps);
          const double c=std::cos(rpy[2]),s=std::sin(rpy[2]);
          const sar::FootVector heading_speed{c*velocity[0]+s*velocity[1],-s*velocity[0]+c*velocity[1],velocity[2]};
          const sar::Command gyro_rate{float(angular[0]),float(angular[1]),float(angular[2])};
          const double fore_range=wb_distance_sensor_get_value(roof_fore);
          const double aft_range=wb_distance_sensor_get_value(roof_aft);
          const bool sensors_valid=std::isfinite(fore_range)&&std::isfinite(aft_range);
          const sar::PassageEvidence evidence{terrain_observation,sensors_valid?terrain_scan_at:-100.,
              peer_clear_for_skill(pose,t),fore_range<.24,aft_range<.24};
          const bool forward_intent=command[0]>.065&&std::abs(command[2])<.20;
          const double look=terrain_observation.roof_edge+1.05;
          const sar::XY beyond{pose.x+c*look,pose.y+s*look};
          const int beyond_cell=navigator.cell(beyond);
          const double gx=navigator.goal.x-pose.x,gy=navigator.goal.y-pose.y;
          const bool route_through=disaster&&rescue.have_goal&&
              gx*c+gy*s>terrain_observation.roof_edge+.85&&
              std::abs(sar::wrap(std::atan2(gy,gx)-rpy[2]))<.34;
          // A side glance while turning to a different route is not a request
          // to retry a nearby roof. Keep checks for forward motion and current overhead sensor returns.
          const bool roof_in_search_route=!showcase||!rescue.have_goal||route_through||evidence.fore||evidence.aft;
          const bool explore_passage=autonomous&&search_mode&&!rescue.finished&&roof_in_search_route&&
              (rescue.active<0||route_through)&&
              terrain_observation.roof_edge<.80&&beyond_cell>=0&&navigator.odds[beyond_cell]<2&&
              std::none_of(rescue.visited.begin(),rescue.visited.end(),[&](sar::XY old){return sar::distance(old,beyond)<.75;});
          const auto before=low_passage->state();
          const bool operator_stop=skill_request==sar::SkillAction::Stop;
          const auto request=low_passage->update(*skill_feedback,skills->motion,evidence,
              t>2.&&(forward_intent||explore_passage)&&!operator_task.active()&&!self_righting.busy(),
              tick%sar::kPolicySteps==0,dq,gyro_rate,sar::body_from_terrain(heading_speed,rpy[0],rpy[1]),
              skill_request,ablation!="low-reference");
          if(low_passage->busy()||low_passage->unavailable()||before!=low_passage->state()){
            command={};
            autonomous_command={};
            view.skill=low_passage->state();
            view.skill_reason=low_passage->reason();
          }
          if(!operator_stop&&request!=sar::SkillAction::None)skill_request=request;
          if(before!=low_passage->state()){
            rescue.event(t,std::string(low_passage->reason()),0,pose);
            std::cout<<"[Low passage] "<<t<<' '<<low_passage->state()<<' '<<low_passage->reason()<<std::endl;
            if(low_passage->reason()=="observed_low_roof")wall_clearance.cancel();
            if(low_passage->reason()=="terrain_passed"){
              progress={};
              if(search_mode)rescue.resume_after_motion(navigator,pose,t);
              else{navigator.path.clear();navigator.arrived=false;}
            }
          }
          if(probe&&terrain_observation.wall<.44)command={};
          if(tick%50==0)terrain_log<<t<<','<<low_passage->state()<<','<<low_passage->reason()<<','
              <<terrain_observation.step_edge<<','<<terrain_observation.rise<<','<<terrain_observation.roof_edge<<','
              <<terrain_observation.overhead<<','<<terrain_observation.wall<<','<<(evidence.fore||evidence.aft)<<','
              <<evidence.fore<<','<<evidence.aft<<','<<pose.x<<','<<pose.y<<','<<position[2]<<','<<rpy[2]<<std::endl;
        }
        if(active_step&&!passage_engaged()){
          const sar::XY pose{position[0],position[1]};
          const auto* velocity=wb_gps_get_speed_vector(gps);
          const double c=std::cos(rpy[2]),s=std::sin(rpy[2]);
          const sar::FootVector heading_speed{c*velocity[0]+s*velocity[1],-s*velocity[0]+c*velocity[1],velocity[2]};
          const sar::Command gyro_rate{float(angular[0]),float(angular[1]),float(angular[2])};
          const double dx=navigator.goal.x-pose.x,dy=navigator.goal.y-pose.y;
          const bool beyond=autonomous&&rescue.have_goal&&!navigator.path.empty()&&
              dx*c+dy*s>step_observation.edge+.24&&
              std::abs(sar::wrap(std::atan2(dy,dx)-rpy[2]))<.40;
          const bool forward=command[0]>.065&&(std::abs(command[2])<.20||beyond);
          const double heading=active_step->heading(rpy[2]);
          const auto outside_sweep=[&](const sar::TeamRadio::Packet& peer){
            // Radio sends every .5 s and Webots receives on the next .1 s tick.
            return t-peer.time<=.72&&sar::clear_of_step_sweep(peer.x-pose.x,peer.y-pose.y,heading);
          };
          const bool step_clear=!radio||(fleet?radio->all_fresh(t)&&
              std::all_of(radio->packets().begin(),radio->packets().end(),
                  [&](const auto& pair){return outside_sweep(pair.second);}):
              radio->peer(t)&&outside_sweep(*radio->peer(t)));
          const auto before=active_step->state();
          const auto request=active_step->update(*skill_feedback,skills->motion,step_observation,step_support,
              terrain_scan_at,step_clear,
              t>2.&&forward&&!operator_task.active()&&!self_righting.busy(),tick%sar::kPolicySteps==0,
              dq,gyro_rate,sar::body_from_terrain(heading_speed,rpy[0],rpy[1]),skill_request,ablation!="step-reference");
          if(step_engaged()||before!=active_step->state()){
            command={};
            autonomous_command={};
            view.skill=active_step->state();
            view.skill_reason=active_step->reason();
          }
          if(skill_request!=sar::SkillAction::Stop&&request!=sar::SkillAction::None)skill_request=request;
          if(before!=active_step->state()){
            rescue.event(t,std::string(active_step->reason()),0,pose);
            std::cout<<"[Active step] "<<t<<' '<<active_step->state()<<' '<<active_step->reason()<<std::endl;
            if(before=="gait")wall_clearance.cancel();
            if(active_step->reason()=="active_step_passed"){
              progress={};
              if(search_mode)rescue.resume_after_motion(navigator,pose,t);
              else{navigator.path.clear();navigator.arrived=false;}
            }
          }
          if(tick%50==0)step_log<<t<<','<<active_step->state()<<','<<active_step->reason()<<','
              <<step_observation.edge<<','<<step_observation.rise<<','<<step_observation.wall<<','<<step_observation.rough<<','
              <<pose.x<<','<<pose.y<<','<<position[2]<<','<<rpy[2]<<','<<skill_feedback->feet<<','
              <<step_support.spread<<','<<active_step->ground()<<','<<step_observation.level_ahead<<','
              <<step_observation.raised_end<<std::endl;
        }
        if(low_gait){
          const auto* velocity=wb_gps_get_speed_vector(gps);
          const double c=std::cos(rpy[2]),s=std::sin(rpy[2]);
          const sar::FootVector heading_speed{c*velocity[0]+s*velocity[1],-s*velocity[0]+c*velocity[1],velocity[2]};
          const sar::Command gyro_rate{float(angular[0]),float(angular[1]),float(angular[2])};
          skill_request=low_gait->update(*skill_feedback,skills->motion,skill_request,
              tick%sar::kPolicySteps==0,dq,gyro_rate,sar::body_from_terrain(heading_speed,rpy[0],rpy[1]));
        }
        if(rear_balance){
          const auto* speed=wb_gps_get_speed_vector(gps);
          const double c=std::cos(rpy[2]),s=std::sin(rpy[2]);
          const sar::Command gyro_rate{float(angular[0]),float(angular[1]),float(angular[2])};
          const sar::FootVector heading_speed{c*speed[0]+s*speed[1],-s*speed[0]+c*speed[1],speed[2]};
          const auto previous_state=rear_balance->state();
          skill_request=rear_balance->update(*skill_feedback,skills->motion,skill_request,tick%sar::kPolicySteps==0,
              dq,gyro_rate,sar::body_from_terrain(heading_speed,rpy[0],rpy[1]));
          if(previous_state!=rear_balance->state()){
            std::cout<<"[Rear balance] "<<t<<' '<<rear_balance->state()<<std::endl;
            if(rear_balance->state()=="stand")skills->motion.resume_from_supported_posture(*skill_feedback);
          }
          rear_balance->log(*skill_feedback,tick%sar::kPolicySteps==0);
          if(rear_balance->owns())command={};
        }
        if(!rear_balance||!rear_balance->owns())skills->motion.update(*skill_feedback,skill_request);
        if (skills->motion.take_reset()) {
          policy->reset_history();
          targets = q;
          compact_targets=q;
          previous_virtual_valid=false;
        }
        if (!skills->motion.gait()) command = {};
        phase = skills->motion.owner_name();
      }
      if (stop || fault || t < 1.0) command = {};
      command[0] = std::clamp(command[0], -.2f, wheeled?.42f:.2f);
      command[1] = wheeled?0.f:std::clamp(command[1], -.15f, .15f);
          if(wheeled&&command[0]==0&&std::abs(command[2])>=.12)command[2]*=2.f;
      const float turn_limit=wheeled?.75f:.35f;
      command[2] = std::clamp(command[2], -turn_limit, turn_limit);
      const sar::Command requested=command;
      if(terrain_motion){
        const sar::XY p{position[0],position[1]};
        const int cell=navigator.cell(p);
        const bool calm=traffic_state.empty()&&(!radio||!std::any_of(navigator.dynamic_peers.begin(),
            navigator.dynamic_peers.end(),[&](sar::XY peer){return sar::distance(p,peer)<1.55;}));
        const double direction=rpy[2]+std::atan2(command[1],command[0]);
        const sar::XY ahead{p.x+.45*std::cos(direction),p.y+.45*std::sin(direction)};
        const bool translate=(probe&&probe_kind=="flat")||(calm&&cell>=0&&navigator.nearest>.8
            &&navigator.odds[cell]<0&&navigator.visible(p,ahead));
        const bool turn=(probe&&probe_kind=="turn")||(calm&&cell>=0&&navigator.odds[cell]<0
            &&navigator.clearance[cell]>.60&&navigator.nearest>.65);
        const int next=navigator.cell(ahead);
        const double lateral_error=probe?position[1]-probe_lane:navigator.ridge_lateral_error;
        const bool compact=(probe&&probe_kind=="ridge")||(measured_terrain&&navigator.ridge_on_route&&calm
            &&cell>=0&&navigator.clearance[cell]>=navigator.footprint&&navigator.visible(p,ahead));
        const bool surface=(compact&&std::abs(lateral_error)<.075)
          || (probe&&(probe_kind=="step"||probe_kind=="stairs"||probe_kind=="ramp"||probe_kind=="rubble"))
          || (measured_terrain&&turn&&translate&&next>=0&&navigator.terrain[next]>=sar::Navigator::Low
            &&navigator.terrain[next]<sar::Navigator::Raised&&navigator.clearance[next]>.55);
        command=motion.apply(requested,{t,p.x,p.y,rpy[2],rpy[0],rpy[1],translate,turn,surface,compact,lateral_error});
        if(disaster&&command!=requested&&!near_wall.permits(p,rpy[2],command))command=requested;
      }
      if(visualize && !autonomous && tick%100==0)view.publish(navigator,{position[0],position[1]},position[2],rpy[2],t,command,fault?"fault":(command[0]==0 && command[1]==0 && command[2]==0)?"manual_stop":"manual",(progress.attempts+(search_mode?rescue.motion_recoveries:0)));
      if (phase != last_phase) {
        std::cout << '[' << (wheeled?"ROSbot":"SDUog") << "] t=" << t << " phase=" << phase << std::endl;
        last_phase = phase;
      }
      const bool skill_owns_joints = skills && !skills->motion.gait();
      const bool rear_owns=rear_balance&&rear_balance->owns();
      const bool compact=skills&&skills->motion.compact_gait();
      if (!wheeled && !fault && !rear_owns && (!skill_owns_joints || skills->motion.handoff() || compact) &&
          t >= 1.0 && tick % sar::kPolicySteps == 0) {
        const sar::Command omega{float(angular[0]), float(angular[1]), float(angular[2])};
        const auto gravity=sar::projected_gravity(rpy[0],rpy[1]);
        if(compact){
          constexpr double offset=.117;
          const auto nominal=sar::offset_foot_height(q,-offset);
          sar::Joints nominal_velocity{};
          if(previous_virtual_valid)
            for(unsigned i=0;i<nominal.size();++i)
              nominal_velocity[i]=std::clamp((nominal[i]-previous_virtual[i])/.02f,-12.f,12.f);
          previous_virtual=nominal;
          previous_virtual_valid=true;
          const auto gait_target=policy->step(nominal,nominal_velocity,omega,gravity,skills->motion.compact_command(*skill_feedback));
          compact_targets=sar::offset_foot_height(gait_target,offset);
        }else targets = policy->step(q,dq,omega,gravity,command);
      }
      double max_torque = 0;
      sar::Joints applied_targets{},applied_torques{};
      const bool passage_owns=low_passage&&low_passage->owns();
      const bool step_owns=active_step&&active_step->owns();
      const sar::Joints* learned_target=passage_owns?&low_passage->target():
          step_owns?&active_step->target():low_gait&&low_gait->owns()?&low_gait->target():nullptr;
      const double torque_limit = rear_owns?sar::RearBalance::torque_limit:
          learned_target?sar::LowGaitPolicy::torque_limit:skills?skills->motion.torque_limit(t):24.;
      if(wheeled)wheel_drive.command(command[0],command[2]);
      for (int i = 0; !wheeled && i < 12; ++i) {
        const double alpha = std::clamp(t / .8, 0., 1.);
        double target = t < 1.0 ? initial[i] + alpha * (sar::kNeutral[i] - initial[i]) : targets[i];
        double kp = t < 1.0 ? 150. : 25.;
        double kd = t < 1.0 ? 1. : .5;
        double velocity = dq[i];
        bool damp = fault;
        if (skill_owns_joints) {
          target = compact ? compact_targets[i] : skills->motion.target()[i];
          kp = skills->motion.kp();
          kd = skills->motion.kd();
          damp = skills->motion.damping(*skill_feedback);
          if (skills->motion.soft_landing()) velocity = skill_dq[i];
          if (skills->motion.handoff()) {
            const double weight = skills->motion.policy_weight(t);
            target += weight*(targets[i]-target);
            kp += weight*(25.-kp);
            kd += weight*(.5-kd);
          }
        }
        if(learned_target){
          target=(*learned_target)[i];
          kp=sar::LowGaitPolicy::kp;
          kd=sar::LowGaitPolicy::kd;
        }
        if(rear_owns){
          target=rear_balance->target()[i];
          kp=sar::RearBalance::kp;
          kd=sar::RearBalance::kd;
        }
        if(rear_balance&&rear_balance->braces_stop(*skill_feedback)){
          if(skills->motion.owner_name()=="emergency"||skills->motion.action_name()=="release")
            target=rear_balance->stop_pose()[i];
          kp=70.;
          kd=2.4;
        }
        const double lower = wb_motor_get_min_position(motors[i]) + .01;
        const double upper = wb_motor_get_max_position(motors[i]) - .01;
        target = std::clamp(target, lower, upper);
        double torque = damp ? -1.5 * dq[i] : kp * (target - q[i]) - kd * velocity;
        if (damp && skills) {
          // Limit overextension during a fall while keeping a compliant joint.
          torque += std::clamp(18.*(std::clamp(double(q[i]),lower,upper)-q[i]),-5.,5.);
        }
        torque = std::clamp(torque, -torque_limit, torque_limit);
        if (!std::isfinite(torque)) throw std::runtime_error("Nonfinite motor torque");
        wb_motor_set_torque(motors[i], torque);
        if(skills){applied_targets[i]=target;applied_torques[i]=torque;}
        max_torque = std::max(max_torque, std::abs(torque));
      }
      if (skills) skills->record(tick,*skill_feedback,position,rpy,skill_request,
                                 compact?skills->motion.compact_command(*skill_feedback):command,max_torque,
                                 applied_targets,applied_torques,rear_owns?rear_balance->state():std::string_view{});
      if(low_gait&&tick%sar::kPolicySteps==0)low_gait->log(*skill_feedback,max_torque);
      if (telemetry && tick % 10 == 0) {
        telemetry << t << ',' << (fault ? "fault" : phase);
        for (int i = 0; i < 3; ++i) telemetry << ',' << position[i];
        for (int i = 0; i < 3; ++i) telemetry << ',' << rpy[i];
        for (float v : command) telemetry << ',' << v;
        telemetry << ',' << max_torque;
        if(probe||terrain_motion){
          for(float v:requested)telemetry << ',' << v;
          telemetry << ',' << int(motion.skill());
        }
        telemetry << '\n';
      }
      ++tick;
    } while (wb_robot_step(sar::kStepMs) != -1);
  } catch (const std::exception& e) {
    std::cerr << "[SDUog] FATAL: " << e.what() << std::endl;
    // A failed inference must never leave the last driving torque latched.
    if (wheels_ready) wheel_drive.command(0,0);
    if (devices_ready) for (auto motor : motors) wb_motor_set_torque(motor, 0.);
    wb_robot_step(sar::kStepMs);
    wb_robot_cleanup();
    return 1;
  }
  wb_robot_cleanup();
  return 0;
}
