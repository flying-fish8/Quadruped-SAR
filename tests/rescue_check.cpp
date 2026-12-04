#include "peer_traffic.hpp"
#include "fleet_traffic.hpp"
#include "cooperative_clearance.hpp"
#include "rescue.hpp"
#include "mission_command.hpp"
#include "step_lookahead.hpp"
#include <iostream>
#include <stdexcept>
void require(bool b,const char* message){if(!b)throw std::runtime_error(message);}
void step_lookahead_contract(){
  sar::StepLookahead scan(0.);
  for(int i=0;i<6;++i)scan.add(.32+i*.03,.08,0.);
  for(int i=0;i<8;++i)scan.add(.60+i*.02,-.14,.025);
  require(scan.describe().rise==0.,"Single-sided return was treated as a traversable deck");
  for(int i=0;i<4;++i)scan.add(.60+i*.004,.14,.025);
  require(scan.describe().rise==0.,"Vertical lip without depth was treated as a deck");
  for(int i=0;i<8;++i)scan.add(.63+i*.02,.14,.025);
  scan.add(.42,.05,.30);
  const auto view=scan.describe();
  require(std::abs(view.rise-.025)<.001&&view.edge>.58&&view.wall<.43&&!view.rough,
          "Paired deck or nearer obstacle recognition failed");
  sar::StepLookahead landing(.025,0.);
  for(double y:{-.14,.14})for(int i=0;i<8;++i)landing.add(.32+.10*i,y,.025);
  require(landing.describe().level_ahead&&landing.describe().raised_end>1.,
          "Continuous landing and elevation relative to entry ground were not retained");
  for(double y:{-.14,.14})for(int i=0;i<4;++i)landing.add(.38+.12*i,y,0.);
  require(!landing.describe().level_ahead,
          "Gaps exposing an underlying floor were treated as a continuous landing");
  sar::StepLookahead debris(0.);
  debris.add(.55,.12,.026);
  debris.add(1.13,.12,.04);
  debris.add(1.12,.15,.22);
  const auto approach=debris.describe();
  require(approach.raised_end==.55&&approach.wall==1.12,
          "The base of a high obstacle extended the low terrain bounds");
  require(!sar::clear_of_step_sweep(1.30,.1,0.)&&!sar::clear_of_step_sweep(-.8,.1,0.)
          &&sar::clear_of_step_sweep(-1.,-.7,0.)&&!sar::clear_of_step_sweep(.1,1.30,1.5708),
          "The heading-aligned step sweep missed a peer or retained an unrelated peer");
}

void deferred_disaster_task(){
  sar::Navigator nav;
  std::fill(nav.odds.begin(),nav.odds.end(),-6);
  nav.inflate();
  sar::Rescue rescue;
  rescue.disaster_search=true;
  const sar::XY pose{0.,0.};
  rescue.flood(nav,pose);
  sar::VictimTrack clue;
  clue.position={1.7,0.};
  clue.sightings=4;
  clue.last=10.;
  clue.defer_until=15.;
  rescue.victims.push_back(clue);
  require(rescue.wait_for_recheck(nav,10.,pose)&&rescue.wait_for_recheck(nav,14.9,pose),
          "Recoverable deferred observation allowed a premature terminal state");
  require(!rescue.wait_for_recheck(nav,15.,pose),
          "Deferred observation kept the team pending after the retry time");
}

void clue_view_respects_wall(){
  sar::Navigator nav;
  nav.known_only=true;
  nav.footprint=.20;
  std::fill(nav.odds.begin(),nav.odds.end(),-6);
  for(int c=0;c<sar::Navigator::count;++c){
    if(std::abs(nav.centre(c).y)<.06){nav.odds[c]=9;nav.heights[c]=.9;}
  }
  nav.inflate();
  sar::Rescue rescue;
  rescue.disaster_search=true;
  rescue.flood(nav,{0.,-2.});
  rescue.receive_clue({0.,1.7},false,10001);
  require(!rescue.select_clue_view(nav,10.),"A measured wall cannot serve as a clue observation route");
}

void operator_contract(){
  const auto now=std::chrono::system_clock::now().time_since_epoch();
  const auto folder=std::filesystem::temp_directory_path()/("sar-command-"+std::to_string(now.count()));
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup(){std::error_code ignored;std::filesystem::remove_all(path,ignored);}
  } cleanup{folder};
  sar::MissionCommand command((folder/"solo").string());
  sar::Navigator nav;
  sar::Rescue rescue;
  std::fill(nav.odds.begin(),nav.odds.end(),-6);
  const double wall=std::chrono::duration<double>(now).count();
  const sar::XY start{0,0};
  auto mailbox=[&](std::string id,const char* action,double x,double deadline,const char* argument="-"){
    std::ofstream(folder/"solo"/"request")<<std::fixed<<id<<' '<<action<<' '<<x<<" 0 1.2 "
        <<argument<<' '<<deadline<<'\n';
  };
  auto receipt=[&](const std::string& id){
    std::ifstream file(folder/"solo"/(id+".json"));
    return std::string(std::istreambuf_iterator<char>(file),{});
  };
  const std::string lost(24,'a'),accepted(24,'b'),stale(24,'c'),expired(24,'d'),refused(24,'e');
  mailbox(lost,"navigate",1.,wall+5.);
  command.poll(nav,rescue,start,2.,true,true,false,false);
  require(receipt(lost).find("command_link_lost")!=std::string::npos&&!command.active(),"Missing lease accepted a task");
  std::ofstream(folder/"lease")<<std::fixed<<wall+2.;
  mailbox(stale,"navigate",1.,wall+5.);
  command.poll(nav,rescue,start,2.,true,false,false,false);
  require(receipt(stale).find("peer_radio_stale")!=std::string::npos&&!command.active(),"Stale peer data accepted a task");
  mailbox(expired,"navigate",1.,wall-1.);
  command.poll(nav,rescue,start,2.,true,true,false,false);
  require(receipt(expired).find("request_deadline")!=std::string::npos&&!command.active(),"Old request replayed");
  mailbox(refused,"skill",0.,wall+5.,"paw");
  command.poll(nav,rescue,start,2.,true,true,true,false);
  require(receipt(refused).find("skill_clearance")!=std::string::npos&&!command.active(),"Skill ignored its live clearance gate");
  mailbox(accepted,"navigate",1.,wall+5.);
  command.poll(nav,rescue,start,2.,true,true,false,false);
  require(command.active()&&!nav.path.empty(),"Controller did not use the shared run lease and observed map");
  std::filesystem::remove(folder/"lease");
  command.poll(nav,rescue,start,5.,true,true,false,false);
  require(!command.active()&&nav.path.empty()&&rescue.survey_reason=="motion_resume"&&
      receipt(accepted).find("expired")!=std::string::npos,"Lease loss did not release the route to autonomy");
}
int main(){
  operator_contract();
  step_lookahead_contract();
  deferred_disaster_task();
  clue_view_respects_wall();
  std::vector<unsigned char> image(320*240*4,70);
  // A 0.4 m diameter marker at a calibrated depth, with a deeply shaded half.
  for(int y=20;y<190;++y)for(int x=140;x<180;++x){int k=4*(y*320+x);image[k]=image[k+1]=0;image[k+2]=x<160?145:36;}
  auto d=sar::detect_markers(image.data(),320,240,1.3,{1,2},0);
  const auto marker_image=image;
  require(d.size()==1,"Shading split one marker into multiple silhouettes");
  double depth=.4*320/(2*std::tan(.65)*40);
  require(std::abs(d[0].position.x-(1+.24+depth))<.02,"Calibrated monocular depth mismatch");
  sar::Navigator nav;sar::Rescue rescue;
  for(int i=0;i<6;++i)rescue.observe(nav,{1,2},0,2+i*.2,image.data(),320,240,1.3);
  require(rescue.victims.size()==1&&rescue.victims[0].sightings==6,"Temporal association duplicated a stationary victim");
  image.assign(image.size(),70);
  require(sar::detect_markers(image.data(),320,240,1.3,{1,2},0).empty(),"Blank image created a victim");
  for(int y=90;y<130;++y)for(int x=140;x<180;++x){int k=4*(y*320+x);image[k]=image[k+1]=0;image[k+2]=145;}
  require(sar::detect_markers(image.data(),320,240,1.3,{1,2},0).empty(),"Squat red distractor passed the marker shape gate");
  // Two observed islands separated by unknown space must not be linked as a safe route.
  for(int c=0;c<sar::Navigator::count;++c){auto p=nav.centre(c);if(p.y>0&&p.y<2&&((p.x>0&&p.x<1)||(p.x>2&&p.x<3)))nav.odds[c]=-6;}
  nav.known_only=true;nav.goal={2.5,1};require(!nav.plan({.5,1}),"Exploration planned through unknown cells");
  sar::Navigator room;for(int c=0;c<sar::Navigator::count;++c){auto p=room.centre(c);if(p.x>0&&p.x<3&&p.y>0&&p.y<2)room.odds[c]=-6;}
  room.inflate();sar::Rescue mission;sar::VictimTrack victim;victim.position={2,1};victim.id=1;victim.sightings=10;mission.victims.push_back(victim);mission.active=0;mission.scanning=false;
  // A previous goal's arrival tolerance must not deadlock the close approach.
  room.goal={.95,1};room.arrived=true;
  auto approach=mission.step(room,{.78,1},0,10,5);
  require(approach[0]>0,"Arrival at an old goal prevented a closer confirmation viewpoint");
  // Stop/align hysteresis must tolerate gait-induced IMU yaw oscillations.
  double yaw=-.25;
  for(int i=0;i<70&&!mission.victims[0].confirmed;++i){double t=11+i*.1;mission.victims[0].last=t;auto cmd=mission.step(room,{.9,1},yaw+(i%2?.015:-.015),t,5);yaw+=cmd[2]*.1;}
  require(mission.victims[0].confirmed,"Yaw jitter prevented a sustained visual confirmation");
  // An empty start with a mapped frontier should depart without a full rotation.
  sar::Navigator start;start.scans=20;
  for(int c=0;c<sar::Navigator::count;++c){auto p=start.centre(c);if(p.x>-1&&p.x<3&&p.y>-1&&p.y<2)start.odds[c]=-6;}
  sar::Rescue empty;
  for(int i=0;i<25;++i){double t=2+i*.1;empty.step(start,{0,0},0,t,5);if(empty.have_goal)break;}
  require(empty.exploration_goals==1&&!empty.scanning,"Empty start waited for an unnecessary full scan");
  // A geometrically nearer victim behind a partition costs more to reach.
  sar::Navigator partition;
  for(int c=0;c<sar::Navigator::count;++c){auto p=partition.centre(c);if(p.x>-1&&p.x<4&&p.y>-3&&p.y<4)partition.odds[c]=-6;if(p.x>1.4&&p.x<1.6&&p.y>-2&&p.y<2)partition.odds[c]=12;}
  partition.inflate();sar::Rescue order;
  sar::VictimTrack near;near.id=1;near.position={2.4,0};near.sightings=10;
  auto accessible=near;accessible.id=2;accessible.position={0,3};order.victims={near,accessible};order.flood(partition,{0,0});
  auto choice=order.rank_targets(partition,{0,0},0,10);
  require(choice.index==1,"Victim ranking ignored the real obstacle detour");
  order.active=0;order.scanning=false;order.last_switch=0;
  order.step(partition,{0,0},0,10,5);
  require(order.active==1&&order.switches==1,"A substantially cheaper newly known victim did not preempt a distant target");
  order.last_switch=10;order.active=0;order.step(partition,{0,0},0,11,5);
  require(order.active==0,"Target switching ignored its anti-oscillation cooldown");
  sar::Navigator margin;int centre=margin.cell({0,0});margin.odds[centre]=-6;margin.clearance[centre]=.4;
  sar::Rescue candidates;require(candidates.free(margin,centre),"Legacy footprint unexpectedly rejected a free candidate");
  margin.footprint=.46;require(!candidates.free(margin,centre),"Frontier candidates disagreed with the planner safety radius");
  sar::Navigator open;std::fill(open.odds.begin(),open.odds.end(),-6);
  sar::Rescue stuck;stuck.scanning=false;stuck.set_goal(open,{2,0},10);bool saw_recovery=false;
  for(int i=0;i<70;++i){auto cmd=stuck.step(open,{.5,0},0,10+i*.1,.75);saw_recovery|=stuck.state=="backoff"&&cmd[0]<-.15;}
  require(saw_recovery&&stuck.motion_recoveries==1,"Low-speed physical stagnation did not trigger one bounded rear-guarded recovery");
  for(int i=70;i<200;++i)stuck.step(open,{.5,0},0,10+i*.1,.75);
  require(stuck.motion_recoveries==2,"A stalled goal retried backoff without a bound");
  sar::Rescue rear_blocked;rear_blocked.scanning=false;rear_blocked.set_goal(open,{2,0},10);bool reversed=false;
  for(int i=0;i<100;++i){auto cmd=rear_blocked.step(open,{.5,0},0,10+i*.1,.75,.5);reversed|=cmd[0]<0;}
  require(!reversed&&rear_blocked.finished&&rear_blocked.state=="motion_blocked","A blocked rear sensor allowed unsafe recovery");
  sar::Rescue jitter;sar::VictimTrack close;close.id=1;close.position={1.17,0};close.sightings=10;jitter.victims.push_back(close);jitter.active=0;jitter.scanning=false;
  for(int i=0;i<35&&!jitter.victims[0].confirmed;++i){double t=10+i*.1;jitter.victims[0].last=t;jitter.victims[0].position.x=i%2?1.20:1.17;jitter.step(open,{0,0},0,t,5);}
  require(jitter.victims[0].confirmed,"Small ranging jitter repeatedly cancelled close confirmation");
  sar::Rescue lost;close.last=1;close.position={1.1,0};lost.victims.push_back(close);lost.active=0;lost.scanning=false;
  lost.step(open,{0,0},0,20,5);
  require(lost.active==0&&lost.state=="confirming","A stale image was rejected before the newly aligned camera could sample");
  for(int i=1;i<16&&!lost.recon;++i)lost.step(open,{0,0},0,20+i*.1,5);
  require(lost.active==-1&&lost.recon&&lost.survey_reason=="reacquire","Stale observation left a robot confirming forever");
  for(int i=16;i<120;++i)lost.step(open,{0,0},0,20+i*.1,5);
  require(!lost.victims[0].confirmed&&lost.active<0,"A lost stale target was immediately selected again");
  sar::Rescue memory;auto far=close;far.position={3,0};far.last=1;memory.victims.push_back(far);memory.flood(open,{0,0});
  require(memory.rank_targets(open,{0,0},0,100).index==0,"A valid occluded distant victim was forgotten just because it was old");
  sar::Rescue reacquired;auto uncertain=close;uncertain.position=d[0].position;uncertain.position.y+=.7;uncertain.reacquiring=true;reacquired.victims.push_back(uncertain);
  for(int i=0;i<3;++i)reacquired.observe(open,{1,2},0,30+i*.2,marker_image.data(),320,240,1.3);
  require(reacquired.victims.size()==1&&sar::distance(reacquired.victims[0].position,d[0].position)<.05,"Reacquisition duplicated or failed to correct an uncertain track");
  // Lose an existing frontier route mid-trip (goal age differs from outage age).
  sar::Navigator cut;
  std::fill(cut.odds.begin(),cut.odds.end(),-6);
  sar::Rescue reroute;reroute.scanning=false;reroute.set_goal(cut,{3,0},19);
  require(reroute.step(cut,{0,0},0,20,5)[0]>0,"Initial route missing");
  for(int y=0;y<cut.ny;++y)cut.odds[y*cut.nx+cut.cell({1,0})%cut.nx]=12;
  require(reroute.step(cut,{0,0},0,21,5)==std::array<float,3>{}&&reroute.state=="replanning","No path reported as moving");
  reroute.step(cut,{0,0},0,22,5);
  require(reroute.have_goal,"Transient route loss cancelled an old goal too early");
  for(int i=0;i<=111&&!reroute.scanning;++i)reroute.step(cut,{0,0},0,22+i*.1,5);
  require(!reroute.have_goal&&reroute.scanning&&!reroute.finished&&reroute.motion_recoveries<=1,"Unreachable goal waited for physical backoff");
  require(reroute.retry_later({3.1,0},34,{0,0})&&!reroute.retry_later({3.1,0},50,{0,0}),"Failed frontier retry is not bounded");
  require(sar::fuse_cell(0,1)<0 && sar::fuse_cell(0,2)>=2 &&
          sar::fuse_cell(6,1)==6 && sar::fuse_cell(-6,2)==-6,
          "Shared map must fill unknown cells and retain strong local evidence");
  require(!sar::peer_wins(1.0,1.1,true) && sar::peer_wins(1.1,1.0,false) &&
          sar::peer_wins(3.0,1.0,true), "Claim ordering must be deterministic and favor the cheaper route");
  sar::Rescue shared;shared.cooperative=true;
  shared.receive_clue({1,0},false);shared.receive_clue({1.05,.05},false);
  require(shared.victims.size()==1&&shared.victims[0].remote_only&&shared.victims[0].last==0,
          "Received observations must not count as local visual evidence");
  shared.receive_clue({1.04,.03},true);
  shared.receive_clue({1.05,.04},true);
  shared.flood(open,{0,0});
  require(shared.peer_confirmed.size()==1&&shared.rank_targets(open,{0,0},0,20).index<0,
          "Peer confirmation must suppress redundant assignment without becoming a local confirmation");
  sar::Rescue projection;
  projection.peer_confirmed.push_back({1.4,0});
  const sar::Detection partial{{2.10,.10},0,0,0,0,0,2.102,.048};
  const sar::Detection separate{{1.40,.61},0,0,0,0,0,1.527,.411};
  require(projection.matches_confirmed_projection(partial,{0,0},0),
          "A farther partial view of an already confirmed marker must not create a new track");
  require(!projection.matches_confirmed_projection(separate,{0,0},0),
          "A separate bearing must remain eligible for independent visual confirmation");
  open.dynamic_peer=sar::XY{1.,0.};open.inflate();
  require(open.clearance[open.cell({1.5,0})]<open.footprint&&open.odds[open.cell({1.5,0})]<0,
          "Moving peer must affect route clearance without polluting map evidence");
  open.dynamic_peer.reset();open.inflate();
  require(open.clearance[open.cell({1.5,0})]>=open.footprint,"Peer obstacle must expire without leaving a wall");
  sar::Navigator wall;
  std::fill(wall.odds.begin(),wall.odds.end(),-6);
  for(int y=0;y<wall.ny;++y)wall.odds[y*wall.nx+wall.cell({1,0})%wall.nx]=12;
  wall.inflate();
  sar::CooperativeClearance space;
  require(space.engage(wall,{.57,0},.32f),"A turn inside the clearance margin needs protection");
  auto away=space.command(wall,{.57,0},0);
  require(away[0]<-.12f&&away[2]==0,"Clearance recovery should translate away from the wall before turning");
  space.command(wall,{.33,0},0);
  require(!space.active(),"Restored clearance must release the turn guard");
  const sar::XY at_buffer{wall.centre(wall.cell({1,0})).x-.50,0};
  const std::array<float,3> gentle{.18f,0,.15f};
  require(space.shallow_arc(wall,at_buffer,1.57079632679,.9,gentle),
          "An observed shallow forward arc can follow the outer edge of the retreat buffer");
  require(!space.shallow_arc(wall,at_buffer,0,.9,gentle),
          "An arc approaching the wall still requires retreat");
  require(!space.shallow_arc(wall,at_buffer,1.57079632679,.55,gentle),
          "A nearer live return prevents the arc");
  sar::PeerTraffic high, low;
  sar::Navigator bay;std::fill(bay.odds.begin(),bay.odds.end(),-6);bay.inflate();
  auto leader=sar::PeerMotion{{-1.1,0},0,"tracking"};
  auto follower=sar::PeerMotion{{1.1,0},3.141592653589793,"tracking"};
  const std::array<float,3> forward{.18f,0,0}, stopped{};
  require(high.step(bay,leader.position,leader.yaw,true,follower,4,10,forward)->command==stopped,
          "Higher priority must stop before the bay has been cleared");
  auto retreat=low.step(bay,follower.position,follower.yaw,false,leader,4,10,forward);
  require(retreat&&std::abs(retreat->command[1])>.14,
          "A head-on robot with observed lateral space should yield sideways");
  require(low.step(bay,follower.position,follower.yaw,false,std::nullopt,4,10,forward)->command==stopped,
          "A stale peer must interrupt an active yield safely");
  follower.position.y=-1.24;follower.state="yield_hold";
  require(high.step(bay,leader.position,leader.yaw,true,follower,4,10,forward)->command==forward,
          "An explicit bay hold should authorize passage");
  sar::PeerTraffic bay_hold;
  bay_hold.step(bay,{1.1,0},follower.yaw,false,leader,4,10,forward,true);
  require(std::string_view(bay_hold.step(bay,{1.1,1.22},follower.yaw,false,leader,4,12,forward,true)->state)=="yield_hold",
          "Reaching the bay must announce a hold");
  require(std::string_view(bay_hold.step(bay,{1.1,1.17},follower.yaw,false,leader,4,12.2,forward,true)->state)=="yield_hold",
          "Standing gait jitter must not revoke an established bay hold");
  sar::PeerTraffic post_pass;
  auto nearby=sar::PeerMotion{{1.08,0},0,"arrived"};
  auto detour=post_pass.step(bay,{0,0},0,false,nearby,4,20,forward);
  require(detour&&std::string_view(detour->state)=="peer_detour"&&detour->command[0]<0,
          "After passing, replan out of a stalled approach by gaining separation");
  nearby.position.x=.89;
  require(post_pass.step(bay,{0,0},0,false,nearby,4,20.1,forward)->command==stopped,
          "The escape option cannot override the hard minimum separation");
  sar::FleetTraffic fleet;
  std::vector<sar::FleetPeer> fleet_peers{{"b",{{1.2,0},3.141592653589793,"tracking"},"none"}};
  require(!fleet.step(bay,{-1.2,0},0,"a",fleet_peers,true,4,9,stopped,false),
          "A parked robot must not start contesting a passing lane");
  auto action=fleet.step(bay,{-1.2,0},0,"a",fleet_peers,true,4,10,forward);
  require(action&&std::string_view(action->state)=="flow_prepare"&&action->command[2]<0,
          "An observed wide corridor should allow a right-side approach");
  fleet_peers[0].motion.state="flow_prepare";
  fleet_peers[0].opponent="a";
  action=fleet.step(bay,{-1.2,0},0,"a",fleet_peers,true,4,10.5,forward);
  require(action&&std::string_view(action->state)=="flow_passing"&&action->command[0]>0,
          "Acknowledging the passing lane should allow both robots to advance");
  fleet_peers.push_back({"c",{{-1.2,.89},0,"tracking"},"none"});
  require(fleet.step(bay,{-1.2,0},0,"a",fleet_peers,true,4,10.6,forward)->command==stopped,
          "A third robot must retain its hard safety margin during a passing maneuver");
  require(fleet.step(bay,{-1.2,0},0,"a",fleet_peers,false,4,11,forward)->command==stopped,
          "Loss of a required peer must stop the fleet maneuver");
  sar::FleetTraffic parked_lane;
  std::vector<sar::FleetPeer> parked_peers{{"b",{{1.16,0},0,"arrived"},"none"},
                                         {"c",{{0,2},0,"arrived"},"none"}};
  action=parked_lane.step(bay,{0,0},0,"a",parked_peers,true,4,20,forward);
  require(action&&std::string_view(action->state)=="peer_detour"&&action->command[0]<0,
          "A clear detour must open space from parked traffic without dropping the fleet guard");
  const int curb=bay.cell({1,1});
  bay.terrain[curb]=1;
  bay.inflate();
  require(bay.clearance[curb]>.46,"Low deck must remain traversable for a legged robot");
  bay.wheeled=true;
  bay.inflate();
  require(bay.clearance[curb]==0,"A wheel route must avoid a detected low deck edge");
  sar::Rescue stalled;
  stalled.disaster_search=true;
  stalled.record_frontier_stall({1.99,1.13},{2.85,1.15},195.);
  require(!stalled.retry_later({2.85,1.15},216.,{1.97,1.13}),
          "One physical stall must leave another attempt available");
  stalled.record_frontier_stall({1.97,1.13},{3.25,1.15},216.);
  require(stalled.retry_later({2.85,1.15},245.,{1.98,1.13})&&
          stalled.retry_later({3.25,1.15},245.,{1.98,1.13}),
          "Adjacent frontiers must retain repeated stalls from a common approach");
  require(!stalled.retry_later({2.85,1.15},245.,{2.65,.8}),
          "A new physical approach must be allowed to retry the frontier");
  std::cout<<"RGB lighting, shape, calibration, association and observed-space planning: PASS\n";
}
