#pragma once

#include "rescue.hpp"
#include <webots/emitter.h>
#include <webots/receiver.h>
#include <cstdint>
#include <string_view>
#include <iomanip>
#include <locale>
#include <optional>
#include <map>

namespace sar {
class TeamRadio {
 public:
  struct Clue { int id, confirmed; double x,y,seen_at; };
  struct Packet {
    std::uint64_t sequence;
    double time,x,y,yaw;
    std::string state, sender, opponent;
    bool wheeled=false;
    std::vector<Clue> clues;
    TaskClaim claim,offer;
    std::vector<int> grid, terrain;
  };
  static constexpr double expiry = 1.5;

  TeamRadio(std::string id, WbDeviceTag emitter, WbDeviceTag receiver, const std::string& folder, bool cooperative=false,bool traffic=false,
            std::vector<std::string> roster={},bool wheeled=false,bool surfaces=false)
      : id_(std::move(id)), peer_(id_ == "sduog-a" ? "sduog-b" : "sduog-a"),
        emitter_(emitter), receiver_(receiver), cooperative_(cooperative), traffic_(traffic),
        roster_(std::move(roster)), wheeled_(wheeled), surfaces_(surfaces) {
    roster_.erase(std::remove(roster_.begin(),roster_.end(),id_),roster_.end());
    wb_receiver_enable(receiver_, 100);
    if (!folder.empty()) {
      log_.open(folder + "/radio.csv");
      if (!log_) throw std::runtime_error("Cannot open radio log");
      log_ << "time,direction,packet\n";
    }
  }

  void set_local_grid(const std::vector<int>& odds, const std::vector<int>& coverage) {
    odds_=&odds;
    coverage_=&coverage;
  }

  const auto* peer(double now) const {
    return latest_ && now-latest_->time<=expiry ? &*latest_ : nullptr;
  }

  const auto& packets() const {return packets_;}
  bool all_fresh(double now) const {
    return std::all_of(roster_.begin(),roster_.end(),[&](const auto& id){
      const auto it=packets_.find(id);
      return it!=packets_.end()&&now-it->second.time<=expiry;
    });
  }
  void set_local_terrain(const std::vector<int>& terrain){ terrain_=&terrain; }
  bool fleet() const {return !roster_.empty();}

  void set_muted(bool muted) { muted_=muted; }
  void poll(double now) { receive(now); }

  void exchange(double now, XY position, double yaw, const std::string& state, const Rescue& rescue,const std::string& opponent={}) {
    receive(now);
    if (muted_ || now < next_send_) return;
    next_send_ = now + .499;
    std::vector<const VictimTrack*> clues;
    for (const auto& track : rescue.victims)
      if (track.sightings >= 3 && !track.remote_only && clues.size() < max_clues) clues.push_back(&track);
    std::ostringstream wire;
    wire.imbue(std::locale::classic());
    const auto sequence = ++sequence_;
    wire << std::fixed << std::setprecision(6) << version() << ' ' << id_ << ' ' << sequence
         << ' ' << now << ' ' << position.x << ' ' << position.y << ' ' << yaw << ' ' << state << ' ' << clues.size();
    for (const auto* clue : clues)
      wire << ' ' << clue->id << ' ' << clue->position.x << ' ' << clue->position.y
           << ' ' << clue->last << ' ' << int(clue->confirmed);
    if(cooperative_){
      const auto& claim=rescue.claim;
      wire << ' ' << claim.kind << ' ' << claim.target.x << ' ' << claim.target.y << ' ' << claim.cost << ' ';
      for(int i=0;i<Navigator::count;i+=2)
        wire << alphabet_[grid_code(i) | (grid_code(i+1)<<3)];
    }
    if(traffic_){
      const TaskClaim offer=now<rescue.offer_until?rescue.offered_task:TaskClaim{};
      wire << ' ' << offer.kind << ' ' << offer.target.x << ' ' << offer.target.y << ' ' << offer.cost;
    }
    if(fleet()){
      wire << ' ' << (wheeled_?'W':'L') << ' ' << (opponent.empty()?"none":opponent) << ' ';
      const int width=surfaces_?3:1;
      const int cells=6/width;
      for(int i=0;i<Navigator::count;i+=cells){
        unsigned bits=0;
        for(int k=0;k<cells&&i+k<Navigator::count;++k)if(terrain_)
          bits|=unsigned((*terrain_)[i+k])<<(k*width);
        wire << alphabet_[bits];
      }
    }
    const std::string data = wire.str();
    if (wb_emitter_send(emitter_, data.data(), int(data.size()))) {
      ++sent_;
      record(now, "tx", data);
    }
  }

  void write_view(std::ostream& json, double now, const Rescue* rescue) const {
    if(fleet()){
      json << ",\"team\":{\"id\":\"" << id_ << "\",\"type\":\"" << (wheeled_?"wheeled":"legged")
           << "\",\"sent\":" << sent_ << ",\"received\":" << received_ << ",\"rejected\":" << rejected_
           << ",\"cooperative\":true,\"claim\":";
      write_claim(json,rescue->claim);
      json << ",\"peers\":[";
      bool first=true;
      for(const auto& [id,p]:packets_){
        if(!first)json << ',';
        first=false;
        json << "{\"id\":\"" << id << "\",\"type\":\"" << (p.wheeled?"wheeled":"legged")
             << "\",\"state\":\"" << p.state << "\",\"opponent\":\"" << p.opponent
             << "\",\"fresh\":" << (now-p.time<=expiry?"true":"false") << ",\"age\":" << now-p.time
             << ",\"sequence\":" << p.sequence << ",\"pose\":[" << p.x << ',' << p.y << ',' << p.yaw << "],\"claim\":";
        write_claim(json,p.claim);
        json << ",\"offer\":";
        write_claim(json,p.offer);
        json << ",\"trace\":[";
        bool head=true;
        for(const auto q:traces_.at(id)){
          if(!head)json<<',';
          head=false;
          json<<'['<<q.x<<','<<q.y<<']';
        }
        json<<"]}";
      }
      json << "]}";
      return;
    }
    json << ",\"team\":{\"id\":\"" << id_ << "\",\"peer_id\":\"" << peer_
         << "\",\"sent\":" << sent_ << ",\"received\":" << received_
         << ",\"rejected\":" << rejected_;
    if(cooperative_ && rescue){
      json << ",\"cooperative\":true,\"claim\":";
      write_claim(json,rescue->claim);
    }
    json << ",\"peer\":";
    if (!latest_) { json << "null}"; return; }
    const auto& p = *latest_;
    json << "{\"sequence\":" << p.sequence << ",\"age\":" << now-p.time
         << ",\"fresh\":" << (now-p.time <= expiry ? "true" : "false")
         << ",\"state\":\"" << p.state << "\",\"pose\":[" << p.x << ',' << p.y << ',' << p.yaw << "],\"clues\":[";
    bool first = true;
    for (const auto& c : p.clues) {
      if (!first) json << ',';
      first = false;
      json << "{\"id\":" << c.id << ",\"x\":" << c.x << ",\"y\":" << c.y
           << ",\"seen_at\":" << c.seen_at << ",\"confirmed\":" << (c.confirmed ? "true" : "false") << '}';
    }
    json << ']';
    if(cooperative_)
      json << ",\"claim\":";
    if(cooperative_) write_claim(json,p.claim);
    if(traffic_){json<<",\"offer\":";write_claim(json,p.offer);}
    json << '}';
    if(cooperative_){
      json << ",\"peer_trace\":[";
      bool start=true;
      for(XY q:trace_){if(!start)json<<','; start=false; json<<'['<<q.x<<','<<q.y<<']';}
      json << ']';
    }
    json << '}';
  }

 private:
  static constexpr std::string_view alphabet_="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
  int grid_code(int i) const {
    return (odds_?occupancy_class((*odds_)[i]):0) | (coverage_&&(*coverage_)[i]?4:0);
  }

 public:
  static void write_claim(std::ostream& json,const TaskClaim& claim){
    json << "{\"kind\":\"" << claim.kind << "\",\"target\":[" << claim.target.x << ',' << claim.target.y
         << "],\"cost\":" << claim.cost << '}';
  }

 private:
  static constexpr unsigned max_clues = 16;
  std::optional<Packet> decode(const std::string& data, double now) const {
    if (data.empty() || data.size() > max_packet() ||
        data.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_ .-") != std::string::npos)
      return {};
    std::istringstream wire(data);
    wire.imbue(std::locale::classic());
    std::string protocol, sender;
    Packet p{};
    unsigned count;
    if (!(wire >> protocol >> sender >> p.sequence >> p.time >> p.x >> p.y >> p.yaw >> p.state >> count) ||
        protocol != version() || count > max_clues ||
        p.sequence == 0 ||
        !std::isfinite(p.time) || p.time > now + .001 || now-p.time > expiry ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw)) return {};
    if(fleet()){
      if(std::find(roster_.begin(),roster_.end(),sender)==roster_.end())return {};
      auto prev=packets_.find(sender);
      if(prev!=packets_.end()&&p.sequence<=prev->second.sequence&&p.time-prev->second.time<=expiry)return {};
    }else if(sender!=peer_||(latest_&&p.sequence<=latest_->sequence))return {};
    p.sender=sender;
    for (unsigned i = 0; i < count; ++i) {
      Clue c{};
      if (!(wire >> c.id >> c.x >> c.y >> c.seen_at >> c.confirmed) ||
          c.id <= 0 || !std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.seen_at) ||
          c.seen_at < 0 || c.seen_at > p.time+.001 || c.confirmed < 0 || c.confirmed > 1) return {};
      p.clues.push_back(c);
    }
    if(cooperative_){
      std::string grid;
      auto& c=p.claim;
      if(!(wire>>c.kind>>c.target.x>>c.target.y>>c.cost>>grid) ||
         std::string_view("NFV").find(c.kind)==std::string_view::npos ||
         !std::isfinite(c.target.x)||!std::isfinite(c.target.y)||!std::isfinite(c.cost)||c.cost<0 ||
         grid.size()!=Navigator::count/2)return {};
      p.grid.reserve(Navigator::count);
      for(char value:grid){
        auto index=alphabet_.find(value);
        if(index==std::string_view::npos)return {};
        p.grid.push_back(int(index&7));p.grid.push_back(int(index>>3));
      }
    }
    if(traffic_){
      auto& o=p.offer;
      if(!(wire>>o.kind>>o.target.x>>o.target.y>>o.cost) ||
         std::string_view("NFV").find(o.kind)==std::string_view::npos ||
         !std::isfinite(o.target.x)||!std::isfinite(o.target.y)||!std::isfinite(o.cost))return {};
    }
    if(fleet()){
      char type;
      std::string bits;
      const int width=surfaces_?3:1;
      const int cells=6/width;
      if(!(wire>>type>>p.opponent>>bits)||(type!='W'&&type!='L')||bits.size()!=surface_size())return {};
      p.wheeled=type=='W';
      p.terrain.reserve(Navigator::count);
      for(char value:bits){
        auto n=alphabet_.find(value);
        if(n==std::string_view::npos)return {};
        for(int k=0;k<cells&&p.terrain.size()<Navigator::count;++k){
          int value=(n>>(k*width))&((1<<width)-1);
          if(value>Navigator::Raised)return {};
          p.terrain.push_back(value);
        }
      }
    }
    if (wire >> protocol) return {};
    return p;
  }

  const char* version() const {
    return fleet()?(surfaces_?"SAR4":"SAR3"):cooperative_?"SAR2":"SAR1";
  }
  size_t surface_size() const {return surfaces_?(Navigator::count+1)/2:(Navigator::count+5)/6;}
  size_t max_packet() const {return 2048+(cooperative_?Navigator::count/2:0)+(fleet()?surface_size():0);}

  void receive(double now) {
    while (wb_receiver_get_queue_length(receiver_) > 0) {
      if(muted_){wb_receiver_next_packet(receiver_);continue;}
      const int size = wb_receiver_get_data_size(receiver_);
      if (size > 0 && size_t(size) <= max_packet()) {
        const std::string data(static_cast<const char*>(wb_receiver_get_data(receiver_)), size);
        if (auto packet = decode(data, now)) {
          if(cooperative_){
            auto& trace=fleet()?traces_[packet->sender]:trace_;
            XY here{packet->x,packet->y};
            if(trace.empty()||distance(trace.back(),here)>.035){
              if(trace.size()>=2400)trace.erase(trace.begin());
              trace.push_back(here);
            }
          }
          if(fleet())packets_[packet->sender]=std::move(*packet);
          else latest_=std::move(packet);
          ++received_;
          record(now, "rx", data);
          wb_receiver_next_packet(receiver_);
          continue;
        }
      }
      ++rejected_;
      wb_receiver_next_packet(receiver_);
    }
  }

  void record(double time, const char* direction, const std::string& data) {
    if (log_) log_ << std::fixed << std::setprecision(6) << time << ',' << direction << ',' << data << std::endl;
  }

  std::string id_, peer_;
  WbDeviceTag emitter_, receiver_;
  bool cooperative_,traffic_,muted_=false;
  std::vector<std::string> roster_;
  bool wheeled_,surfaces_;
  const std::vector<int>* terrain_=nullptr;
  std::map<std::string,Packet> packets_;
  std::map<std::string,std::vector<XY>> traces_;
  const std::vector<int>* odds_=nullptr;
  const std::vector<int>* coverage_=nullptr;
  std::vector<XY> trace_;
  std::ofstream log_;
  std::uint64_t sequence_=0, sent_=0, received_=0, rejected_=0;
  double next_send_=0;
  std::optional<Packet> latest_;
};
}  // namespace sar
