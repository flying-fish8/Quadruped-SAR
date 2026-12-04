#pragma once
#include "legged_skills.hpp"
#include <optional>

namespace sar {
inline bool clear_of_step_sweep(double dx,double dy,double heading){
  const double c=std::cos(heading),s=std::sin(heading);
  const double along=dx*c+dy*s,across=-dx*s+dy*c;
  // Include the slow forward travel and a margin over normal fleet spacing.
  return std::hypot(along-std::clamp(along,0.,.48),across)>=1.03;
}

struct StepObservation {
  double edge=4., rise=0., wall=4.;
  bool rough=false;
  double raised_end=0.;
  bool level_ahead=false;
};

// A low deck needs returns in both front lanes and longitudinally repeated
// samples of its top. Height bins are relative to supporting foot positions.
class StepLookahead {
 public:
  explicit StepLookahead(double floor,std::optional<double> entry_floor={}):
      floor_(floor),entry_floor_(entry_floor.value_or(floor)){}
  void add(double x,double y,double z){
    if(x<.23||x>1.55||std::abs(y)>.25)return;
    const double h=z-floor_;
    if(h>.065&&h<.52)wall_=std::min(wall_,x);
    if(std::abs(h)<.010&&x>.25&&x<.70)++floor_points_;
    if(std::abs(y)<.027)return;
    const int side=y<0?0:1;
    const int depth_bin=std::clamp(int((x-.23)/.10),0,13);
    const unsigned bin=1u<<depth_bin;
    if(std::abs(h)<.009)level_bins_[side]|=bin;
    if(h<-.012&&h>-.13)below_bins_[side]|=bin;
    if(z-entry_floor_>.012&&z-entry_floor_<.125)
      raised_ranges_[depth_bin]=std::max(raised_ranges_[depth_bin],x);
    if(h<=.012||h>.061)return;
    const int level=std::clamp(int(std::round(h/.006)),0,10);
    Band& b=bands_[side][level];
    b.first=std::min(b.first,x);
    b.last=std::max(b.last,x);
    b.sum+=h;
    ++b.count;
    rough_x_[side]=std::min(rough_x_[side],x);
    rough_mask_[side]|=1u<<std::clamp(int((x-.23)/.11),0,11);
    ++rough_hits_[side];
    rough_height_=std::max(rough_height_,h);
  }

  StepObservation describe() const {
    StepObservation result;
    result.wall=wall_;
    // A high obstacle also returns points from its base. Do not make the
    // hind feet clear the wall in order to finish crossing the preceding rubble.
    for(double x:raised_ranges_)if(x<wall_-.10)result.raised_end=std::max(result.raised_end,x);
    result.level_ahead=spans_landing(level_bins_[0])&&spans_landing(level_bins_[1])&&
                       !multiple(below_bins_[0])&&!multiple(below_bins_[1]);
    if(floor_points_<4)return result;
    double score=0.;
    for(int level=2;level<=9;++level){
      const Band& a=bands_[0][level];
      const Band& b=bands_[1][level];
      if(a.count<3||b.count<3||a.last-a.first<.055||b.last-b.first<.055||
         std::abs(a.first-b.first)>.17||std::max(a.first,b.first)>.93)continue;
      const double evidence=std::min(a.count,b.count);
      if(evidence<=score)continue;
      score=evidence;
      result.edge=.5*(a.first+b.first);
      result.rise=(a.sum+b.sum)/(a.count+b.count);
    }
    if(!score&&rough_hits_[0]>=5&&rough_hits_[1]>=5&&
       multiple(rough_mask_[0])&&multiple(rough_mask_[1])&&rough_height_<.048&&
       std::max(rough_x_[0],rough_x_[1])<.85){
      result.edge=.5*(rough_x_[0]+rough_x_[1]);
      result.rise=rough_height_;
      result.rough=true;
    }
    return result;
  }

 private:
  struct Band {double first=4.,last=0.,sum=0.;int count=0;};
  const double floor_,entry_floor_;
  double wall_=4.,rough_height_=0.;
  int floor_points_=0;
  std::array<std::array<Band,11>,2> bands_{};
  std::array<int,2> rough_hits_{};
  std::array<unsigned,2> rough_mask_{};
  std::array<unsigned,2> level_bins_{},below_bins_{};
  std::array<double,2> rough_x_{4.,4.};
  std::array<double,14> raised_ranges_{};
  static bool multiple(unsigned mask){
    mask&=mask-1;
    return mask&&(mask&(mask-1));
  }
  static bool spans_landing(unsigned mask){
    // Several distinct ranges over at least half a meter. Range layers
    // can leave unobserved bins even on an uninterrupted plane.
    const unsigned first=mask&(~mask+1);
    for(int i=0;i<3&&mask;++i)mask&=mask-1;
    return first&&mask&&(mask&~((first<<5)-1));
  }
};

struct SupportPlane {
  std::array<FootVector,4> feet{};
  double median=0.,spread=1.;
  bool measured=false;
};

inline SupportPlane measured_support(const SkillFeedback& f){
  SupportPlane support;
  std::array<double,4> heights{};
  size_t count=0;
  for(int i=0;i<4;++i){
    support.feet[i]=terrain_from_body(foot_position(f.joints,i),f.roll,f.pitch);
    if(f.feet&(1u<<i))heights[count++]=f.height+support.feet[i][2]-.028;
  }
  if(count>=2){
    // Sort the at most four supported toes without inspecting lifted feet.
    for(size_t i=1;i<count;++i)for(size_t j=i;j>0&&heights[j]<heights[j-1];--j)std::swap(heights[j],heights[j-1]);
    support.median=.5*(heights[(count-1)/2]+heights[count/2]);
    support.spread=heights[count-1]-heights[0];
    support.measured=true;
  }
  return support;
}
}
