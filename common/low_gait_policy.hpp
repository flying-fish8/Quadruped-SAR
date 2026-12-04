#pragma once
#include "legged_kinematics.hpp"
#include "legged_skills.hpp"
#include <fstream>

namespace sar {

struct StepGround {double height=0.,rise=0.;};

// This contract is paired with training/low_gait.py. It predicts residual
// joint targets; command validation and torque ownership stay in Webots.
class LowGaitPolicy {
 public:
  static constexpr size_t size=55;
  static constexpr double kp=60., kd=.9, torque_limit=20.;
  static constexpr double tau=6.283185307179586;

  explicit LowGaitPolicy(const std::string& path,bool rear_model=false)
      : runtime_(ORT_LOGGING_LEVEL_WARNING,"SDUog-low"), session_(nullptr) {
    if(path=="reference")return;
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    session_=Ort::Session(runtime_,path.c_str(),options);
    Ort::AllocatorWithDefaultOptions allocator;
    if(session_.GetInputCount()!=1||session_.GetOutputCount()!=1||
       std::string_view(session_.GetInputNameAllocated(0,allocator).get())!="low_observation"||
       std::string_view(session_.GetOutputNameAllocated(0,allocator).get())!="low_residual")
      throw std::runtime_error("Unexpected low gait inputs or outputs");
    const auto metadata=session_.GetModelMetadata();
    const auto contract=metadata.LookupCustomMetadataMapAllocated("sar.contract",allocator);
    const auto hz=metadata.LookupCustomMetadataMapAllocated("sar.policy_hz",allocator);
    const auto order=metadata.LookupCustomMetadataMapAllocated("sar.joint_order",allocator);
    constexpr std::string_view expected_order="FL_hip_joint,FL_thigh_joint,FL_calf_joint,FR_hip_joint,FR_thigh_joint,FR_calf_joint,"
        "RL_hip_joint,RL_thigh_joint,RL_calf_joint,RR_hip_joint,RR_thigh_joint,RR_calf_joint";
    passage_=contract&&std::string_view(contract.get())=="sduog.low_gait.v2";
    step_=contract&&std::string_view(contract.get())=="sduog.active_step.v1";
    guided_rear_=contract&&std::string_view(contract.get())=="sduog.rear_balance.v2";
    const bool profile_ok=contract&&(rear_model?(guided_rear_||std::string_view(contract.get())=="sduog.rear_balance.v1"):
                                    (passage_||step_||std::string_view(contract.get())=="sduog.low_gait.v1"));
    if(!profile_ok||!hz||std::string_view(hz.get())!="50"||
       !order||std::string_view(order.get())!=expected_order)
      throw std::runtime_error("Unexpected low gait ONNX metadata");
    const auto input=session_.GetInputTypeInfo(0);
    const auto output=session_.GetOutputTypeInfo(0);
    check(input, size);
    check(output, 12);
  }

  void reset() {
    previous_={};
    index_=0;
  }

  Joints step(const SkillFeedback& feedback,const Joints& dq,const Command& omega,
              const Command& gravity,const FootVector& body_velocity,float forward,float turn=0.f,
              StepGround ground={},bool use_residual=true) {
    const double phase=std::fmod(double(index_)*.04,1.);
    const double ramp=std::min(1.,double(index_+1)/16.);
    ++index_;
    const Joints neutral=step_?step_reference(0.,0.,0.,0.):reference(0.,0.,0.,passage_);
    Joints target=step_?step_reference(phase,forward*ramp,turn,ground.rise):reference(phase,forward*ramp,turn,passage_);
    if(!session_||!use_residual)return target;

    std::array<float,size> obs{};
    std::copy(omega.begin(),omega.end(),obs.begin());
    std::copy(gravity.begin(),gravity.end(),obs.begin()+3);
    obs[6]=forward;
    obs[7]=step_?float(ground.rise*10.):0.f;
    obs[8]=(passage_||step_)?turn:0.f;
    obs[9]=float((step_?feedback.height-ground.height-.233:feedback.height-(passage_?.193:.225))*5.);
    for(size_t i=0;i<3;++i)obs[10+i]=float(body_velocity[i]);
    for(size_t i=0;i<12;++i){
      obs[13+i]=feedback.joints[i]-neutral[i];
      obs[25+i]=dq[i]*.1f;
    }
    for(int i=0;i<4;++i)obs[49+i]=bool(feedback.feet&(1u<<i));
    obs[53]=float(std::sin(tau*phase));obs[54]=float(std::cos(tau*phase));
    const auto correction=residual(obs);
    for(size_t i=0;i<target.size();++i)target[i]+=.16f*correction[i];
    return target;
  }

  const Joints& residual(std::array<float,size> obs) {
    if(!session_)return previous_;
    std::copy(previous_.begin(),previous_.end(),obs.begin()+37);
    if(!std::all_of(obs.begin(),obs.end(),[](float v){return std::isfinite(v);}))
      throw std::runtime_error("Nonfinite low gait observation");

    auto mem=Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,OrtMemTypeDefault);
    const std::array<int64_t,2> shape{1,size};
    auto tensor=Ort::Value::CreateTensor<float>(mem,obs.data(),obs.size(),shape.data(),shape.size());
    const char* input="low_observation";
    const char* output="low_residual";
    auto result=session_.Run(Ort::RunOptions{nullptr},&input,&tensor,1,&output,1);
    const auto* action=result.front().GetTensorData<float>();
    for(size_t i=0;i<previous_.size();++i){
      if(!std::isfinite(action[i])||std::abs(action[i])>1.0001f)
        throw std::runtime_error("Out-of-contract low gait residual");
      previous_[i]=std::clamp(action[i],-1.f,1.f);
    }
    return previous_;
  }

  bool passage() const {return passage_;}
  bool active_step() const {return step_;}
  bool guided_rear() const {return guided_rear_;}

  static float heading_request(double yaw_error,double cross_error) {
    return float(std::clamp(-1.6*std::remainder(yaw_error,tau)-1.8*cross_error,-.35,.35));
  }

  static Joints reference(double phase,double forward,double turn=0.,bool passage=false) {
    Joints out{};
    for(int leg=0;leg<4;++leg){
      const double speed=passage?forward-turn*(leg%2?-.1253:.1253):forward;
      const double stride=std::clamp(speed,0.,passage?.25:.22)*.60/4.;
      const double p=std::fmod(phase+((leg==1||leg==2)?.5:0.),1.);
      const bool swing=p<.40;
      const double u=swing?p/.40:(p-.40)/.60;
      const double x=-.012+(swing?-1.:1.)*stride*std::cos(tau*.5*u);
      const double lift=swing?(passage?.056:.073)*std::clamp(forward/.13,0.,1.)*std::pow(std::sin(tau*.5*u),2):0.;
      // Leg geometry is in body coordinates and FL has a 3 mm longer calf.
      const double down=(passage?.180:.205)-lift, calf=leg==0?.200:.197;
      const double knee=std::acos(std::clamp((x*x+down*down-.211*.211-calf*calf)/(2*.211*calf),-1.,1.));
      out[3*leg]=0;
      out[3*leg+1]=float(std::atan2(x,down)-std::atan2(calf*std::sin(knee),.211+calf*std::cos(knee)));
      out[3*leg+2]=float(knee);
    }
    return out;
  }

  static Joints step_reference(double phase,double forward,double turn,double rise) {
    Joints target{};
    for(int leg=0;leg<4;++leg){
      const double offset=leg%2?-.0745:.0745;
      const double speed=forward-turn*std::copysign(.1253,offset);
      const double half_stride=std::clamp(speed,0.,.24)*.60/4.;
      const double p=std::fmod(phase+((leg==1||leg==2)?.5:0.),1.);
      const bool swing=p<.40;
      const double u=swing?p/.40:(p-.40)/.60;
      const double x=-.012+(swing?-1.:1.)*half_stride*std::cos(tau*.5*u);
      const double lift=swing?(.080+.55*rise)*std::clamp(forward/.105,0.,1.)*std::pow(std::sin(tau*.5*u),2):0.;
      const double down=std::max(.127,.224-lift),calf=leg==0?.200:.197;
      const double knee=std::acos(std::clamp((x*x+down*down-.211*.211-calf*calf)/(2*.211*calf),-1.,1.));
      target[3*leg]=0;
      target[3*leg+1]=float(std::atan2(x,down)-std::atan2(calf*std::sin(knee),.211+calf*std::cos(knee)));
      target[3*leg+2]=float(knee);
    }
    return target;
  }

 private:
  Ort::Env runtime_;
  Ort::Session session_;
  Joints previous_{};
  int index_=0;
  bool passage_=false,step_=false,guided_rear_=false;

  static void check(const Ort::TypeInfo& info,size_t width){
    auto tensor=info.GetTensorTypeAndShapeInfo();
    if(tensor.GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT||
       tensor.GetShape()!=std::vector<int64_t>{1,int64_t(width)})
      throw std::runtime_error("Unexpected low gait tensor shape or dtype");
  }
};

class LowGaitTrial {
 public:
  LowGaitTrial(const std::string& model,const char* speed,const char* log)
      : policy_(model), speed_(speed?std::stof(speed):.16f) {
    if(!std::isfinite(speed_)||speed_<.10f||speed_>.19f||!log)
      throw std::runtime_error("Invalid flat low gait trial configuration");
    log_.open(log);
    if(!log_)throw std::runtime_error("Cannot write low gait diagnostics");
    log_<<"t,stage,reason,x,y,z,roll,pitch,yaw,feet,forward,max_torque\n";
  }

  SkillAction update(const SkillFeedback& f,const LeggedSkills& motion,SkillAction request,
                     bool tick_policy,const Joints& dq,const Command& omega,
                     const FootVector& body_speed) {
    if(request==SkillAction::Stop){fail("emergency_stop");return request;}
    if(state_==State::Waiting&&f.time>=5.0){
      if(motion.owner_name()=="posture"&&motion.action_name()=="lower"&&
         motion.outcome()=="complete"&&f.upright(.20)&&f.still()&&f.feet==15&&
         f.height>.174&&f.height<.264&&f.time<=6.0){
        target_=f.joints;
        policy_.reset();
        x_=f.x;y_=f.y;yaw_=f.yaw;
        started_=f.time;
        state_=State::Driving;
      }else if(f.time>6.0){
        fail("entry_guard");
      }
    }
    if(!owns())return request;
    if(f.feet)last_contact_=f.time;
    if(!f.upright(.39)||f.height<.145||f.height>.281||f.angular_speed>5.||
       (last_contact_>0.&&f.time-last_contact_>.13)){
      fail("posture_or_contact_guard");
      return SkillAction::Stop;
    }
    if(state_==State::Driving&&f.time-started_>=6.){
      state_=State::Settling;
      origin_=target_;
      settle_at_=f.time;
    }
    if(state_==State::Driving&&tick_policy){
      try{
        const double cross=-(f.x-x_)*std::sin(yaw_)+(f.y-y_)*std::cos(yaw_);
        const auto turn=LowGaitPolicy::heading_request(f.yaw-yaw_,cross);
        target_=policy_.step(f,dq,omega,projected_gravity(f.roll,f.pitch),body_speed,speed_,turn);
      }catch(const std::exception&){
        fail("policy_inference");
        return SkillAction::Stop;
      }
    }
    if(state_==State::Settling){
      const double u=std::clamp((f.time-settle_at_)/.55,0.,1.);
      const double weight=u*u*(3.-2.*u);
      const auto stand=stance(.217);
      for(size_t i=0;i<target_.size();++i)target_[i]=float(origin_[i]+weight*(stand[i]-origin_[i]));
      if(u>=1.&&f.feet==15&&f.still()&&f.upright(.23)){
        state_=State::Done;
        return SkillAction::Stand;
      }
      if(f.time-settle_at_>1.55){
        fail("exit_support");
        return SkillAction::Stop;
      }
    }
    return SkillAction::None;
  }

  bool owns() const {return state_==State::Driving||state_==State::Settling;}
  const Joints& target() const {return target_;}
  void log(const SkillFeedback& f,double torque){
    constexpr std::array stages{"waiting","driving","settling","completed","aborted"};
    log_<<f.time<<','<<stages[unsigned(state_)]<<','<<reason_<<','<<f.x<<','<<f.y<<','<<f.height<<','
        <<f.roll<<','<<f.pitch<<','<<f.yaw<<','<<f.feet<<','<<(state_==State::Driving?speed_:0.f)<<','<<torque<<std::endl;
  }

 private:
  enum class State { Waiting, Driving, Settling, Done, Aborted };
  State state_=State::Waiting;
  LowGaitPolicy policy_;
  float speed_;
  Joints target_{},origin_{};
  double started_=0.,settle_at_=0.,last_contact_=-1.;
  double x_=0.,y_=0.,yaw_=0.;
  std::string_view reason_="none";
  std::ofstream log_;

  void fail(std::string_view reason){state_=State::Aborted;reason_=reason;}
};
}
