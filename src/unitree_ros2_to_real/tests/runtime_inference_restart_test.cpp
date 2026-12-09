/**
 * @file runtime_inference_restart_test.cpp
 * @brief Runtime inference restart test assertion fixtures and regression contracts.
 */
#include "real_controller_core.hpp"
#include "policy_tensor_io.hpp"
#include "policy_thread.hpp"
#include <ATen/Parallel.h>
#include <iostream>
#include <thread>
#include <chrono>
#include <stdexcept>
/**
 * @brief Throw the supplied validation diagnostic when its required condition is false.
 * @param[in] v Whether v is selected for this operation.
 * @param[in] why Why text used by this operation.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
static void require(bool v,const char* why){if(!v)throw std::runtime_error(why);}
/**
 * @brief Set deterministic leg feedback and varied velocity commands for restart-equivalence
 *   checks.
 * @param c C exposing `agent`.
 * @param[in] n N value in the representation given by `int n`.
 */
static void feedback(sim2real::RealControllerCore& c,int n){auto& a=c.agent();
 a.obs.dof_pos=a.params.default_dof_pos.clone();a.obs.command=torch::tensor({float((n%3-1)*.5),float((n%5-2)*.25),float((n%3-1)*.5)});
}
/**
 * @brief Run the assertions and fixtures for runtime inference restart contracts.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
int main(int argc,char** argv){try{
 require(argc==3,"config/model required");at::set_num_threads(1);at::set_num_interop_threads(1);
 sim2real::RealControllerCore before,after;before.Load(argv[1],argv[2]);after.Load(argv[1],argv[2]);
 feedback(before,0);before.agent().ResetPolicyState();
 {torch::InferenceMode guard;feedback(after,0);after.agent().ResetPolicyState();}
 for(int n=0;n<30;++n){feedback(before,n);auto expected=before.agent().Act();
  require(expected.requires_grad(),"reproduce unguarded autograd output");
  if(n>0)require(before.agent().UnifiedActorHistory().requires_grad(),"previous action retained in history graph");
  torch::InferenceMode guard;feedback(after,n);auto actual=after.agent().Act();
  require(!actual.requires_grad()&&!after.agent().obs.action.requires_grad()&&!after.agent().UnifiedActorHistory().requires_grad(),"no inference graphs");
  require(torch::allclose(expected,actual,1e-5,1e-6),"guard changes numerical outputs/history");
 }
 {
  torch::InferenceMode guard;
  torch::Tensor input;std::array<float,6> values{1,2,3,4,5,6};
  sim2real::CopyPolicyInput(input,values);const auto* storage=input.data_ptr<float>();
  values[0]=7;sim2real::CopyPolicyInput(input,values);
  require(input.data_ptr<float>()==storage&&input[0].item<float>()==7,"input buffer not reused/copied");
  torch::Tensor borrowed=torch::zeros({6},torch::kFloat64);
  sim2real::CopyPolicyInput(borrowed,values);
  require(borrowed.scalar_type()==torch::kFloat32&&borrowed.is_inference(),"invalid buffer not replaced");
  auto& owner=after.agent();
  sim2real::Legs measured{};measured.fill(.3F);
  after.SetMeasuredLegs(measured,measured);const auto* leg_storage=owner.obs.dof_pos.data_ptr<float>();
  const auto captured_history=owner.UnifiedActorHistory().clone();
  measured.fill(.4F);after.SetMeasuredLegs(measured,measured);
  require(owner.obs.dof_pos.data_ptr<float>()==leg_storage,"leg input allocation on every update");
  require(torch::equal(captured_history,owner.UnifiedActorHistory()),"input reuse mutated history");
  const auto* output=sim2real::PolicyOutputData(owner.obs.action);
  for(int i=0;i<12;++i)require(output[i]==owner.obs.action[i].item<float>(),"action pointer order changed");
  auto& a=after.agent();const auto history=a.UnifiedActorHistory().clone(),action=a.obs.action.clone();
  {PolicyStateTransaction rejected(a);feedback(after,7);a.Act();}
  require(torch::equal(history,a.UnifiedActorHistory())&&torch::equal(action,a.obs.action),"rejected job rolls history and action back");
  try{PolicyStateTransaction failed(a);a.Act();throw std::runtime_error("synthetic failure");}catch(const std::runtime_error&){}
  require(torch::equal(history,a.UnifiedActorHistory())&&torch::equal(action,a.obs.action),"exception rolls policy state back");
  {PolicyStateTransaction accepted(a);a.Act();accepted.Commit();}
  require(!torch::equal(history,a.UnifiedActorHistory()),"accepted job commits history");
 }
 std::exception_ptr error;double worst_first=0;
 // Constructor guard is thread-local: execute reset/Act on a separate worker as ROS does.
 for(int session=0;session<5;++session){
 std::thread worker([&]{try{require(torch::autograd::GradMode::is_enabled(),"worker default grad enabled");
  sim2real::InitializePolicyThread();require(omp_get_max_threads()==1,"new worker OpenMP setting");
  {std::this_thread::sleep_for(std::chrono::milliseconds(20));
   for(int n=0;n<200;++n){torch::InferenceMode guard;feedback(after,n);
    if(n==0)after.agent().ResetPolicyState();auto start=std::chrono::steady_clock::now();auto output=after.agent().Act();
    if(n==0)worst_first=std::max(worst_first,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count());
    require(output.numel()==12&&torch::isfinite(output).all().item<bool>(),"finite output");
    require(!output.requires_grad()&&!after.agent().UnifiedActorHistory().requires_grad(),"restart retained autograd graph");
    require(omp_get_max_threads()==1,"worker OpenMP changed after Act");
   }
  }
 }catch(...){error=std::current_exception();}});worker.join();if(error)std::rethrow_exception(error);
 }
 std::cout<<"PASS real actor: unguarded output/history retain autograd; guarded numerical parity30 frames; worker restarts5x200 frames no graphs; max_first_act_ms="<<worst_first<<" (synthetic, not physical deadline certification)\n";
 return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
