#ifndef ROBOT_TOOL_H
#define ROBOT_TOOL_H
#include <robot_kit/robot_dynamics.h>
#include <Eigen/Dense>
#include <math.h>
#include <iostream>
#include <vector>
#include <deque>
#include <map>
#include <set>
#include <forward_list>
#include <memory>
#include <initializer_list>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <robot_kit/pose.h>
#include <robot_kit/robot_state.h>




struct Link{
  State_Cartesian baseState;
  std::string name;
  double mass;
  Eigen::Matrix<double,3,1> barycenter;
  Eigen::Matrix<double,3,3> inertia;
  std::map<std::string, Eigen::Matrix<double,4,4>> T_b_l; // trans matrix local to base

  Link(std::string _name):name(_name){

  }

  // acc B_Q to A_Q
  Eigen::Matrix<double,6,1> Tacc_A_B(State_Cartesian S_A_B, State_Cartesian S_B_Q){
    Eigen::Matrix<double,6,1> acc_A_Q;
    Eigen::Matrix<double,3,3> R_A_B = S_A_B.position.rot();
    Eigen::Matrix<double,3,1> omega_A_B = S_A_B.vel.tail(3);
    Eigen::Matrix<double,3,1> v_B_Q = S_B_Q.vel.head(3);
    Eigen::Matrix<double,3,1> beta_A_B = S_A_B.acc.tail(3);
    Eigen::Matrix<double,3,1>  P_A_Q = R_A_B * S_B_Q.position.trans();

    acc_A_Q.head(3) = S_A_B.acc.head(3) + R_A_B * S_B_Q.acc.head(3) + 2 * omega_A_B.cross(v_B_Q) + beta_A_B.cross(P_A_Q) + omega_A_B.cross(omega_A_B.cross(P_A_Q));

    acc_A_Q.tail(3) = S_A_B.acc.tail(3)+ R_A_B * S_B_Q.acc.tail(3) + omega_A_B.cross(R_A_B * S_B_Q.vel.tail(3));
    return acc_A_Q;
  }

//  // acc_B to acc_A, state_A_B are fixed
//  // single link acc recursion formula;
//  Eigen::Matrix<double,6,1> Tacc_A_B_link(Pose T_A_B, Eigen::Matrix<double,6,1> acc_B, Eigen::Matrix<double,3,1> omega_B){
//    Eigen::Matrix<double,6,1> acc_A;
//    Eigen::Matrix<double,3,1> P_B_A = - T_A_B.rot().transpose() * T_A_B.trans();
//    Eigen::Matrix<double,3,1> beta_B = acc_B.tail(3);
//    acc_A.head(3) = T_A_B.rot() * (acc_B.head(3) + beta_B.cross(P_B_A) + omega_B.cross(omega_B.cross(P_B_A)));
//    acc_A.tail(3) = T_A_B.rot() * acc_B.tail(3);
//    return acc_A;
//  }

  // acc_B to acc_A, state_A_B are fixed
  // single link acc recursion formula;
  Eigen::Matrix<double,6,1> Tacc_W_A_B_link(Pose T_W_A, Pose T_W_B, Eigen::Matrix<double,6,1> acc_W_B, Eigen::Matrix<double,3,1> omega_W_B){
//    Pose T_A_B = T_W_A.inverse() * T_W_B;
    Eigen::Matrix<double,6,1> acc_W_A;
    Eigen::Matrix<double,3,1> P_W_B_A = T_W_A.trans() - T_W_B.trans();
    Eigen::Matrix<double,3,1> beta_B = acc_W_B.tail(3);
    acc_W_A.head(3) = (acc_W_B.head(3) + beta_B.cross(P_W_B_A) + omega_W_B.cross(omega_W_B.cross(P_W_B_A)));
    acc_W_A.tail(3) = acc_W_B.tail(3);
    return acc_W_A;
  }

  // force_B to force_A, state_A_B are fixed
  // single link force recursion formula;
  Eigen::Matrix<double,6,1> Tforce_A_B_link(Pose T_A_B, Eigen::Matrix<double,6,1> force_B){
    Eigen::Matrix<double,6,1> force_A;
    force_A.head(3) = T_A_B.rot() * force_B.head(3);
    force_A.tail(3) = T_A_B.rot() * force_B.tail(3) + wedge(T_A_B.trans()) * T_A_B.rot() * force_B.head(3);
    return force_A;
  }

  Eigen::Matrix<double,3,3> wedge(Eigen::Matrix<double,3,1> vector){
    Eigen::Matrix<double,3,3> ret;
    ret << 0, -vector[2], vector[1],
        vector[2], 0, -vector[0],
        -vector[1], vector[0], 0;
    return ret;
  }

};



struct Tool_Args
{
public:
  std::string name;
  double mass;
  Eigen::Matrix<double,3,1> barycenter;
  Eigen::Matrix<double,3,3> inertia;
  std::map<std::string, Eigen::Matrix<double, 4,4>> T_b_l;
  Eigen::Matrix<double,3,1> gravity;

  Tool_Args(std::string _name):name(_name)
  {
    mass = 0;
    barycenter = Eigen::MatrixXd::Zero(3,1);
    T_b_l.insert(std::pair<std::string, Eigen::Matrix<double,4,4>>("toolBase", Eigen::MatrixXd::Identity(4,4)));
  }


  Tool_Args():name("noName")
  {
    mass = 0;
    barycenter = Eigen::MatrixXd::Zero(3,1);
    T_b_l.insert(std::pair<std::string, Eigen::Matrix<double,4,4>>("toolBase", Eigen::MatrixXd::Identity(4,4)));
  }

  bool addTCP(std::string tcpName, Eigen::Matrix<double, 4,4> _T_tb_tcp)
  {
    return T_b_l.insert(std::pair<std::string, Eigen::Matrix<double, 4,4>>(tcpName, _T_tb_tcp)).second;
  }

};


struct Tool: public Link
{
public:
//  std::string name;
//  double mass;
//  // same frame
//  Eigen::Matrix<double,3,1> barycenter;
//  Eigen::Matrix<double,3,3> inertia;
//  std::map<std::string, Eigen::Matrix<double, 4,4>> T_b_l;
  Eigen::Matrix<double, 4,4> T_w_tb; //tool base frame
  Eigen::Matrix<double,3,1> gravity;
  std::map<std::string, Tool_Args> toolLib;

  //  std::shared_ptr<Control_Flow<State_Cartesian<D>>>* tb;

  Tool():Link("noTool")
  {
    std::string defaulName = "noTool";
    Tool_Args defaultTool(defaulName);
    toolLib.insert(std::pair<std::string, Tool_Args>(defaulName, defaultTool));
    name = defaulName;
    mass = 0;
    barycenter = Eigen::MatrixXd::Zero(3,1);
  }

  Tool(Tool_Args tool):Link(tool.name)
  {
    name = tool.name;
    mass = tool.mass;
    barycenter = tool.barycenter;
    T_b_l = tool.T_b_l;
    toolLib.insert(std::pair<std::string, Tool_Args>(tool.name,tool));
  }

  bool addTool(Tool_Args _tool)
  {
    return toolLib.insert(std::pair<std::string, Tool_Args>(_tool.name, _tool)).second;
  }

  bool delateTool(std::string toolName)
  {
    //to do
    return false;
  }

  bool modifyTool(Tool_Args defaultTool)
  {
    // to do
    return false;
  }

  bool switchTool(std::string toolName){
    auto Previous = toolLib.find(name);
    if(Previous != toolLib.end())
    {
      Previous->second.mass = mass;
      Previous->second.barycenter = barycenter;
      Previous->second.inertia = inertia;
      Previous->second.T_b_l = T_b_l;
      Previous->second.gravity = gravity;
    }

    auto it = toolLib.find(toolName);
    if(it!= toolLib.end())
    {
      name = it->second.name;
      mass = it->second.mass;
      barycenter = it->second.barycenter;
      inertia = it->second.inertia;
      gravity = it->second.gravity;
      T_b_l = it->second.T_b_l;
      return true;
    }
    std::cout << "switchTool Error" << std::endl;
    return false;
  }

  bool findTCP(std::string tcpName, size_t earlyStateNum = 0)
  {
    auto it = T_b_l.find(tcpName);
    if(it!= T_b_l.end()) return true;
    else return false;
  }

  bool addTCP(std::string tcpName, Eigen::Matrix<double, 4, 4> _T_base_tcp)
  {
    auto it = T_b_l.find(tcpName);
    if(it!= T_b_l.end())
    {
      std::cout << "   " << tcpName << "   have exist! "<< std::endl;
      it->second = _T_base_tcp;
    }else {
      return T_b_l.insert(std::pair<std::string, Eigen::Matrix<double, 4, 4>>(tcpName, _T_base_tcp)).second;
    }
  }

  Tool_Args toolArgs_W(Eigen::Matrix<double,3,3> R_W_L){ //world
    Tool_Args ret(name);
    if((gravity.norm() - 9.81) < 1.0){
      ret.gravity = gravity;
    }else{
      ret.gravity << 0,0,-9.81;
    }
    ret.mass = mass;
    ret.barycenter = R_W_L * barycenter;
    ret.inertia = R_W_L * inertia * R_W_L.transpose();
    return ret;
  }

  Tool_Args toolArgs_L(Eigen::Matrix<double,3,3> R_W_L){ //local
    Tool_Args ret(name);
    if((gravity.norm() - 9.81) < 1.0){
      ret.gravity = gravity;
    }else{
      ret.gravity << 0,0,-9.81;
    }
    ret.gravity = R_W_L * ret.gravity;
    ret.barycenter = barycenter;
    ret.inertia = inertia;
    return ret;
  }

  Eigen::Matrix<double,6,1> dynamics(const Tool_Args tool, const State_Cartesian& state){
    Eigen::Matrix<double,3,1> a = state.acc.head(3);
    Eigen::Matrix<double,3,1> w = state.vel.head(3);
    Eigen::Matrix<double,3,1> biasTau = tool.mass * tool.barycenter;
    Eigen::Matrix<double,6,1> force;
    force.head(3) = tool.mass * (a + tool.gravity) + a.cross(biasTau) + w.cross(w.cross(biasTau));
    force.tail(3) = biasTau.cross(a + tool.gravity) + tool.inertia * a + w.cross(tool.inertia * w);
    return force;
  }



  Eigen::Matrix<double,6,1> dynamics_W(const State_Cartesian& state){ //world
    return dynamics(toolArgs_W(state.position.rot()), state);
  }

  Eigen::Matrix<double,6,1> dynamics_L(const State_Cartesian& state){ //local
    return dynamics(toolArgs_L(state.position.rot()), state);
  }

//  void transStateDiffTcp(State_Cartesian* tcpState_origin,State_Cartesian* tcpState_target, std::string tcpName_origin, std::string tcpName_target)
//  {
//    auto tcp_origin = T_b_l.find(tcpName_origin);
//    auto tcp_target = T_b_l.find(tcpName_target);

//    if(tcp_origin != T_b_l.end() && tcp_target != T_b_l.end())
//    {
//      //      return TcpState_w(flangeState_w, it->second);
//      Eigen::Isometry3d T_origin_target;
//      T_origin_target = tcp_origin->second.inverse() * tcp_target->second;
//      tcpState_target->position = (tcpState_origin->position.T() * T_origin_target).matrix();
//      Eigen::Matrix<double,3,1> translation_target_origin = tcpState_target->position.translation() - tcpState_origin->position.translation();

//      tcpState_target->vel = tcpState_origin->translationVelocity(tcpState_origin->vel, translation_target_origin);
//      tcpState_target->acc = tcpState_origin->translationAcceleration(tcpState_origin->acc, translation_target_origin);
//      tcpState_target->force = tcpState_origin->translationForce(tcpState_origin->force, translation_target_origin);

//    }else{
//      std::cout << "transStateDiffTcp Error" << std::endl;
//      exit(-1);
//    }
//  }

//  Eigen::Matrix<double,6,1> gravity_tcp_tcp(const Eigen::Matrix<double,3,3> R_w_tb, std::string tcpName = "toolBase")
//  {
//    Eigen::Matrix<double,6,1> ret;
//    auto it = T_b_l.find(tcpName);
//    if(it == T_b_l.end()){
//      std::cout << "Error! no tcp named " << tcpName << std::endl;
//      return ret;
//    }
//    Eigen::Matrix<double,3,1> gravity_w, gravity_tcp, gravityTorque_tcp;

//    gravity_w << 0, 0, -mass;
//    gravity_tcp = it->second.block(0,0,3,3).transpose() * R_w_tb * gravity_w;
//    Eigen::Matrix<double,3,3> gravity_tcp_skewSymmetricMatrix;
//    gravity_tcp_skewSymmetricMatrix << 0, gravity_tcp(2), -gravity_tcp(1),
//        -gravity_tcp(2), 0 , gravity_tcp(0),
//        gravity_tcp(1), -gravity_tcp(0), 0;
//    gravityTorque_tcp = gravity_tcp_skewSymmetricMatrix * barycenter;

//    ret.head(3) = gravity_tcp;
//    ret.tail(3) = gravityTorque_tcp;
//    return ret;
//  }

//  Eigen::Matrix<double,6,1> gravity_w_tcp(const Eigen::Matrix<double,3,3> R_w_tb, std::string tcpName = "toolBase")
//  {
//    Eigen::Matrix<double,6,1> ret;
//    auto it = T_b_l.find(tcpName);
//    if(it == T_b_l.end()){
//      std::cout << "Error! no tcp named " << tcpName << std::endl;
//      return ret;
//    }
//    Eigen::Matrix<double,3,1> gravity_w, barycenter_w, gravityTorque_w;
//    gravity_w << 0, 0, -mass;
//    barycenter_w = R_w_tb * it->second.block(0,0,3,3) * barycenter;
//    Eigen::Matrix<double,3,3> gravity_w_skewSymmetricMatrix;
//    gravity_w_skewSymmetricMatrix << 0, gravity_w(2), -gravity_w(1),
//        -gravity_w(2), 0 , gravity_w(0),
//        gravity_w(1), -gravity_w(0), 0;

//    gravityTorque_w = gravity_w_skewSymmetricMatrix * barycenter_w;
//    ret.head(3) = gravity_w;
//    ret.tail(3) = gravityTorque_w;
//    return ret;
//  }


};






#endif //ROBOT_TOOL_H
