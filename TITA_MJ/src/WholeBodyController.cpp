#include <WholeBodyController.hpp>

namespace labrob {

WholeBodyControllerParams WholeBodyControllerParams::getDefaultParams() {
  static WholeBodyControllerParams params;
  params.Kp_motion = 250.0;                    // 120.0
  params.Kd_motion = 105.0;                     // 65.0
  params.Ki_motion = 0.0;                     // 65.0

  params.Kp_roll = 200.0;                     // 120.0
  params.Kd_roll = 80.0;                      // 65.0
  params.Ki_roll = 75.0;                     // 65.0
  params.Kp_pitch = 200.0;                     // 120.0
  params.Kd_pitch = 80.0;                      // 65.0
  params.Ki_pitch = 75.0;                     // 65.0
  params.Kp_yaw = 200.0;                     // 120.0
  params.Kd_yaw = 80.0;                      // 65.0
  params.Ki_yaw = 0.0;                     // 65.0

  params.Kp_torso = Eigen::Matrix3d::Zero();
  params.Kp_torso(0, 0) = params.Kp_roll;
  params.Kp_torso(1, 1) = params.Kp_pitch;
  params.Kp_torso(2, 2) = params.Kp_yaw;
  params.Kd_torso = Eigen::Matrix3d::Zero();
  params.Kd_torso(0, 0) = params.Kd_roll;
  params.Kd_torso(1, 1) = params.Kd_pitch;
  params.Kd_torso(2, 2) = params.Kd_yaw;
  params.Ki_torso = Eigen::Matrix3d::Zero();
  params.Ki_torso(0, 0) = params.Ki_roll;
  params.Ki_torso(1, 1) = params.Ki_pitch;
  params.Ki_torso(2, 2) = params.Ki_yaw;



  params.Kp_regulation = 0.0;            
  params.Kd_regulation = 0.0;      

  params.Kp_wheel = 250.0;                     // 95.0  
  params.Kd_wheel = 75.0;                      // 75.0               

  params.weight_q_ddot = 1e-6;                 // 1e-6    
  params.weight_com = 0.5;                     // 0.05           
  params.weight_lwheel = 0.05;                 // 0.05              
  params.weight_rwheel = 0.05;                 // 0.05              
  params.weight_base = 0.01;                   // 0.05        
  params.weight_angular_momentum = 0.00001;    // 0.00001
  params.weight_regulation = 0.0; 

  params.cmm_selection_matrix_x = 1e-6;       
  params.cmm_selection_matrix_y = 1e-6;       
  params.cmm_selection_matrix_z = 1e-4;
                  
  params.mu = 0.9;                              // 0.9

  params.weight_tau_reg = 1e-8;   // prova per gambe trascinate

  params.integral_clamp_torso = 0.7; // anti-windup clamp for the torso orientation integral term
  params.integral_clamp_com = 0.7; // anti-windup clamp for the torso orientation integral term

  return params;
}

WholeBodyControllerParams WholeBodyControllerParams::getRobustParams() {
  auto params = WholeBodyControllerParams::getDefaultParams();
  params.Kp_motion = 2500.0;
  params.Kd_motion = 300.0; 
  params.Ki_motion = 100.0;                     

  // params.Kp_torso = 2500.0;                     // 120.0
  // params.Kd_torso = 300.0;                      // 65.0
  // params.Ki_torso = 100.0;                     // 65.0


  params.Kp_roll = 200.0;                     // 120.0
  params.Kd_roll = 80.0;                      // 65.0
  params.Ki_roll = 75.0;                     // 65.0
  params.Kp_pitch = 200.0;                     // 120.0
  params.Kd_pitch = 80.0;                      // 65.0
  params.Ki_pitch = 75.0;                     // 65.0
  params.Kp_yaw = 200.0;                     // 120.0
  params.Kd_yaw = 80.0;                      // 65.0
  params.Ki_yaw = 0.0;                     // 65.0

  params.Kp_torso = Eigen::Matrix3d::Zero();
  params.Kp_torso(0, 0) = params.Kp_roll;
  params.Kp_torso(1, 1) = params.Kp_pitch;
  params.Kp_torso(2, 2) = params.Kp_yaw;
  params.Kd_torso = Eigen::Matrix3d::Zero();
  params.Kd_torso(0, 0) = params.Kd_roll;
  params.Kd_torso(1, 1) = params.Kd_pitch;
  params.Kd_torso(2, 2) = params.Kd_yaw;
  params.Ki_torso = Eigen::Matrix3d::Zero();
  params.Ki_torso(0, 0) = params.Ki_roll;
  params.Ki_torso(1, 1) = params.Ki_pitch;
  params.Ki_torso(2, 2) = params.Ki_yaw;

  params.Kp_wheel = 1600.0;   
  params.Kd_wheel = 200.0;          

  params.weight_com = 1.1;         
  params.weight_lwheel = 1.1;           
  params.weight_rwheel = 1.1;          
  params.weight_base = 0.4;   

  return params;
}

WholeBodyControllerParams WholeBodyControllerParams::getJumpParams() {
  auto jump_params = WholeBodyControllerParams::getDefaultParams();
  jump_params.Kp_motion = 1000.0;
  jump_params.Kd_motion = 200.0; 
  jump_params.Ki_motion = 100.0; 

  // jump_params.Kp_torso = 1000.0;
  // jump_params.Kd_torso = 200.0; 
  // jump_params.Ki_torso = 100.0; 


  jump_params.Kp_roll = 200.0;                     // 120.0
  jump_params.Kd_roll = 80.0;                      // 65.0
  jump_params.Ki_roll = 75.0;                     // 65.0
  jump_params.Kp_pitch = 200.0;                     // 120.0
  jump_params.Kd_pitch = 80.0;                      // 65.0
  jump_params.Ki_pitch = 75.0;                     // 65.0
  jump_params.Kp_yaw = 200.0;                     // 120.0
  jump_params.Kd_yaw = 80.0;                      // 65.0
  jump_params.Ki_yaw = 0.0;                     // 65.0

  jump_params.Kp_torso = Eigen::Matrix3d::Zero();
  jump_params.Kp_torso(0, 0) = jump_params.Kp_roll;
  jump_params.Kp_torso(1, 1) = jump_params.Kp_pitch;
  jump_params.Kp_torso(2, 2) = jump_params.Kp_yaw;
  jump_params.Kd_torso = Eigen::Matrix3d::Zero();
  jump_params.Kd_torso(0, 0) = jump_params.Kd_roll;
  jump_params.Kd_torso(1, 1) = jump_params.Kd_pitch;
  jump_params.Kd_torso(2, 2) = jump_params.Kd_yaw;
  jump_params.Ki_torso = Eigen::Matrix3d::Zero();
  jump_params.Ki_torso(0, 0) = jump_params.Ki_roll;
  jump_params.Ki_torso(1, 1) = jump_params.Ki_pitch;
  jump_params.Ki_torso(2, 2) = jump_params.Ki_yaw;

  jump_params.Kp_wheel = 1800.0;   
  jump_params.Kd_wheel = 100.0;      
  
  jump_params.weight_angular_momentum = 0.0;   
  return jump_params;
}



WholeBodyController::WholeBodyController(
    const WholeBodyControllerParams& params,
    const pinocchio::Model& robot_model,
    double sample_time,
    std::map<std::string, double>& armatures): 
    robot_model_(&robot_model),
    sample_time_(sample_time),
    params_(params)
{

  robot_data_ = pinocchio::Data(*robot_model_);

  right_leg4_idx_ = robot_model_->getFrameId("right_leg_4");
  left_leg4_idx_ = robot_model_->getFrameId("left_leg_4");
  base_link_idx_ = robot_model_->getFrameId("base_link");

  wheel_radius_ = 0.0925;
  wheel_width_  = 0.034;
  wheel_length_  = 0.005;

  J_right_wheel_ = Eigen::MatrixXd::Zero(6, robot_model_->nv);
  J_left_wheel_ = Eigen::MatrixXd::Zero(6, robot_model_->nv);
  J_base_link_ = Eigen::MatrixXd::Zero(6, robot_model_->nv);

  J_right_wheel_dot_ = Eigen::MatrixXd::Zero(6, robot_model_->nv);
  J_left_wheel_dot_ = Eigen::MatrixXd::Zero(6, robot_model_->nv);
  J_base_link_dot_ = Eigen::MatrixXd::Zero(6, robot_model_->nv);

  n_joints_ = robot_model_->nv - 6;
  n_contacts_ = 4;
  n_wbc_variables_ = 6 + 2 * n_joints_ + 2 * 3 * n_contacts_;
  n_wbc_equalities_ = 6 + n_joints_ + 2 * 3 + 2 * 3 * n_contacts_;
  n_wbc_inequalities_ = 2 * 4 * n_contacts_ + 3 * n_joints_;


  M_armature_ = Eigen::VectorXd::Zero(n_joints_);
  for (pinocchio::JointIndex joint_id = 2;
       joint_id < (pinocchio::JointIndex) robot_model_->njoints;
       ++joint_id) {
    std::string joint_name = robot_model_->names[joint_id];
    M_armature_(joint_id - 2) = armatures[joint_name];
  }

  wbc_solver_ptr_ = std::make_unique<qpsolvers::QPSolverEigenWrapper<double>>(
      std::make_shared<qpsolvers::HPIPMQPSolver>(
          n_wbc_variables_, n_wbc_equalities_, n_wbc_inequalities_
      )
  );
}

void
WholeBodyController::compute_inverse_dynamics(
    const labrob::RobotState& robot_state,
    const labrob::DesiredConfiguration& desired,
    labrob::JointCommand& joint_torque, 
    labrob::JointCommand& joint_acceleration
) {

  auto start_time = std::chrono::high_resolution_clock::now();
  
  auto q = robot_state_to_pinocchio_joint_configuration(*robot_model_, robot_state);
  auto qdot = robot_state_to_pinocchio_joint_velocity(*robot_model_, robot_state);
  
  // Compute pinocchio terms
  pinocchio::jacobianCenterOfMass(*robot_model_, robot_data_, q);
  pinocchio::computeJointJacobiansTimeVariation(*robot_model_, robot_data_, q, qdot);
  pinocchio::framesForwardKinematics(*robot_model_, robot_data_, q);

  pinocchio::getFrameJacobian(*robot_model_, robot_data_, base_link_idx_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J_base_link_);
  pinocchio::getFrameJacobian(*robot_model_, robot_data_, right_leg4_idx_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J_right_wheel_);
  pinocchio::getFrameJacobian(*robot_model_, robot_data_, left_leg4_idx_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J_left_wheel_);

  pinocchio::centerOfMass(*robot_model_, robot_data_, q, qdot, 0.0 * qdot); // This is to compute the drift term
  pinocchio::getFrameJacobianTimeVariation(*robot_model_, robot_data_, base_link_idx_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J_base_link_dot_);
  pinocchio::getFrameJacobianTimeVariation(*robot_model_, robot_data_, right_leg4_idx_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J_right_wheel_dot_);
  pinocchio::getFrameJacobianTimeVariation(*robot_model_, robot_data_, left_leg4_idx_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J_left_wheel_dot_);
  

  // J_contact_wheel construction
  Eigen::Vector3d r_wheel_center = robot_data_.oMf[right_leg4_idx_].translation();
  Eigen::Matrix3d r_wheel_R = robot_data_.oMf[right_leg4_idx_].rotation();
  Eigen::Vector3d l_wheel_center = robot_data_.oMf[left_leg4_idx_].translation();
  Eigen::Matrix3d l_wheel_R = robot_data_.oMf[left_leg4_idx_].rotation();
  
  // extract right Center - contact point vector
  Eigen::Vector3d right_rCP = labrob::get_rCP(r_wheel_R, wheel_radius_);
  Eigen::Vector3d w_r = J_right_wheel_.bottomRows<3>() * qdot;
  
  // extract left Center - contact point vector
  Eigen::Vector3d left_rCP = labrob::get_rCP(l_wheel_R, wheel_radius_);
  Eigen::Vector3d w_l = J_left_wheel_.bottomRows<3>() * qdot;
  
  // in jump state control also the wheel orientation
  int select_wheel_pose = (desired.in_contact == true) ? 3 : 6;

  const auto& J_com = robot_data_.Jcom;
  const auto& centroidal_momentum_matrix = pinocchio::ccrba(*robot_model_, robot_data_, q, qdot);
  const auto& a_com_drift = robot_data_.acom[0];
  const auto a_lwheel_drift = J_left_wheel_dot_.topRows(select_wheel_pose) * qdot;
  const auto a_rwheel_drift = J_right_wheel_dot_.topRows(select_wheel_pose) * qdot;
  const auto a_base_orientation_drift = J_base_link_dot_.bottomRows<3>() * qdot;
  
  Eigen::Vector3d current_com_pos = robot_data_.com[0];
  Eigen::Vector3d current_com_vel = robot_data_.vcom[0];

  Eigen::Matrix3d current_base_link_pos = robot_data_.oMf[base_link_idx_].rotation();
  Eigen::Vector3d current_base_link_vel = J_base_link_.bottomRows<3>() * qdot;

  Eigen::Matrix3d r_virtual_frame_R = labrob::compute_virtual_frame(r_wheel_R);
  Eigen::Matrix3d l_virtual_frame_R = labrob::compute_virtual_frame(l_wheel_R);

  Eigen::Matrix3d r_contact_frame = labrob::compute_contact_frame(r_wheel_R);
  Eigen::Matrix3d l_contact_frame = labrob::compute_contact_frame(l_wheel_R);

  labrob::SE3 current_lwheel_pos = labrob::SE3(l_virtual_frame_R, l_wheel_center);
  Eigen::VectorXd current_lwheel_vel = J_left_wheel_ * qdot;

  labrob::SE3 current_rwheel_pos = labrob::SE3(r_virtual_frame_R, r_wheel_center);
  Eigen::VectorXd current_rwheel_vel = J_right_wheel_ * qdot;
  

  // Compute desired accelerations
  auto err_com = desired.com.pos - current_com_pos;
  auto err_com_vel = desired.com.vel - current_com_vel;

  auto err_lwheel = err_frameplacement(
      pinocchio::SE3(desired.lwheel.pos.R, desired.lwheel.pos.p), 
      pinocchio::SE3(current_lwheel_pos.R, current_lwheel_pos.p)
  );
  auto err_lwheel_vel = desired.lwheel.vel - current_lwheel_vel;

   auto err_rwheel = err_frameplacement(
      pinocchio::SE3(desired.rwheel.pos.R, desired.rwheel.pos.p), 
      pinocchio::SE3(current_rwheel_pos.R, current_rwheel_pos.p)
  );
  auto err_rwheel_vel = desired.rwheel.vel - current_rwheel_vel;


  auto err_base_orientation = err_rotation(desired.base_link.pos, current_base_link_pos);
  auto err_base_orientation_vel = desired.base_link.vel - current_base_link_vel;

  Eigen::VectorXd q_joint = q.tail(q.size() - 7);
  Eigen::VectorXd qdot_joint = qdot.tail(qdot.size() - 6);

  Eigen::VectorXd err_posture(6 + n_joints_);
  err_posture << Eigen::VectorXd::Zero(6), desired.qjnt - q_joint;

  Eigen::VectorXd err_posture_vel(6 + n_joints_); 
  err_posture_vel << Eigen::VectorXd::Zero(6), desired.qjntdot - qdot_joint;

  Eigen::MatrixXd err_posture_selection_matrix = Eigen::MatrixXd::Zero(6 + n_joints_, 6 + n_joints_);
  Eigen::MatrixXd matrix_with_no_wheel = Eigen::MatrixXd::Identity(n_joints_, n_joints_);
  matrix_with_no_wheel(3, 3) = 0.0;
  matrix_with_no_wheel(7, 7) = 0.0;
  err_posture_selection_matrix.block(6, 6, n_joints_, n_joints_) = matrix_with_no_wheel;

  Eigen::MatrixXd cmm_selection_matrix = Eigen::MatrixXd::Zero(3, 6);
  cmm_selection_matrix(0, 3) = params_.cmm_selection_matrix_x;
  cmm_selection_matrix(1, 4) = params_.cmm_selection_matrix_y;
  cmm_selection_matrix(2, 5) = params_.cmm_selection_matrix_z;


  // added integral action
  // Integrate with anti-windup clamp
  base_orient_error_integral_ += err_base_orientation * sample_time_;
  base_orient_error_integral_ = base_orient_error_integral_.cwiseMax(-params_.integral_clamp_torso)
                                                          .cwiseMin( params_.integral_clamp_torso);
  
  // added integral action
  // Integrate with anti-windup clamp
  com_error_integral_ += err_com * sample_time_;
  com_error_integral_ = com_error_integral_.cwiseMax(-params_.integral_clamp_com)
                                                          .cwiseMin( params_.integral_clamp_com);

  Eigen::VectorXd desired_qddot(6 + n_joints_);
  desired_qddot << Eigen::VectorXd::Zero(6), desired.qjntddot;
  Eigen::VectorXd a_jnt_total = desired_qddot + params_.Kp_regulation * err_posture + params_.Kd_regulation * err_posture_vel;
  Eigen::VectorXd a_com_total = desired.com.acc + params_.Kp_motion * err_com + params_.Kd_motion * err_com_vel + params_.Ki_motion * com_error_integral_;
  Eigen::VectorXd a_lwheel_total = desired.lwheel.acc.head(select_wheel_pose) + params_.Kp_wheel * err_lwheel.head(select_wheel_pose) + params_.Kd_wheel * err_lwheel_vel.head(select_wheel_pose);
  Eigen::VectorXd a_rwheel_total = desired.rwheel.acc.head(select_wheel_pose) + params_.Kp_wheel * err_rwheel.head(select_wheel_pose) + params_.Kd_wheel * err_rwheel_vel.head(select_wheel_pose);  
  Eigen::VectorXd a_base_orientation_total = desired.base_link.acc + params_.Kp_torso * err_base_orientation + params_.Kd_torso * err_base_orientation_vel + params_.Ki_torso * base_orient_error_integral_;

  

  // Build cost function
  Eigen::MatrixXd H_acc = Eigen::MatrixXd::Zero(6 + n_joints_, 6 + n_joints_);
  Eigen::VectorXd f_acc = Eigen::VectorXd::Zero(6 + n_joints_);

  H_acc += params_.weight_q_ddot * Eigen::MatrixXd::Identity(6 + n_joints_, 6 + n_joints_);
  H_acc += params_.weight_com * (J_com.transpose() * J_com);
  H_acc += params_.weight_lwheel * (J_left_wheel_.topRows(select_wheel_pose).transpose() * J_left_wheel_.topRows(select_wheel_pose));
  H_acc += params_.weight_rwheel * (J_right_wheel_.topRows(select_wheel_pose).transpose() * J_right_wheel_.topRows(select_wheel_pose));
  H_acc += params_.weight_base * (J_base_link_.bottomRows<3>().transpose() * J_base_link_.bottomRows<3>());
  H_acc += params_.weight_regulation * err_posture_selection_matrix;
  H_acc += params_.weight_angular_momentum * centroidal_momentum_matrix.transpose() * cmm_selection_matrix.transpose() *
      std::pow(sample_time_, 2.0) * cmm_selection_matrix * centroidal_momentum_matrix;

  f_acc += params_.weight_com * J_com.transpose() * (a_com_drift - a_com_total);
  f_acc += params_.weight_lwheel * J_left_wheel_.topRows(select_wheel_pose).transpose() * (a_lwheel_drift - a_lwheel_total);
  f_acc += params_.weight_rwheel * J_right_wheel_.topRows(select_wheel_pose).transpose() * (a_rwheel_drift - a_rwheel_total);
  f_acc += params_.weight_base * J_base_link_.bottomRows<3>().transpose() * (a_base_orientation_drift - a_base_orientation_total);
  f_acc += -params_.weight_regulation * err_posture_selection_matrix * a_jnt_total;
  f_acc += params_.weight_angular_momentum * centroidal_momentum_matrix.transpose() * cmm_selection_matrix.transpose() *
      sample_time_ * cmm_selection_matrix * centroidal_momentum_matrix * qdot;




  // Joint limits constraints
  auto q_jnt_dot_min = -robot_model_->velocityLimit.tail(n_joints_);
  auto q_jnt_dot_max = robot_model_->velocityLimit.tail(n_joints_);
  auto q_jnt_min = robot_model_->lowerPositionLimit.tail(n_joints_);
  auto q_jnt_max = robot_model_->upperPositionLimit.tail(n_joints_);

  auto tau_min = -robot_model_->effortLimit.tail(n_joints_);
  auto tau_max = robot_model_->effortLimit.tail(n_joints_);

  Eigen::MatrixXd C_acc = Eigen::MatrixXd::Zero(2 * n_joints_, 6 + n_joints_);
  Eigen::VectorXd d_min_acc(2 * n_joints_);
  Eigen::VectorXd d_max_acc(2 * n_joints_);
  C_acc.rightCols(n_joints_).topRows(n_joints_).diagonal().setConstant(sample_time_);
  C_acc.rightCols(n_joints_).bottomRows(n_joints_).diagonal().setConstant(std::pow(sample_time_, 2.0) / 2.0);
  d_min_acc << q_jnt_dot_min - qdot_joint, q_jnt_min - q_joint - sample_time_ * qdot_joint;
  d_max_acc << q_jnt_dot_max - qdot_joint, q_jnt_max - q_joint - sample_time_ * qdot_joint;



  Eigen::MatrixXd M = pinocchio::crba(*robot_model_, robot_data_, q);
  // We need to do this since the inertia matrix in Pinocchio is only upper triangular
  M.triangularView<Eigen::StrictlyLower>() = M.transpose().triangularView<Eigen::StrictlyLower>();
  M.diagonal().tail(n_joints_) += M_armature_;

  // Computing Coriolis, centrifugal and gravitational effects
  auto& c = pinocchio::rnea(*robot_model_, robot_data_, q, qdot, Eigen::VectorXd::Zero(6 + n_joints_));


  Eigen::MatrixXd T_l(6, 3 * n_contacts_);
  Eigen::MatrixXd T_r(6, 3 * n_contacts_);
  Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();

  if (n_contacts_ == 1){
    std::vector<Eigen::Vector3d> pcis(1);
    pcis[0] <<  0.0, 0.0, - wheel_radius_;
  
    std::vector<Eigen::Vector3d> pcis_l(1);
    std::vector<Eigen::Vector3d> pcis_r(1);

    for (int i = 0; i < n_contacts_; ++i) {
    pcis_l[i] = current_lwheel_pos.R * pcis[i];
    pcis_r[i] = current_rwheel_pos.R * pcis[i];
  }
    T_l << I3,
        pinocchio::skew(pcis_l[0]);
    T_r << I3,
        pinocchio::skew(pcis_r[0]);

  } else if (n_contacts_ == 2) {
    std::vector<Eigen::Vector3d> pcis(2);
    pcis[0] <<  0.0,  wheel_width_ / 2.0, - wheel_radius_;
    pcis[1] <<  0.0, -wheel_width_ / 2.0, - wheel_radius_;
  
    std::vector<Eigen::Vector3d> pcis_l(2);
    std::vector<Eigen::Vector3d> pcis_r(2);

    for (int i = 0; i < n_contacts_; ++i) {
    pcis_l[i] = current_lwheel_pos.R * pcis[i];
    pcis_r[i] = current_rwheel_pos.R * pcis[i];
  }
    T_l << I3, I3,
          pinocchio::skew(pcis_l[0]), pinocchio::skew(pcis_l[1]);
    T_r << I3, I3,
          pinocchio::skew(pcis_r[0]), pinocchio::skew(pcis_r[1]);
  } else if (n_contacts_ == 4){
    std::vector<Eigen::Vector3d> pcis(4);
    pcis[0] <<  wheel_length_ / 2.0,  wheel_width_ / 2.0, - wheel_radius_;
    pcis[1] <<  wheel_length_ / 2.0,  - wheel_width_ / 2.0, - wheel_radius_;
    pcis[2] <<  - wheel_length_ / 2.0,  wheel_width_ / 2.0, - wheel_radius_;
    pcis[3] <<  - wheel_length_ / 2.0,  - wheel_width_ / 2.0, - wheel_radius_;

    std::vector<Eigen::Vector3d> pcis_l(4);
    std::vector<Eigen::Vector3d> pcis_r(4);

    for (int i = 0; i < n_contacts_; ++i) {
      pcis_l[i] = current_lwheel_pos.R * pcis[i];
      pcis_r[i] = current_rwheel_pos.R * pcis[i];
    }
    T_l << I3, I3, I3, I3,
        pinocchio::skew(pcis_l[0]), pinocchio::skew(pcis_l[1]), pinocchio::skew(pcis_l[2]), pinocchio::skew(pcis_l[3]);
    T_r << I3, I3, I3, I3,
        pinocchio::skew(pcis_r[0]), pinocchio::skew(pcis_r[1]), pinocchio::skew(pcis_r[2]), pinocchio::skew(pcis_r[3]);
  }

  
  // QP formulation
  Eigen::MatrixXd H_force_one = 1e-6 * Eigen::MatrixXd::Identity(3 * n_contacts_, 3 * n_contacts_);
  Eigen::VectorXd f_force_one = Eigen::VectorXd::Zero(3 * n_contacts_);

  Eigen::MatrixXd C_force_block(4, 3);
  C_force_block <<  1.0,  0.0, -params_.mu,
                    0.0,  1.0, -params_.mu,
                   -1.0,  0.0, -params_.mu,
                    0.0, -1.0, -params_.mu;
  
  Eigen::VectorXd d_min_force_one = -10000.0 * Eigen::VectorXd::Ones(4 * n_contacts_);
  Eigen::VectorXd d_max_force_one = Eigen::VectorXd::Zero(4 * n_contacts_);

  Eigen::MatrixXd H_tau = params_.weight_tau_reg * Eigen::MatrixXd::Identity(n_joints_, n_joints_);
  Eigen::VectorXd f_tau = -params_.weight_tau_reg * desired.tau_prev;

  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(H_acc.rows() + 2 * H_force_one.rows() + H_tau.rows(), H_acc.cols() + 2 * H_force_one.cols() + H_tau.cols());
  H.block(0, 0, H_acc.rows(), H_acc.cols()) = H_acc;
  H.block(H_acc.rows(), H_acc.cols(), H_force_one.rows(), H_force_one.cols()) = H_force_one;
  H.block(H_acc.rows() + H_force_one.rows(),
          H_acc.cols() + H_force_one.cols(),
          H_force_one.rows(),
          H_force_one.cols()) = H_force_one;
  H.block(H_acc.rows() + 2 * H_force_one.rows(),
          H_acc.cols() + 2 * H_force_one.cols(),
          H_tau.rows(),
          H_tau.cols()) = H_tau;
  Eigen::VectorXd f(f_acc.size() + 2 * f_force_one.size() + f_tau.size());
  f << f_acc, f_force_one, f_force_one, f_tau;

  // No contact constraint
  Eigen::MatrixXd A_no_contact = Eigen::MatrixXd::Zero(2 * 3 * n_contacts_, 2 * 3 * n_contacts_);   
  Eigen::VectorXd b_no_contact = Eigen::VectorXd::Zero(2 * 3 * n_contacts_);
  
  if (desired.in_contact == false){
    Eigen::MatrixXd A_no_contact_left = Eigen::MatrixXd::Zero(3 * n_contacts_, 3 * n_contacts_);   
    Eigen::MatrixXd A_no_contact_right = Eigen::MatrixXd::Zero(3 * n_contacts_, 3 * n_contacts_);   
    A_no_contact_left = Eigen::MatrixXd::Identity(3 * n_contacts_, 3 * n_contacts_);
    A_no_contact_right = Eigen::MatrixXd::Identity(3 * n_contacts_, 3 * n_contacts_);

    // TODO: extend the constraint to the single contact case
    A_no_contact.block(0,0, A_no_contact_left.rows(), A_no_contact_left.cols()) = A_no_contact_left;
    A_no_contact.block(A_no_contact_left.rows(), A_no_contact_left.cols(), A_no_contact_right.rows(), A_no_contact_right.cols()) = A_no_contact_right;
  }
  
  // Pure Rolling without sliding constraint
  Eigen::MatrixXd A_acc = Eigen::MatrixXd::Zero(6, 6 + n_joints_);
  Eigen::VectorXd b_acc = Eigen::VectorXd::Zero(6);
  
  // TODO: extend the constraint to the single contact case
  if (desired.in_contact == true){
    Eigen::Vector3d nl = l_virtual_frame_R.col(1);
    Eigen::Vector3d nr = r_virtual_frame_R.col(1);
    
    Eigen::Vector3d wl_virtual = (I3 - nl * nl.transpose()) * w_l;
    Eigen::Vector3d wr_virtual = (I3 - nr * nr.transpose()) * w_r;

    A_acc.topRows(3) = J_left_wheel_.topRows(3) - pinocchio::skew(left_rCP) * J_left_wheel_.bottomRows(3);
    b_acc.topRows(3) = (-J_left_wheel_dot_.topRows(3) + pinocchio::skew(left_rCP) * J_left_wheel_dot_.bottomRows(3)) * qdot - w_l.cross(wl_virtual.cross(left_rCP));

    A_acc.bottomRows(3) = J_right_wheel_.topRows(3) - pinocchio::skew(right_rCP) * J_right_wheel_.bottomRows(3);
    b_acc.bottomRows(3) = (-J_right_wheel_dot_.topRows(3) + pinocchio::skew(right_rCP) * J_right_wheel_dot_.bottomRows(3)) * qdot - w_r.cross(wr_virtual.cross(right_rCP));
  }


  // System dynamics
  Eigen::MatrixXd S_Mat = Eigen::MatrixXd::Zero(6 + n_joints_, n_joints_);
  S_Mat.block(6, 0, n_joints_, n_joints_) = Eigen::MatrixXd::Identity(n_joints_, n_joints_);

  Eigen::MatrixXd A_dyn(6 + n_joints_, 6 + 2 * n_joints_ + 2 * 3 * n_contacts_);
  A_dyn << M, -J_left_wheel_.transpose() * T_l, -J_right_wheel_.transpose() * T_r, -S_Mat;

  Eigen::VectorXd b_dyn = -c;
  

  // Build A and b matrices
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(A_acc.rows() + A_no_contact.rows() + A_dyn.rows(), n_wbc_variables_);
  A.block(0, 0, A_acc.rows(), A_acc.cols()) = A_acc;
  A.block(A_acc.rows(), A_acc.cols(), A_no_contact.rows(), A_no_contact.cols()) = A_no_contact;
  A.bottomRows(A_dyn.rows()) = A_dyn;
  Eigen::VectorXd b(b_acc.rows() + b_no_contact.rows() + b_dyn.rows());
  b << b_acc, b_no_contact, b_dyn;
  
  
  // Contatct forces constraints
  Eigen::MatrixXd C_force_left = Eigen::MatrixXd::Zero(4 * n_contacts_, 3 * n_contacts_);
  for (int i = 0; i < n_contacts_; ++i) {
    C_force_left.block(4 * i, 3 * i, 4, 3) = C_force_block * l_contact_frame.transpose();
  }
  Eigen::MatrixXd C_force_right = Eigen::MatrixXd::Zero(4 * n_contacts_, 3 * n_contacts_);
  for (int i = 0; i < n_contacts_; ++i) {
    C_force_right.block(4 * i, 3 * i, 4, 3) = C_force_block * r_contact_frame.transpose();
  }



  // Build C and d matrices
  Eigen::MatrixXd C_eff = Eigen::MatrixXd::Identity(n_joints_, n_joints_);
  Eigen::VectorXd d_min_eff(n_joints_);
  Eigen::VectorXd d_max_eff(n_joints_);
  d_min_eff << tau_min;
  d_max_eff << tau_max;

  Eigen::MatrixXd C(C_acc.rows() + 2 * C_force_left.rows() + C_eff.rows(), n_wbc_variables_);
  C << C_acc, Eigen::MatrixXd::Zero(C_acc.rows(), 2 * 3 * n_contacts_ + n_joints_),
      Eigen::MatrixXd::Zero(C_force_left.rows(), 6 + n_joints_), C_force_left, Eigen::MatrixXd::Zero(C_force_left.rows(), 3 * n_contacts_ + n_joints_),
      Eigen::MatrixXd::Zero(C_force_right.rows(), 6 + n_joints_), Eigen::MatrixXd::Zero(C_force_right.rows(), 3 * n_contacts_), C_force_right, Eigen::MatrixXd::Zero(C_force_right.rows(), n_joints_),
      Eigen::MatrixXd::Zero(n_joints_, 6 + n_joints_), Eigen::MatrixXd::Zero(n_joints_, 2 * 3 * n_contacts_), C_eff;
  Eigen::VectorXd d_min(d_min_acc.rows() + 2 * d_min_force_one.rows() + d_min_eff.rows());
  Eigen::VectorXd d_max(d_max_acc.rows() + 2 * d_max_force_one.rows() + d_max_eff.rows());
  d_min << d_min_acc, d_min_force_one, d_min_force_one, d_min_eff;
  d_max << d_max_acc, d_max_force_one, d_max_force_one, d_max_eff;





  // DEBUG PRINT
  // std::cout << " r_wheel_center" << r_wheel_center << std::endl;
  // std::cout << " l_wheel_center" << l_wheel_center << std::endl;
  // std::cout << " current_com_pos" << current_com_pos << std::endl;

  // std::cout << "err_com" << err_com << std::endl;
  // std::cout << "err_rwheel" << err_rwheel << std::endl;
  // std::cout << "err_lwheel" << err_lwheel << std::endl;
  // std::cout << "err_posture" << err_posture << std::endl;



  wbc_solver_ptr_->solve(H, f, A, b, C, d_min, d_max);
  Eigen::VectorXd solution = wbc_solver_ptr_->get_solution();
  Eigen::VectorXd q_ddot = solution.head(6 + n_joints_);  
  contact_forces_ = solution.segment(6 + n_joints_, 2 * 3 * n_contacts_);
  Eigen::VectorXd tau = solution.tail(n_joints_);



  // Fine misurazione del tempo
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();

  // Stampa del tempo di esecuzione
  // std::cout << "Tempo di esecuzione del controllore Whole Body: " << duration << " microsecondi" << std::endl;


  for(pinocchio::JointIndex joint_id = 2; joint_id < (pinocchio::JointIndex) robot_model_->njoints; ++joint_id) {
    const auto& joint_name = robot_model_->names[joint_id];
    joint_torque[joint_name] = tau[joint_id - 2];
    joint_acceleration[joint_name] = q_ddot[joint_id - 2 + 6];  // +6 skip the floating base
  }
 
}

}