/**
 * /file MultiControllerState.h
 * \author Emek Baris Kucuktabak
 * \version 0.1
 * \date 2020-11-09
 * \copyright Copyright (c) 2020
 *
 *
 */

#ifndef SRC_MULTICONTROLLERSTATE_H
#define SRC_MULTICONTROLLERSTATE_H

#include "State.h"
#include "RobotM1.h"
#include "MultiM1MachineROS.h"
#include "TrajectoryPlayer.h"

// dynamic reconfigure
#include <dynamic_reconfigure/server.h>
#include <CORC/dynamic_paramsConfig.h>

// string
#include <string>

// random
#include <iostream>
#include <vector>
#include <random>
#include <cmath>
#include <algorithm>

/**
 * \brief A multi purpose state with different controllers implemented
 *
 *
 */
class MultiControllerState : public State {
    RobotM1 *robot_;
    MultiM1MachineROS *multiM1MachineRos_;

public:
    void entry(void);
    void during(void);
    void exit(void);
    MultiControllerState(StateMachine *m, RobotM1 *exo, MultiM1MachineROS *multiM1MachineRos, const char *name = NULL) :
                        State(m, name), robot_(exo), multiM1MachineRos_(multiM1MachineRos){};

    // Calibration terms
    int cali_stage;
    int cali_velocity;
    double cali_tau_thresh;
    double cali_vel_thresh;
    double cali_tau_safety;

    // Fixed angle terms
    int fixed_stage_;
    double fixed_q; //fixed angular position in degrees

    // Subject-specific settings
    bool set_arom_ = false;
    bool set_prom_ = false;
    double arom_df = 0;
    double arom_pf = 0;
    double arom_center = 45;

    double prom_df = 0;
    double prom_pf = 0;
    double prom_center = 45;

    bool set_mvc_ = false;
    double mvc_df = 1;
    double mvc_pf = -1;
    double mvc_offset = 0;
    double n_offset = 0;
    bool set_offset_ = false;

    // System identification with torque control
    int cycle; // cycle counter for system identification
    int max_cycle; // number of cycles for system identification
    int id_mode; // mode for system identification (sine = 1; ramp = 2)
    int counter; // loop counter
    double freq; //frequency of sine term
    double mag; //magnitude of sine term
    double s_mag; //current value of sine term
    double s_mag_prev; //previous value of sine term

    double step; // step of ramp function (torque)
    double max_tau; // magnitude of ramp function (torque)
    bool dir; // flag for current direction of ramp function
    bool start; // flag for initial cycle of system identification
    double v_bias; // vertical bias of robot

    double step_angle_;

    // Triangle back-and-forth trajectory (self-contained, no force sensor) - bang-bang velocity control
    double sine_amp_ = 10.0;    // half-range of the trajectory [deg]
    double sine_speed_ = 20.0;  // constant speed while moving [deg/s]
    double sine_accel_ = 80.0;  // acceleration/deceleration at the turn-around points [deg/s^2]
    double sine_stroke_accel_ = 80.0; // sine_accel_ latched at the last flip, used for the current stroke [deg/s^2]
    bool sine_passive_rom_ = false;   // true: clamp to the passive ROM only, ignore the active ROM
    double sine_center_ = 0.0;  // trajectory midpoint [deg], captured on mode entry
    int sine_dir_ = 1;          // current direction of travel: +1 or -1
    double sine_cmd_vel_ = 0.0; // last commanded velocity [deg/s], ramped towards sine_speed_

    // Recorded trajectory playback (mode 13) - velocity feedforward + P on position error
    TrajectoryPlayer traj_;            // thigh reference [deg, deg/s], loaded once in entry()
    ros::Publisher traj_pub_;          // reference/command/measured, for rosbag analysis
    sensor_msgs::JointState traj_msg_;
    double traj_rate_ = 0.25;   // requested playback rate (1 = real time), live from rqt
    double traj_kp_ = 5.0;      // position-error gain [1/s], live from rqt
    bool traj_run_ = false;     // rqt run/pause toggle
    double traj_vertical_ = 81.5; // joint angle [deg] with the thigh vertical (thigh_bench_deg = 0)
    double traj_scale_ = 1.0;   // joint deg per thigh deg (sign = direction)
    double traj_vertical_used_ = 81.5, traj_scale_used_ = 1.0; // mapping latched on mode entry
    int traj_stage_ = 0;        // 0 approach start pose, 1 ready/playing/paused, 2 finished, 3 fault
    bool traj_armed_ = false;   // run only after traj_run was seen false in this mode entry
    double traj_t_ = 0.0;       // trajectory time [s]
    double traj_rate_eff_ = 0.0; // playback rate actually applied, slewed towards the request
    double traj_cmd_vel_ = 0.0; // last commanded velocity [deg/s]
    double traj_settle_ = 0.0;  // time spent settled at the start pose [s]
    double traj_q_ref_ = 0.0, traj_dq_ref_ = 0.0; // current reference in joint coordinates [deg, deg/s]
    double traj_err_sq_ = 0.0, traj_err_max_ = 0.0; // tracking error stats since last report
    int traj_err_n_ = 0;
    double traj_next_report_ = 0.0; // trajectory time of the next console report [s]

    double r2d;
    double d2r;

    // Transparency parameters
    double kp_;
    double ki_;
    double kd_;
    double tick_max_;
    double wRatio_;
    double fRatio_;
    int controller_mode_;
    double vel_thresh_;
    double kp_mod_;

    double control_freq;
    int current_mode;
    double torque_error_last_time_step = 0;

    double error;
    double delta_error;
    double integral_error;

    double spring_tor;
    double tick_count;

    Eigen::VectorXd q; //positive dorsi-flexion
    Eigen::VectorXd dq;
    Eigen::VectorXd tau;
    Eigen::VectorXd tau_s; //positive dorsi-flexion
    Eigen::VectorXd tau_s_filtered;
    Eigen::VectorXd tau_cmd;

    // External trigger
    int digitalInValue_;
    int digitalOutValue_;

    RobotParameters m1Params;
private:
    // dynamic reconfigure server and callback
    dynamic_reconfigure::Server<CORC::dynamic_paramsConfig> server_;
    void dynReconfCallback(CORC::dynamic_paramsConfig &config, uint32_t level);

    std::chrono::steady_clock::time_point time0;

protected:
    struct timespec initTime;   /*<! Time of state init */
    double lastTime;            /*<! Time of last during() call (in seconds since state init())*/
    double elapsedTime;         /*<! Time since state init() in seconds*/
    double dt;                  /*<! Time between last two during() calls (in seconds)*/
};


#endif //SRC_MULTICONTROLLERSTATE_H
