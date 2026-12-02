#include "MultiControllerState.h"

double timeval_to_sec_t(struct timespec *ts)
{
    return (double)(ts->tv_sec + ts->tv_nsec / 1000000000.0);
}

void MultiControllerState::entry(void)
{

    spdlog::info("Multi Controller State is entered.");

    // Conversion factors between degrees and radians
    d2r = M_PI / 180.;
    r2d = 180. / M_PI;

    // Timing
    clock_gettime(CLOCK_MONOTONIC, &initTime);
    lastTime = timeval_to_sec_t(&initTime);

    control_freq = 1 / 0.003; // 333 Hz
    robot_->setControlFreq(control_freq);

    // Set up dynamic parameter server
    dynamic_reconfigure::Server<CORC::dynamic_paramsConfig>::CallbackType f;
    f = boost::bind(&MultiControllerState::dynReconfCallback, this, _1, _2);
    server_.setCallback(f);

    // Initialize static parameters (if configFlag is not set, bypass dynamic reconfigure for parameters)
    m1Params = robot_->sendRobotParams();
    v_bias = -1 * m1Params.t_bias[0] * 180. / M_PI;
    arom_df = m1Params.tracking_df[0];
    arom_pf = m1Params.tracking_pf[0];
    arom_center = 0.5 * (arom_df + arom_pf);
    prom_df = m1Params.passive_df[0];
    prom_pf = m1Params.passive_pf[0];
    mvc_df = m1Params.mvc_df[0];
    mvc_pf = m1Params.mvc_pf[0];
    if (!m1Params.configFlag)
    {
        // Update PID and feedforward gains from yaml parameter file
        kp_ = m1Params.kp[0];
        ki_ = m1Params.ki[0];
        kd_ = m1Params.kd[0];
        robot_->setMotorTorqueCutOff(m1Params.motor_torque_cutoff_freq[0]);
        robot_->setSensorCutOff(m1Params.sensor_cutoff_freq[0]);
        fRatio_ = m1Params.friction_ratio[0];
        wRatio_ = m1Params.weight_ratio[0];
        tick_max_ = m1Params.tick_max[0];
        vel_thresh_ = m1Params.vel_thresh[0];
        kp_mod_ = m1Params.kp_mod[0];
    }
    robot_->initTorqueControl();
    robot_->tau_spring[0] = 0; // for ROS publish only

    // Interaction torque control vectors
    q = Eigen::VectorXd::Zero(1);
    dq = Eigen::VectorXd::Zero(1);
    tau = Eigen::VectorXd::Zero(1);
    tau_s = Eigen::VectorXd::Zero(1);
    tau_cmd = Eigen::VectorXd::Zero(1);

    // Initialize parameters
    error = 0;
    delta_error = 0;
    integral_error = 0;
    tick_count = 0;
    cali_tau_thresh = -15;
    cali_tau_safety = 21;
    cali_vel_thresh = 2;

    controller_mode_ = -1;

    // System identification
    cycle = 0;
    id_mode = 1; // sine = 1; ramp = 2
    counter = 0;
    max_cycle = 4;
    freq = 0;
    mag = 0;
    s_mag = 0;
    s_mag_prev = 0;
    step = 0;
    max_tau = 4;
    dir = true;

    // Trajectory playback (mode 13): load the reference once here, never in the control loop
    ros::NodeHandle nh("~");
    std::string traj_file;
    nh.param<std::string>("trajectory_file", traj_file, "");
    if (traj_file.empty())
    {
        spdlog::warn("No ~trajectory_file parameter set: trajectory_playback (mode 13) disabled.");
    }
    else if (traj_.load(traj_file, "t", "thigh_bench_deg", "thigh_bench_dps", "thigh_bench_dps2"))
    {
        spdlog::info("Trajectory loaded: {} samples, {:.1f}..{:.1f} s, thigh {:.2f}..{:.2f} deg, peak {:.1f} deg/s ({})",
                     traj_.size(), traj_.startTime(), traj_.endTime(), traj_.minPos(), traj_.maxPos(), traj_.maxAbsVel(), traj_file);
    }
    else
    {
        spdlog::error("Trajectory load failed ({}): {}. trajectory_playback (mode 13) disabled.", traj_file, traj_.error());
    }
    traj_pub_ = nh.advertise<sensor_msgs::JointState>("trajectory", 10);
    traj_msg_.name = {"t_ref", "rate", "stage", "q_ref", "dq_ref", "dq_cmd", "q", "dq"}; // all in position[], deg / deg/s / s
    traj_msg_.position.resize(traj_msg_.name.size());

    digitalInValue_ = 0;
    digitalOutValue_ = 0;
    robot_->setDigitalOut(digitalOutValue_);
}
void MultiControllerState::during(void)
{

    // Compute some basic time values
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);

    double now = timeval_to_sec_t(&ts);
    elapsedTime = (now - timeval_to_sec_t(&initTime));
    dt = now - lastTime;
    lastTime = now;

    tick_count = tick_count + 1;
    if (controller_mode_ == 0)
    { // homing (only needs to be performed once after M1 is turned ON)
        if (cali_stage == 1)
        {
            // set calibration velocity
            JointVec dq_t;
            dq_t(0) = cali_velocity; // calibration velocity
            if (robot_->setJointVel(dq_t) != SUCCESS)
            {
                std::cout << "Error: " << std::endl;
            }

            // monitor velocity and motor torque
            dq = robot_->getJointVel();
            tau = robot_->getJointTor();
            if ((dq(0) <= cali_vel_thresh) & (tau(0) <= cali_tau_thresh))
            {
                cali_velocity = 0;
                robot_->applyCalibration();
                robot_->initPositionControl();
                cali_stage = 2;
            }
            else
            {
                robot_->printJointStatus();
            }

            // safety tau
            if (abs(tau(0)) >= cali_tau_safety)
            {
                robot_->initTorqueControl();
                std::cout << "Calibration safety error!" << std::endl;
                cali_stage = 3;
            }
        }
        else if (cali_stage == 2)
        {
            // set position control to vertical
            JointVec q_t;
            q_t(0) = v_bias;
            if (robot_->setJointPos(q_t) != SUCCESS)
            {
                std::cout << "Error: " << std::endl;
            }

            // monitor position
            q = robot_->getJointPos();
            if (abs(q(0) - v_bias) < 0.001)
            {
                robot_->initTorqueControl();
                std::cout << "Calibration done!" << std::endl;
                cali_stage = 3;
                robot_->enableJointPositionSafety(); // re-enable safety limits
            }
            else
            {
                robot_->printJointStatus();
            }
        }
        else if (cali_stage == 3)
        {
            robot_->setJointTor(Eigen::VectorXd::Zero(M1_NUM_JOINTS));
        }
    }
    else if (controller_mode_ == 1)
    { // zero torque mode
        robot_->setJointTor(Eigen::VectorXd::Zero(M1_NUM_JOINTS));
    }
    else if (controller_mode_ == 2)
    { // follow position commands
        JointVec q_cmd;
        q_cmd = multiM1MachineRos_->jointPositionCommand_;
        if (q_cmd(0) > -0.75 && q_cmd(0) < 0.75)
        {
            q_cmd(0) = r2d * q_cmd(0) + arom_center;
        }
        else
        {
            q_cmd(0) = arom_center;
            std::cout << "Position command out of range" << std::endl;
        }
        if (robot_->setJointPos(q_cmd) != SUCCESS)
        {
            std::cout << "Error: " << std::endl;
        }

        // filter interaction torque, read EMG for subject-specific torque measures
        tau_s_filtered = robot_->getJointTor_s_filt();
        double tau_offset = robot_->getTorqueOffset();

        if (set_offset_)
        {
            n_offset += 1;
            mvc_offset = (mvc_offset + tau_s_filtered(0));
        }

        if (set_mvc_)
        {
            // torque
            if ((tau_s_filtered(0) - tau_offset) > mvc_df)
            {
                mvc_df = tau_s_filtered(0) - tau_offset;
            }
            if ((tau_s_filtered(0) - tau_offset) < mvc_pf)
            {
                mvc_pf = tau_s_filtered(0) - tau_offset;
            }
        }
    }
    else if (controller_mode_ == 3)
    { // follow torque commands
        robot_->setJointTor(multiM1MachineRos_->jointTorqueCommand_);
    }
    else if (controller_mode_ == 4 || controller_mode_ == 5)
    { // virtual spring or transparency - torque mode
        tau = robot_->getJointTor();

        // get position and check for ROM update
        q = robot_->getJointPos(); // degrees
        if (set_arom_)
        {
            if (q(0) > arom_df)
            {
                arom_df = q(0);
            }
            if (q(0) < arom_pf)
            {
                arom_pf = q(0);
            }
        }

        // get velocity
        dq = robot_->getJointVel(); // degrees per second

        // get filtered interaction torque
        tau_s_filtered = robot_->getJointTor_s_filt();

        // get desired interaction torque from virtual spring
        spring_tor = multiM1MachineRos_->interactionTorqueCommand_(0);
        robot_->tau_spring[0] = spring_tor; // for ROS publish only

        // apply PID for feedback control
        if (controller_mode_ == 4)
        {
            error = tau_s_filtered(0) + spring_tor; // interaction torque error (desired interaction torque is spring_tor)
        }
        else if (controller_mode_ == 5)
        {
            error = tau_s_filtered(0); // interaction torque error (desired interaction torque is 0)
        }
        delta_error = (error - torque_error_last_time_step) * control_freq; // derivative of interaction torque error
        integral_error = integral_error + error / control_freq;             // integral of interaction torque error

        double kp;
        // Vary proportional gain based on velocity (if kp_mod_ == 0, constant proportional gain)
        if (abs(dq(0)) < vel_thresh_)
        {
            kp = kp_ * (1 + kp_mod_ * (1 - abs(dq(0)) / vel_thresh_));
        }
        else
        {
            kp = kp_;
        }

        tau_cmd(0) = error * kp + delta_error * kd_ + integral_error * ki_;
        torque_error_last_time_step = error;
        robot_->setJointTor_comp(tau_cmd, fRatio_, wRatio_);

        // reset integral_error every n seconds (tick_max_)
        if (tick_count >= control_freq * tick_max_)
        {
            integral_error = 0;
            tick_count = 0;
        }
    }
    else if (controller_mode_ == 6)
    { // zero velocity mode - hold current position via the drive velocity loop
        if (robot_->setJointVel(Eigen::VectorXd::Zero(M1_NUM_JOINTS)) != SUCCESS)
        {
            std::cout << "Error " << std::endl;
        }
    }
    else if (controller_mode_ == 7)
    { // center angle (ROM) - zero velocity mode
        if (fixed_stage_ == 2)
        {
            // set fixed center angle
            JointVec q_t;
            q_t(0) = arom_center;
            if (robot_->setJointPos(q_t) != SUCCESS)
            {
                std::cout << "Error: " << std::endl;
            }

            // monitor position
            q = robot_->getJointPos();
            if (abs(q(0) - arom_center) < 0.001)
            {
                robot_->initVelocityControl();
                std::cout << "Holding user position (" << arom_center << " deg) with zero velocity" << std::endl;
                fixed_stage_ = 3;
            }
            else
            {
                robot_->printJointStatus();
            }
        }
        else if (fixed_stage_ == 3)
        {
            // apply zero velocity mode
            robot_->setJointVel(Eigen::VectorXd::Zero(M1_NUM_JOINTS));

            // monitor position and velocity
            q = robot_->getJointPos();
            dq = robot_->getJointVel();
            if ((dq(0) < 0.0 && q(0) < arom_pf) || (dq(0) > 0.0 && q(0) > arom_df))
            {
                robot_->initTorqueControl();
                std::cout << "Error: outside of ROM limits" << std::endl;
                fixed_stage_ = 4;
            }
        }
        else if (fixed_stage_ == 4)
        {
            // apply zero torque mode
            robot_->setJointTor(Eigen::VectorXd::Zero(M1_NUM_JOINTS));
        }

        // filter interaction torque, read EMG for subject-specific torque measures
        tau_s_filtered = robot_->getJointTor_s_filt();
        double tau_offset = robot_->getTorqueOffset();

        if (set_offset_)
        {
            n_offset += 1;
            mvc_offset = (mvc_offset + tau_s_filtered(0));
        }

        if (set_mvc_)
        {
            // torque
            if ((tau_s_filtered(0) - tau_offset) > mvc_df)
            {
                mvc_df = tau_s_filtered(0) - tau_offset;
            }
            if ((tau_s_filtered(0) - tau_offset) < mvc_pf)
            {
                mvc_pf = tau_s_filtered(0) - tau_offset;
            }
        }
    }
    else if (controller_mode_ == 8)
    { // passive rom - velocity mode
        JointVec dq_t = multiM1MachineRos_->jointVelocityCommand_;
        // monitor joint angle
        q = robot_->getJointPos();
        if (set_prom_)
        {
            robot_->printJointStatus();
            if (q(0) > prom_df)
            {
                prom_df = q(0);
            }
            if (q(0) < prom_pf)
            {
                prom_pf = q(0);
            }
        }
        else
        {
            dq_t(0) = 0.0; // set zero velocity
        }

        // safety feature: restrict absolute velocity to under 8 deg/s, between joint limits
        if (abs(dq_t(0)) > 8.0)
        {
            dq_t(0) = 0.0;
        }

        // set velocity for joint
        if (robot_->setJointVel(dq_t) != SUCCESS)
        {
            std::cout << "Error: " << std::endl;
        }
    }
    else if (controller_mode_ == 9)
    { // triangle back-and-forth trajectory - bang-bang VELOCITY control (self-contained, no force sensor)
        const double SINE_LIMIT_MARGIN = 3.0; // stay this far [deg] inside the hard joint limits
        const double SINE_MAX_SPEED = 360.0;  // hard cap on commanded speed [deg/s]
        const double SINE_MAX_ACCEL = 4000.0; // hard cap on rate of change of the commanded velocity [deg/s^2]
        const double SINE_OVERSHOOT_TOL = 2.0; // past a turn-around point by more than this [deg] -> emergency brake

        // Safe band [deg]: passive (hard) joint limits with a margin - always enforced ...
        Eigen::VectorXd qp_lim = robot_->getPositionLimits(1); // [df, pf] in rad
        double lo = std::min(qp_lim(0), qp_lim(1)) * r2d + SINE_LIMIT_MARGIN;
        double hi = std::max(qp_lim(0), qp_lim(1)) * r2d - SINE_LIMIT_MARGIN;
        // ... then the active ROM, only if it looks valid (a running set_arom capture
        // temporarily sets arom_df/arom_pf to 0/90) and not overridden from rqt.
        if (!sine_passive_rom_ && arom_df - arom_pf > 2.0)
        {
            lo = std::max(lo, arom_pf);
            hi = std::min(hi, arom_df);
        }
        if (hi < lo) { hi = lo; }

        // Turn-around points: requested amplitude around the entry position, each side
        // clamped independently to the band (not forced symmetric - so being near one
        // edge doesn't starve the amplitude available on the other side).
        double centre = std::max(lo, std::min(hi, sine_center_));
        double top = std::min(hi, centre + sine_amp_);
        double bottom = std::max(lo, centre - sine_amp_);

        // Flip direction early by the braking distance v^2/(2a), so the decelerating ramp
        // stops at the turn-around point instead of overshooting it (matters at high speed).
        // The acceleration is latched per stroke (sine_stroke_accel_, updated only when the
        // commanded velocity crosses zero): lowering sine_accel mid-stroke would otherwise
        // lengthen the braking distance after the flip was already decided, and overshoot.
        q = robot_->getJointPos(); // actual position [deg]
        double brake = sine_cmd_vel_ * sine_cmd_vel_ / (2.0 * sine_stroke_accel_);
        // Only flip while already moving in the current direction, so a braking distance
        // larger than the range can't make it chatter back and forth.
        if (sine_dir_ > 0 && sine_cmd_vel_ >= 0.0 && q(0) >= top - brake)
        {
            sine_dir_ = -1;
        }
        else if (sine_dir_ < 0 && sine_cmd_vel_ <= 0.0 && q(0) <= bottom + brake)
        {
            sine_dir_ = 1;
        }
        double accel = sine_stroke_accel_;

        // Hard guard: still moving outwards past a turn-around point -> brake at the maximum rate.
        if ((q(0) > top + SINE_OVERSHOOT_TOL && sine_cmd_vel_ > 0.0) ||
            (q(0) < bottom - SINE_OVERSHOOT_TOL && sine_cmd_vel_ < 0.0))
        {
            accel = SINE_MAX_ACCEL;
        }

        // sine_speed_ is the plateau (max) speed - ramp the actual command towards it so
        // direction reversals decelerate/accelerate smoothly instead of stepping instantly.
        double speed = std::max(0.0, std::min(SINE_MAX_SPEED, sine_speed_));
        double target_vel = sine_dir_ * speed;
        double dt_s = std::min(std::max(dt, 0.0), 0.05); // guard against a stale/large dt
        double max_dvel = accel * dt_s;
        double dvel = std::max(-max_dvel, std::min(max_dvel, target_vel - sine_cmd_vel_));
        double prev_cmd_vel = sine_cmd_vel_;
        sine_cmd_vel_ += dvel;
        if (prev_cmd_vel * sine_cmd_vel_ <= 0.0)
        { // at rest / reversing: safe point to pick up a new sine_accel for the next stroke
            sine_stroke_accel_ = std::max(10.0, std::min(SINE_MAX_ACCEL, sine_accel_));
        }

        JointVec dq_t;
        dq_t(0) = sine_cmd_vel_;
        if (robot_->setJointVel(dq_t) != SUCCESS)
        {
            std::cout << "Error: triangle trajectory velocity command rejected" << std::endl;
        }
    }
    else if (controller_mode_ == 13)
    { // recorded trajectory playback - VELOCITY control: reference velocity feedforward + P on position error
        const double TRAJ_LIMIT_MARGIN = 3.0;     // fault if the joint gets this close [deg] to the passive limits
        const double TRAJ_MAX_SPEED = 360.0;      // hard cap on commanded speed [deg/s]
        const double TRAJ_MAX_ERR = 10.0;         // tracking error [deg] that triggers a fault stop
        const double TRAJ_APPROACH_SPEED = 20.0;  // move to the start pose at most this fast [deg/s]
        const double TRAJ_APPROACH_ACCEL = 50.0;  // ... with this acceleration [deg/s^2]
        const double TRAJ_RATE_SLEW = 0.5;        // playback rate change per second (smooth start/pause/resume)
        const double TRAJ_STOP_ACCEL = 2000.0;    // fault: brake the command to zero this fast [deg/s^2]

        double dt_s = std::min(std::max(dt, 0.0), 0.05); // guard against a stale/large dt
        q = robot_->getJointPos();   // [deg]
        dq = robot_->getJointVel();  // [deg/s]
        Eigen::VectorXd qp_lim = robot_->getPositionLimits(1); // [df, pf] in rad
        double lo = std::min(qp_lim(0), qp_lim(1)) * r2d + TRAJ_LIMIT_MARGIN;
        double hi = std::max(qp_lim(0), qp_lim(1)) * r2d - TRAJ_LIMIT_MARGIN;

        double p = 0.0, v = 0.0;
        if (traj_stage_ != 3)
        {
            traj_.sample(traj_t_, p, v);
        }
        traj_q_ref_ = traj_vertical_used_ + traj_scale_used_ * p;
        traj_dq_ref_ = 0.0;
        double err = traj_q_ref_ - q(0);
        double cmd = 0.0;

        if (traj_stage_ == 0)
        { // slowly move to the first trajectory sample, then wait there
            double target = std::max(-TRAJ_APPROACH_SPEED, std::min(TRAJ_APPROACH_SPEED, 2.0 * err));
            double max_dvel = TRAJ_APPROACH_ACCEL * dt_s;
            cmd = traj_cmd_vel_ + std::max(-max_dvel, std::min(max_dvel, target - traj_cmd_vel_));
            traj_settle_ = (std::fabs(err) < 0.5 && std::fabs(dq(0)) < 2.0) ? traj_settle_ + dt_s : 0.0;
            if (traj_settle_ > 0.5)
            {
                traj_stage_ = 1;
                std::cout << "Trajectory: at start pose (" << traj_q_ref_ << " deg). Tick traj_run to play." << std::endl;
            }
        }
        else if (traj_stage_ == 1)
        { // play / pause: the playback rate is slewed, so starting, pausing and rate changes are smooth
            if (!traj_run_)
            {
                traj_armed_ = true;
            }
            double rate_req = (traj_run_ && traj_armed_) ? std::max(0.05, std::min(1.0, traj_rate_)) : 0.0;
            double max_drate = TRAJ_RATE_SLEW * dt_s;
            traj_rate_eff_ += std::max(-max_drate, std::min(max_drate, rate_req - traj_rate_eff_));
            traj_t_ += traj_rate_eff_ * dt_s;
            if (traj_t_ >= traj_.endTime())
            {
                traj_t_ = traj_.endTime();
                traj_rate_eff_ = 0.0;
                traj_stage_ = 2;
                std::cout << "Trajectory: finished, holding the final pose." << std::endl;
            }
            traj_.sample(traj_t_, p, v);
            traj_q_ref_ = traj_vertical_used_ + traj_scale_used_ * p;
            traj_dq_ref_ = traj_scale_used_ * v * traj_rate_eff_; // d/dt of q_ref(t_ref(t))
            err = traj_q_ref_ - q(0);
            cmd = traj_dq_ref_ + traj_kp_ * err;

            traj_err_sq_ += err * err;
            traj_err_max_ = std::max(traj_err_max_, std::fabs(err));
            traj_err_n_++;
            if (traj_t_ >= traj_next_report_)
            {
                std::cout << "Trajectory: t=" << traj_t_ << " s, rate " << traj_rate_eff_ << ", error rms "
                          << std::sqrt(traj_err_sq_ / std::max(1, traj_err_n_)) << " / max " << traj_err_max_ << " deg" << std::endl;
                traj_err_sq_ = 0.0;
                traj_err_max_ = 0.0;
                traj_err_n_ = 0;
                traj_next_report_ += 10.0;
            }
            if (std::fabs(err) > TRAJ_MAX_ERR || q(0) < lo || q(0) > hi)
            {
                traj_stage_ = 3;
                std::cout << "Trajectory FAULT at t=" << traj_t_ << " s: q=" << q(0) << " deg, ref=" << traj_q_ref_
                          << " deg (error limit " << TRAJ_MAX_ERR << ", band " << lo << ".." << hi << "). Stopping." << std::endl;
            }
        }
        else if (traj_stage_ == 2)
        { // finished: hold the final pose
            cmd = std::max(-TRAJ_APPROACH_SPEED, std::min(TRAJ_APPROACH_SPEED, 2.0 * err));
        }
        if (traj_stage_ == 3)
        { // fault: brake to zero velocity and stay there until the mode is re-selected
            double max_dvel = TRAJ_STOP_ACCEL * dt_s;
            cmd = traj_cmd_vel_ - std::max(-max_dvel, std::min(max_dvel, traj_cmd_vel_));
        }

        traj_cmd_vel_ = std::max(-TRAJ_MAX_SPEED, std::min(TRAJ_MAX_SPEED, cmd));
        JointVec dq_t;
        dq_t(0) = traj_cmd_vel_;
        if (robot_->setJointVel(dq_t) != SUCCESS)
        {
            std::cout << "Error: trajectory velocity command rejected" << std::endl;
        }

        traj_msg_.header.stamp = ros::Time::now();
        traj_msg_.position = {traj_t_, traj_rate_eff_, (double)traj_stage_, traj_q_ref_, traj_dq_ref_, traj_cmd_vel_, q(0), dq(0)};
        traj_pub_.publish(traj_msg_);
    }
    else if (controller_mode_ == 10)
    { // system identification - torque mode
        counter = counter + 1;
        if (counter % 100 == 1)
        {
            robot_->printJointStatus();
        }

        // change frequency/magnitude/step amount after max_cycle
        if (cycle >= max_cycle)
        {
            cycle = 0;
            start = true;
            counter = 0;

            if (id_mode == 1)
            {
                mag = mag + 0.2;   // sine wave magnitude (torque)
                freq = freq + 0.1; // sine wave frequency (torque)
                if (mag > 4.6)
                {
                    freq = 0.1;
                    mag = 2.6;
                    id_mode = 2;
                    std::cout << "switch to ramp" << std::endl;
                }
            }
            else if (id_mode == 2)
            {
                step = step + 0.2; // slope of ramp (torque)
                if (step > 1.00)
                {
                    step = 0.1;
                    max_tau = 4;
                    id_mode = 1;
                    std::cout << "switch to sine" << std::endl;
                }
            }
        }

        q = robot_->getJointPos();
        if (id_mode == 1)
        {
            // set sinusoidal torque input
            if (cycle == 0 && start)
            {
                start = false;
                std::cout << std::setprecision(2) << "torque magnitude: " << mag << "; frequency: " << freq
                          << "; Cycle: " << cycle << std::endl;
            }
            s_mag = sin(2 * M_PI * freq * counter / control_freq);
            tau_cmd(0) = mag * s_mag + 0.2; // mag * s_mag + 0.8;
            if (s_mag_prev < 0 && s_mag > 0)
            {
                cycle = cycle + 1;
                if (cycle < max_cycle)
                {
                    std::cout << std::setprecision(2) << "torque magnitude: " << mag << "; frequency: " << freq
                              << "; Cycle: " << cycle << std::endl;
                }
            }
            s_mag_prev = s_mag;
        }
        else if (id_mode == 2)
        {
            // set ramp torque input
            if (cycle == 0 && start)
            {
                start = false;
                std::cout << std::setprecision(2) << "step magnitude: " << step << "; Cycle: " << cycle
                          << std::endl;
            }
            // change torque direction while monitoring angle between 10 and 80 degrees
            if (dir)
            {
                if (q(0) < 80)
                {
                    tau_cmd(0) = tau_cmd(0) + step;
                }
                else
                {
                    dir = false;
                }
            }
            else
            {
                if (q(0) > 10)
                {
                    tau_cmd(0) = tau_cmd(0) - step;
                }
                else
                {
                    dir = true;
                    cycle = cycle + 1;
                    if (cycle < max_cycle)
                    {
                        std::cout << std::setprecision(2) << "step magnitude: " << step << "; Cycle: " << cycle
                                  << std::endl;
                    }
                }
            }
            // set upper and lower limits of ramp torque command
            if (tau_cmd(0) > max_tau)
            {
                tau_cmd(0) = max_tau;
            }
            else if (tau_cmd(0) < -1 * max_tau)
            {
                tau_cmd(0) = -1 * max_tau;
            }
        }
        // set joint torque command
        if (robot_->setJointTor(tau_cmd) != SUCCESS)
        {
            std::cout << "Error: " << std::endl;
        }
    }
    else if (controller_mode_ == 11)
    { // Send high for external trigger with NI DAQ

        double time = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - time0).count() / 1000.0;
        if (time > 2.0)
        {
            if (digitalOutValue_ == 1)
            {
                digitalOutValue_ = 0;
                robot_->setDigitalOut(digitalOutValue_);
            }
        }
        else if (time > 1.0)
        {
            if (digitalOutValue_ == 0)
            {
                digitalOutValue_ = 1;
                robot_->setDigitalOut(digitalOutValue_);
            }
        }
    }
    else if (controller_mode_ == 12)
    { // monitor velocity commands
        JointVec dq_t = multiM1MachineRos_->jointVelocityCommand_;
        // monitor joint angle (only move within ROM limits)
        q = robot_->getJointPos();
        if (abs(dq_t(0)) > 0.0)
        {
            robot_->printJointStatus();
            if ((dq_t(0) < 0.0 && q(0) < prom_pf) || (dq_t(0) > 0.0 && q(0) > prom_df))
            {
                dq_t(0) = 0.0;
                std::cout << "Outside passive limits " << std::endl;
            }
        }
        // set velocity for joint
        if (robot_->setJointVel(dq_t) != SUCCESS)
        {
            std::cout << "Error " << std::endl;
        }

        // filter interaction torque (for visualization)
        tau_s_filtered = robot_->getJointTor_viz_filt();
        double tau_offset = robot_->getTorqueOffset();

        if (set_offset_)
        {
            n_offset += 1;
            mvc_offset = (mvc_offset + tau_s_filtered(0));
        }

        if (set_mvc_)
        {
            // torque
            if ((tau_s_filtered(0) - tau_offset) > mvc_df)
            {
                mvc_df = tau_s_filtered(0) - tau_offset;
            }
            if ((tau_s_filtered(0) - tau_offset) < mvc_pf)
            {
                mvc_pf = tau_s_filtered(0) - tau_offset;
            }
        }
    }
    // Read setDigitalOut signal
    //     digitalInValue_ = robot_->getDigitalIn();
}

void MultiControllerState::exit(void)
{
    robot_->initTorqueControl();
    robot_->setJointTor(Eigen::VectorXd::Zero(M1_NUM_JOINTS));
}

void MultiControllerState::dynReconfCallback(CORC::dynamic_paramsConfig &config, uint32_t level)
{

    // Update PID and feedforward gains from RQT GUI
    if (m1Params.configFlag)
    {
        kp_ = 1.5;                        // config.kp;
        kd_ = 0.0;                        // config.kd;
        ki_ = 0.17;                       // config.ki;
        vel_thresh_ = 15;                 // config.vel_thresh;
        robot_->setVelThresh(15);         // config.vel_thresh);
        robot_->setTorqueThresh(0.2);     // config.tau_thresh);
        robot_->setMotorTorqueCutOff(50); // config.motor_torque_cutoff_freq);
        robot_->setSensorCutOff(15);      // config.sensor_cutoff_freq);

        fRatio_ = 0.5; // config.friction_ratio;
        wRatio_ = 0.5; // config.weight_ratio;
        kp_mod_ = 0;   // config.kp_mod;
        robot_->setStaticFrictionFlag(kp_mod_);

        // Hysteresis friction
        robot_->setHysteresisFrictionParams(3, 1.5); // config.f_s_hys, config.f_d_hys);

        if (tick_max_ != 60) // config.tick_max)
        {
            tick_max_ = 60; // config.tick_max;
            tick_count = 0;
        }
    }
    else
    {
        std::cout << "Dynamic reconfigure parameter setting is disabled (set configFlag to true to enable)" << std::endl;
    }

    // Sinusoidal position trajectory parameters (always live, independent of configFlag)
    sine_amp_ = config.sine_amp;
    sine_speed_ = config.sine_speed;
    sine_accel_ = config.sine_accel;
    sine_passive_rom_ = config.sine_passive_rom;

    // Trajectory playback parameters (rate/kp/run live; vertical/scale latched on mode 13 entry)
    traj_rate_ = config.traj_rate;
    traj_kp_ = config.traj_kp;
    traj_run_ = config.traj_run;
    traj_vertical_ = config.traj_vertical;
    traj_scale_ = config.traj_scale;

    // Switch between AROM measurement
    if (set_arom_ != config.set_arom)
    {
        set_arom_ = config.set_arom;
        if (!set_arom_)
        {
            // End measurement
            if (arom_df == 0 && arom_pf == 90)
            {
                std::cout << "AROM measurement error " << std::endl;
            }
            else
            {
                arom_center = 0.5 * (arom_df + arom_pf);
                robot_->setMaxActiveAngles(arom_df, arom_pf);
            }
        }
        else
        {
            std::cout << "Begin ROM measurement... " << std::endl;
            arom_df = 0;
            arom_pf = 90;
            arom_center = 45;
        }
    }
    // Switch between PROM measurement
    // if (set_prom_ != config.set_prom)
    // {
    //     set_prom_ = config.set_prom;
    //     if (!set_prom_)
    //     {
    //         // End measurement
    //         if (prom_df == 0 && prom_pf == 90)
    //         {
    //             std::cout << "ROM measurement error " << std::endl;
    //         }
    //         else
    //         {
    //             robot_->setMaxPassiveAngles(prom_df, prom_pf);
    //         }
    //     }
    //     else
    //     {
    //         std::cout << "Begin ROM measurement... " << std::endl;
    //         prom_df = 0;
    //         prom_pf = 90;
    //         prom_center = 45;
    //     }
    // }
    // Switch between MVC measurement
    // if (set_mvc_ != config.set_mvc)
    // {
    //     set_mvc_ = config.set_mvc;
    //     if (!set_mvc_)
    //     {
    //         // End measurement
    //         robot_->setMaxTorques(mvc_df, abs(mvc_pf));
    //     }
    //     else
    //     {
    //         std::cout << "Begin MVC measurement... " << std::endl;
    //         mvc_df = -1;
    //         mvc_pf = 1;
    //     }
    // }
    // Switch between torque offset measurement
    // if (set_offset_ != config.set_offset)
    // {
    //     set_offset_ = config.set_offset;
    //     if (!set_offset_)
    //     {
    //         // End measurement
    //         robot_->setTorqueOffset((mvc_offset / n_offset));
    //     }
    //     else
    //     {
    //         std::cout << "Begin offset measurement... " << std::endl;
    //         mvc_offset = 0;
    //         n_offset = 1;
    //     }
    // }
    // Change control mode on RQT GUI change
    if (controller_mode_ != config.controller_mode)
    {
        controller_mode_ = config.controller_mode;
        if (controller_mode_ == 0)
        {
            if (m1Params.calibFlag) {
                robot_->disableJointPositionSafety(); // temporarily disable limits
                robot_->initVelocityControl();
                cali_stage = 1;
                cali_velocity = -20;
            }
            else {
                std::cout << "Calibration mode disabled, defaulting to zero_torque (set calibFlag to true to enable)" << std::endl;
                controller_mode_ = 1;
            }
        }

        cycle = 0;
        counter = 0;

        if (controller_mode_ == 1)
            robot_->initTorqueControl();
        if (controller_mode_ == 2)
            robot_->initPositionControl();
        if (controller_mode_ == 3)
            robot_->initTorqueControl();
        if (controller_mode_ == 4)
            robot_->initTorqueControl();
        if (controller_mode_ == 5)
            robot_->initTorqueControl();

        if (controller_mode_ == 6)
            robot_->initVelocityControl();
        if (controller_mode_ == 7)
        {
            robot_->initPositionControl();
            fixed_stage_ = 2;
        }
        if (controller_mode_ == 8)
            robot_->initVelocityControl();
        if (controller_mode_ == 9)
        {
            robot_->initVelocityControl();
            sine_center_ = robot_->getJointPos()(0); // oscillate about the current position
            sine_dir_ = 1; // start by moving towards the top turn-around point
            sine_cmd_vel_ = 0.0; // ramp up smoothly from rest
            sine_stroke_accel_ = std::max(10.0, std::min(4000.0, sine_accel_));
        }
        if (controller_mode_ == 10)
        {
            robot_->initTorqueControl();
            freq = 0.1;
            mag = 2.6;      // magnitude for sine wave (without compensation = 3, with compensation = 0.6)
            s_mag = 0;      // current value of sine wave
            s_mag_prev = 0; // previous value of sine wave
            step = 0.1;     // step for ramp
            dir = true;
            start = true;
        }
        if (controller_mode_ == 11)
            time0 = std::chrono::steady_clock::now();
        if (controller_mode_ == 11)
            robot_->setDigitalOut(0);
        if (controller_mode_ == 12)
            robot_->initVelocityControl();
        if (controller_mode_ == 13)
        {
            robot_->initVelocityControl();
            traj_vertical_used_ = traj_vertical_; // mapping is fixed for the whole run
            traj_scale_used_ = traj_scale_;
            traj_t_ = traj_.loaded() ? traj_.startTime() : 0.0;
            traj_rate_eff_ = 0.0;
            traj_cmd_vel_ = 0.0;
            traj_settle_ = 0.0;
            traj_armed_ = !traj_run_; // traj_run already ticked: wait for it to be cleared and re-ticked
            traj_err_sq_ = 0.0;
            traj_err_max_ = 0.0;
            traj_err_n_ = 0;
            traj_next_report_ = traj_t_ + 10.0;
            traj_stage_ = 0;
            if (!traj_.loaded())
            {
                std::cout << "Trajectory: no trajectory loaded (check ~trajectory_file), not moving." << std::endl;
                traj_stage_ = 3;
            }
            else
            {
                // the whole mapped trajectory must fit inside the passive ROM (minus margin)
                Eigen::VectorXd qp_lim = robot_->getPositionLimits(1);
                double lo = std::min(qp_lim(0), qp_lim(1)) * r2d + 3.0;
                double hi = std::max(qp_lim(0), qp_lim(1)) * r2d - 3.0;
                double a = traj_vertical_used_ + traj_scale_used_ * traj_.minPos();
                double b = traj_vertical_used_ + traj_scale_used_ * traj_.maxPos();
                std::cout << "Trajectory: joint range " << std::min(a, b) << ".." << std::max(a, b) << " deg, allowed "
                          << lo << ".." << hi << " deg, rate " << traj_rate_ << ", kp " << traj_kp_ << std::endl;
                if (std::min(a, b) < lo || std::max(a, b) > hi)
                {
                    std::cout << "Trajectory: does not fit the passive ROM, not moving. Check traj_vertical / traj_scale." << std::endl;
                    traj_stage_ = 3;
                }
                if (!traj_armed_)
                {
                    std::cout << "Trajectory: traj_run is already ticked - untick and tick it again to start." << std::endl;
                }
            }
        }
    }

    return;
}
