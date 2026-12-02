/**
 * /file TrajectoryPlayer.h
 * \brief Loads a uniformly sampled reference trajectory (position, velocity, acceleration)
 *        from CSV and evaluates it at any time with C2 quintic Hermite interpolation.
 *
 * Used by MultiControllerState mode 13 (trajectory_playback). Header-only and ROS-free so
 * it can be tested offline. Units are whatever the CSV columns use (deg, deg/s, deg/s^2
 * for the m1_fox_bench_v1 trajectory_analysis.csv thigh columns).
 */

#ifndef SRC_TRAJECTORYPLAYER_H
#define SRC_TRAJECTORYPLAYER_H

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

class TrajectoryPlayer {
public:
    // Load columns tCol/pCol/vCol/aCol (matched by header name) from a CSV with a uniform time grid.
    // Returns false and fills error_ on any problem (missing file/column, non-uniform grid, NaN).
    bool load(const std::string &path, const std::string &tCol, const std::string &pCol,
              const std::string &vCol, const std::string &aCol) {
        p_.clear(); v_.clear(); a_.clear(); error_.clear(); ok_ = false;
        FILE *f = fopen(path.c_str(), "r");
        if (!f) { error_ = "cannot open " + path; return false; }

        std::vector<char> line(1 << 16);
        if (!fgets(line.data(), line.size(), f)) { fclose(f); error_ = "empty file"; return false; }
        int it = -1, ip = -1, iv = -1, ia = -1, n = 0;
        std::stringstream header(line.data());
        std::string name;
        while (std::getline(header, name, ',')) {
            name.erase(name.find_last_not_of(" \r\n") + 1);
            if (name == tCol) it = n;
            if (name == pCol) ip = n;
            if (name == vCol) iv = n;
            if (name == aCol) ia = n;
            n++;
        }
        if (it < 0 || ip < 0 || iv < 0 || ia < 0) { fclose(f); error_ = "missing column in header"; return false; }
        int last = std::max(std::max(it, ip), std::max(iv, ia));

        std::vector<double> t;
        while (fgets(line.data(), line.size(), f)) {
            double vals[4] = {NAN, NAN, NAN, NAN};
            char *s = line.data();
            for (int c = 0; c <= last && s; c++) {
                char *end;
                double x = strtod(s, &end);
                if (c == it) vals[0] = x;
                if (c == ip) vals[1] = x;
                if (c == iv) vals[2] = x;
                if (c == ia) vals[3] = x;
                s = strchr(end, ',');
                if (s) s++;
            }
            if (!(std::isfinite(vals[0]) && std::isfinite(vals[1]) && std::isfinite(vals[2]) && std::isfinite(vals[3]))) {
                fclose(f); error_ = "non-finite value at row " + std::to_string(t.size() + 1); return false;
            }
            t.push_back(vals[0]); p_.push_back(vals[1]); v_.push_back(vals[2]); a_.push_back(vals[3]);
        }
        fclose(f);
        if (t.size() < 2) { error_ = "fewer than 2 samples"; return false; }

        t0_ = t.front();
        h_ = (t.back() - t.front()) / (t.size() - 1);
        for (size_t i = 0; i < t.size(); i++) {
            if (std::fabs(t[i] - (t0_ + i * h_)) > 1e-6) { error_ = "non-uniform time grid at row " + std::to_string(i + 1); return false; }
        }
        ok_ = true;
        return true;
    }

    // Position and velocity at time tau (clamped to the trajectory's time span).
    void sample(double tau, double &pos, double &vel) const {
        double x = (tau - t0_) / h_;
        size_t i;
        double s;
        if (x <= 0.0) { i = 0; s = 0.0; }
        else if (x >= p_.size() - 1) { i = p_.size() - 2; s = 1.0; }
        else { i = (size_t)x; s = x - i; }

        double s2 = s * s, s3 = s2 * s, s4 = s3 * s, s5 = s4 * s;
        double h = h_, hh = h_ * h_;
        // Quintic Hermite basis: endpoint position, velocity and acceleration at both ends.
        double H0 = 1 - 10 * s3 + 15 * s4 - 6 * s5, H1 = s - 6 * s3 + 8 * s4 - 3 * s5, H2 = 0.5 * s2 - 1.5 * s3 + 1.5 * s4 - 0.5 * s5;
        double H5 = 10 * s3 - 15 * s4 + 6 * s5, H4 = -4 * s3 + 7 * s4 - 3 * s5, H3 = 0.5 * s3 - s4 + 0.5 * s5;
        double dH0 = -30 * s2 + 60 * s3 - 30 * s4, dH1 = 1 - 18 * s2 + 32 * s3 - 15 * s4, dH2 = s - 4.5 * s2 + 6 * s3 - 2.5 * s4;
        double dH5 = 30 * s2 - 60 * s3 + 30 * s4, dH4 = -12 * s2 + 28 * s3 - 15 * s4, dH3 = 1.5 * s2 - 4 * s3 + 2.5 * s4;

        pos = H0 * p_[i] + h * H1 * v_[i] + hh * H2 * a_[i] + H5 * p_[i + 1] + h * H4 * v_[i + 1] + hh * H3 * a_[i + 1];
        vel = (dH0 * p_[i] + dH5 * p_[i + 1]) / h + dH1 * v_[i] + dH4 * v_[i + 1] + h * (dH2 * a_[i] + dH3 * a_[i + 1]);
    }

    bool loaded() const { return ok_; }
    double startTime() const { return t0_; }
    double endTime() const { return t0_ + h_ * (p_.size() - 1); }
    size_t size() const { return p_.size(); }
    double minPos() const { return *std::min_element(p_.begin(), p_.end()); }
    double maxPos() const { return *std::max_element(p_.begin(), p_.end()); }
    double maxAbsVel() const {
        double m = 0;
        for (double x : v_) m = std::max(m, std::fabs(x));
        return m;
    }
    const std::string &error() const { return error_; }

private:
    std::vector<double> p_, v_, a_;
    double t0_ = 0.0, h_ = 1.0;
    std::string error_;
    bool ok_ = false;
};

#endif //SRC_TRAJECTORYPLAYER_H
