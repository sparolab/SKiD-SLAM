// Part of SKiD-SLAM++ (BSD-3-Clause, the LICENSE of this repository). It uses the interface of tbai (github.com/tbai-lab), which is fetched from its
// origin at build time and states no licence; nothing of tbai is copied here.
#pragma once
// Included by tbai_ros_bob/src/simple_blind.cpp after its own headers (exploration/scripts/fetch_assets.sh puts it there).
#include <pinocchio/algorithm/center-of-mass.hpp>

// Added for the SKiD-SLAM++ stack (not upstream): "HOLD", standing still where the policy is. After HOLD is asked for, the policy
// goes on (it steps on the spot) until its clock is between two swings (all planned foot heights below 0.03 m), all four feet touch
// the ground and the centre of mass lies MARGIN inside the four feet; then the joints are held where they are, with the static
// controller's gains and at first the torque the policy's last command gave. No foot is moved. The gait clock stands meanwhile.
// A body that turns TURNED away from its attitude at the hold is tipping: the policy takes over again and looks for a new stance.
class BobWithHold : public tbai::rl::RosBobController {
   public:
    using tbai::rl::RosBobController::RosBobController;
    bool isSupported(const std::string &type) override { return type == "BOB" || type == "HOLD"; }
    void changeController(const std::string &type, tbai::scalar_t t) override {
        RosBobController::changeController(type, t);
        asked_ = type == "HOLD";
        askedAt_ = t;
        if (!asked_) hold_.clear();
    }
    std::vector<tbai::MotorCommand> getMotorCommands(tbai::scalar_t t, tbai::scalar_t dt) override {
        if (!hold_.empty()) {
            const double turned = std::max(std::abs(state_.x[0] - roll_), std::abs(state_.x[1] - pitch_));
            if (turned < TURNED) return hold_;
            TBAI_LOG_WARN(logger_, "HOLD released after {} s: the body turned {} rad", t - heldAt_, turned);
            hold_.clear();
            askedAt_ = t;
        }
        if (asked_ && !last_.empty() && cpg_->legHeights().maxCoeff() < 0.03 && allFeetTouch()) {
            const double m = margin();
            if (m > MARGIN) {
                hold_ = last_;
                for (size_t i = 0; i < hold_.size(); ++i) {
                    const double q = state_.x[12 + i], v = state_.x[24 + i];
                    const double torque = last_[i].kp * (last_[i].desired_position - q) - last_[i].kd * v;
                    hold_[i].desired_position = q + torque / KP;
                    hold_[i].kp = KP;
                    hold_[i].kd = KD;
                }
                heldAt_ = t;
                roll_ = state_.x[0];
                pitch_ = state_.x[1];
                TBAI_LOG_INFO(logger_, "HOLD after {} s, margin {} m", t - askedAt_, m);
                return hold_;
            }
        }
        last_ = RosBobController::getMotorCommands(t, dt);
        return last_;
    }

   private:
    static constexpr double KP = 400.0, KD = 5.0;  // config static_controller
    static constexpr double MARGIN = 0.12, TURNED = 0.07;
    bool allFeetTouch() const {
        for (bool c : state_.contactFlags)
            if (!c) return false;
        return state_.contactFlags.size() == 4;
    }
    // smallest horizontal distance of the centre of mass to the edges of the quadrilateral of the feet, negative outside
    double margin() {
        const auto s = getBobnetState();
        tbai::vector_t q(19);
        q << s.basePositionWorld, s.baseOrientationWorld, s.jointPositions;
        const Eigen::Vector3d com = pinocchio::centerOfMass(pinocchioModel_, pinocchioData_, q);
        const Eigen::Vector3d f[4] = {s.lfFootPositionWorld, s.lhFootPositionWorld, s.rhFootPositionWorld, s.rfFootPositionWorld};
        double m = 1e9;
        for (int i = 0; i < 4; ++i) {  // counter-clockwise seen from above
            const Eigen::Vector2d e = (f[(i + 1) % 4] - f[i]).head<2>(), d = (com - f[i]).head<2>();
            m = std::min(m, (e.x() * d.y() - e.y() * d.x()) / e.norm());
        }
        return m;
    }
    bool asked_ = false;
    tbai::scalar_t askedAt_ = 0.0, heldAt_ = 0.0;
    double roll_ = 0.0, pitch_ = 0.0;
    std::vector<tbai::MotorCommand> last_, hold_;
};
