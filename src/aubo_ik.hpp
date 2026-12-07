#ifndef AUBO_IK_HPP
#define AUBO_IK_HPP

#include <array>
#include <vector>

namespace aubo_local {

constexpr double kPi = 3.14159265358979323846;

enum class RobotModel : int {
    AUBO_I5 = 0,
    AUBO_I10 = 2,
    AUBO_I10S = 7,
};

struct DhParams {
    double d1;
    double a2;
    double a3;
    double d4;
    double d5;
    double d6;
};

using JointArray = std::array<double, 6>;

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

using Mat4 = std::array<std::array<double, 4>, 4>;

struct Pose {
    Vec3 pos;
    Quat ori;
};

struct JointLimits {
    JointArray min_rad;
    JointArray max_rad;
};

struct RobotSpec {
    const char* name;
    RobotModel model;
    DhParams dh;
    double reach_m;
    double max_payload_kg;
    JointLimits joint_limits;
    JointArray max_joint_vel_rad_s;
    JointArray max_joint_acc_rad_s2;
    double max_tcp_vel_m_s;
    double max_tcp_acc_m_s2;
};

struct IkResult {
    bool ok = false;
    JointArray joints{};
    double pos_err = 0.0;
    double rot_err = 0.0;
    double solve_time_us = 0.0;
    int valid_branch_count = 0;
};

JointLimits defaultJointLimits();
RobotSpec robotSpec(RobotModel model = RobotModel::AUBO_I10);

double wrapAngle(double rad);
double degToRad(double deg);
double radToDeg(double rad);
bool adjustAngleToLimits(double angle, double min_v, double max_v, double q_ref, double& out);

Quat quatNormalize(const Quat& q);
Quat rpyToQuat(double rx, double ry, double rz);
bool isValidPose(const Pose& pose);
double orientationErrorRad(const Quat& actual, const Quat& desired);

Mat4 poseToMat4(const Pose& pose);
Pose mat4ToPose(const Mat4& T);

Mat4 forwardKinematicsMat(const JointArray& q, const DhParams& dh = robotSpec().dh);
Pose forwardKinematics(const JointArray& q, const DhParams& dh = robotSpec().dh);
std::array<Vec3, 7> forwardKinematicsJointPositions(
    const JointArray& q,
    const DhParams& dh = robotSpec().dh);

double rotationMatrixError(const Mat4& A, const Mat4& B);
double positionError(const Vec3& a, const Vec3& b);

std::vector<JointArray> inverseKinematicsAll(
    const Pose& target,
    const DhParams& dh = robotSpec().dh,
    double q6_fallback = 0.0);

IkResult solveBestIK(
    const Pose& target,
    const JointArray& q_current,
    const RobotSpec& spec = robotSpec(),
    const std::array<double, 6>& weights = {1.5, 1.5, 1.2, 1.0, 0.8, 0.5});

}  // namespace aubo_local

#endif  // AUBO_IK_HPP
