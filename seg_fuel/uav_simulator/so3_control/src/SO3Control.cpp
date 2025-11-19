#include <iostream>
#include <so3_control/SO3Control.h>

#include <ros/ros.h>

SO3Control::SO3Control() : mass_(0.5), g_(9.81), cos_max_tilt_angle_(-1.0) {
  acc_.setZero();
}

void SO3Control::setMass(const double mass) {
  mass_ = mass;
}

void SO3Control::setGravity(const double g) {
  g_ = g;
}

void SO3Control::setPosition(const Eigen::Vector3d& position) {
  pos_ = position;
}

void SO3Control::setVelocity(const Eigen::Vector3d& velocity) {
  vel_ = velocity;
}

/*void SO3Control::calculateControl(const Eigen::Vector3d& des_pos, const Eigen::Vector3d& des_vel,
                                  const Eigen::Vector3d& des_acc, const double des_yaw,
                                  const double des_yaw_dot, const Eigen::Vector3d& kx,
                                  const Eigen::Vector3d& kv) {
  //  ROS_INFO("Error %lf %lf %lf", (des_pos - pos_).norm(),
  //           (des_vel - vel_).norm(), (des_acc - acc_).norm());

    Eigen::Vector3d totalError = (des_pos - pos_) + (des_vel - vel_) + (des_acc - acc_);

    Eigen::Vector3d ka(fabs(totalError[0]) > 3 ? 0 : (fabs(totalError[0]) * 0.2),
                       fabs(totalError[1]) > 3 ? 0 : (fabs(totalError[1]) * 0.2),
                       fabs(totalError[2]) > 3 ? 0 : (fabs(totalError[2]) * 0.2));

    force_.noalias() = kx.asDiagonal() * (des_pos - pos_) + kv.asDiagonal() * (des_vel - vel_) +
                       mass_ * *//*(Eigen::Vector3d(1, 1, 1) - ka).asDiagonal() **//* (des_acc) +
                       mass_ * ka.asDiagonal() * (des_acc - acc_) + mass_ * g_ * Eigen::Vector3d(0, 0, 1);

    // Limit control angle to 45 degree
    double theta = M_PI / 2;
    double c = cos(theta);
    Eigen::Vector3d f;
    f.noalias() = kx.asDiagonal() * (des_pos - pos_) + kv.asDiagonal() * (des_vel - vel_) +  //
                  mass_ * des_acc +                                                                    //
                  mass_ * ka.asDiagonal() * (des_acc - acc_);
    if (Eigen::Vector3d(0, 0, 1).dot(force_ / force_.norm()) < c) {
        double nf = f.norm();
        double A = c * c * nf * nf - f(2) * f(2);
        double B = 2 * (c * c - 1) * f(2) * mass_ * g_;
        double C = (c * c - 1) * mass_ * mass_ * g_ * g_;
        double s = (-B + sqrt(B * B - 4 * A * C)) / (2 * A);
        force_.noalias() = s * f + mass_ * g_ * Eigen::Vector3d(0, 0, 1);
    }
    // Limit control angle to 45 degree

    Eigen::Vector3d b1c, b2c, b3c;
    Eigen::Vector3d b1d(cos(des_yaw), sin(des_yaw), 0);

    if (force_.norm() > 1e-6)
        b3c.noalias() = force_.normalized();
    else
        b3c.noalias() = Eigen::Vector3d(0, 0, 1);

    b2c.noalias() = b3c.cross(b1d).normalized();
    b1c.noalias() = b2c.cross(b3c).normalized();

    Eigen::Matrix3d R;
    R << b1c, b2c, b3c;

    orientation_ = Eigen::Quaterniond(R);
}*/

void SO3Control::setCurrentOrientation(const Eigen::Quaterniond& current_orientation)
{
    current_orientation_ = current_orientation;
}

void SO3Control::calculateControl(const Eigen::Vector3d& des_pos, const Eigen::Vector3d& des_vel,
                                  const Eigen::Vector3d& des_acc, const double des_yaw,
                                  const double des_yaw_dot, const Eigen::Vector3d& kx,
                                  const Eigen::Vector3d& kv) {
    //  ROS_INFO("Error %lf %lf %lf", (des_pos - pos_).norm(),
    //           (des_vel - vel_).norm(), (des_acc - acc_).norm());

    Eigen::Vector3d totalError = (des_pos - pos_) + (des_vel - vel_) + (des_acc - acc_);
    Eigen::Vector3d e_pos = des_pos - pos_;
    //printf("e_pos along x, y, z are: (%f, %f, %f)\n", e_pos[0], e_pos[1], e_pos[2]);
    Eigen::Vector3d e_vel = des_vel - vel_;
    //printf("e_vel along x, y, z are: (%f, %f, %f)\n", e_vel[0], e_vel[1], e_vel[2]);
    Eigen::Vector3d ki = Eigen::Vector3d(0.0, 0.0, 0.0);
    Eigen::Vector3d ki_b = Eigen::Vector3d(0.0, 0.0, 0.0);
    double max_pos_int_b_ = 0.5;
    double max_pos_int_ = 0.5;

    for(int i = 1; i < 3; i++)
    {
        if(kx(i) != 0)
            pos_int_(i) += ki(i) * e_pos(i);

        if(pos_int_(i) > max_pos_int_)
            pos_int_(i) = max_pos_int_;
        else if(pos_int_(i) < -max_pos_int_)
            pos_int_(i) = -max_pos_int_;
    }

    Eigen::Quaterniond q(current_orientation_);
    const Eigen::Vector3d e_pos_b = q.inverse() * e_pos;
    for(int i = 0; i < 3; i++)
    {
        if(kx(i) != 0)
            pos_int_b_(i) += ki_b(i) * e_pos_b(i);

        if(pos_int_b_(i) > max_pos_int_b_)
            pos_int_b_(i) = max_pos_int_b_;
        else if(pos_int_b_(i) < -max_pos_int_b_)
            pos_int_b_(i) = -max_pos_int_b_;
    }
    const Eigen::Vector3d acc_grav = g_ * Eigen::Vector3d::UnitZ();
    const Eigen::Vector3d acc_control = kx.asDiagonal() * e_pos + kv.asDiagonal() * e_vel + pos_int_ + des_acc;
    Eigen::Vector3d acc_total = acc_control + acc_grav;

    double lamda = 1.0;
    if(Eigen::Vector3d::UnitZ().dot(acc_total.normalized()) < cos_max_tilt_angle_)
    {
        const double x = acc_control.x(), y = acc_control.y(), z = acc_control.z();
        const double cot_max_tilt_angle = cos_max_tilt_angle_ / std::sqrt(1 - cos_max_tilt_angle_ * cos_max_tilt_angle_);
        lamda = - g_ / (z - std::sqrt(x * x + y * y) * cot_max_tilt_angle);
        if(lamda > 0 && lamda <= 1)
            acc_total = lamda * acc_control + acc_grav;
    }

    force_.noalias() = mass_ * acc_total;
    //printf("force along x, y, z are: (%f, %f, %f)\n", force_[0], force_[1], force_[2]);

    Eigen::Vector3d b1c, b2c, b3c;
    const Eigen::Vector3d b2d(-std::sin(des_yaw), std::cos(des_yaw), 0);
    if(force_.norm() > 1e-6)
        b3c.noalias() = force_.normalized();
    else
        b3c.noalias() = Eigen::Vector3d::UnitZ();

    b1c.noalias() = b2d.cross(b3c).normalized();
    b2c.noalias() = b3c.cross(b1c).normalized();

    const Eigen::Vector3d force_dot =
            mass_ * lamda * (kx.asDiagonal() * e_vel );
    const Eigen::Vector3d b3c_dot = b3c.cross(force_dot / force_.norm()).cross(b3c);
    const Eigen::Vector3d b2d_dot(-std::cos(des_yaw) * des_yaw_dot, -std::sin(des_yaw) * des_yaw_dot, 0);
    const Eigen::Vector3d b1c_dot =
            b1c.cross(((b2d_dot.cross(b3c) + b2d.cross(b3c_dot)) / (b2d.cross(b3c)).norm()).cross(b1c));
    const Eigen::Vector3d b2c_dot = b3c_dot.cross(b1c) + b3c.cross(b1c_dot);

    Eigen::Matrix3d R;
    R << b1c, b2c, b3c;
    orientation_ = Eigen::Quaterniond(R);

    Eigen::Matrix3d R_dot;
    R_dot << b1c_dot, b2c_dot, b3c_dot;

    const Eigen::Matrix3d omega_hat = R.transpose() * R_dot;
    angular_velocity_ = Eigen::Vector3d(omega_hat(2, 1), omega_hat(0, 2), omega_hat(1, 0));
}

const Eigen::Vector3d& SO3Control::getComputedForce(void) {
  return force_;
}

const Eigen::Quaterniond& SO3Control::getComputedOrientation(void) {
  return orientation_;
}

void SO3Control::setAcc(const Eigen::Vector3d& acc) {
  //acc_ = acc;
  acc_=Eigen::Vector3d::Zero();
  //printf("imu along x, y, z are: (%f, %f, %f)\n", acc_[0], acc_[1], acc_[2]);
}

const Eigen::Vector3d& SO3Control::getComputedAngularVelocity(void)
{
    return angular_velocity_;
}

void SO3Control::resetIntegrals()
{
    pos_int_ = Eigen::Vector3d::Zero();
    pos_int_b_ = Eigen::Vector3d::Zero();
}
