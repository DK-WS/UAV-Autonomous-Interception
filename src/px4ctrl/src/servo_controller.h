#ifndef SERVO_CONTROLLER_H_
#define SERVO_CONTROLLER_H_
#include <Eigen/Dense>
#include <mavros/frame_tf.h>
#include "input.h"

#define NONE_COLOR "\033[0m"
#define YELLOW "\033[1;33m"
#define BLUE "\033[0;34m"
#define RED "\033[0;31m"

class Servo_Controller
{
private:
    Eigen::Vector3d p_img_;
    Eigen::Matrix3d Rcb;
    double k1, k2, k3, k4, k5, k6;
    double f_oc;
    Parameter_t param_;

    double K = 1;
    double Vm = 1;
    double last_q_h = 0;
    double last_q_v = 0;
    double sigma_m_v = 0;
    double sigma_m_h = 0;

public:
    Servo_Controller(Parameter_t &param) : param_(param)
    {
        Rcb << 0, 0, 1,
            -1, 0, 0,
            0, -1, 0;

        k1 = param_.servo_gain.k1;
        ROS_WARN_STREAM("Gain:"<<k1);
        k4 = param_.servo_gain.k4;

        k2 = param_.servo_gain.k2;
        k3 = param_.servo_gain.k3;

        k5 = param_.servo_gain.k5;

        k6 = param_.servo_gain.k6;

        p_img_.setZero();

        f_oc = 1690;

        K = 1;
        Vm = 1;
        last_q_h = 0;
        last_q_v = 0;
        sigma_m_v = 0;
        sigma_m_h = 0;

    }

    Eigen::Vector3d calculateControl(Eigen::Vector3d &p_ing)
    {

        // double dqv = v(1);
        // double dqh = v(2);

        // double Amv = K*Vm*dqv;
        // double Amh = K*Vm*dqh;

        // double dsigma_m_v = Amv /Vm;
        // double dsigma_m_h = Amh /Vm;

        // sigma_m_v += dsigma_m_v;
        // sigma_m_h += dsigma_m_h;
        ROS_ERROR_STREAM("p_ing:"<<p_ing.transpose());
        double f = p_ing(0);
        double den = sqrt(pow(f, 2)+pow(p_ing(1), 2)+pow(p_ing(2), 2));
        double vx = k1*f/den;
        double vy = k1*p_ing(1)/den;
        double vz = k1*p_ing(2)/den;

        ROS_ERROR_STREAM("vel_des:"<<vx<<","<<vy<<","<<vz);

        // double vx = 0;
        // double vy = 0;
        // double vz = 0;


        Eigen::Vector3d vel(vx, vy, vz);

       

        return vel;
        // double ex = p_img(0) ;
        // double ey = p_img(1);
        // std::cout << BLUE << "ex:" << ex << ",ey:" << ey << NONE_COLOR << "\n";

        // double vc_xd = 0.001 * ex;
        // double vc_yd = 0.001 * ey;
        


        // Eigen::MatrixX3d R_be = q.toRotationMatrix();

        // Eigen::Vector3d v_c_des = Eigen::Vector3d(vc_xd, vc_yd, 0.3); // v^{c}_des= ||v^{c}_des|| * lambda_los
        // Eigen::Vector3d v_b_des = Rcb * v_c_des;                 // vb = Rcb*vc

        // std::cout << YELLOW << "v_c_des:" << v_c_des.transpose() << NONE_COLOR << "\n";
        // std::cout << YELLOW << "v_b_des:" << v_b_des.transpose() << NONE_COLOR << "\n";

        // return Eigen::Vector3d(v_b_des(0),v_b_des(1),v_b_des(2));

        // p_img_ = p_img;
        // double ex = p_img_(0) - (param_.img_info.width / 2);
        // double ey = p_img_(1) - (param_.img_info.height / 2);

        // Eigen::Vector3d ypr = mavros::ftf::quaternion_to_rpy(q);
        // std::cout << "---servo_update---" << std::endl;
        // std::cout << "ypr:" << ypr << std::endl;

        // Eigen::MatrixX3d R_q = q.toRotationMatrix();
        // Eigen::Vector3d v_b = R_q.inverse() * v;
        // Eigen::Vector3d v_c = Rcb.inverse() * v_b;

        // double f = (k4 * (v_c(1) - k1 * ey) + 9.81) / R_q(2, 2);

        // std::cout << "f:" << f << std::endl;

        // double theta_d = std::max(-0.1, atan(ey / f_oc));

        // std::cout << "ex:" << ex << ",ey:" << ey << std::endl;
        // std::cout << "theta_d:" << theta_d << std::endl;
        // std::cout << "e_theta:" << ypr(1) - theta_d << std::endl;

        // Eigen::Vector3d Omega_bd, Omega_cd;
        // double wcd_1 = -(k2 * ey + k3 * (ypr(1) - theta_d));
        // double wcd_2 = k5 * ex;
        // double wcd_3 = k6 * (ypr(2) - 0);

        // Omega_cd << wcd_1, wcd_2, wcd_3;
        // Omega_bd = Rcb * Omega_cd;

        // std::cout << "Omega_bd:" << Omega_bd.transpose() << std::endl;

        // Eigen::Vector4d u;
        // u << f, Omega_bd(0), Omega_bd(1), Omega_bd(2);

        // return u;
    }
};

#endif