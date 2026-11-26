#ifndef USE_IKFOM_H
#define USE_IKFOM_H

#include <IKFoM_toolkit/esekfom/esekfom.hpp>

typedef MTK::vect<3, double> vect3;
typedef MTK::SO3<double> SO3;
typedef MTK::S2<double, 98090, 10000, 1> S2;
typedef MTK::vect<1, double> vect1;
typedef MTK::vect<2, double> vect2;

/*
 * FAST-LIO2 在流形上定义名义状态 x，而不是把旋转矩阵的 9 个元素直接塞进普通向量。
 * 状态依次为：
 *   p_WI, R_WI, R_IL, t_IL, v_WI, b_g, b_a, g_W。
 * 其中 W 是初始化时建立的世界系，I 是 IMU 系，L 是 LiDAR 系；R_AB 表示把 B 系向量
 * 旋到 A 系。SO(3) 的局部误差为 3 维，重力只允许改变方向、模长固定在球面 S2 上，
 * 因而名义量看似有 24 个分量，真正用于协方差和线性化的误差状态只有 23 维：
 *   3 + 3 + 3 + 3 + 3 + 3 + 3 + 2 = 23。
 * 这就是后文 df_dx 为 24x23、滤波器协方差 P 为 23x23 的原因。
 */
MTK_BUILD_MANIFOLD(state_ikfom,
((vect3, pos))
((SO3, rot))
((SO3, offset_R_L_I))
((vect3, offset_T_L_I))
((vect3, vel))
((vect3, bg))
((vect3, ba))
((S2, grav))
);

MTK_BUILD_MANIFOLD(input_ikfom,
((vect3, acc))
((vect3, gyro))
);

MTK_BUILD_MANIFOLD(process_noise_ikfom,
((vect3, ng))
((vect3, na))
((vect3, nbg))
((vect3, nba))
);

MTK::get_cov<process_noise_ikfom>::type process_noise_cov()
{
    /*
     * 连续过程噪声 w=[n_g,n_a,n_bg,n_ba]：陀螺/加计白噪声以及两种偏置随机游走。
     * 这里给出默认对角阵；运行时 IMU_Processing.hpp 会用 YAML 参数对应的协方差覆盖它。
     */
    MTK::get_cov<process_noise_ikfom>::type cov = MTK::get_cov<process_noise_ikfom>::type::Zero();
    MTK::setDiagonal<process_noise_ikfom, vect3, 0>(cov, &process_noise_ikfom::ng, 0.0001);// 0.03
    MTK::setDiagonal<process_noise_ikfom, vect3, 3>(cov, &process_noise_ikfom::na, 0.0001); // *dt 0.01 0.01 * dt * dt 0.05
    MTK::setDiagonal<process_noise_ikfom, vect3, 6>(cov, &process_noise_ikfom::nbg, 0.00001); // *dt 0.00001 0.00001 * dt *dt 0.3 //0.001 0.0001 0.01
    MTK::setDiagonal<process_noise_ikfom, vect3, 9>(cov, &process_noise_ikfom::nba, 0.00001);   //0.001 0.05 0.0001/out 0.01
    return cov;
}

//double L_offset_to_I[3] = {0.04165, 0.02326, -0.0284}; // Avia
//vect3 Lidar_offset_to_IMU(L_offset_to_I, 3);
Eigen::Matrix<double, 24, 1> get_f(state_ikfom &s, const input_ikfom &in)
{
    /*
     * IMU 连续时间运动学模型：
     *   p_dot = v
     *   R_dot = R * Exp((omega_m-b_g) dt)
     *   v_dot = R(a_m-b_a) + g
     *   b_g_dot = b_a_dot = 0（随机游走由 df_dw 注入）
     * 外参 R_IL、t_IL 在预测阶段视为常量。res 是流形库需要的名义状态导数。
     */
    Eigen::Matrix<double, 24, 1> res = Eigen::Matrix<double, 24, 1>::Zero();
    vect3 omega;
    in.gyro.boxminus(omega, s.bg);
    vect3 a_inertial = s.rot * (in.acc-s.ba);
    for(int i = 0; i < 3; i++ ){
        res(i) = s.vel[i];
        res(i + 3) =  omega[i];
        res(i + 12) = a_inertial[i] + s.grav[i];
    }
    return res;
}

Eigen::Matrix<double, 24, 23> df_dx(state_ikfom &s, const input_ikfom &in)
{
    /*
     * F = df/d(delta x) 是上述运动学在当前名义状态附近的一阶线性化。
     * 关键块可对应到：
     *   d(p_dot)/d(delta v) = I；
     *   d(v_dot)/d(delta theta) = -R[a_m-b_a]_x；
     *   d(v_dot)/d(delta b_a) = -R；
     *   d(theta_dot)/d(delta b_g) = -I。
     * 重力属于 S2，只有两个切空间自由度，所以最后一块是 3x2 的球面切空间映射。
     */
    Eigen::Matrix<double, 24, 23> cov = Eigen::Matrix<double, 24, 23>::Zero();
    cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
    vect3 acc_;
    in.acc.boxminus(acc_, s.ba);
    vect3 omega;
    in.gyro.boxminus(omega, s.bg);
    cov.template block<3, 3>(12, 3) = -s.rot.toRotationMatrix()*MTK::hat(acc_);
    cov.template block<3, 3>(12, 18) = -s.rot.toRotationMatrix();
    Eigen::Matrix<state_ikfom::scalar, 2, 1> vec = Eigen::Matrix<state_ikfom::scalar, 2, 1>::Zero();
    Eigen::Matrix<state_ikfom::scalar, 3, 2> grav_matrix;
    s.S2_Mx(grav_matrix, vec, 21);
    cov.template block<3, 2>(12, 21) =  grav_matrix;
    cov.template block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity();
    return cov;
}


Eigen::Matrix<double, 24, 12> df_dw(state_ikfom &s, const input_ikfom &in)
{
    /* G = df/dw 把 12 维 IMU 噪声映射到状态导数，预测协方差使用
     * P_{k+1} = F_d P_k F_d^T + G_d Q G_d^T。负号来自“测量减偏置/噪声”的约定。 */
    Eigen::Matrix<double, 24, 12> cov = Eigen::Matrix<double, 24, 12>::Zero();
    cov.template block<3, 3>(12, 3) = -s.rot.toRotationMatrix();
    cov.template block<3, 3>(3, 0) = -Eigen::Matrix3d::Identity();
    cov.template block<3, 3>(15, 6) = Eigen::Matrix3d::Identity();
    cov.template block<3, 3>(18, 9) = Eigen::Matrix3d::Identity();
    return cov;
}

vect3 SO3ToEuler(const SO3 &orient)
{
    Eigen::Matrix<double, 3, 1> _ang;
    Eigen::Vector4d q_data = orient.coeffs().transpose();
    //scalar w=orient.coeffs[3], x=orient.coeffs[0], y=orient.coeffs[1], z=orient.coeffs[2];
    double sqw = q_data[3]*q_data[3];
    double sqx = q_data[0]*q_data[0];
    double sqy = q_data[1]*q_data[1];
    double sqz = q_data[2]*q_data[2];
    double unit = sqx + sqy + sqz + sqw; // if normalized is one, otherwise is correction factor
    double test = q_data[3]*q_data[1] - q_data[2]*q_data[0];

    if (test > 0.49999*unit) { // singularity at north pole

        _ang << 2 * std::atan2(q_data[0], q_data[3]), M_PI/2, 0;
        double temp[3] = {_ang[0] * 57.3, _ang[1] * 57.3, _ang[2] * 57.3};
        vect3 euler_ang(temp, 3);
        return euler_ang;
    }
    if (test < -0.49999*unit) { // singularity at south pole
        _ang << -2 * std::atan2(q_data[0], q_data[3]), -M_PI/2, 0;
        double temp[3] = {_ang[0] * 57.3, _ang[1] * 57.3, _ang[2] * 57.3};
        vect3 euler_ang(temp, 3);
        return euler_ang;
    }

    _ang <<
            std::atan2(2*q_data[0]*q_data[3]+2*q_data[1]*q_data[2] , -sqx - sqy + sqz + sqw),
            std::asin (2*test/unit),
            std::atan2(2*q_data[2]*q_data[3]+2*q_data[1]*q_data[0] , sqx - sqy - sqz + sqw);
    double temp[3] = {_ang[0] * 57.3, _ang[1] * 57.3, _ang[2] * 57.3};
    vect3 euler_ang(temp, 3);
        // euler_ang[0] = roll, euler_ang[1] = pitch, euler_ang[2] = yaw
    return euler_ang;
}

#endif
