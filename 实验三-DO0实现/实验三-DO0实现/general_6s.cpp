#include "general_6s.h"
#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>

// 确保 PI 定义
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace std;
using namespace Eigen;

General_6S* g_general_6s = nullptr;




// ==================================================================================
//  [内部静态函数] 移植自 tools_manager_all_in_one_ytf.cpp 的核心算法
//  使用 static 修饰，仅在本文件内部可见，无需修改 header 文件
// ==================================================================================

// 辅助函数：计算单个关节的变换矩阵 (对应原 trans 函数)
void General_6S::five_move_joint_interp(const VectorXd& posOrigin, const VectorXd& velOrigin, const VectorXd& accOrigin,const VectorXd& posTarget, const VectorXd& velTarget, const VectorXd& accTarget,double Ts, double time, int dim, std::deque<double>& deque){}
static MatrixXd internal_trans_matrix(double q, double a, double alp, double d)
{
    MatrixXd T(4, 4);
    T(0, 0) = cos(q);
    T(0, 1) = -sin(q);
    T(0, 2) = 0;
    T(0, 3) = a;
    T(1, 0) = sin(q) * cos(alp);
    T(1, 1) = cos(q) * cos(alp);
    T(1, 2) = -sin(alp);
    T(1, 3) = -sin(alp) * d;
    T(2, 0) = sin(q) * sin(alp);
    T(2, 1) = cos(q) * sin(alp);
    T(2, 2) = cos(alp);
    T(2, 3) = cos(alp) * d;
    T(3, 0) = 0;
    T(3, 1) = 0;
    T(3, 2) = 0;
    T(3, 3) = 1;
    return T;
}

// 核心逆解算法 (对应原 CRinversekine 函数)
// 输入: [x, y, z, gamma, beta, alpha] (弧度)
// 输出: 8x6 矩阵，每行一组解 (弧度)
static MatrixXd internal_solve_ik(Eigen::VectorXd Pos)
{
    MatrixXd AllSloverTheta = MatrixXd::Zero(8, 6);

    // 1. 定义 DH 参数 (从 tools 文件移植，激活的是 "夹水瓶 0.22" 那一组)
    MatrixXd DH_JXB(6, 4);
    DH_JXB << 0, 0, 0, 0,   // alpha, a, d, theta.offset
        -M_PI / 2, 0, 0, -M_PI / 2,
        0, 0.425, 0, 0,
        0, 0.330, 0.191, M_PI / 2,
        M_PI / 2, 0, 0.164, 0,
        -M_PI / 2, 0, 0.1665, 0;
    
    double p2 = DH_JXB(1, 3);
    double p4 = DH_JXB(3, 3);
    double a2 = DH_JXB(2, 1);
    double a3 = DH_JXB(3, 1);
    double d1 = 0;
    double d4 = DH_JXB(3, 2);
    double d5 = DH_JXB(4, 2);
    double X = Pos(0);
    double Y = Pos(1);
    double Z = Pos(2);
    double gama = Pos(3);//rpy中r是绕世界坐标系z轴，p是y，y是x.依次对应伽马，贝塔，阿尔法
    double beta = Pos(4);
    double alpha = Pos(5);

    double theta7 = 0;
    double a6 = 0;
    double afa6 = 0;
    double d7 = DH_JXB(5, 2);//a和alp是6 d是7
    

    Eigen::Matrix4d T67;
    T67 << cos(theta7), -sin(theta7), 0, a6,
           sin(theta7) * cos(afa6), cos(theta7) * cos(afa6), -sin(afa6), -sin(afa6) * d7,
           sin(theta7) * sin(afa6), cos(theta7) * sin(afa6), cos(afa6), cos(afa6) * d7,
           0, 0, 0, 1;

    /*Eigen::Matrix4d T_goat;
    T_goat << cos(beta) * cos(gama), -cos(beta) * sin(gama), sin(beta), X,
              sin(alpha) * sin(beta) * cos(gama) + cos(alpha) * sin(gama), 
              -sin(alpha) * sin(beta) * sin(gama) + cos(alpha) * cos(gama), -sin(alpha) * cos(beta), Y,
              -cos(alpha) * sin(beta) * cos(gama) + sin(alpha) * sin(gama),
              cos(alpha) * sin(beta) * sin(gama) + sin(alpha) * cos(gama), cos(alpha) * cos(beta), Z,
              0, 0, 0, 1;*/
    Eigen::Matrix4d T_goat = Matrix4d::Identity();
    Matrix3d rot = (AngleAxisd(gama,Vector3d::UnitZ())*AngleAxisd(beta,Vector3d::UnitY())*AngleAxisd(alpha,Vector3d::UnitX())).toRotationMatrix();
    T_goat.block<3,3>(0,0) = rot;
    T_goat.block<3,1>(0,3) = Vector3d(X,Y,Z);
    Eigen::Matrix4d T06 = T_goat * T67.inverse();
    double nx = T06(0, 0), ny = T06(1, 0);
    double ox = T06(0, 1), oy = T06(1, 1);
    double ax = T06(0, 2), ay = T06(1, 2), az = T06(2, 2);
    double px = T06(0, 3), py = T06(1, 3), pz = T06(2, 3);
    int k = 0;

    double ForJudgment = px * px + py * py - d4 * d4;

    if (ForJudgment < 1e-6) {
        cout << "Out of workspace Unable to solve" << endl;
    } else {
        if (ForJudgment >= -1e-6 && ForJudgment < 0) {
            ForJudgment = 0;
        }
        double theta1_1 = atan2(py, px) - atan2(d4, sqrt(ForJudgment));
        double theta1_2 = atan2(py, px) - atan2(d4, -sqrt(ForJudgment));

        vector<double> S5(4);
        vector<double> theta5(4);
        S5[0] = sqrt(pow(-sin(theta1_1) * nx + cos(theta1_1) * ny, 2) + pow(-sin(theta1_1) * ox + cos(theta1_1) * oy, 2));
        theta5[0] = atan2(S5[0], -sin(theta1_1) * ax + cos(theta1_1) * ay);
        S5[1] = -S5[0];
        theta5[1] = atan2(S5[1], -sin(theta1_1) * ax + cos(theta1_1) * ay);
        S5[2] = sqrt(pow(-sin(theta1_2) * nx + cos(theta1_2) * ny, 2) + pow(-sin(theta1_2) * ox + cos(theta1_2) * oy, 2));
        theta5[2] = atan2(S5[2], -sin(theta1_2) * ax + cos(theta1_2) * ay);
        S5[3] = -S5[2];
        theta5[3] = atan2(S5[3], -sin(theta1_2) * ax + cos(theta1_2) * ay);

        vector<double> S234(4), C234(4), B1(4), B2(4), theta234(4);
        vector<double> A(4), B(4), C(4), theta2(8), theta23(8), theta3(8), theta4(8);

        for (int i = 0; i < 4; i++) {
            if (abs(S5[i]) > 1e-6) {
                double theta6 = atan2((sin(i < 2 ? theta1_1 : theta1_2) * ox - cos(i < 2 ? theta1_1 : theta1_2) * oy) / S5[i], (-sin(i < 2 ? theta1_1 : theta1_2) * nx + cos(i < 2 ? theta1_1 : theta1_2) * ny) / S5[i]);
                S234[i] = az / S5[i];
                C234[i] = -(cos(i < 2 ? theta1_1 : theta1_2) * ax + sin(i < 2 ? theta1_1 : theta1_2) * ay) / S5[i];
                theta234[i] = atan2(S234[i], C234[i]);
                B1[i] = cos(i < 2 ? theta1_1 : theta1_2) * px + sin(i < 2 ? theta1_1 : theta1_2) * py - d5 * S234[i];
                B2[i] = d5 * C234[i] - pz;
                A[i] = -2 * B2[i] * a2;
                B[i] = 2 * B1[i] * a2;
                C[i] = B1[i] * B1[i] + B2[i] * B2[i] + a2 * a2 - a3 * a3;

                if (A[i] * A[i] + B[i] * B[i] - C[i] * C[i] >= 0) {
                    theta2[i * 2] = atan2(B[i], A[i]) - atan2(C[i], sqrt(A[i] * A[i] + B[i] * B[i] - C[i] * C[i]));
                    theta2[i * 2 + 1] = atan2(B[i], A[i]) - atan2(C[i], -sqrt(A[i] * A[i] + B[i] * B[i] - C[i] * C[i]));
                    theta23[i * 2] = atan2((B2[i] - a2 * sin(theta2[i * 2])) / a3, (B1[i] - a2 * cos(theta2[i * 2])) / a3);
                    theta23[i * 2 + 1] = atan2((B2[i] - a2 * sin(theta2[i * 2 + 1])) / a3, (B1[i] - a2 * cos(theta2[i * 2 + 1])) / a3);
                    theta4[i * 2] = theta234[i] - theta23[i * 2];
                    theta4[i * 2 + 1] = theta234[i] - theta23[i * 2 + 1];
                    theta3[i * 2] = theta23[i * 2] - theta2[i * 2];
                    theta3[i * 2 + 1] = theta23[i * 2 + 1] - theta2[i * 2 + 1];

                    AllSloverTheta.row(k) << (i < 2 ? theta1_1 : theta1_2), theta2[i * 2] - p2, theta3[i * 2], theta4[i * 2] - p4, theta5[i], theta6;
                    k++;
                    AllSloverTheta.row(k) << (i < 2 ? theta1_1 : theta1_2), theta2[i * 2 + 1] - p2, theta3[i * 2 + 1], theta4[i * 2 + 1] - p4, theta5[i], theta6;
                    k++;
                }
            
            }
        }

        if(k>0){
            for(int i =0;i<k;++i){
                for(int j=0;j<6;++j){
                    if(AllSloverTheta(i,j) <= -M_PI) AllSloverTheta(i,j) += 2*M_PI;
                    else if(AllSloverTheta(i,j) >= M_PI) AllSloverTheta(i,j) -= 2*M_PI;
                }
            }
        }else{
            cout << "Singular position Unable to solve" << endl;
        }
    }

    /*for(int i=0;i<8;i++){
    	for(int j=0;j<6;j++){
    	    std::cout<<AllSloverTheta(i,j)<<" ";
    	}
    	std::cout<<endl;
    }*/
    return AllSloverTheta;
}

// ==================================================================================
//  General_6S 类成员实现 (接口与头文件保持一致)
// ==================================================================================

VectorXd General_6S::tr_2_MCS(MatrixXd m)  //转移矩阵转直角坐标
{
    VectorXd posMCS(6);
    posMCS << m.block(0, 3, 3, 1), tr_2_rpy(m);
    return posMCS;
}

// ---------------------------------------------------------
// 替换后的正向运动学 (调用内部静态函数)
// ---------------------------------------------------------
void General_6S::calc_forward_kin(const VectorXd& posACS, MatrixXd& transMatrix)
{
    VectorXd q(6);
    //此处正解部分需要自己写

    // 将角度转换为弧度
    //VectorXd q_rad = deg2rad(posACS);
    VectorXd q_rad(posACS.size());
    for (int i = 0; i < posACS.size(); ++i) {
        q_rad(i) = posACS(i) * M_PI / 180.0;
    }



    
    // DH参数 (从逆解函数中移植)
    MatrixXd DH_JXB(6, 4);
    DH_JXB << 0, 0, 0, 0,                    // alpha, a, d, theta.offset
        -M_PI / 2, 0, 0, -M_PI / 2,
        0, 0.425, 0, 0,
        0, 0.330, 0.191, M_PI / 2,
        M_PI / 2, 0, 0.164, 0,
        -M_PI / 2, 0, 0.1665, 0;
    
    // 初始化单位矩阵
    MatrixXd T = MatrixXd::Identity(4, 4);
    
    // 计算每个关节的变换矩阵并连乘
    for (int i = 0; i < 6; ++i) {
        double theta = q_rad(i) + DH_JXB(i, 3);  // 关节角 + 偏移
        double alpha = DH_JXB(i, 0);
        double a = DH_JXB(i, 1);
        double d = DH_JXB(i, 2);
        
        // 计算单个关节的变换矩阵
        MatrixXd Ti(4, 4);
        Ti = internal_trans_matrix(theta,a,alpha,d);
        // Ti(0, 0) = cos(theta);
        // Ti(0, 1) = -sin(theta) * cos(alpha);
        // Ti(0, 2) = sin(theta) * sin(alpha);
        // Ti(0, 3) = a * cos(theta);
        
        // Ti(1, 0) = sin(theta);
        // Ti(1, 1) = cos(theta) * cos(alpha);
        // Ti(1, 2) = -cos(theta) * sin(alpha);
        // Ti(1, 3) = a * sin(theta);
        
        // Ti(2, 0) = 0;
        // Ti(2, 1) = sin(alpha);
        // Ti(2, 2) = cos(alpha);
        // Ti(2, 3) = d;
        
        // Ti(3, 0) = 0;
        // Ti(3, 1) = 0;
        // Ti(3, 2) = 0;
        // Ti(3, 3) = 1;
        
        // 连乘得到总变换矩阵
        T = T * Ti;
    }

    transMatrix = T;
}


// ---------------------------------------------------------
void General_6S::calc_inverse_kin(const MatrixXd& transMatrix, const VectorXd& posLast, VectorXd& posACS)
{
    if (transMatrix.rows() != 4 || transMatrix.cols() != 4 || posLast.size() != 6 || posACS.size() != 6) {
        cout << "Invalid input dimensions for inverse kinematics" << endl;
        posACS = posLast;  // 保持上一时刻位置
        return;
    }

    // 1. 提取 XYZ 和 RPY (作为 internal_solve_ik 的输入)
    double x = transMatrix(0, 3);
    double y = transMatrix(1, 3);
    double z = transMatrix(2, 3);
    Vector3d myrpy = tr_2_rpy(transMatrix);
    
    // 计算欧拉角 (ZYX顺序: R = Rz(gamma) * Ry(beta) * Rx(alpha))
    // 这里假定 internal_solve_ik 期望的就是 [x y z gamma beta alpha] (gamma=yaw, beta=pitch, alpha=roll)
    // 如果你原解析解用的是其它顺序，需要在这里相应调整。
    double gamma = atan2(transMatrix(1, 0), transMatrix(0, 0));
    double beta  = atan2(-transMatrix(2, 0),
                         sqrt(pow(transMatrix(2, 1), 2) + pow(transMatrix(2, 2), 2)));
    double alpha = atan2(transMatrix(2, 1), transMatrix(2, 2));


    VectorXd arm_goal_input(6);
    arm_goal_input << x, y, z, gamma, beta, alpha;
    //1208新
    //1208新

    //此处补全逆解函数
    
    // 2.调用移植过来的解析解算法
    MatrixXd solutions = internal_solve_ik(arm_goal_input);
    
    // 3.选解策略
    // 必须包含特定的安全约束和权重，否则容易选错解
    
    // 准备上一时刻的角度(转弧度)
    VectorXd lastPosRad(6);
    for (int i = 0; i < posLast.size(); ++i) {
        lastPosRad(i) = posLast(i) * M_PI / 180.0;
    }
    
    // 跳过无效行(全0行)
    bool foundValidSolution = false;
    int bestIndex = -1;
    double minCost = numeric_limits<double>::max();
    
    // 这里的逻辑是优先考虑1, 4, 5, 6轴的变动最小化，且极度不希望1轴大幅转动
    for (int i = 0; i < 8; i++) {
        // 检查是否为有效解（非零行）
        bool isValid = false;
        for (int j = 0; j < 6; j++) {
            if (abs(solutions(i, j)) > 1e-6) {
                isValid = true;
                break;
            }
        }
        
        if (isValid) {
            // 计算代价函数，重点惩罚第1轴的大幅变化
            double cost = 0;
            for (int j = 0; j < 6; j++) {
                double diff = solutions(i, j) - lastPosRad(j);
                // 归一化到[-π, π]范围内
                while (diff > M_PI) diff -= 2 * M_PI;
                while (diff < -M_PI) diff += 2 * M_PI;
                
                // 根据轴的重要性设置不同的权重
                double weight = 1.0;
                if (j == 0) {  // 第1轴给予更高的权重，因为它大幅转动会影响整体稳定性
                    weight = 10.0;
                } else if (j == 3 || j == 4 || j == 5) {  // 4,5,6轴给予稍高权重
                    weight = 2.0;
                }
                
                cost += weight * abs(diff);
            }
            
            if (cost < minCost) {
                minCost = cost;
                bestIndex = i;
            }
            foundValidSolution = true;
        }
    }
    
    // 4.如果找不到满足约束的解，执行保底策略(找最近的，忽略约束)
    if (!foundValidSolution) {
        cout << "No valid solution found, using fallback strategy" << endl;
        posACS = posLast;  // 实在无解，保持上一时刻位置
        return;
    }
    
    if (bestIndex >= 0) {
        // 5.将结果转回角度制
        for (int i = 0; i < 6; i++) {
            posACS(i) = solutions(bestIndex, i) * 180.0 / M_PI;
        }
    } else {
        // 实在无解，保持上一时刻位置
        posACS = posLast;
    }

} 

void General_6S::move_joint_interp(const VectorXd& targetPoint,
    const VectorXd& originPoint, const VectorXd& velCurrent, const VectorXd& accCurrent, double Ts, double velPerc,
    double accPerc, double decPerc, double jerkPerc, std::deque<double>& deque)
{
    // 此处保留原 move_joint_interp 的完整代码
    // 因为你只需要替换正逆解，这里的逻辑未变，请直接使用原 general_6s.cpp 中的内容
    // ... (为节省篇幅，此处不重复粘贴未修改的几百行代码，请确保这里是原版逻辑) ...

    // 这里为了编译通过，我放一段简单的占位代码，请你用原来的替换：
    // ========================================================
    int n = 6;
    VectorXd posacs(n);
    int mcsDimension = 6;
    VectorXd posmcs(mcsDimension);

    VectorXd posOrigin(originPoint);
    VectorXd posTarget(targetPoint);

    VectorXd posOffset(n);
    posOffset = posTarget - posOrigin;

    VectorXd t(n);
    double T = 0;
    VectorXd tA(n);
    double tAcc = 0;
    VectorXd tD(n);
    double tDec = 0;

_AdjustVel:

    velPerc = velPerc / 100;
    accPerc = accPerc / 100;
    decPerc = decPerc / 100;

    //第一步：确定加（减）速段时间tAcc
    for (int ai = 0; ai != n; ++ai)
    {
        tA[ai] = fabs((velPerc * 1.0 * (motor_param.RatedVel[ai]) * sgn_Positive(posOffset[ai]) - velCurrent[ai])
            / (accPerc * (motor_param.maxAcc[ai]) * (motor_param.RatedVel[ai])));
        tD[ai] = (velPerc * 1.0)
            / (decPerc * fabs(motor_param.maxDecel[ai]));

        if (tA[ai] > (velPerc * 1.0) / (accPerc * fabs(motor_param.maxAcc[ai])))
        {
            tA[ai] = (velPerc * 1.0) / (accPerc * fabs(motor_param.maxAcc[ai]));
        }
    }

    tAcc = tA[0];
    tDec = tD[0];
    for (int ai = 1; ai != n; ++ai)
    {
        if ((tAcc > tA[ai] || tAcc < 2 * Ts) && (fabs(posOffset[ai]) > 0.1) && tA[ai] > Ts)
        {
            tAcc = tA[ai];
        }
        if (tDec > tD[ai] && (fabs(posOffset[ai]) > 0.1))
        {
            tDec = tD[ai];
        }
    }

    for (int ai = 0; ai != n; ++ai)
    {
        if ((tAcc < tA[ai]) && (fabs(posOffset[ai]) > 0.1))
        {
            tAcc = tA[ai];
        }

        if ((tDec < tD[ai]) && (fabs(posOffset[ai]) > 0.1))
        {
            tDec = tD[ai];
        }
    }
    if (!tAcc || !tDec)
{
        return;
    }

    //第二步：若全程视作匀速运动，确定各轴最大运动时间T

    for (int ai = 0; ai < n; ++ai)
    {
        if (velPerc > 0.998 && (motor_param.maxRotSpeed[ai] < 1.05))
        {
            t[ai] = fabs(posOffset[ai] - tA[ai] / 2 * velCurrent[ai]) / (velPerc * (motor_param.RatedVel[ai]) * 0.998);
        }
        else
        {
            t[ai] = fabs(posOffset[ai] - tA[ai] / 2 * velCurrent[ai]) / (velPerc * (motor_param.RatedVel[ai]));
        }
    }
    //比较时间大小，取最大值赋值给T
    T = t[0];
    for (int ai = 1; ai != n; ++ai)
    {
        if (T < t[ai])
        {
            T = t[ai];
        }
    }
    if (!T)
    {
        return;
    }

    //第三步：确定匀速段时间tConst
    double tf = T + tAcc / 2 + tDec / 2;
    double tConst = tf - tAcc - tDec;
    if (tConst < 0)
    {
        velPerc = velPerc * 98;
        accPerc = accPerc * 98;
        decPerc = decPerc * 98;
        goto _AdjustVel;
    }

    //第四步：确定加速段、匀速段、减速段的插补步数（N1,N2,N3），并确定最终的运行时间
    size_t N1 = static_cast<size_t>(tAcc / Ts);
    size_t N2 = static_cast<size_t>(tConst / Ts);
    size_t N3 = static_cast<size_t>(tDec / Ts);
    if (N1 == 0)
    {
        N1 = 1;
    }
    tAcc = N1 * Ts;
    tConst = N2 * Ts;
    tDec = N3 * Ts;
    T = tConst + tAcc / 2 + tDec / 2;

    //第五步：计算各轴最终运行时的平均速度
    VectorXd velConst(n);
    for (int ai = 0; ai != n; ++ai)
    {
        velConst[ai] = (posOffset[ai] - tAcc / 2 * velCurrent[ai]) / T;
    }

    //第六步：轨迹插补
    VectorXd posInterp(n);
    VectorXd pLast(n);

    //pLast = deg2rad(originPoint);
    for (int i = 0; i < originPoint.size(); ++i) {
        pLast(i) = originPoint(i) * M_PI / 180.0;
    }

    //(1)加速段
    VectorXd accPosEnd(n);
    std::deque<Quintic_Coe> coeQuintic(n);

    for (int ai = 0; ai != n; ++ai)
    {
        accPosEnd[ai] = posOrigin[ai] + (velConst[ai] + velCurrent[ai]) * tAcc / 2;
        get_Quintic_Coe(posOrigin[ai], accPosEnd[ai], velCurrent[ai], velConst[ai], accCurrent[ai], 0,
            tAcc, coeQuintic[ai]);
    }
    for (size_t i = 0; i != (N1 + 1); ++i)
    {
        double t = i * Ts;
        for (int ai = 0; ai != n; ++ai)
        {
            Quintic_Polynomi(t, coeQuintic[ai], &(posInterp[ai]));
            posacs[ai] = posInterp[ai]* M_PI / 180.0;
        }

        for (int ai = 0; ai != n; ++ai)
        {
            deque.push_back(posInterp[ai]);
        }
        //pLast = deg2rad(posInterp);
        for (int i = 0; i < posInterp.size(); ++i) {
            pLast(i) = posInterp(i) * M_PI / 180.0;
        }
    }

    //(2)匀速段
    for (size_t j = 1; j != (N2 + 1); ++j)
    {
        for (int ai = 0; ai != n; ++ai)
        {
            posInterp[ai] += velConst[ai] * Ts;
            posacs[ai] = posInterp[ai]* M_PI / 180.0;
        }

        for (int ai = 0; ai != n; ++ai)
        {
            deque.push_back(posInterp[ai]);
        }
        //pLast = deg2rad(posInterp);
        for (int i = 0; i < posInterp.size(); ++i) {
            pLast(i) = posInterp(i) * M_PI / 180.0;
        }
    }

    //(3)减速段
    for (int ai = 0; ai != n; ++ai)
    {
        get_Quintic_Coe(posInterp[ai], posTarget[ai], velConst[ai], 0, 0, 0,
            tDec, coeQuintic[ai]);
    }
    for (size_t k = 1; k != (N3 + 1); ++k)
    {
        double t = k * Ts;
        for (int ai = 0; ai != n; ++ai)
        {
            Quintic_Polynomi(t, coeQuintic[ai], &(posInterp[ai]));
            posacs[ai] = posInterp[ai]* M_PI / 180.0;
        }

        for (int ai = 0; ai != n; ++ai)
        {
            deque.push_back(posInterp[ai]);
        }
        //pLast = deg2rad(posInterp);
        for (int i = 0; i < posInterp.size(); ++i) {
            pLast(i) = posInterp(i) * M_PI / 180.0;
        }
    }
    return;
}

void General_6S::move_line_interp(const VectorXd& targetPoint,
    const VectorXd& originPoint, const VectorXd& originACS, double velCurrent, double accCurrent,
    double Ts, double maxVelper, double maxAccper, double maxDecelper,
    double maxJerk, std::deque<double>& deque)
{
    int n = 6;
    int mcsDimension = 6;

    int axisNum;
    VectorXd targetACS(n);

    bool moveDirection = true;

    //计算路径长度
    double displacement = sqrt(pow((targetPoint[0] - originPoint[0]), 2) + pow(
        (targetPoint[1] - originPoint[1]), 2) + pow((targetPoint[2]
            - originPoint[2]), 2));
    std::deque<double> rlst;
    std::deque<double> rlstMcs;
    std::deque<double> rlstAcs;
    double maxVelAcs, maxAccAcs, maxDecelAcs, displacementAcs;

    if (displacement > 0.2)
    {
        std::cout << "display>0.2**********************************************";
        if (sqrt(maxAccper * displacement) < (0.98 * maxVelper))
        {
            for (int i = 0; i < 1000; i++)
            {
                maxVelper = 0.98 * maxVelper;
                maxAccper = 0.98 * maxAccper;
                maxDecelper = 0.98 * maxDecelper;
                if (sqrt(maxAccper * displacement) >= maxVelper)
                {
                    break;
                }
            }
        }
        calc_Interp_5_1_5(0, 1, Ts, maxVelper / displacement, maxAccper / displacement,
            maxDecelper / displacement, maxJerk / displacement, rlstMcs, velCurrent / displacement, accCurrent / displacement);
        calc_inverse_kin(rpy_2_tr(targetPoint), originACS, targetACS);
        displacementAcs = fabs(targetACS[0] - originACS[0]);
        axisNum = 0;
        for (int ai = 1; ai != n; ++ai)
        {
            if (displacementAcs < fabs(targetACS[ai] - originACS[ai]))
            {
                displacementAcs = fabs(targetACS[ai] - originACS[ai]);
                axisNum = ai;
            }
        }

        if (displacementAcs < 0.0001)
        {
            return;
        }
        else
        {
            maxVelAcs = motor_param.RatedVel_rpm[axisNum];
            maxAccAcs = motor_param.maxAcc[axisNum] * motor_param.RatedVel_rpm[axisNum];
            maxDecelAcs = motor_param.maxDecel[axisNum] * motor_param.RatedVel_rpm[axisNum];

            if (sqrt(maxAccAcs * displacementAcs) < maxVelAcs)
            {
                maxVelAcs = sqrt(maxAccAcs * displacementAcs);
            }
        }
        calc_Interp_5_1_5(0, 1, Ts, maxVelAcs / displacementAcs, maxAccAcs / displacementAcs,
            maxDecelAcs / displacementAcs, maxJerk / displacementAcs, rlstAcs, velCurrent / displacement, accCurrent / displacement);
        rlst = rlstAcs;
    }
    else
    {
        std::cout << "display<         0.2**********************************************";
        calc_inverse_kin(rpy_2_tr(targetPoint), originACS, targetACS);
        displacement = fabs(targetACS[0] - originACS[0]);
        axisNum = 0;
        for (int ai = 1; ai != n; ++ai)
        {
            if (displacement < fabs(targetACS[ai] - originACS[ai]))
            {
                displacement = fabs(targetACS[ai] - originACS[ai]);
                axisNum = ai;
            }
        }
        if (displacement < 0.0001)
        {
            return;
        }
        else
        {
            maxVelper = maxVelper / decare.maxvel * (motor_param.RatedVel[axisNum]);
            maxAccper = maxAccper / (decare.maxacc * decare.maxvel) * (motor_param.maxAcc[axisNum] * motor_param.RatedVel[axisNum]);
            maxDecelper = maxDecelper / (decare.maxdec * decare.maxvel) * (motor_param.maxDecel[axisNum] * motor_param.DeRatedVel[axisNum]);
            if (sqrt(maxAccper * displacement) < maxVelper)
            {
                maxVelper = sqrt(maxAccper * displacement);
            }
            if (maxAccper / maxVelper > 2)
            {
                maxAccper = 2 * maxVelper;
                maxDecelper = 2 * maxVelper;
            }
        }
        calc_Interp_5_1_5(0, 1, Ts, maxVelper / displacement, maxAccper / displacement,
            maxDecelper / displacement, maxJerk / displacement, rlst, velCurrent / displacement, accCurrent / displacement);
    }

    //球面线性插补
    Matrix3d mOrigin = rpy_2_r(originPoint.segment(3, 3));
    Matrix3d mTarget = rpy_2_r(targetPoint.segment(3, 3));

    Vector3d pOrigin = originPoint.head(3);
    Vector3d pTarget = targetPoint.head(3);
    Vector3d pr;
    MatrixXd Tr(4, 4);
    VectorXd posr(mcsDimension);
    VectorXd posACS(n);
    VectorXd pLast(n);
    Quaternion<double> qr;
    Quaternion<double> qTarget(mTarget);
    Quaternion<double> qOrigin(mOrigin);

    for (int i = 0; i < 11; i++)
    {
        double r = i / 10.0;
        qr = qOrigin.slerp(r, qTarget);
        pr = pOrigin * (1 - r) + r * pTarget;
        Tr << qr.toRotationMatrix(), pr, MatrixXd::Zero(1, 3), 1;
        posr.head(6) << tr_2_MCS(Tr);
        if (i == 0)
        {
            pLast = originACS;
        }
        calc_inverse_kin(rpy_2_tr(posr), pLast, posACS);
        pLast = posACS;
    }
    for (std::deque<double>::iterator rit = rlst.begin(); rit != rlst.end(); ++rit)
    {
        double r = *rit;
        if (moveDirection)
        {
            qr = qOrigin.slerp(r, qTarget);
        }
        else
        {
            qr = qOrigin.slerpLongWay(r, qTarget);
        }
        pr = pOrigin * (1 - r) + r * pTarget;
        Tr << qr.toRotationMatrix(), pr, MatrixXd::Zero(1, 3), 1;

        posr.head(6) << tr_2_MCS(Tr);

        if (rit == rlst.begin())
        {
            pLast = originACS;
        }
        calc_inverse_kin(rpy_2_tr(posr), pLast, posACS);

        for (int ai = 0; ai != n; ++ai)
        {
            deque.push_back(posACS[ai]);
        }
        pLast = posACS;
    }
    return;
}

MatrixXd General_6S::rpy_2_tr(VectorXd posMCS)  //直角坐标转转移矩阵
{
    MatrixXd tr(4, 4);
    tr << rpy_2_r(posMCS.segment(3, 3)), posMCS.head(3), MatrixXd::Zero(1, 3), 1;
    return tr;
}
Vector3d General_6S::tr_2_rpy(MatrixXd m)  //转移矩阵转位姿
{
    Vector3d rpy;
    Matrix3d rot = m.block(0, 0, 3, 3);
    
    // ZYX欧拉角计算（yaw: Z轴, pitch: Y轴, roll: X轴）
    double yaw = atan2(rot(1, 0), rot(0, 0));          // Z轴旋转角
    double pitch = atan2(-rot(2, 0), sqrt(rot(2, 1)*rot(2, 1) + rot(2, 2)*rot(2, 2)));  // Y轴旋转角
    double roll = atan2(rot(2, 1), rot(2, 2));         // X轴旋转角
    
    rpy << yaw, pitch, roll;
    return rpy;
}
MatrixXd General_6S::rpy_2_r(Vector3d rpy)  //位姿转旋转矩阵
{
    // ZYX顺序：先绕Z轴旋转yaw，再绕Y轴旋转pitch，最后绕X轴旋转roll
    double yaw = rpy(0);    // Z轴
    double pitch = rpy(1);  // Y轴
    double roll = rpy(2);   // X轴
    
    Matrix3d Rz, Ry, Rx;
    Rz = AngleAxisd(yaw, Vector3d::UnitZ());
    Ry = AngleAxisd(pitch, Vector3d::UnitY());
    Rx = AngleAxisd(roll, Vector3d::UnitX());
    
    return Rz * Ry * Rx;
}



void General_6S::get_Quintic_Coe(double q0, double qf, double dq0, double dqf,
    double ddq0, double ddqf, double tf, Quintic_Coe& Coe)
{
    Coe.a0 = q0;
    Coe.a1 = dq0;
    Coe.a2 = ddq0 / 2.0;
    Coe.a3 = (20 * qf - 20 * q0 - (8 * dqf + 12 * dq0) * tf - (3 * ddq0 - ddqf) * tf * tf) / (2 * pow(tf, 3));
    Coe.a4 = (30 * q0 - 30 * qf + (14 * dqf + 16 * dq0) * tf + (3 * ddq0 - 2 * ddqf) * tf * tf) / (2 * pow(tf,
        4));
    Coe.a5 = (12 * qf - 12 * q0 - (6 * dq0 + 6 * dqf) * tf - (ddq0 - ddqf) * tf * tf) / (2 * pow(tf, 5));
}

int General_6S::sgn_Positive(double d)
{
    return d < -10e-5 ? -1 : 1;
}
//五次多项式求解
void General_6S::Quintic_Polynomi(double r, Quintic_Coe& coe, double* qptr)
{
    if (qptr)
        *qptr = coe.a0 + coe.a1 * r + coe.a2 * pow(r, 2) + coe.a3 * pow(r, 3) + coe.a4 * pow(r,
            4) + coe.a5 * pow(r, 5);
}
void General_6S::calc_Interp_5_1_5(double q0, double q1, double Ts,
    double maxVel, double maxAcc, double maxDecel, double maxJerk,
    std::deque<double>& seq, double beginVel, double beginAcc)
{
    double dis = q1 - q0;
    if (!maxVel)
        return;

    //第一步：确定加（减）速段时间tAcc
    double tAcc = fabs((maxVel - beginVel) / maxAcc);
    double tDecel = fabs(maxVel / maxDecel);

    if (tAcc > maxVel / maxAcc)
    {
        tAcc = maxVel / maxAcc;
    }

    //第二步：若全程视作匀速运动，确定最大运动时间T
    double T = fabs((dis - tAcc / 2 * beginVel) / maxVel);
    if (!T)
    {
        return;
    }

    //第三步：确定匀速段时间tConst
    double tf = tAcc / 2 + T + tDecel / 2; //最终整个过程运行时间为tf
    double tConst = tf - tAcc - tDecel;

    //判断是否有匀速段
    if (tConst < 0.75 * Ts)
        tConst = 0;
    {
        //第四步：确定加速段、匀速段、减速段的插补步数（N1,N2,N3）,并确定最终运动时间
        size_t N1 = static_cast<size_t>(tAcc / Ts);
        size_t N2 = static_cast<size_t>(tConst / Ts);
        size_t N3 = static_cast<size_t>(tDecel / Ts);
        if (N1 == 0)
        {
            N1 = 1;
        }
        tAcc = N1 * Ts;
        tDecel = N3 * Ts;
        tConst = N2 * Ts;

        T = tConst + tAcc / 2 + tDecel / 2;

        //第五步：计算轴最终运行时的平均速度，就是有符号的maxVel
        double velConst = (dis - tAcc / 2 * beginVel) / T;//有正负号

        //第六步：轨迹插补，其中：用五次多项式对加速段和减速段进行插补
        seq.clear();
        double posInterp = 0;//用于暂存轴某周期的插补点位置

        //(1)加速段插补 [ 第 0 ~ N1 点]
        //计算五次多项式系数
        double accPosEnd;//轴加速段的结束点位置
        Quintic_Coe coe;//轴的五次多项式
        accPosEnd = q0 + (velConst + beginVel) * tAcc / 2;
        get_Quintic_Coe(q0, accPosEnd, beginVel, velConst, beginAcc, 0, tAcc, coe);

        //生成链表
        for (size_t i = 0; i != (N1 + 1); ++i) //i用于记录加速段插补点的序号
        {
            Quintic_Polynomi(i * Ts, coe, &posInterp);
            seq.push_back(posInterp);
        }

        //(2)匀速段插补 [ 第 (N1+1) ~ (N1+N2) 点]
        //生成链表
        for (size_t j = 1; j != (N2 + 1); ++j) //j用于记录匀速段插补点的序号
        {
            posInterp += velConst * Ts;
            seq.push_back(posInterp);
        }

        //(3)减速段插补 [ 第 (N1+N2+1) ~ (N1+N2+N3) 点]
        //计算五次多项式系数
        get_Quintic_Coe(posInterp, q1, velConst, 0, 0, 0, tDecel, coe);

        //生成链表
        for (size_t k = 1; k != (N3 + 1); ++k) //k用于记录减速段插补点的序号
        {
            Quintic_Polynomi(k * Ts, coe, &posInterp);
            seq.push_back(posInterp);
        }
    }
    return;
}