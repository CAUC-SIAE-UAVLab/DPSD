#include <ros/ros.h>
#include <serial/serial.h>
#include <geometry_msgs/PointStamped.h>
#include <string.h>
#include <unistd.h>
#include <Eigen/Geometry>
#include <Eigen/Core>
#include <opencv2/core/eigen.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/calib3d/calib3d.hpp>
#include "../include/read_serial_thread.h"
#include <ceres/ceres.h>
#include <chrono>
#include "/usr/local/include/ceres/rotation.h"
#include <iostream>
#include <fstream>
#include <random>
uint8_t tmp = 0;
// cv::Mat K1 = (cv::Mat_<double>(3,3) << 7.1, 0, 0.4, 0, 7.1, -0.3, 0, 0, 1);
// cv::Mat K2 = (cv::Mat_<double>(3,3) << 6.6, 0, -0.3, 0, 6.6, -0.2, 0, 0, 1);//调整后的值  //目前定位效果最好的标定结果

// cv::Mat K1 = (cv::Mat_<double>(3,3) << 7.1, 0, 0.12, 0, 7.1, -0.5, 0, 0, 1);
// cv::Mat K2 = (cv::Mat_<double>(3,3) << 6.6, 0, -0.2, 0, 6.6, -0.2, 0, 0, 1);
cv::Mat K1 = (cv::Mat_<double>(3,3) << 7.1, 0, 0.08, 0, 7.1, -0.5, 0, 0, 1);
cv::Mat K2 = (cv::Mat_<double>(3,3) << 6.6, 0, -0.2, 0, 6.6, -0.37, 0, 0, 1);

cv::Mat R_init = (cv::Mat_<double>(3,3) << 1, 0, 0, 0, 1, 0, 0, 0, 1); // 初始旋转
cv::Mat T_init = (cv::Mat_<double>(3,1) << 0.1, 0.1, 0.2); // 初始平移

// double Ri[3] = {-0.00898415,0.00814251,0.0112166};
// double Ti[3] = {321.858,-178.089,-234.229};
// double R_euroc[3] = {-0.177439,0.190135,3.09473};
// double LED6K[3] = {-130.36,1172.02,2882.71};// LED世界坐标  //目前定位效果最好的标定结果

double Ri[3] = {0.044943,0.0249153,-0.00719484};
double Ti[3] = {-38.8424,98.5248,-186.236};
double R_euroc[3] = {0.0188695,0.0801628,3.1351};
double LED6K[3] = {578.328,506.282,2909.51};

// cv::Point3f LED6K_3D = {-130.36,1172.02,2882.71}; //6K光源世界坐标
double pose[2] = {0,0};
double R_eurocz[1] = {0};

// LED世界坐标映射
struct LedBeacon {
    uint8_t freq_id;
    cv::Point3f world_pos;
};
std::vector<LedBeacon> led_map = {
    {1, cv::Point3f(-5430, -1180, 2986)},  // 4.5kHz LED   
    {2, cv::Point3f(578.328,506.282,2909.51)},   // 6kHz LED (毫米)   302
    {3, cv::Point3f(6670, -4980, 2944)}, // 8kHz LED   走廊
    {4, cv::Point3f(18010, -2280, 2996)}  // 10kHz LED    301
};

// 获取LED坐标
cv::Point3f getLedWorldPos(uint8_t freq_id) {
    for (const auto& led : led_map) {
        if (led.freq_id == freq_id) {
            return led.world_pos;
        }
    }
    return cv::Point3f(0.0f, 0.0f, 0.0f); // 无有效信号
}


/*PSD内参*/
// cv::Mat K1 = (cv::Mat_<double>(3,3) << 5.4, 0, 0.2, 0, 5.4, -0.1, 0, 0, 1); // PSD1 内参
// cv::Mat K2 = (cv::Mat_<double>(3,3) << 5.4, 0, 0.2, 0, 5.4, -0.1, 0, 0, 1); // PSD2 内参
// cv::Mat R = (cv::Mat_<double>(3,3) << 1, 0, 0, 0, 1, 0, 0, 0, 1); // 外参旋转
// cv::Mat T = (cv::Mat_<double>(3,1) << -210, 0, 0); // 外参平移
// std::vector<cv::Point2f> ptsPiexl_2d;
// cv::Point2f Position2d;
// // float dx = 0.029044;//转换图像尺寸为430×429
// // float dy = 0.027084;
// float qw ,qx ,qy ,qz;

// /*ceres优化参数：（已成功实现100HZ位姿更新速率）*/
// //三自由度估计包括x、y以及绕z轴旋转，Z的位置为120-130之间的随机数
// cv::Mat K_real = ( cv::Mat_<double> ( 3,3 ) << 5.4, 0, 0.2, 0, 5.4, -0.1, 0, 0, 1);//16point
// double R_euroc3[1]={3.138};//绕z轴需要估计
// double R_euroc[3]={-0.002,0.03,3.138};//PSD坐标系初始位置与世界坐标系之间的旋转矩阵。绕x和y轴的欧拉角作为固定值，不再参与优化。
// double Psd[3]={20,20,125};//PSD的xy作为优化变量，z固定不变
// double Psd_z[1]={125};
// std::vector<cv::Point2f> ptsReal_2d;

testThread::testThread()
{
    std::cout<<"start testThread"<<std::endl;
}
testThread::~testThread()
{
    std::cout<<"end read_serial thread"<<std::endl;
    shutdown = true;
    pthread_join(readID, NULL);
    pthread_join(pnpID, NULL);
    for(int i = 0;i < NUM; i++){
        pthread_cond_signal(&m_cond);
    }
    // pthread_join(pnpID, NULL);

    if(threadIDs){
        delete[] threadIDs;
    }


    pthread_mutex_destroy(&m_mutex);
    pthread_cond_destroy(&m_cond);
    pthread_cond_destroy(&m_cond_pnp);
}
void testThread::startWork(int num)     
{
    std::cout<<"start startWork()"<<std::endl;
    ros::NodeHandle nh;  //创建节点句柄nh，用于与ROS系统交互
    pub = nh.advertise<geometry_msgs::PointStamped>("dpsdData",10);
    //通过nh.advertise创建一个ROS发布者(Publisher)，用于发布geometry_msgs::PointStamped类型的消息
    //消息主题名称为dpsdData,最多可以缓存10条消息

    // 确保 pub 初始化完成
    if (!pub) {
    ROS_ERROR("Publisher not initialized in main.cpp");
    return;
    }
    do
    {
        this->NUM = num;
        threadIDs = new pthread_t[num];
        if(threadIDs == nullptr){
            std::cout << "threadIDs fail" << std::endl;
            break;
        }
        memset(threadIDs, 0, sizeof(pthread_t) * num);
        if(pthread_mutex_init(&m_mutex,NULL) !=0 ||
        pthread_cond_init(&m_cond,NULL) != 0 ||
        pthread_cond_init(&m_cond_pnp,NULL) !=0){
            std::cout<<" mutex and cond fail"<<std::endl;
            break;
        }

        //三个线程锁对que这个公共队列中的数据进行处理
        pthread_create(&readID, nullptr ,read_serial,this);
        for(int i = 0 ; i < num; i++){
            pthread_create(&threadIDs[i],nullptr ,dataProcess,this);
        }
        // pthread_create(&pnpID, nullptr ,solvePosition,this);//solvePnp线程
        return;
    } while (0);

    if(threadIDs){
        delete[] threadIDs;
        threadIDs = nullptr;//重置指针以免重复释放
        }
}
// struct DualPSDCeres 
// {
//     DualPSDCeres( cv::Point2f u1v1,cv::Point2f u2v2,cv::Point3f xyz ) : Ppsd1(u1v1),Ppsd2(u2v2),Pw(xyz) {}
//     template <typename T>
//     bool operator()(const T* const pose, T* residual) const {
//         // 机器人位姿
//         T x = pose[0], y = pose[1], theta = pose[2];
//         T cos_theta = ceres::cos(theta);
//         T sin_theta = ceres::sin(theta);

//         // LED在PSD1坐标系下在坐标
//         T P_c1[3];
//         P_c1[0] = T(R_init.at<double>(0,0)) * T(P_w.x) + T(R_init.at<double>(0,1)) * T(P_w.y )+ 
//                   T(R_init.at<double>(0,2)) * T(P_w.z) + T(T_init.at<double>(0));
//         P_c1[1] = T(R_init.at<double>(1,0)) * T(P_w.x) + T(R_init.at<double>(1,1)) * T(P_w.y)+ 
//                   T(R_init.at<double>(1,2)) * T(P_w.z) + T(T_init.at<double>(1));
//         P_c1[2] = T(R_init.at<double>(2,0)) * T(P_w.x) + T(R_init.at<double>(2,1)) * T(P_w.y) + 
//                   T(R_init.at<double>(2,2)) * T(P_w.z) + T(T_init.at<double>(2));

//         // PSD1坐标系下光源位置
//         T P_psd1[3];
//         P_psd1[0] = cos_theta * (P_c1[0] - x) + sin_theta * (P_c1[1] - y);
//         P_psd1[1] = -sin_theta * (P_c1[0] - x) + cos_theta * (P_c1[1] - y);
//         P_psd1[2] = P_c1[2];

//         // PSD1投影
//         T u1 = T(K1.at<double>(0,0)) * P_psd1[0] / P_psd1[2] + T(K1.at<double>(0,2));
//         T v1 = T(K1.at<double>(1,1)) * P_psd1[1] / P_psd1[2] + T(K1.at<double>(1,2));
//         residual[0] = T(Ppsd1.x) - u1;
//         residual[1] = T(Ppsd1.y) - v1;

//         // PSD2坐标系下光源位置
//         T P_psd2[3];
//         P_psd2[0] = Ri.at<double>(0,0) * P_psd1[0] + Ri.at<double>(0,1) * P_psd1[1] + 
//                     Ri.at<double>(0,2) * P_psd1[2] + Ti.at<double>(0);
//         P_psd2[1] = Ri.at<double>(1,0) * P_psd1[0] + Ri.at<double>(1,1) * P_psd1[1] + 
//                     Ri.at<double>(1,2) * P_psd1[2] + Ti.at<double>(1);
//         P_psd2[2] = Ri.at<double>(2,0) * P_psd1[0] + Ri.at<double>(2,1) * P_psd1[1] + 
//                     Ri.at<double>(2,2) * P_psd1[2] + Ti.at<double>(2);

//         // PSD2投影
//         T u2 = K2.at<double>(0,0) * P_psd2[0] / P_psd2[2] + K2.at<double>(0,2);
//         T v2 = K2.at<double>(1,1) * P_psd2[1] / P_psd2[2] + K2.at<double>(1,2);
//         residual[2] = T(Ppsd2.x) - u2;
//         residual[3] = T(Ppsd2.y) - v2;

//         return true;
//     }

//     static ceres::CostFunction* Create(cv::Point2f u1v1,cv::Point2f u2v2,cv::Point3f xyz) {
//         return new ceres::AutoDiffCostFunction<DualPSDCeres, 4, 3>(
//             new DualPSDCeres(u1v1,u2v2,xyz));//4代表残差的个数，3代表待优化量的维数
//     }

//     const cv::Point2f Ppsd1u;
//     const cv::Point2f Ppsd2;
//     const cv::Point3f Pw;
// };
struct testThread::DualPSDCeres
{
    // _uv是psd平面上2维坐标，_xyz是LED的世界坐标
    DualPSDCeres ( cv::Point2f u1v1, cv::Point2f u2v2, cv::Point3f xyz) :_u1v1(u1v1),_u2v2(u2v2),_xyz(xyz){}
    // 残差的计算
    template <typename T>
    bool operator() (
			const T* const pose,
            T* residual ) const     // 残差
    {
        //首先根据PSD的外参将LED灯的世界坐标系转换到PSD坐标系并归一化
        //R_euroc[0,1,2] are the angle-axis rotation
        T tmp[3];
        T P1[3]; //PSD1坐标系下LED坐标

        tmp[0] = T(_xyz.x)-pose[0]-T(120);
        tmp[1] = T(_xyz.y)-pose[1]+T(120);//LED世界坐标减PSD平移量（公式最右括号内容
        tmp[2] = T(_xyz.z); 

        T R_euroct[3];
        R_euroct[0] = T(R_euroc[0]);
        R_euroct[1] = T(R_euroc[1]);
        R_euroct[2] = T(R_euroc[2]);

        ceres::AngleAxisRotatePoint(R_euroct, tmp, P1);//括号内三个量分别为：旋转向量，待旋转点， 旋转后的点
        T x1 = P1[0]/P1[2]; 
        T y1 = P1[1]/P1[2]; //归一化坐标

        T u1= x1*K1.at<double>(0,0)+K1.at<double>(0,2);
        T v1= y1*K1.at<double>(1,1)+K1.at<double>(1,2); //PSD1理论光斑坐标

        residual[0] = T(_u1v1.x)-u1;
        residual[1] = T(_u1v1.y)-v1; //PSD1残差

        T P2[3]; //PSD2坐标系下LED坐标
        T temp[3];
        T Ri[3];
        ceres::AngleAxisRotatePoint(Ri, P1, temp);//括号内三个量分别为：旋转向量，待旋转点， 旋转后的点
        P2[0] = temp[0] + Ti[0];
        P2[1] = temp[1] + Ti[1];
        P2[2] = temp[2] + Ti[2];    

        // temp[0] = P1[0] + Ti[0];
        // temp[1] = P1[1] + Ti[1];
        // temp[2] = P1[2] + Ti[2];
        // T Ri[3];
        // ceres::AngleAxisRotatePoint(Ri, temp, P2);//括号内三个量分别为：旋转向量，待旋转点， 旋转后的点


        T x2 = P2[0]/P2[2];
        T y2 = P2[1]/P2[2]; //归一化坐标

        T u2= x2*K2.at<double>(0,0)+K2.at<double>(0,2);
        T v2= y2*K2.at<double>(1,1)+K2.at<double>(1,2); //PSD2理论光斑坐标

        residual[2] = T(_u2v2.x)-u2;
        residual[3] = T(_u2v2.y)-v2; //PSD2残差

        return true;
    }
            static ceres::CostFunction* Create(cv::Point2f u1v1, cv::Point2f u2v2, cv::Point3f xyz) {
            //第一个4代表残差个数，
            return (new ceres::AutoDiffCostFunction<DualPSDCeres,4,2>(
                    new DualPSDCeres(u1v1,u2v2,xyz)));
        }
    const cv::Point2f _u1v1;
    const cv::Point2f _u2v2;
    const cv::Point3f _xyz;

};
void* testThread::read_serial(void* arg) 
{
    testThread* pool = static_cast<testThread*>(arg);
    ROS_INFO("Starting read_serial thread for dual PSD");

    // 串口配置
    serial::Serial sp;
    serial::Timeout to = serial::Timeout::simpleTimeout(100);
    sp.setPort("/dev/ttyUSB1");
    sp.setBaudrate(57600);
    sp.setTimeout(to);

    // 打开串口
    try { sp.open(); }
    catch (serial::IOException& e) {
        ROS_ERROR("Unable to open /dev/ttyUSB0: %s", e.what());
        pool->shutdown = true;
        pthread_mutex_lock(&pool->m_mutex);
        pthread_cond_broadcast(&pool->m_cond);
        pthread_mutex_unlock(&pool->m_mutex);
        return nullptr;
    }
    if (!sp.isOpen()) {
        ROS_ERROR("Failed to open /dev/ttyUSB0");
        pool->shutdown = true;
        pthread_mutex_lock(&pool->m_mutex);
        pthread_cond_broadcast(&pool->m_cond);
        pthread_mutex_unlock(&pool->m_mutex);
        return nullptr;
    }
    ROS_INFO("/dev/ttyUSB0 opened successfully");

    // 主循环
    ros::Rate loop_rate1(25);
    uint8_t buffer[512];
    while (ros::ok() && !pool->shutdown) {
        pthread_mutex_lock(&pool->m_mutex);
        size_t n = sp.available();
        if (n >= 11) { // 确保至少一包双PSD数据
            n = sp.read(buffer, std::min(n, size_t(512)));
            for (size_t i = 0; i < n; i++) {
                pool->que.push(buffer[i]);
            }
            // ROS_INFO("Read %zu bytes, queue size: %zu", n, pool->que.size());
            pthread_cond_signal(&pool->m_cond);
        }
        pthread_mutex_unlock(&pool->m_mutex);
        loop_rate1.sleep();
    }

    // 清理
    ROS_INFO("Exiting read_serial loop");
    pthread_mutex_lock(&pool->m_mutex);
    pool->shutdown = true;
    pthread_cond_broadcast(&pool->m_cond);
    pthread_mutex_unlock(&pool->m_mutex);
    sp.close();
    return nullptr;
}
void* testThread::dataProcess(void* arg) {
    testThread* pool = static_cast<testThread*>(arg);
    ros::Rate loop_rate2(50);
    // std::ofstream fout("/path/to/psd_data.csv", std::ios::app);
    // if (!fout.is_open()) {
    //     ROS_ERROR("Failed to open psd_data.csv");
    //     pool->shutdown = true;
    //     return nullptr;
    // }
    // fout << "x1,y1,x2,y2,x,y,theta\n";

    // while (ros::ok() && !pool->shutdown) {
    //     pthread_mutex_lock(&pool->m_mutex);
    //     while (pool->que.size() < 10 && !pool->shutdown) {  
    //         pthread_cond_wait(&pool->m_cond, &pool->m_mutex);  
    //     }
    //     if (pool->shutdown) {
    //         pthread_mutex_unlock(&pool->m_mutex);
    //         // fout.close();
    //         return nullptr;
    //     }
    while (ros::ok()) {
        pthread_mutex_lock(&pool->m_mutex);
        while (pool->que.size() < 11 && !pool->shutdown) { // 修改：11字节
            pthread_cond_wait(&pool->m_cond, &pool->m_mutex);
        }
        if (pool->shutdown) {
            pthread_mutex_unlock(&pool->m_mutex);
            pool->ExitProcessThread();
            return nullptr;
        }

        uint8_t tmp = pool->que.front(); pool->que.pop();
        if (tmp == 0x42 && pool->que.front() == 0x42) {
            pool->que.pop(); // 移除第二个0x42

            // 解析PSD1坐标 (4字节)
            tmp = pool->que.front(); pool->que.pop();
            uint16_t X1 = (pool->que.front() << 8) | tmp; pool->que.pop();
            double PositionX1 = ((double)X1 - 30000) / 6000;
            tmp = pool->que.front(); pool->que.pop();
            uint16_t Y1 = (pool->que.front() << 8) | tmp; pool->que.pop();
            double PositionY1 = ((double)Y1 - 30000) / 6000;

            // 解析PSD2坐标 (4字节)
            tmp = pool->que.front(); pool->que.pop();
            uint16_t X2 = (pool->que.front() << 8) | tmp; pool->que.pop();
            double PositionX2 = ((double)X2 - 30000) / 6000;
            tmp = pool->que.front(); pool->que.pop();
            uint16_t Y2 = (pool->que.front() << 8) | tmp; pool->que.pop();
            double PositionY2 = ((double)Y2 - 30000) / 6000;

            // 解析max_freq_id (1字节)
            uint8_t current_freq_id = pool->que.front(); pool->que.pop();

            // 验证坐标范围
            if (PositionX1 >= -5 && PositionX1 <= 5 && PositionY1 >= -5 && PositionY1 <= 5 &&
                PositionX2 >= -5 && PositionX2 <= 5 && PositionY2 >= -5 && PositionY2 <= 5 &&
                PositionX1 != 0 && PositionX2 != 0 && PositionY1 != 0 && PositionY2 != 0 ) {
                cv::Point2f p1(PositionX1, PositionY1);
                cv::Point2f p2(PositionX2, PositionY2);
                pool->ptsReal_2d_1.push_back(p1);
                pool->ptsReal_2d_2.push_back(p2);
                ROS_INFO("Dual PSD: PSD1(%.3f, %.3f), PSD2(%.3f, %.3f), FreqID=%d", 
                         PositionX1, PositionY1, PositionX2, PositionY2, current_freq_id);

                // 根据current_freq_id选择LED坐标
                if (current_freq_id > 0 && current_freq_id <= 4) { // 有效频率ID
                    cv::Point3f led_pos = getLedWorldPos(current_freq_id);
                    if (led_pos != cv::Point3f(0.0f, 0.0f, 0.0f)) {
                        ceres::Problem problem;
                        ceres::CostFunction* cost_function = 
                            DualPSDCeres::Create(p1, p2, led_pos); // 使用cv::Point3f
                        problem.AddResidualBlock(cost_function, nullptr, pose);
                        ceres::Solver::Options options;
                        options.linear_solver_type = ceres::DENSE_SCHUR;
                        options.minimizer_progress_to_stdout = false;
                        ceres::Solver::Summary summary;
                        ceres::Solve(options, &problem, &summary);

                        if (pose[0] > -30000 && pose[0] < 30000 &&
                            pose[1] > -30000 && pose[1] < 30000) {
                            geometry_msgs::PointStamped DPSD_msg;
                            DPSD_msg.header.stamp = ros::Time::now();
                            DPSD_msg.point.x = pose[0]/1000; //毫米
                            DPSD_msg.point.y = pose[1]/1000;
                            // DPSD_msg.point.x = pose[0]/1000; //米，运行融合算法需要切换为米为单位
                            // DPSD_msg.point.y = pose[1]/1000;
                            DPSD_msg.point.z = 0;

                            if (pool->pub) {
                                pool->pub.publish(DPSD_msg);
                            }
                            ROS_INFO("Robot Pose: (%.3f, %.3f), LED: (%.3f, %.3f, %.3f), FreqID=%d", 
                                     pose[0], pose[1], led_pos.x, led_pos.y, led_pos.z, current_freq_id);
                        } else {
                            ROS_WARN("Invalid pose: (%.3f, %.3f)", pose[0], pose[1]);
                        }
                    } else {
                        ROS_WARN("Invalid freq_id: %d", current_freq_id);
                    }
                } else {
                    ROS_WARN("No valid signal (freq_id=%d), skipping PSD constraint", current_freq_id);
                }
            } else {
                ROS_ERROR("Invalid PSD coordinates: PSD1(%.3f, %.3f), PSD2(%.3f, %.3f)", 
                          PositionX1, PositionY1, PositionX2, PositionY2);
            }
        } else {
            ROS_WARN("Invalid packet header: %x", tmp);
        }
        pthread_mutex_unlock(&pool->m_mutex);
        loop_rate2.sleep();
    }
    return nullptr;
}
// void* testThread::solvePosition(void* arg)  //暂时用不到
// {
//     testThread* pool = static_cast<testThread*> (arg);
//     while(1){
//         pthread_mutex_lock(&pool->m_mutex);
//         while(ptsPiexl_2d.size()<4 && !pool->shutdown){
//             ptsPiexl_2d.clear();
//             pthread_cond_wait(&pool->m_cond_pnp,&pool->m_mutex);
//         }
//         if(pool->shutdown){//串口关闭，退出程序
//             pthread_mutex_unlock(&pool->m_mutex);
//             pool->ExitPnpThread();
//             return nullptr;
//         }
//         ROS_INFO_STREAM("start pnp:");
//         cv::Mat r, t;
//         cv::solvePnP(pool->pts_3d, ptsPiexl_2d, K_piexl, cv::Mat(), r, t, 0);
//         cv::Mat R_1, R;
//         cv::Mat t_1;
//         cv::Rodrigues(r, R);
//         cv::invert(R, R_1, 0);
//         t_1 = -(R_1 * t);
//         Eigen::Matrix3f eigenRotation;        
//         cv::cv2eigen(R_1,eigenRotation);
//         Eigen::Quaternionf quater(eigenRotation);
//         // pool->f.open("/home/robot/catkin_PSDPub/src/data.txt",std::ios::out|std::ios::app);
//         // pool->f<<ros::Time::now()<<" "<<t_1.at<double>(0,0) <<" "<< t_1.at<double>(1,0)<<" "<<  t_1.at<double>(2,0) <<" "<< 
//         //                                 quater.x()<<" "<< quater.y()<<" "<< quater.z()<<" "<< quater.w()<<std::endl;
//         // pool->f.close();         
//         ptsPiexl_2d.clear();
//         pthread_mutex_unlock(&pool->m_mutex);
//         std::cout << " R = " << std::endl << R << std::endl;
//         std::cout << " t = " << std::endl << t << std::endl; 
//     }
//     return nullptr;
// }
void testThread::ExitReadthread()
{
    pthread_t tid = pthread_self();
    if(readID == tid){
        readID = 0;
        std::cout<<"pthread exit read = "<<std::to_string(pthread_self())<<std::endl;
    }
    pthread_exit(NULL);
    return ;
}
void testThread::ExitPnpThread()
{
    pthread_t tid = pthread_self();
    if(pnpID == tid){
        pnpID = 0;
        std::cout<<"pthread exit pnp = "<<std::to_string(pthread_self())<<std::endl;
    }
    pthread_exit(NULL);
    return ;
}
void testThread::ExitProcessThread()
{
    pthread_t tid = pthread_self();
    for(int i = 0; i < NUM; i++){
        if(threadIDs[i] == tid){
            threadIDs[i] = 0;
            std::cout<<"pthread exit = "<<std::to_string(pthread_self())<<std::endl;
        }
    }

    pthread_exit(NULL);
    return ;
}
// void testThread::cam2pixel(const float px,const float py, const cv::Mat &K)
// {
//     float u = px/dx+K_piexl.at<float>(0, 2);
//     float v = py/dy+K_piexl.at<float>(1, 2);

//     Position2d.x = u;
//     Position2d.y = v;
//     return ;
// }
// void testThread::Matrix2Quaternion(const cv::Mat &matrix)
// {
// 		float a[4][4] = {0};
// 		for(int i=0;i<4;i++)
// 			for(int j=0;j<4;j++)
// 			a[i][j]=matrix.at<float>(i,j);

// 		float trace = a[0][0] + a[1][1] + a[2][2]; 
// 		if( trace > 0 ) {
// 			// I changed M_EPSILON to 0
// 			float s = 0.5f / sqrtf(trace+ 1.0f);
// 			qw = 0.25f / s;
// 			qx = ( a[2][1] - a[1][2] ) * s;
// 			qy = ( a[0][2] - a[2][0] ) * s;
// 			qz = ( a[1][0] - a[0][1] ) * s;
// 		} else {
// 			if ( a[0][0] > a[1][1] && a[0][0] > a[2][2] ) {
// 			float s = 2.0f * sqrtf( 1.0f + a[0][0] - a[1][1] - a[2][2]);
// 			qw = (a[2][1] - a[1][2] ) / s;
// 			qx = 0.25f * s;
// 			qy = (a[0][1] + a[1][0] ) / s;
// 			qz = (a[0][2] + a[2][0] ) / s;
// 			} else if (a[1][1] > a[2][2]) {
// 			float s = 2.0f * sqrtf( 1.0f + a[1][1] - a[0][0] - a[2][2]);
// 			qw = (a[0][2] - a[2][0] ) / s;
// 			qx = (a[0][1] + a[1][0] ) / s;
// 			qy = 0.25f * s;
// 			qz = (a[1][2] + a[2][1] ) / s;
// 			} else {
// 			float s = 2.0f * sqrtf( 1.0f + a[2][2] - a[0][0] - a[1][1] );
// 			qw = (a[1][0] - a[0][1] ) / s;
// 			qx = (a[0][2] + a[2][0] ) / s;
// 			qy = (a[1][2] + a[2][1] ) / s;
// 			qz = 0.25f * s;
// 			}    
// 		}
//         return ;
// }