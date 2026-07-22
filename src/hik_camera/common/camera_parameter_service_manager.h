#ifndef MVCC_CAMERA_PARAMETER_SERVICE_MANAGER_H
#define MVCC_CAMERA_PARAMETER_SERVICE_MANAGER_H

#include "ros/ros.h"
#include "hik_camera.h"

// 包含所有服务类型
#include "hik_camera/GetFloatValue.h"
#include "hik_camera/SetFloatValue.h"
#include "hik_camera/GetStringValue.h"
#include "hik_camera/SetStringValue.h"
#include "hik_camera/ExecuteCommand.h"
#include "hik_camera/GetEnumValue.h"
#include "hik_camera/SetEnumValue.h"
#include "hik_camera/GetIntegerValue.h"
#include "hik_camera/SetIntegerValue.h"
#include "hik_camera/GetBoolValue.h"
#include "hik_camera/SetBoolValue.h"

using namespace std;

/**
 * @brief 相机参数服务管理器类
 * 
 * 该类负责管理所有相机参数相关的ROS1服务，包括：
 * - 浮点型参数的读写服务
 * - 字符串型参数的读写服务
 * - 整型参数的读写服务
 * - 布尔型参数的读写服务
 * - 枚举型参数的读写服务
 * - 命令执行服务
 */
class CameraParameterServiceManager
{
public:
    /**
     * @brief 构造函数
     * @param nodeHandle ROS1节点句柄
     * @param camera 海康相机对象指针
     */
    CameraParameterServiceManager(ros::NodeHandle* nodeHandle, HikCamera* camera);
    
    /**
     * @brief 析构函数
     */
    ~CameraParameterServiceManager();

private:
    // 服务回调函数声明
    bool handleGetFloatValue(
        hik_camera::GetFloatValue::Request& request,
        hik_camera::GetFloatValue::Response& response);
    
    bool handleSetFloatValue(
        hik_camera::SetFloatValue::Request& request,
        hik_camera::SetFloatValue::Response& response);

    bool handleGetStringValue(
        hik_camera::GetStringValue::Request& request,
        hik_camera::GetStringValue::Response& response);
    
    bool handleSetStringValue(
        hik_camera::SetStringValue::Request& request,
        hik_camera::SetStringValue::Response& response);

    bool handleExecuteCommand(
        hik_camera::ExecuteCommand::Request& request,
        hik_camera::ExecuteCommand::Response& response);

    bool handleGetEnumValue(
        hik_camera::GetEnumValue::Request& request,
        hik_camera::GetEnumValue::Response& response);

    bool handleSetEnumValue(
        hik_camera::SetEnumValue::Request& request,
        hik_camera::SetEnumValue::Response& response);

    bool handleGetIntegerValue(
        hik_camera::GetIntegerValue::Request& request,
        hik_camera::GetIntegerValue::Response& response);

    bool handleSetIntegerValue(
        hik_camera::SetIntegerValue::Request& request,
        hik_camera::SetIntegerValue::Response& response);

    bool handleGetBoolValue(
        hik_camera::GetBoolValue::Request& request,
        hik_camera::GetBoolValue::Response& response);

    bool handleSetBoolValue(
        hik_camera::SetBoolValue::Request& request,
        hik_camera::SetBoolValue::Response& response);

    /**
     * @brief 初始化所有服务
     */
    void initializeServices();

private:
    ros::NodeHandle* nodeHandle_;                    ///< ROS1节点句柄
    HikCamera* camera_;                      ///< 海康相机对象指针
    
    // 服务成员变量
    ros::ServiceServer get_float_value_service_;
    ros::ServiceServer set_float_value_service_;
    ros::ServiceServer get_string_value_service_;
    ros::ServiceServer set_string_value_service_;
    ros::ServiceServer execute_command_service_;
    ros::ServiceServer get_enum_value_service_;
    ros::ServiceServer set_enum_value_service_;
    ros::ServiceServer get_integer_value_service_;
    ros::ServiceServer set_integer_value_service_;
    ros::ServiceServer get_bool_value_service_;
    ros::ServiceServer set_bool_value_service_;
};

#endif // MVCC_CAMERA_PARAMETER_SERVICE_MANAGER_H
