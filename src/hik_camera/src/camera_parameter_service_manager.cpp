#include "camera_parameter_service_manager.h"

CameraParameterServiceManager::CameraParameterServiceManager(ros::NodeHandle* nodeHandle, HikCamera* camera)
    : nodeHandle_(nodeHandle), camera_(camera)
{
    if (nodeHandle_ == nullptr) {
        throw std::invalid_argument("NodeHandle pointer cannot be null");
    }
    
    if (camera_ == nullptr) {
        throw std::invalid_argument("Camera pointer cannot be null");
    }
    
    ROS_INFO("Initializing Camera Parameter Service Manager...");
    
    // 初始化所有服务
    initializeServices();
    
    ROS_INFO("Camera Parameter Service Manager initialized successfully");
}

CameraParameterServiceManager::~CameraParameterServiceManager()
{
    ROS_INFO("Camera Parameter Service Manager destroyed");
}

void CameraParameterServiceManager::initializeServices()
{
    // 创建所有参数服务
    get_float_value_service_ = nodeHandle_->advertiseService(
        "get_float_value",
        &CameraParameterServiceManager::handleGetFloatValue, this);

    set_float_value_service_ = nodeHandle_->advertiseService(
        "set_float_value",
        &CameraParameterServiceManager::handleSetFloatValue, this);

    get_string_value_service_ = nodeHandle_->advertiseService(
        "get_string_value",
        &CameraParameterServiceManager::handleGetStringValue, this);

    set_string_value_service_ = nodeHandle_->advertiseService(
        "set_string_value",
        &CameraParameterServiceManager::handleSetStringValue, this);

    execute_command_service_ = nodeHandle_->advertiseService(
        "execute_command",
        &CameraParameterServiceManager::handleExecuteCommand, this);

    get_enum_value_service_ = nodeHandle_->advertiseService(
        "get_enum_value",
        &CameraParameterServiceManager::handleGetEnumValue, this);

    set_enum_value_service_ = nodeHandle_->advertiseService(
        "set_enum_value",
        &CameraParameterServiceManager::handleSetEnumValue, this);

    get_integer_value_service_ = nodeHandle_->advertiseService(
        "get_integer_value",
        &CameraParameterServiceManager::handleGetIntegerValue, this);

    set_integer_value_service_ = nodeHandle_->advertiseService(
        "set_integer_value",
        &CameraParameterServiceManager::handleSetIntegerValue, this);

    get_bool_value_service_ = nodeHandle_->advertiseService(
        "get_bool_value",
        &CameraParameterServiceManager::handleGetBoolValue, this);

    set_bool_value_service_ = nodeHandle_->advertiseService(
        "set_bool_value",
        &CameraParameterServiceManager::handleSetBoolValue, this);
}

// GetFloatValue服务的实现
bool CameraParameterServiceManager::handleGetFloatValue(
    hik_camera::GetFloatValue::Request& request,
    hik_camera::GetFloatValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true; // 服务回调函数返回值通常表示处理是否成功
    }

    ROS_INFO("handleGetFloatValue: recv Get [%s] command", request.str_key.c_str());
    
    // 使用通用接口获取浮点型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_FLOAT;
    
    int nRet = camera_->getCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.value = param.value.floatValue;
        response.success = true;
        response.message = "Get float value successfully";
        ROS_INFO("Get [%s] value: %f", 
                   request.str_key.c_str(), param.value.floatValue);
    } else {
        response.success = false;
        response.message = "Failed to get float value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to get [%s] float value, error: 0x%x", 
                    request.str_key.c_str(), nRet);
    }
    return true;
}

// SetFloatValue服务的实现
bool CameraParameterServiceManager::handleSetFloatValue(
    hik_camera::SetFloatValue::Request& request,
    hik_camera::SetFloatValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true;
    }

    ROS_INFO("handleSetFloatValue: recv Set [%s] to %f command", 
               request.str_key.c_str(), request.value);
    
    // 使用通用接口设置浮点型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_FLOAT;
    param.value.floatValue = request.value;
    
    int nRet = camera_->setCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.success = true;
        response.message = "Set float value successfully";
        ROS_INFO("Set [%s] to %f successfully", 
                   request.str_key.c_str(), request.value);
    } else {
        response.success = false;
        response.message = "Failed to set float value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to set [%s] to %f, error: 0x%x", 
                    request.str_key.c_str(), request.value, nRet);
    }
    return true;
}

// GetStringValue服务的实现
bool CameraParameterServiceManager::handleGetStringValue(
    hik_camera::GetStringValue::Request& request,
    hik_camera::GetStringValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true;
    }

    ROS_INFO("handleGetStringValue: recv Get [%s] command", request.str_key.c_str());
    
    // 使用通用接口获取字符串型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_STRING;
    
    int nRet = camera_->getCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.value = std::string(param.value.szStringValue);
        response.success = true;
        response.message = "Get string value successfully";
        ROS_INFO("Get [%s] value: %s", 
                   request.str_key.c_str(), param.value.szStringValue);
    } else {
        response.success = false;
        response.message = "Failed to get string value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to get [%s] string value, error: 0x%x", 
                    request.str_key.c_str(), nRet);
    }
    return true;
}

// SetStringValue服务的实现
bool CameraParameterServiceManager::handleSetStringValue(
    hik_camera::SetStringValue::Request& request,
    hik_camera::SetStringValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true;
    }

    if (request.value.empty()) {
        response.success = false;
        response.message = "Parameter value is empty";
        return true;
    }

    ROS_INFO("handleSetStringValue: recv Set [%s] to %s command", 
               request.str_key.c_str(), request.value.c_str());
    
    // 使用通用接口设置字符串型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_STRING;
    strncpy(param.value.szStringValue, request.value.c_str(), sizeof(param.value.szStringValue) - 1);
    param.value.szStringValue[sizeof(param.value.szStringValue) - 1] = '\0';
    
    int nRet = camera_->setCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.success = true;
        response.message = "Set string value successfully";
        ROS_INFO("Set [%s] to %s successfully", 
                   request.str_key.c_str(), request.value.c_str());
    } else {
        response.success = false;
        response.message = "Failed to set string value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to set [%s] to %s, error: 0x%x", 
                    request.str_key.c_str(), request.value.c_str(), nRet);
    }
    return true;
}

// ExecuteCommand服务的实现
bool CameraParameterServiceManager::handleExecuteCommand(
    hik_camera::ExecuteCommand::Request& request,
    hik_camera::ExecuteCommand::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Command key is empty";
        return true;
    }

    ROS_INFO("handleExecuteCommand: recv Execute [%s] command", request.str_key.c_str());
        
    // 使用通用接口设置字符串型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_COMMAND;


    int nRet = camera_->setCameraParameter(request.str_key.c_str(), &param);
    if (MV_OK == nRet) {
        response.success = true;
        response.message = "execute command  successfully";
        ROS_INFO("execute command [%s] successfully", 
                   request.str_key.c_str());
    } else {
        response.success = false;
        response.message = "execute command, error: " + std::to_string(nRet);
        ROS_ERROR("Failed execute command [%s], error: 0x%x", 
                    request.str_key.c_str(), nRet);
    }
    return true;
}

// GetEnumValue服务的实现
bool CameraParameterServiceManager::handleGetEnumValue(
    hik_camera::GetEnumValue::Request& request,
    hik_camera::GetEnumValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true;
    }

    ROS_INFO("handleGetEnumValue: recv Get [%s] command", request.str_key.c_str());
    
    // 使用通用接口获取枚举型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_ENUM;
    
    int nRet = camera_->getCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.value = param.value.intValue;  // 枚举值存储在intValue中
        response.str_value = std::string(param.value.szStringValue);  // 字符串表示
        response.success = true;
        response.message = "Get enum value successfully";
        ROS_INFO("Get [%s] value: %lld, string: %s", 
                   request.str_key.c_str(), param.value.intValue, param.value.szStringValue);
    } else {
        response.success = false;
        response.message = "Failed to get enum value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to get [%s] enum value, error: 0x%x", 
                    request.str_key.c_str(), nRet);
    }
    return true;
}

// SetEnumValue服务的实现
bool CameraParameterServiceManager::handleSetEnumValue(
    hik_camera::SetEnumValue::Request& request,
    hik_camera::SetEnumValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true;
    }

    if (request.strvalue.empty()) {
        response.success = false;
        response.message = "Parameter value is empty";
        return true;
    }

    ROS_INFO("handleSetEnumValue: recv Set [%s] to %s command", 
               request.str_key.c_str(), request.strvalue.c_str());
    
    // 使用通用接口设置枚举型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_ENUM;
    strncpy(param.value.szStringValue, request.strvalue.c_str(), sizeof(param.value.szStringValue) - 1);
    param.value.szStringValue[sizeof(param.value.szStringValue) - 1] = '\0';
    
    int nRet = camera_->setCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.success = true;
        response.message = "Set enum value successfully";
        ROS_INFO("Set [%s] to %s successfully", 
                   request.str_key.c_str(), request.strvalue.c_str());
    } else {
        response.success = false;
        response.message = "Failed to set enum value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to set [%s] to %s, error: 0x%x", 
                    request.str_key.c_str(), request.strvalue.c_str(), nRet);
    }
    return true;
}

// GetIntegerValue服务的实现
bool CameraParameterServiceManager::handleGetIntegerValue(
    hik_camera::GetIntegerValue::Request& request,
    hik_camera::GetIntegerValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true;
    }

    ROS_INFO("handleGetIntegerValue: recv Get [%s] command", request.str_key.c_str());
    
    // 使用通用接口获取整型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_INT;
    
    int nRet = camera_->getCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.value = param.value.intValue;
        response.success = true;
        response.message = "Get integer value successfully";
        ROS_INFO("Get [%s] value: %lld", 
                   request.str_key.c_str(), param.value.intValue);
    } else {
        response.success = false;
        response.message = "Failed to get integer value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to get [%s] integer value, error: 0x%x", 
                    request.str_key.c_str(), nRet);
    }
    return true;
}

// SetIntegerValue服务的实现
bool CameraParameterServiceManager::handleSetIntegerValue(
    hik_camera::SetIntegerValue::Request& request,
    hik_camera::SetIntegerValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true;
    }

    ROS_INFO("handleSetIntegerValue: recv Set [%s] to %lld command", 
               request.str_key.c_str(), (long long)request.value);
    
    // 使用通用接口设置整型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_INT;
    param.value.intValue = request.value;
    
    int nRet = camera_->setCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.success = true;
        response.message = "Set integer value successfully";
        ROS_INFO("Set [%s] to %lld successfully", 
                   request.str_key.c_str(), (long long)request.value);
    } else {
        response.success = false;
        response.message = "Failed to set integer value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to set [%s] to %lld, error: 0x%x", 
                    request.str_key.c_str(), (long long)request.value, nRet);
    }
    return true;
}

// GetBoolValue服务的实现
bool CameraParameterServiceManager::handleGetBoolValue(
    hik_camera::GetBoolValue::Request& request,
    hik_camera::GetBoolValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true;
    }

    ROS_INFO("handleGetBoolValue: recv Get [%s] command", request.str_key.c_str());
    
    // 使用通用接口获取布尔型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_BOOL;
    
    int nRet = camera_->getCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.value = param.value.boolValue;
        response.success = true;
        response.message = "Get bool value successfully";
        ROS_INFO("Get [%s] value: %s", 
                   request.str_key.c_str(), param.value.boolValue ? "true" : "false");
    } else {
        response.success = false;
        response.message = "Failed to get bool value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to get [%s] bool value, error: 0x%x", 
                    request.str_key.c_str(), nRet);
    }
    return true;
}

// SetBoolValue服务的实现
bool CameraParameterServiceManager::handleSetBoolValue(
    hik_camera::SetBoolValue::Request& request,
    hik_camera::SetBoolValue::Response& response)
{
    if (request.str_key.empty()) {
        response.success = false;
        response.message = "Parameter key is empty";
        return true;
    }

    ROS_INFO("handleSetBoolValue: recv Set [%s] to %s command", 
               request.str_key.c_str(), request.value ? "true" : "false");
    
    // 使用通用接口设置布尔型参数值
    HIK_CAMERA_NODE_Param param;
    param.type = HIK_CAMERA_NODE_BOOL;
    param.value.boolValue = request.value;
    
    int nRet = camera_->setCameraParameter(request.str_key.c_str(), &param);
    
    if (MV_OK == nRet) {
        response.success = true;
        response.message = "Set bool value successfully";
        ROS_INFO("Set [%s] to %s successfully", 
                   request.str_key.c_str(), request.value ? "true" : "false");
    } else {
        response.success = false;
        response.message = "Failed to set bool value, error: " + std::to_string(nRet);
        ROS_ERROR("Failed to set [%s] to %s, error: 0x%x", 
                    request.str_key.c_str(), request.value ? "true" : "false", nRet);
    }
    return true;
}
