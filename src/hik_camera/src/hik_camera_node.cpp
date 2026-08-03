#include "hik_camera.h"
#include "camera_parameter_service_manager.h"

// ROS1相关头文件
#include <ros/ros.h>
#include "sensor_msgs/Image.h"
#include "sensor_msgs/CameraInfo.h"
#include "sensor_msgs/image_encodings.h"
#include "std_msgs/Header.h"
#include <XmlRpcValue.h>
#include <algorithm>
#include <cstring>
#include <limits>
#include <sstream>
#include <stdexcept>

// 自定义消息头文件
#include "hik_camera/FrameInfo.h"

using namespace std;

// 前向声明
class HikCamera;
class CameraParameterServiceManager;

class HikCameraNode
{
public:
    HikCameraNode() : nh_(), pnh_("~"), camera_(), seq_(0)
    {
        pnh_.param<std::string>("serial_number", serial_number_, "");
        pnh_.param<std::string>("device_ip", device_ip_, "");
        pnh_.param<std::string>("host_ip", host_ip_, "");
        pnh_.param<std::string>("frame_id", frame_id_, "camera_optical_frame");
        pnh_.param<std::string>("resolution", resolution_, "current");

        ROS_INFO("Starting HIKROBOT camera driver");
        int nRet;
        if (!device_ip_.empty() || !host_ip_.empty())
        {
            if (device_ip_.empty() || host_ip_.empty())
            {
                throw std::runtime_error(
                    "both ~device_ip and ~host_ip are required for direct GigE connection");
            }

            ROS_INFO("Opening GigE camera directly: device IP [%s], host IP [%s]",
                     device_ip_.c_str(), host_ip_.c_str());
            nRet = camera_.open(serial_number_.empty() ? nullptr : serial_number_.c_str(),
                                device_ip_.c_str(), host_ip_.c_str());
        }
        else if (serial_number_.empty())
        {
            ROS_INFO("No serial number specified; opening the first detected camera");
            nRet = camera_.open();
        }
        else
        {
            ROS_INFO("Opening camera with serial number [%s]", serial_number_.c_str());
            nRet = camera_.open(serial_number_.c_str());
        }

        if (nRet != MV_OK)
        {
            ROS_ERROR("Unable to open camera (MVS error %#x)", nRet);
            throw std::runtime_error("camera connection failed");
        }

        configureCamera();
        configureResolution();

        image_pub_ = nh_.advertise<sensor_msgs::Image>("image_raw", 4);
        info_pub_ = nh_.advertise<sensor_msgs::CameraInfo>("camera_info", 4);
        frame_info_pub_ = nh_.advertise<hik_camera::FrameInfo>("frame_info", 4);

        // 方式1: 注册经过处理后的图像  (接口上报的相机图像已经经过解码和格式转换)
        nRet = camera_.registerProcessedImageCallback(HikCameraNode::onNewProcessedFrameReport, this);
        if (nRet != MV_OK)
        {
            throw std::runtime_error("failed to register image callback");
        }

        // 方式2： 注册相机输出的图像，（图像没有经过处理， 应用层根据需要进行处理后发布)
       // camera_.registerImageCallback(HikCameraNode::onNewFrameReport, this);

        // 创建相机参数服务管理器
        try {
            parameter_service_manager_ = std::make_unique<CameraParameterServiceManager>(&nh_, &camera_);
        } catch (const std::exception& e) {
            ROS_ERROR("Failed to create parameter service manager: %s", e.what());
            camera_.close();
            throw;
        }

        nRet = camera_.start();
        if (nRet != MV_OK)
        {
            ROS_ERROR("Unable to start image acquisition (MVS error %#x)", nRet);
            camera_.close();
            throw std::runtime_error("camera acquisition failed");
        }
        ROS_INFO("Camera is streaming: image_raw, camera_info, frame_info");
    }

    ~HikCameraNode()
    {
        camera_.stop();
        camera_.close();
        ROS_INFO("[Publisher] Camera stopped and closed.");
    }


public:

    // 注册处理过的图像
    static void onNewProcessedFrameReport(unsigned char * pData, MV_FRAME_OUT_INFO_EX* frame_info, void* pUser)
    {
        if (pUser)
        {
            HikCameraNode* publisher = static_cast<HikCameraNode*>(pUser);
            publisher->onNewProcessedFrameReport(pData, frame_info);
        }
    }

    //注册相机直接输出图像
    static void onNewFrameReport(unsigned char * pData, MV_FRAME_OUT_INFO_EX* frame_info, void* pUser)
    {
        if (pUser)
        {
            HikCameraNode* publisher = static_cast<HikCameraNode*>(pUser);
            publisher->onNewFrameProc(pData, frame_info);
        }
    }

private:
    struct ResolutionPreset
    {
        bool use_camera_maximum;
        int64_t width;
        int64_t height;
    };

    static ResolutionPreset parseResolutionPreset(const std::string& preset)
    {
        if (preset == "full")
        {
            return {true, 0, 0};
        }
        if (preset == "1080p")
        {
            return {false, 1920, 1080};
        }
        if (preset == "720p")
        {
            return {false, 1280, 720};
        }
        if (preset == "vga")
        {
            return {false, 640, 480};
        }

        throw std::runtime_error(
            "unsupported ~resolution [" + preset +
            "]; expected current, full, 1080p, 720p, or vga");
    }

    MVCC_INTVALUE_EX getIntegerNode(const char* name)
    {
        MVCC_INTVALUE_EX value;
        std::memset(&value, 0, sizeof(value));
        const int result = camera_.GetIntValue(name, &value);
        if (result != MV_OK)
        {
            std::ostringstream message;
            message << "could not read camera node [" << name
                    << "] (MVS error 0x" << std::hex << result << ")";
            throw std::runtime_error(message.str());
        }
        return value;
    }

    void setIntegerNode(const char* name, int64_t value)
    {
        const int result = camera_.SetIntValue(name, value);
        if (result != MV_OK)
        {
            std::ostringstream message;
            message << "could not set camera node [" << name << "] to "
                    << std::dec << value << " (MVS error 0x"
                    << std::hex << result << ")";
            throw std::runtime_error(message.str());
        }
    }

    static void validateIntegerNodeValue(const char* name,
                                         int64_t value,
                                         const MVCC_INTVALUE_EX& limits)
    {
        const int64_t minimum = static_cast<int64_t>(limits.nMin);
        const int64_t maximum = static_cast<int64_t>(limits.nMax);
        const int64_t increment = limits.nInc > 0
                                      ? static_cast<int64_t>(limits.nInc)
                                      : 1;
        if (value < minimum || value > maximum ||
            (value - minimum) % increment != 0)
        {
            std::ostringstream message;
            message << "requested " << name << " " << value
                    << " is unsupported; camera range is [" << minimum
                    << ", " << maximum << "] with increment " << increment;
            throw std::runtime_error(message.str());
        }
    }

    static int64_t centeredOffset(int64_t full_size,
                                  int64_t roi_size,
                                  const MVCC_INTVALUE_EX& limits)
    {
        const int64_t minimum = static_cast<int64_t>(limits.nMin);
        const int64_t maximum = static_cast<int64_t>(limits.nMax);
        const int64_t increment = limits.nInc > 0
                                      ? static_cast<int64_t>(limits.nInc)
                                      : 1;
        const int64_t requested = (full_size - roi_size) / 2;
        const int64_t aligned = minimum +
            ((requested - minimum) / increment) * increment;
        return std::max(minimum, std::min(aligned, maximum));
    }

    void configureResolution()
    {
        if (resolution_ == "current")
        {
            ROS_INFO("Resolution preset is [current]; keeping camera/YAML ROI settings");
            return;
        }

        // Parse before writing anything so an invalid preset cannot alter camera state.
        const ResolutionPreset preset = parseResolutionPreset(resolution_);

        // A persisted non-zero offset can prevent Width/Height from being enlarged.
        // Reset the ROI origin first, while acquisition is still stopped.
        const MVCC_INTVALUE_EX offset_x_before = getIntegerNode("OffsetX");
        const MVCC_INTVALUE_EX offset_y_before = getIntegerNode("OffsetY");
        setIntegerNode("OffsetX", static_cast<int64_t>(offset_x_before.nMin));
        setIntegerNode("OffsetY", static_cast<int64_t>(offset_y_before.nMin));

        const MVCC_INTVALUE_EX width_limits = getIntegerNode("Width");
        const MVCC_INTVALUE_EX height_limits = getIntegerNode("Height");
        const int64_t full_width = static_cast<int64_t>(width_limits.nMax);
        const int64_t full_height = static_cast<int64_t>(height_limits.nMax);
        const int64_t width = preset.use_camera_maximum ? full_width : preset.width;
        const int64_t height = preset.use_camera_maximum ? full_height : preset.height;

        validateIntegerNodeValue("Width", width, width_limits);
        validateIntegerNodeValue("Height", height, height_limits);
        setIntegerNode("Width", width);
        setIntegerNode("Height", height);

        // Smaller presets are sensor ROIs. Center them instead of cropping from
        // the upper-left corner, respecting the camera-reported offset increments.
        const MVCC_INTVALUE_EX offset_x_limits = getIntegerNode("OffsetX");
        const MVCC_INTVALUE_EX offset_y_limits = getIntegerNode("OffsetY");
        const int64_t offset_x = centeredOffset(full_width, width, offset_x_limits);
        const int64_t offset_y = centeredOffset(full_height, height, offset_y_limits);
        setIntegerNode("OffsetX", offset_x);
        setIntegerNode("OffsetY", offset_y);

        const MVCC_INTVALUE_EX actual_width = getIntegerNode("Width");
        const MVCC_INTVALUE_EX actual_height = getIntegerNode("Height");
        if (static_cast<int64_t>(actual_width.nCurValue) != width ||
            static_cast<int64_t>(actual_height.nCurValue) != height)
        {
            throw std::runtime_error("camera did not retain the requested resolution");
        }

        ROS_INFO("Resolution preset [%s]: %lldx%lld, centered ROI offset (%lld, %lld)",
                 resolution_.c_str(),
                 static_cast<long long>(width),
                 static_cast<long long>(height),
                 static_cast<long long>(offset_x),
                 static_cast<long long>(offset_y));
    }

    static std::string parameterValueToString(const XmlRpc::XmlRpcValue& value)
    {
        std::ostringstream output;
        switch (value.getType())
        {
            case XmlRpc::XmlRpcValue::TypeBoolean:
                return static_cast<bool>(value) ? "true" : "false";
            case XmlRpc::XmlRpcValue::TypeInt:
                output << static_cast<int>(value);
                return output.str();
            case XmlRpc::XmlRpcValue::TypeDouble:
                output << static_cast<double>(value);
                return output.str();
            case XmlRpc::XmlRpcValue::TypeString:
                return static_cast<std::string>(value);
            default:
                throw std::runtime_error("camera parameter values must be scalar");
        }
    }

    void configureCamera()
    {
        XmlRpc::XmlRpcValue parameters;
        if (!pnh_.getParam("camera_parameters", parameters))
        {
            ROS_INFO("No camera_parameters configured; using current camera settings");
            return;
        }
        if (parameters.getType() != XmlRpc::XmlRpcValue::TypeArray)
        {
            throw std::runtime_error("~camera_parameters must be a YAML list");
        }

        for (int i = 0; i < parameters.size(); ++i)
        {
            XmlRpc::XmlRpcValue& item = parameters[i];
            if (item.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
                !item.hasMember("name") || !item.hasMember("value"))
            {
                throw std::runtime_error("each camera parameter needs name and value fields");
            }

            const std::string name = static_cast<std::string>(item["name"]);
            const std::string value = parameterValueToString(item["value"]);
            const int result = camera_.setCameraParameterbyString(name, value);
            if (result != MV_OK)
            {
                ROS_WARN("Could not set camera parameter [%s] to [%s] (MVS error %#x)",
                         name.c_str(), value.c_str(), result);
            }
        }
    }

    sensor_msgs::ImagePtr makeImageMessage(const unsigned char* data,
                                           uint32_t width,
                                           uint32_t height,
                                           MvGvspPixelType pixel_type,
                                           uint64_t buffer_size,
                                           const std_msgs::Header& header)
    {
        uint32_t channels;
        std::string encoding;
        if (pixel_type == PixelType_Gvsp_Mono8)
        {
            channels = 1;
            encoding = sensor_msgs::image_encodings::MONO8;
        }
        else if (pixel_type == PixelType_Gvsp_RGB8_Packed)
        {
            channels = 3;
            encoding = sensor_msgs::image_encodings::RGB8;
        }
        else
        {
            ROS_ERROR_THROTTLE(1.0, "Unsupported pixel type %#x",
                               static_cast<unsigned int>(pixel_type));
            return sensor_msgs::ImagePtr();
        }

        if (data == nullptr || width == 0 || height == 0 ||
            width > std::numeric_limits<size_t>::max() / channels)
        {
            ROS_ERROR_THROTTLE(1.0, "Invalid camera image buffer or dimensions");
            return sensor_msgs::ImagePtr();
        }

        const size_t step = static_cast<size_t>(width) * channels;
        if (height > std::numeric_limits<size_t>::max() / step)
        {
            ROS_ERROR_THROTTLE(1.0, "Camera image size overflow");
            return sensor_msgs::ImagePtr();
        }

        const size_t image_size = step * height;
        if (buffer_size < image_size)
        {
            ROS_ERROR_THROTTLE(1.0,
                               "Camera buffer is too small: got %llu, need %zu",
                               static_cast<unsigned long long>(buffer_size), image_size);
            return sensor_msgs::ImagePtr();
        }

        sensor_msgs::ImagePtr image(new sensor_msgs::Image);
        image->header = header;
        image->height = height;
        image->width = width;
        image->encoding = encoding;
        image->is_bigendian = false;
        image->step = step;
        image->data.resize(image_size);
        std::memcpy(image->data.data(), data, image_size);
        return image;
    }


    void onNewFrameProc(unsigned char * pData, MV_FRAME_OUT_INFO_EX* frame_info)
    {

        int nRet = MV_OK; 

        // 对图像进行解码处理
        HIK_CAMERA_IMAGE_DECODE_INOUT decode_info;
        memset(&decode_info, 0, sizeof(HIK_CAMERA_IMAGE_DECODE_INOUT));

        decode_info.nWidth = frame_info->nExtendWidth;
        decode_info.nHeight = frame_info->nExtendHeight;
        decode_info.enPixelType = frame_info->enPixelType;
        decode_info.pBufAddr = pData;
        decode_info.nBufLen = frame_info->nFrameLenEx;
        nRet = camera_.imageDecodingProcess(&decode_info);
        if(nRet != MV_OK)
        {
            ROS_ERROR("[onNewFrameProc] imageDecodingProcess failed, [%#x].", nRet);
            return;
        }
        ROS_DEBUG("Image decoding succeeded");


#if 0

        // 方式1: 发送相机的原始数据 
        auto message = std::make_unique<sensor_msgs::msg::Image>();
        
        // 设置消息头
        message->header.stamp = this->now();
        message->header.frame_id = "camera_frame";
        
        // 直接填充原始数据
        message->height = decode_info.nHeight;
        message->width = decode_info.nWidth;
        message->encoding = "mono8";  // 或其他合适的编码格式 (根据实际情况调整)
   
        // 关键：直接复制原始数据
        size_t data_size = decode_info.nDestBufLen;
        message->data.resize(data_size);
        memcpy(message->data.data(),  decode_info.pDestBufAddr, data_size);
        
        image_pub_->publish(std::move(message));
#endif 

        // 方式2：发送转换后的图像格式 (需要对图像进行格式转换处理) 
        HIK_CAMERA_IMAGE_CONVERT_INOUT convert_info ;
        memset(&convert_info, 0, sizeof(HIK_CAMERA_IMAGE_CONVERT_INOUT));
        convert_info.nWidth = decode_info.nWidth;  // 使用解码后的尺寸
        convert_info.nHeight = decode_info.nHeight; // 使用解码后的尺寸
        convert_info.enPixelType = decode_info.enDestPixelType; // 使用解码后的像素格式
        convert_info.pBufAddr = decode_info.pDestBufAddr; // 使用解码后的数据地址
        convert_info.nBufLen = decode_info.nDestBufLen; // 使用解码后的数据长度

        if(camera_.IsMonoPixelFormat(decode_info.enDestPixelType))
        {
            convert_info.enDestPixelType = PixelType_Gvsp_Mono8; // 目标像素格式
        }
        else
        {
            convert_info.enDestPixelType = PixelType_Gvsp_RGB8_Packed; // 目标像素格式
        }

        nRet = camera_.imageConvertProcess(&convert_info);
        if(nRet != MV_OK)
        {
            ROS_ERROR( "[onNewFrameProc] imageConvertProcess failed, [%#x].", nRet);
            return;
        }
        ROS_DEBUG("Image conversion succeeded");


        // 发送图像数据到ROS1
        sensor_msgs::ImagePtr image_ptr;
        sensor_msgs::CameraInfoPtr info_ptr(new sensor_msgs::CameraInfo);
        
        // 设置 Header
        std_msgs::Header header;
        header.stamp = ros::Time::now();  // 或从相机获取精确时间戳  
        
        header.frame_id = frame_id_;
        image_ptr = makeImageMessage(convert_info.pDestBufAddr,
                                     convert_info.nWidth,
                                     convert_info.nHeight,
                                     convert_info.enDestPixelType,
                                     convert_info.nDestBufLen,
                                     header);
        if (!image_ptr)
        {
            return;
        }
        


        // === 2. 创建 CameraInfo 消息 ===
        info_ptr->header = header;
        info_ptr->width = convert_info.nWidth;
        info_ptr->height = convert_info.nHeight;

        // === 发布标准 消息 ===
        image_pub_.publish(image_ptr);
        info_pub_.publish(info_ptr);


        ROS_DEBUG_THROTTLE(5.0, "Publishing image_raw and camera_info");

        // 创建并发布FrameInfo消息
        if(frame_info_pub_.getNumSubscribers() > 0)
        {
            hik_camera::FrameInfo frame_info_msg;
            
            // 填充FrameInfo消息
            frame_info_msg.image = *image_ptr;
            frame_info_msg.header = header;
            
            frame_info_msg.n_extend_width = convert_info.nWidth;
            frame_info_msg.n_extend_height = convert_info.nHeight;
            frame_info_msg.n_frame_len_ex = convert_info.nDestBufLen;
            frame_info_msg.en_pixel_type = static_cast<uint32_t>(convert_info.enDestPixelType);


            frame_info_msg.n_frame_num = frame_info->nFrameNum;
            frame_info_msg.n_dev_timestamp_high = frame_info->nDevTimeStampHigh;
            frame_info_msg.n_dev_timestamp_low = frame_info->nDevTimeStampLow;
            frame_info_msg.n_host_timestamp = frame_info->nHostTimeStamp;
            frame_info_msg.n_second_count = frame_info->nSecondCount;
            frame_info_msg.n_cycle_count = frame_info->nCycleCount;
            frame_info_msg.n_cycle_offset = frame_info->nCycleOffset;
            frame_info_msg.f_gain = frame_info->fGain;
            frame_info_msg.f_exposure_time = frame_info->fExposureTime;
            frame_info_msg.n_average_brightness = frame_info->nAverageBrightness;
            frame_info_msg.n_red = frame_info->nRed;
            frame_info_msg.n_green = frame_info->nGreen;
            frame_info_msg.n_blue = frame_info->nBlue;
            frame_info_msg.n_frame_counter = frame_info->nFrameCounter;
            frame_info_msg.n_trigger_index = frame_info->nTriggerIndex;
            frame_info_msg.n_input = frame_info->nInput;
            frame_info_msg.n_output = frame_info->nOutput;
            frame_info_msg.n_offset_x = frame_info->nOffsetX;
            frame_info_msg.n_offset_y = frame_info->nOffsetY;
            frame_info_msg.n_chunk_width = frame_info->nChunkWidth;
            frame_info_msg.n_chunk_height = frame_info->nChunkHeight;
            frame_info_msg.n_lost_packet = frame_info->nLostPacket;
            
            // 处理未解析的Chunk数据
            // 注意：根据实际SDK结构体定义调整字段名
            frame_info_msg.n_unparsed_chunk_num = frame_info->nUnparsedChunkNum;
            if (frame_info->nUnparsedChunkNum > 0)
            {
                frame_info_msg.unparsed_chunk_content.resize(frame_info->nUnparsedChunkNum);
                for(unsigned int i = 0; i < frame_info->nUnparsedChunkNum; i++)
                {
                    // 透传Chunk 信息
                    // 注释掉Chunk数据处理，因为某些SDK版本中MV_FRAME_OUT_INFO_EX结构体可能没有stChunkInfo成员
                    
                    frame_info_msg.unparsed_chunk_content[i].p_chunk_data.resize(frame_info->UnparsedChunkList.pUnparsedChunkContent[i].nChunkLen);
                    memcpy(frame_info_msg.unparsed_chunk_content[i].p_chunk_data.data(), 
                           frame_info->UnparsedChunkList.pUnparsedChunkContent[i].pChunkData, 
                           frame_info->UnparsedChunkList.pUnparsedChunkContent[i].nChunkLen);
                    frame_info_msg.unparsed_chunk_content[i].n_chunk_id = frame_info->UnparsedChunkList.pUnparsedChunkContent[i].nChunkID;
                    frame_info_msg.unparsed_chunk_content[i].n_chunk_len = frame_info->UnparsedChunkList.pUnparsedChunkContent[i].nChunkLen;
                    
                }
            }
            
            // 发布FrameInfo消息
            frame_info_pub_.publish(frame_info_msg);

            ROS_DEBUG_THROTTLE(5.0, "Publishing frame_info");
        }
        
        seq_++;
    }

    void onNewProcessedFrameReport(unsigned char * pData, MV_FRAME_OUT_INFO_EX* frame_info)
    {


        // 在这里创建所有的消息
        // 创建智能指针
        sensor_msgs::ImagePtr image_ptr;
        sensor_msgs::CameraInfoPtr info_ptr(new sensor_msgs::CameraInfo);
        
        // 设置 Header
        std_msgs::Header header;
        header.stamp = ros::Time::now();  // 或从相机获取精确时间戳  
        header.seq = seq_;
        header.frame_id = frame_id_;

        image_ptr = makeImageMessage(pData,
                                     frame_info->nExtendWidth,
                                     frame_info->nExtendHeight,
                                     frame_info->enPixelType,
                                     frame_info->nFrameLenEx,
                                     header);
        if (!image_ptr)
        {
            return;
        }
        
        // === 2. 创建 CameraInfo 消息 ===
        info_ptr->header = header;
        info_ptr->width = frame_info->nExtendWidth;
        info_ptr->height = frame_info->nExtendHeight;

        // === 发布标准 消息 ===
        image_pub_.publish(image_ptr);
        info_pub_.publish(info_ptr);

        ROS_DEBUG_THROTTLE(5.0, "Publishing image_raw and camera_info");

        // 创建并发布FrameInfo消息
        if(frame_info_pub_.getNumSubscribers() > 0)
        {
            hik_camera::FrameInfo frame_info_msg;
            
            // 填充FrameInfo消息
            frame_info_msg.image = *image_ptr;
            frame_info_msg.header = header;
            
            frame_info_msg.n_extend_width = frame_info->nExtendWidth;
            frame_info_msg.n_extend_height = frame_info->nExtendHeight;
            frame_info_msg.n_frame_len_ex = frame_info->nFrameLenEx;
            frame_info_msg.en_pixel_type = static_cast<uint32_t>(frame_info->enPixelType);
            frame_info_msg.n_frame_num = frame_info->nFrameNum;
            frame_info_msg.n_dev_timestamp_high = frame_info->nDevTimeStampHigh;
            frame_info_msg.n_dev_timestamp_low = frame_info->nDevTimeStampLow;
            frame_info_msg.n_host_timestamp = frame_info->nHostTimeStamp;
            frame_info_msg.n_second_count = frame_info->nSecondCount;
            frame_info_msg.n_cycle_count = frame_info->nCycleCount;
            frame_info_msg.n_cycle_offset = frame_info->nCycleOffset;
            frame_info_msg.f_gain = frame_info->fGain;
            frame_info_msg.f_exposure_time = frame_info->fExposureTime;
            frame_info_msg.n_average_brightness = frame_info->nAverageBrightness;
            frame_info_msg.n_red = frame_info->nRed;
            frame_info_msg.n_green = frame_info->nGreen;
            frame_info_msg.n_blue = frame_info->nBlue;
            frame_info_msg.n_frame_counter = frame_info->nFrameCounter;
            frame_info_msg.n_trigger_index = frame_info->nTriggerIndex;
            frame_info_msg.n_input = frame_info->nInput;
            frame_info_msg.n_output = frame_info->nOutput;
            frame_info_msg.n_offset_x = frame_info->nOffsetX;
            frame_info_msg.n_offset_y = frame_info->nOffsetY;
            frame_info_msg.n_chunk_width = frame_info->nChunkWidth;
            frame_info_msg.n_chunk_height = frame_info->nChunkHeight;
            frame_info_msg.n_lost_packet = frame_info->nLostPacket;
            
            // 处理未解析的Chunk数据
            // 注意：根据实际SDK结构体定义调整字段名
            frame_info_msg.n_unparsed_chunk_num = frame_info->nUnparsedChunkNum;
            if (frame_info->nUnparsedChunkNum > 0)
            {
                frame_info_msg.unparsed_chunk_content.resize(frame_info->nUnparsedChunkNum);
                for(unsigned int i = 0; i < frame_info->nUnparsedChunkNum; i++)
                {
                    // 透传Chunk 信息
                    // 注释掉Chunk数据处理，因为某些SDK版本中MV_FRAME_OUT_INFO_EX结构体可能没有stChunkInfo成员
                    
                    frame_info_msg.unparsed_chunk_content[i].p_chunk_data.resize(frame_info->UnparsedChunkList.pUnparsedChunkContent[i].nChunkLen);
                    memcpy(frame_info_msg.unparsed_chunk_content[i].p_chunk_data.data(), 
                           frame_info->UnparsedChunkList.pUnparsedChunkContent[i].pChunkData, 
                           frame_info->UnparsedChunkList.pUnparsedChunkContent[i].nChunkLen);
                    frame_info_msg.unparsed_chunk_content[i].n_chunk_id = frame_info->UnparsedChunkList.pUnparsedChunkContent[i].nChunkID;
                    frame_info_msg.unparsed_chunk_content[i].n_chunk_len = frame_info->UnparsedChunkList.pUnparsedChunkContent[i].nChunkLen;
                    
                }
            }
            
            // 发布FrameInfo消息
            frame_info_pub_.publish(frame_info_msg);

            ROS_DEBUG_THROTTLE(5.0, "Publishing frame_info");
        }
        
        seq_++;
    }

private:
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    HikCamera camera_;
    ros::Publisher image_pub_;
    ros::Publisher info_pub_;
    ros::Publisher frame_info_pub_;
    
    // 相机参数服务管理器
    std::unique_ptr<CameraParameterServiceManager> parameter_service_manager_;

    string serial_number_;
    string device_ip_;
    string host_ip_;
    string frame_id_;
    string resolution_;
    uint32_t seq_;
};


int main(int argc, char** argv)
{
    ros::init(argc, argv, "hik_camera_driver");
    try
     {
        HikCameraNode node;
        ros::spin();
        
    } catch (const std::exception& e) 
    {
        // 捕获构造函数中抛出的异常
        ROS_ERROR("HIKROBOT camera driver stopped: %s", e.what());
        return -1;
    }

    return 0;
}
