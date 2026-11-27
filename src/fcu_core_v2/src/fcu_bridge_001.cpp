#include <ros/ros.h>
#include "square_landing_gate.h"
#include <eigen3/Eigen/Dense>
#include <serial/serial.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/BatteryState.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/InertiaStamped.h>
#include <std_msgs/String.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int16.h>
#include <std_msgs/UInt8.h>
#include <std_msgs/UInt32.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_srvs/Trigger.h>
#include <tf/transform_broadcaster.h>
#include <cmath>
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <iostream>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include "fcu_bridge.h"
#include "../mavlink/common/mavlink.h"
using namespace std;
#define BUF_SIZE 32768//数据缓存区大小
#define DRONE_PORT 333 //port
static int drone_port=DRONE_PORT;
static int bandrate=460800;//虚拟串口波特率
static string drone_ip = "192.168.0.201"; //ip
static string usb_port = "/dev/ttyACM0"; //usb虚拟串口文件描述符
static mavlink_channel_t mav_chan=MAVLINK_COMM_1;//MAVLINK_COMM_0虚拟串口发送，MAVLINK_COMM_1网口发送
static bool offboard=false;//是否使用机载电脑
static bool use_uwb=true;//是否使用UWB基站
static bool set_goal=false;//远程电脑用于设置轨迹规划的目标，机载电脑应为false
static bool simple_target=true;//仅机载电脑配置：是否为简单目标点,simple_target表示目标只有位置，没有速度和加速度
static bool telemetry_only=false;
static bool flight_commands_only=false;
static bool square_control_enabled=false;
static double square_max_radius=6.8;
static bool heartbeat_as_onboard_controller=false;
static int mavlink_system_id=254;
static int fcu_target_system_id=1;
static int fcu_target_component_id=1;
static bool heartbeat_armed_state_reliable=true;
static bool vendor_legacy_command_ack=false;
static double imu_rate_hz=50.0;
static double scaled_imu_accel_scale=0.001;
static string imu_frame_id="imu_link";
static double imu_orientation_timeout=1.0;
static bool use_vision_attitude=false;
static float odom_init_x=0.0f, odom_init_y=0.0f, odom_init_z=0.0f;
static int channel;
static int socket_cli;
static int get_drone;
struct sockaddr_in drone_addr;
static serial::Serial ser; //声明串口对象
static mavlink_system_t mavlink_system;
static mavlink_message_t msg_received;
static mavlink_status_t status;
static mavlink_scaled_imu_t imu;
static mavlink_global_vision_position_estimate_t pose;
static mavlink_global_position_int_t position;
static mavlink_battery_status_t batt;
static mavlink_heartbeat_t heartbeat;
static mavlink_command_long_t cmd_long;
static mavlink_attitude_quaternion_t attitude_quaternion;
static mavlink_attitude_quaternion_t vision_attitude={};
static mavlink_set_position_target_local_ned_t set_position_target;
static mavlink_set_gps_global_origin_t gps_global_origin,set_gps_global_origin;
static uint8_t buffer[BUF_SIZE];
static uint8_t TxBuffer[BUF_SIZE];
static uint8_t RxBuffer[BUF_SIZE];
static uint8_t TxBuffer_buf[BUF_SIZE];
static double time_start=0.0f;
static double time_odom=0.0f;
static bool armed=false;
static bool get_gnss_origin=false;
static uint8_t imu_target_system=0;
static uint8_t imu_target_component=0;
static bool imu_stream_requested=false;
static bool imu_message_received=false;
static bool legacy_imu_stream_requested=false;
static double imu_request_time=0.0;
static double highres_imu_last_received=0.0;
static bool imu_orientation_received=false;
static double imu_orientation_last_received=0.0;
static bool vision_orientation_received=false;
static double vision_orientation_last_received=0.0;
static bool imu_previous_orientation_valid=false;
static geometry_msgs::Quaternion imu_previous_orientation;
static double imu_last_published=0.0;
static double serial_last_open_attempt=0.0;
static double last_fcu_heartbeat_wall=0.0;
static double last_arm_request_wall=0.0;
static double last_fcu_pose_wall=0.0;
static double square_last_target_wall=0.0;
static double square_origin_x=0.0;
static double square_origin_y=0.0;
static double square_takeoff_yaw=0.0;
static bool square_session_active=false;
static SquareLandingGate square_landing_gate;
static bool square_targets_started=false;
static bool log_all_mavlink_msgids=false;
static bool log_mavlink_tx=false;
ros::Subscriber gnss_origin;
ros::Publisher gnss_global;
ros::Publisher imu_global;
ros::Publisher odom_global;
ros::Subscriber odom;
ros::Subscriber gnss_001;
ros::Subscriber cmd;
ros::Subscriber mission;
ros::Subscriber motion;
ros::Subscriber square_target_sub;
ros::ServiceServer arm_service;
ros::ServiceServer takeoff_service;
ros::ServiceServer land_service;
ros::ServiceServer disarm_service;
ros::Publisher path_global;
ros::Publisher goal;
ros::Publisher command;
ros::Publisher battery;
ros::Publisher fcu_base_mode_pub;
ros::Publisher fcu_custom_mode_pub;
ros::Publisher fcu_system_status_pub;
ros::Publisher uwb_distance;
std_msgs::Int16 cmd_pub;
std_msgs::Float32MultiArray uwb_distance_pub;
sensor_msgs::NavSatFix gnss_pub;
sensor_msgs::BatteryState batt_pub;
sensor_msgs::Imu imu_pub;
nav_msgs::Odometry odom_pub;
nav_msgs::Path path_pub;
geometry_msgs::PoseStamped odomPose;
geometry_msgs::PoseStamped goal_pub;
geometry_msgs::PoseStamped odom_target;
nav_msgs::Path path_target;
ros::Publisher path_target_pub;
tf::TransformBroadcaster *br = nullptr;
RingBuffer mav_buf_send;
RingBuffer mav_buf_receive;

struct MavlinkMessageNameEntry {
	const char *name;
	uint32_t msgid;
};

struct MavlinkMessageStats {
	uint64_t count;
	uint8_t sysid;
	uint8_t compid;
};

static const MavlinkMessageNameEntry mavlink_message_names[] = MAVLINK_MESSAGE_NAMES;
static std::map<uint32_t, MavlinkMessageStats> mavlink_message_stats;
static std::set<uint32_t> mavlink_seen_msgids;
static double mavlink_stats_last_report = 0.0;

const char *mavlink_message_name(uint32_t msgid){
	for(size_t i=0; i<sizeof(mavlink_message_names)/sizeof(mavlink_message_names[0]); i++){
		if(mavlink_message_names[i].msgid==msgid){
			return mavlink_message_names[i].name;
		}
	}
	return "UNKNOWN";
}

void record_mavlink_message(const mavlink_message_t& msg){
	const uint32_t msgid=msg.msgid;
	const bool first_seen=mavlink_seen_msgids.insert(msgid).second;
	if(first_seen){
		ROS_INFO("[MAVLink RX] first: msgid=%u name=%s sysid=%u compid=%u",
			static_cast<unsigned int>(msgid), mavlink_message_name(msgid),
			static_cast<unsigned int>(msg.sysid),
			static_cast<unsigned int>(msg.compid));
		if(msgid==MAVLINK_MSG_ID_SCALED_IMU ||
		   msgid==MAVLINK_MSG_ID_RAW_IMU ||
		   msgid==MAVLINK_MSG_ID_HIGHRES_IMU){
			ROS_INFO("[IMU RX] receiving msgid=%u name=%s sysid=%u compid=%u",
				static_cast<unsigned int>(msgid), mavlink_message_name(msgid),
				static_cast<unsigned int>(msg.sysid),
				static_cast<unsigned int>(msg.compid));
		}
	}

	MavlinkMessageStats& stats=mavlink_message_stats[msgid];
	stats.count++;
	stats.sysid=msg.sysid;
	stats.compid=msg.compid;

	const double now=ros::WallTime::now().toSec();
	if(mavlink_stats_last_report==0.0){
		mavlink_stats_last_report=now;
		return;
	}
	if(now-mavlink_stats_last_report<5.0){
		return;
	}

	std::ostringstream summary;
	summary << "[MAVLink RX] 5 s summary (msgid -> name -> count -> sysid -> compid):";
	for(std::map<uint32_t, MavlinkMessageStats>::const_iterator it=mavlink_message_stats.begin();
		it!=mavlink_message_stats.end(); ++it){
		summary << "\n  " << it->first
			<< " -> " << mavlink_message_name(it->first)
			<< " -> " << it->second.count
			<< " -> " << static_cast<unsigned int>(it->second.sysid)
			<< " -> " << static_cast<unsigned int>(it->second.compid);
	}
	ROS_INFO_STREAM(summary.str());
	mavlink_message_stats.clear();
	mavlink_stats_last_report=now;
}

void flush_data(void){
	uint16_t length=rbGetCount(&mav_buf_send);
	if(length>0){
  	  for(uint16_t i=0; i<length; i++){
  		  TxBuffer_buf[i]=rbPop(&mav_buf_send);
  	  }
		if (mav_chan == MAVLINK_COMM_0){
			const size_t sent=ser.write(TxBuffer_buf,length);
			for(size_t i=sent; i<length; i++){
				rbPush(&mav_buf_send, TxBuffer_buf[i]);
			}
		}else{
			const ssize_t sent=send(socket_cli, TxBuffer_buf, length, MSG_NOSIGNAL);
			if(sent<0){
				const int send_error=errno;
				for(uint16_t i=0; i<length; i++){
					rbPush(&mav_buf_send, TxBuffer_buf[i]);
				}
				if(send_error==EAGAIN || send_error==EWOULDBLOCK || send_error==EINTR){
					if(log_mavlink_tx){
						ROS_WARN_THROTTLE(1.0,
							"[MAVLink TCP TX] send deferred: attempted=%u errno=%d (%s)",
							static_cast<unsigned int>(length), send_error,
							std::strerror(send_error));
					}
				}else{
					ROS_ERROR_THROTTLE(1.0,
						"[MAVLink TCP TX] send failed: attempted=%u errno=%d (%s)",
						static_cast<unsigned int>(length), send_error,
						std::strerror(send_error));
				}
				return;
			}

			for(uint16_t i=static_cast<uint16_t>(sent); i<length; i++){
				rbPush(&mav_buf_send, TxBuffer_buf[i]);
			}
			if(static_cast<uint16_t>(sent)<length){
				ROS_WARN_THROTTLE(1.0,
					"[MAVLink TCP TX] partial send: attempted=%u sent=%ld queued=%u",
					static_cast<unsigned int>(length), static_cast<long>(sent),
					static_cast<unsigned int>(rbGetCount(&mav_buf_send)));
			}
			if(log_mavlink_tx){
				ROS_INFO("[MAVLink TCP TX] attempted=%u sent=%ld queued=%u",
					static_cast<unsigned int>(length), static_cast<long>(sent),
					static_cast<unsigned int>(rbGetCount(&mav_buf_send)));
			}
		}
	}
}

void mav_send_buffer(mavlink_channel_t chan, char *buf, uint16_t len){
	(void)chan;
  for(uint16_t i=0; i<len; i++){
    rbPush(&mav_buf_send, buf[i]);
		if(mav_buf_send.flagOverflow){
			ROS_ERROR_THROTTLE(1.0,
				"[MAVLink TX buffer] overflow; outgoing bytes are being dropped");
			mav_buf_send.flagOverflow=0;
		}
  }
}

void mavlink_send_msg(mavlink_channel_t chan, mavlink_message_t *msg)
{
	uint8_t wire_buffer[MAVLINK_MAX_PACKET_LEN];
	const uint16_t wire_length=mavlink_msg_to_send_buffer(wire_buffer, msg);

	if(log_mavlink_tx && msg->msgid==MAVLINK_MSG_ID_COMMAND_LONG){
		mavlink_command_long_t command_long = {};
		mavlink_msg_command_long_decode(msg, &command_long);
		if(command_long.command==MAV_CMD_SET_MESSAGE_INTERVAL){
			std::ostringstream hex_bytes;
			hex_bytes << std::hex << std::uppercase << std::setfill('0');
			for(uint16_t i=0; i<wire_length; i++){
				if(i>0){
					hex_bytes << ' ';
				}
				hex_bytes << std::setw(2) << static_cast<unsigned int>(wire_buffer[i]);
			}
			ROS_INFO("[MAVLink TX frame] channel=%u magic=0x%02X msgid=%u len=%u "
				"seq=%u command=%u target_system=%u target_component=%u "
				"requested_msgid=%.0f interval_us=%.0f wire_length=%u",
				static_cast<unsigned int>(chan), static_cast<unsigned int>(msg->magic),
				static_cast<unsigned int>(msg->msgid), static_cast<unsigned int>(msg->len),
				static_cast<unsigned int>(msg->seq),
				static_cast<unsigned int>(command_long.command),
				static_cast<unsigned int>(command_long.target_system),
				static_cast<unsigned int>(command_long.target_component),
				static_cast<double>(command_long.param1),
				static_cast<double>(command_long.param2),
				static_cast<unsigned int>(wire_length));
			ROS_INFO_STREAM("[MAVLink TX hex] " << hex_bytes.str());
		}
	}

	mav_send_buffer(chan, reinterpret_cast<char *>(wire_buffer), wire_length);
}

bool request_message_interval(uint32_t message_id, uint32_t interval_us){
	mavlink_command_long_t request = {};
	mavlink_message_t request_msg;
	request.target_system=imu_target_system;
	request.target_component=imu_target_component;
	request.command=MAV_CMD_SET_MESSAGE_INTERVAL;
	request.confirmation=0;
	request.param1=static_cast<float>(message_id);
	request.param2=static_cast<float>(interval_us);
	request.param3=0.0f;
	request.param4=0.0f;
	request.param5=0.0f;
	request.param6=0.0f;
	request.param7=0.0f;

	// Existing outbound messages in this bridge are encoded on MAVLink channel 0.
	// Keep a single sequence-number stream on the TCP connection; mav_chan below
	// still selects the physical serial/TCP transport.
	const uint16_t encoded_length=mavlink_msg_command_long_encode(
		mavlink_system.sysid, mavlink_system.compid, &request_msg, &request);
	if(encoded_length==0){
		ROS_ERROR("Failed to encode message interval request: msgid=%u name=%s",
			static_cast<unsigned int>(message_id), mavlink_message_name(message_id));
		return false;
	}

	mavlink_send_msg(mav_chan, &request_msg);
	const double rate_hz=interval_us>0 ? 1000000.0/static_cast<double>(interval_us) : 0.0;
	ROS_INFO("Requested MAVLink message interval: target_system=%u "
		"target_component=%u msgid=%u name=%s interval_us=%u rate_hz=%.2f",
		static_cast<unsigned int>(imu_target_system),
		static_cast<unsigned int>(imu_target_component),
		static_cast<unsigned int>(message_id), mavlink_message_name(message_id),
		static_cast<unsigned int>(interval_us), rate_hz);
	return true;
}

bool request_legacy_imu_stream(uint16_t rate_hz){
	mavlink_request_data_stream_t request = {};
	mavlink_message_t request_msg;
	request.target_system=imu_target_system;
	request.target_component=imu_target_component;
	request.req_stream_id=MAV_DATA_STREAM_RAW_SENSORS;
	request.req_message_rate=rate_hz;
	request.start_stop=1;

	const uint16_t encoded_length=mavlink_msg_request_data_stream_encode(
		mavlink_system.sysid, mavlink_system.compid, &request_msg, &request);
	if(encoded_length==0){
		ROS_ERROR("Failed to encode REQUEST_DATA_STREAM for RAW_SENSORS");
		return false;
	}

	mavlink_send_msg(mav_chan, &request_msg);
	ROS_WARN("No requested IMU message received; sent compatibility fallback: "
		"REQUEST_DATA_STREAM target_system=%u target_component=%u "
		"stream_id=%u (RAW_SENSORS) rate_hz=%u start=1",
		static_cast<unsigned int>(imu_target_system),
		static_cast<unsigned int>(imu_target_component),
		static_cast<unsigned int>(request.req_stream_id),
		static_cast<unsigned int>(rate_hz));
	return true;
}

void send_mavlink_link_ping(){
	mavlink_ping_t ping = {};
	mavlink_message_t ping_msg;
	ping.time_usec=ros::WallTime::now().toNSec()/1000ULL;
	ping.seq=1;
	// A zero target is a PING request. A MAVLink autopilot should echo it back
	// addressed to this sender, which verifies the WiFi path is bidirectional.
	ping.target_system=0;
	ping.target_component=0;
	mavlink_msg_ping_encode(
		mavlink_system.sysid, mavlink_system.compid, &ping_msg, &ping);
	mavlink_send_msg(mav_chan, &ping_msg);
	ROS_INFO("[MAVLink TX] broadcast PING seq=%u for bidirectional-link check",
		static_cast<unsigned int>(ping.seq));
}

const char *mav_result_name(uint8_t result){
	// Mcontroller-v7 uses its legacy MAV_CMD_ACK enum inside COMMAND_ACK:
	// 1 means OK and 2 means FAIL, unlike the standard MAV_RESULT enum.
	if(vendor_legacy_command_ack){
		switch(result){
			case 1: return "VENDOR_ACK_OK (execution not confirmed)";
			case 2: return "VENDOR_ACK_ERR_FAIL";
			case 3: return "VENDOR_ACK_ERR_ACCESS_DENIED";
			case 4: return "VENDOR_ACK_ERR_NOT_SUPPORTED";
			case 5: return "VENDOR_ACK_ERR_COORDINATE_FRAME_NOT_SUPPORTED";
			case 6: return "VENDOR_ACK_ERR_COORDINATES_OUT_OF_RANGE";
			case 7: return "VENDOR_ACK_ERR_X_LAT_OUT_OF_RANGE";
			case 8: return "VENDOR_ACK_ERR_Y_LON_OUT_OF_RANGE";
			case 9: return "VENDOR_ACK_ERR_Z_ALT_OUT_OF_RANGE";
			default: return "VENDOR_ACK_UNKNOWN";
		}
	}
	switch(result){
		case MAV_RESULT_ACCEPTED:
			return "ACCEPTED";
		case MAV_RESULT_TEMPORARILY_REJECTED:
			return "TEMPORARILY_REJECTED";
		case MAV_RESULT_DENIED:
			return "DENIED";
		case MAV_RESULT_UNSUPPORTED:
			return "UNSUPPORTED";
		case MAV_RESULT_FAILED:
			return "FAILED";
		case MAV_RESULT_IN_PROGRESS:
			return "IN_PROGRESS";
		default:
			return "UNKNOWN";
	}
}

double orientation_norm(const mavlink_attitude_quaternion_t& orientation){
  // Convert before arithmetic so finite float inputs cannot overflow when
  // squared. hypot also avoids underflow for small components.
  return std::hypot(
    std::hypot(static_cast<double>(orientation.q1), static_cast<double>(orientation.q2)),
    std::hypot(static_cast<double>(orientation.q3), static_cast<double>(orientation.q4)));
}

bool publish_imu(){
  const double now=ros::WallTime::now().toSec();
  const double orientation_now=ros::SteadyTime::now().toSec();
  if(!std::isfinite(imu_pub.linear_acceleration.x) ||
     !std::isfinite(imu_pub.linear_acceleration.y) ||
     !std::isfinite(imu_pub.linear_acceleration.z) ||
     !std::isfinite(imu_pub.angular_velocity.x) ||
     !std::isfinite(imu_pub.angular_velocity.y) ||
     !std::isfinite(imu_pub.angular_velocity.z)){
    ROS_WARN_THROTTLE(1.0, "Dropping IMU sample with non-finite values");
    return false;
  }
  imu_pub.header.frame_id=imu_frame_id;
  // Receipt time in the ROS clock. Flight-controller clock synchronization is
  // not assumed, so time_boot_ms/time_usec must not be used as ROS epoch time.
  imu_pub.header.stamp=ros::Time::now();
  const mavlink_attitude_quaternion_t* orientation=nullptr;
  if(imu_orientation_received && orientation_now-imu_orientation_last_received<=imu_orientation_timeout){
    orientation=&attitude_quaternion;
  }else if(use_vision_attitude && vision_orientation_received &&
           orientation_now-vision_orientation_last_received<=imu_orientation_timeout){
    orientation=&vision_attitude;
    ROS_INFO_ONCE("[IMU orientation] converting GLOBAL_VISION_POSITION_ESTIMATE Euler angles to quaternion (Mcontroller compatibility)");
  }
  imu_pub.orientation_covariance[0]=orientation ? 0.0 : -1.0;
  if(!orientation){
    imu_pub.orientation.x=0.0;
    imu_pub.orientation.y=0.0;
    imu_pub.orientation.z=0.0;
    imu_pub.orientation.w=1.0;
    imu_previous_orientation_valid=false;
  }else{
    // FRD body / NED reference -> FLU body / NWU reference. Preserve X
    // rather than claiming an ENU reference for this controller's attitude.
    const double norm=orientation_norm(*orientation);
    imu_pub.orientation.w=orientation->q1/norm;
    imu_pub.orientation.x=orientation->q2/norm;
    imu_pub.orientation.y=-orientation->q3/norm;
    imu_pub.orientation.z=-orientation->q4/norm;
    // q and -q represent the same rotation. Keep successive valid samples
    // in the same hemisphere, including yaw wraparound and source switches.
    if(imu_previous_orientation_valid &&
       imu_pub.orientation.w*imu_previous_orientation.w+
       imu_pub.orientation.x*imu_previous_orientation.x+
       imu_pub.orientation.y*imu_previous_orientation.y+
       imu_pub.orientation.z*imu_previous_orientation.z<0.0){
      imu_pub.orientation.w=-imu_pub.orientation.w;
      imu_pub.orientation.x=-imu_pub.orientation.x;
      imu_pub.orientation.y=-imu_pub.orientation.y;
      imu_pub.orientation.z=-imu_pub.orientation.z;
    }
    imu_previous_orientation=imu_pub.orientation;
    imu_previous_orientation_valid=true;
  }
  imu_message_received=true;
  imu_last_published=now;
  imu_global.publish(imu_pub);
  return true;
}

void reset_serial_link(){
  rbClear(&mav_buf_send);
  rbClear(&mav_buf_receive);
  std::memset(mavlink_get_channel_status(MAVLINK_COMM_0), 0, sizeof(mavlink_status_t));
  std::memset(&status, 0, sizeof(status));
  imu_target_system=0;
  imu_target_component=0;
  imu_stream_requested=false;
  imu_message_received=false;
  legacy_imu_stream_requested=false;
  imu_request_time=0.0;
  highres_imu_last_received=0.0;
  imu_orientation_received=false;
  imu_orientation_last_received=0.0;
  vision_orientation_received=false;
  vision_orientation_last_received=0.0;
  imu_previous_orientation_valid=false;
  imu_last_published=0.0;
  last_fcu_heartbeat_wall=0.0;
  last_arm_request_wall=0.0;
  mavlink_seen_msgids.clear();
  mavlink_message_stats.clear();
  mavlink_stats_last_report=0.0;
}

void close_serial_link(){
  try{ if(ser.isOpen()) ser.close(); }
  catch(const std::exception& e){ ROS_WARN("Serial close: %s", e.what()); }
  reset_serial_link();
}

bool open_serial_link(){
  const double now=ros::WallTime::now().toSec();
  if(now-serial_last_open_attempt<1.0) return false;
  serial_last_open_attempt=now;
  try{
    ser.setPort(usb_port);
    ser.setBaudrate(bandrate);
    serial::Timeout timeout=serial::Timeout::simpleTimeout(20);
    ser.setTimeout(timeout);
    ser.open();
    ser.flushInput();
    reset_serial_link();
    ROS_INFO("Serial connected: port=%s baud=%d", usb_port.c_str(), bandrate);
    return true;
  }catch(const std::exception& e){
    ROS_WARN_THROTTLE(5.0, "Waiting for serial port %s: %s", usb_port.c_str(), e.what());
    close_serial_link();
    return false;
  }
}

//心跳
void mav_send_heartbeat(void){
  mavlink_message_t msg_heartbeat;
  mavlink_heartbeat_t heartbeat = {};
  heartbeat.type=(offboard || heartbeat_as_onboard_controller) ?
    MAV_TYPE_ONBOARD_CONTROLLER : MAV_TYPE_GCS;
  heartbeat.autopilot=MAV_AUTOPILOT_INVALID;
  heartbeat.base_mode=(telemetry_only || flight_commands_only) ?
    0 : MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
  heartbeat.custom_mode=0;
  heartbeat.system_status=MAV_STATE_ACTIVE;
  heartbeat.mavlink_version=3;
  mavlink_msg_heartbeat_encode(mavlink_system.sysid, mavlink_system.compid, &msg_heartbeat, &heartbeat);
  if(log_mavlink_tx){
    ROS_INFO("[MAVLink TX heartbeat] channel=%u sysid=%u compid=%u type=%u "
      "autopilot=%u base_mode=%u system_status=%u mavlink_version=%u",
      static_cast<unsigned int>(mav_chan),
      static_cast<unsigned int>(mavlink_system.sysid),
      static_cast<unsigned int>(mavlink_system.compid),
      static_cast<unsigned int>(heartbeat.type),
      static_cast<unsigned int>(heartbeat.autopilot),
      static_cast<unsigned int>(heartbeat.base_mode),
      static_cast<unsigned int>(heartbeat.system_status),
      static_cast<unsigned int>(heartbeat.mavlink_version));
  }
  mavlink_send_msg(mav_chan, &msg_heartbeat);
}

uint8_t target_system_id(){
  return imu_target_system!=0 ? imu_target_system :
    static_cast<uint8_t>(fcu_target_system_id);
}

uint8_t target_component_id(){
  return imu_target_component!=0 ? imu_target_component :
    static_cast<uint8_t>(fcu_target_component_id);
}

//解锁
void mav_send_arm(void){
  mavlink_set_mode_t setmode = {};
  mavlink_message_t msg_setmode;
  setmode.target_system=target_system_id();
  setmode.base_mode=MAV_MODE_AUTO_ARMED;
  setmode.custom_mode=0;
  mavlink_msg_set_mode_encode(mavlink_system.sysid, mavlink_system.compid, &msg_setmode, &setmode);
  mavlink_send_msg(mav_chan, &msg_setmode);
}

//锁定
void mav_send_disarm(void){
  mavlink_set_mode_t setmode = {};
  mavlink_message_t msg_setmode;
  setmode.target_system=target_system_id();
  setmode.base_mode=MAV_MODE_AUTO_DISARMED;
  setmode.custom_mode=0;
  mavlink_msg_set_mode_encode(mavlink_system.sysid, mavlink_system.compid, &msg_setmode, &setmode);
  mavlink_send_msg(mav_chan, &msg_setmode);
}

//起飞
void mav_send_takeoff(void){
  mavlink_command_long_t command_long = {};
  mavlink_message_t msg_command_long;
  command_long.target_system=target_system_id();
  command_long.target_component=target_component_id();
  command_long.command=MAV_CMD_NAV_TAKEOFF;
  mavlink_msg_command_long_encode(mavlink_system.sysid, mavlink_system.compid, &msg_command_long, &command_long);
  mavlink_send_msg(mav_chan, &msg_command_long);
}

//降落
void mav_send_land(void){
  mavlink_command_long_t command_long = {};
  mavlink_message_t msg_command_long;
  command_long.target_system=target_system_id();
  command_long.target_component=target_component_id();
  command_long.command=MAV_CMD_NAV_LAND;
  mavlink_msg_command_long_encode(mavlink_system.sysid, mavlink_system.compid, &msg_command_long, &command_long);
  mavlink_send_msg(mav_chan, &msg_command_long);
}

//追踪
void mav_send_follow(float mode){
	mavlink_message_t msg_command_long;
	mavlink_command_long_t command_long = {};
	command_long.target_system=target_system_id();
	command_long.target_component=target_component_id();
	command_long.command=MAV_CMD_DO_FOLLOW;
	command_long.param1=mode;
	mavlink_msg_command_long_encode(mavlink_system.sysid, mavlink_system.compid, &msg_command_long, &command_long);
	mavlink_send_msg(mav_chan, &msg_command_long);
}

bool flight_control_link_ready(std::string& reason){
  if(mav_chan!=MAVLINK_COMM_0 || !ser.isOpen()){
    reason="flight-controller serial link is closed";
    return false;
  }
  const double age=ros::WallTime::now().toSec()-last_fcu_heartbeat_wall;
  if(last_fcu_heartbeat_wall<=0.0 || age<0.0 || age>3.0){
    reason="no recent heartbeat from the configured flight controller";
    return false;
  }
  return true;
}

bool arm_service_handler(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response){
  if(!flight_control_link_ready(response.message)) return true;
  mav_send_arm();
  last_arm_request_wall=ros::WallTime::now().toSec();
  response.success=true;
  response.message="arm frame queued; flight-controller armed state is not confirmed";
  ROS_WARN("Operator requested FCU arm through the Pi serial link");
  return true;
}

bool takeoff_service_handler(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response){
  if(!flight_control_link_ready(response.message)) return true;
  const double age=ros::WallTime::now().toSec()-last_arm_request_wall;
  if(last_arm_request_wall<=0.0 || age<0.0 || age>30.0){
    response.message="takeoff requires an arm request through this service within 30 seconds";
    return true;
  }
  if(square_control_enabled){
    const double pose_age=ros::WallTime::now().toSec()-last_fcu_pose_wall;
    if(last_fcu_pose_wall<=0.0 || pose_age<0.0 || pose_age>0.5){
      response.message="square takeoff requires a fresh FCU position";
      return true;
    }
    square_origin_x=odom_pub.pose.pose.position.x;
    square_origin_y=odom_pub.pose.pose.position.y;
    square_takeoff_yaw=pose.yaw;
  }
  if(square_control_enabled) square_landing_gate.begin_takeoff(ros::WallTime::now().toSec());
  mav_send_takeoff();
  last_arm_request_wall=0.0;
  if(square_control_enabled){
    square_session_active=true;
    square_targets_started=false;
    square_last_target_wall=ros::WallTime::now().toSec();
  }
  response.success=true;
  response.message="takeoff frame queued; flight-controller acceptance is not confirmed";
  ROS_WARN("Operator requested FCU takeoff through the Pi serial link");
  return true;
}

void dispatch_square_land_if_ready(){
  if(mav_chan==MAVLINK_COMM_0 && ser.isOpen() &&
     square_landing_gate.consume(ros::WallTime::now().toSec())){
    mav_send_land();
    ROS_WARN("Single FCU NAV_LAND queued after autonomous flight state; no automatic resend");
  }
}

void request_square_land(){
  square_session_active=false;
  last_arm_request_wall=0.0;
  square_landing_gate.request();
  dispatch_square_land_if_ready();
}

bool land_service_handler(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response){
  if(mav_chan!=MAVLINK_COMM_0 || !ser.isOpen()){
    response.message="flight-controller serial link is closed";
    return true;
  }
  if(square_control_enabled){
    request_square_land();
  }else{
    mav_send_land();
  }
  square_session_active=false;
  last_arm_request_wall=0.0;
  response.success=true;
  response.message=square_control_enabled ?
    (square_landing_gate.sent() ? "land queued once; observing touchdown; duplicate requests do not resend" :
                                "land pending autonomous flight state; no frame sent yet") :
    "land frame queued; flight-controller acceptance is not confirmed";
  ROS_WARN("Operator requested FCU land through the Pi serial link");
  return true;
}

bool disarm_service_handler(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response){
  if(mav_chan!=MAVLINK_COMM_0 || !ser.isOpen()){
    response.message="flight-controller serial link is closed";
    return true;
  }
  mav_send_disarm();
  square_landing_gate.clear();
  square_session_active=false;
  last_arm_request_wall=0.0;
  response.success=true;
  response.message="disarm frame queued; flight-controller acceptance is not confirmed";
  ROS_WARN("Operator requested FCU disarm through the Pi serial link");
  return true;
}

//设置目标。注意：这里输入的目标都是全局坐标系下的目标值
static mavlink_set_position_target_local_ned_t set_position_target_local_ned;
static mavlink_message_t msg_position_target_local_ned;
void mav_send_target(float target_pos_x, float target_pos_y, float target_pos_z, //单位：m
                    float target_vel_x, float target_vel_y, float target_vel_z,  //单位：m/s
                    float target_acc_x, float target_acc_y, float target_acc_z,  //单位：m/ss
                    float target_yaw, float target_yaw_rate){                    //单位：rad, rad/s
  if(ros::Time::now().toSec()<time_start+5.0f){
		return;
	}
  if(set_goal){
    printf("set_goal\n");
    set_position_target_local_ned.coordinate_frame=MAV_FRAME_MISSION;
  }else{
    if(simple_target){
      set_position_target_local_ned.coordinate_frame=MAV_FRAME_GLOBAL;
    }else{
      set_position_target_local_ned.coordinate_frame=MAV_FRAME_VISION_NED;
    }
    path_target.header.frame_id = "map";
    path_target.header.stamp = ros::Time::now();
    odom_target.pose.position.x=target_pos_x;
    odom_target.pose.position.y=-target_pos_y;//FRU->FLU
    odom_target.pose.position.z=target_pos_z;
    path_target.poses.push_back(odom_target);
    path_target_pub.publish(path_target);
  }
  set_position_target_local_ned.target_system=target_system_id();
  set_position_target_local_ned.target_component=target_component_id();
  set_position_target_local_ned.x=target_pos_x;
  set_position_target_local_ned.y=target_pos_y;
  set_position_target_local_ned.z=target_pos_z;
  set_position_target_local_ned.vx=target_vel_x;
  set_position_target_local_ned.vy=target_vel_y;
  set_position_target_local_ned.vz=target_vel_z;
  set_position_target_local_ned.afx=target_acc_x;
  set_position_target_local_ned.afy=target_acc_y;
  set_position_target_local_ned.afz=target_acc_z;
  set_position_target_local_ned.yaw=target_yaw;
  set_position_target_local_ned.yaw_rate=0.0f;
  mavlink_msg_set_position_target_local_ned_encode(mavlink_system.sysid, mavlink_system.compid, &msg_position_target_local_ned, &set_position_target_local_ned);
  mavlink_send_msg(mav_chan, &msg_position_target_local_ned);
}

void squareTargetHandler(const geometry_msgs::PointStamped::ConstPtr& target){
  if(!square_control_enabled || !square_session_active) return;
  if(ros::Time::now().toSec()<time_start+5.0){
    ROS_WARN_THROTTLE(1.0, "Square target withheld during bridge startup guard");
    return;
  }
  std::string reason;
  if(!flight_control_link_ready(reason)){
    ROS_ERROR_THROTTLE(1.0, "Square target withheld: %s", reason.c_str());
    return;
  }
  const double now=ros::WallTime::now().toSec();
  const double pose_age=now-last_fcu_pose_wall;
  if(last_fcu_pose_wall<=0.0 || pose_age<0.0 || pose_age>0.5){
    ROS_ERROR_THROTTLE(1.0, "Square target withheld: stale FCU position");
    return;
  }
  const double x=target->point.x, y=target->point.y, z=target->point.z;
  const double message_age=(ros::Time::now()-target->header.stamp).toSec();
  if(target->header.frame_id!="map" || !std::isfinite(x) ||
     !std::isfinite(y) || !std::isfinite(z) || z<0.7 || z>1.3 ||
     target->header.stamp.isZero() || message_age<0.0 || message_age>0.5 ||
      std::hypot(x-square_origin_x, y-square_origin_y)>square_max_radius){
    ROS_ERROR_THROTTLE(1.0, "Square target withheld: invalid frame or route bounds");
    return;
  }
  // ROS map Y is the negative of the controller's Y in odom_global_001.
  mav_send_target(static_cast<float>(x), static_cast<float>(-y),
                  static_cast<float>(z), 0.0f, 0.0f, 0.0f,
                  0.0f, 0.0f, 0.0f,
                  static_cast<float>(square_takeoff_yaw), 0.0f);
  square_last_target_wall=now;
  square_targets_started=true;
}

void mav_send_actuator_control(float control1, float control2, float control3, float control4, float control5, float control6, float control7, float control8 ){
		mavlink_set_actuator_control_target_t set_actuator_control_target = {};
	  mavlink_message_t msg_set_actuator_control_target;
		set_actuator_control_target.target_system=target_system_id();
		set_actuator_control_target.target_component=target_component_id();
	  set_actuator_control_target.controls[0]=control1;
	  set_actuator_control_target.controls[1]=control2;
	  set_actuator_control_target.controls[2]=control3;
	  set_actuator_control_target.controls[3]=control4;
	  set_actuator_control_target.controls[4]=control5;
	  set_actuator_control_target.controls[5]=control6;
	  set_actuator_control_target.controls[6]=control7;
		set_actuator_control_target.controls[7]=control8;
	  mavlink_msg_set_actuator_control_target_encode(mavlink_system.sysid, mavlink_system.compid, &msg_set_actuator_control_target, &set_actuator_control_target);
	  mavlink_send_msg(mav_chan, &msg_set_actuator_control_target);
}

void parse_data(void){
	 int chan = 0;
  uint16_t n=rbGetCount(&mav_buf_receive);
	if(n){
		// printf("Reading from serial port:%d\n",n);
		for(int i=0; i<n; i++){
			const uint8_t parse_result=mavlink_parse_char(
				chan, rbPop(&mav_buf_receive), &msg_received, &status);
			if(log_all_mavlink_msgids && status.packet_rx_drop_count>0){
				ROS_WARN("[MAVLink RX parser] parse_error=%u state=%u packet_index=%u",
					static_cast<unsigned int>(status.packet_rx_drop_count),
					static_cast<unsigned int>(status.parse_state),
					static_cast<unsigned int>(status.packet_idx));
			}
			if(parse_result){
				if(log_all_mavlink_msgids){
					ROS_INFO("[MAVLink RX raw msgid] magic=0x%02X msgid=%u name=%s "
						"len=%u seq=%u sysid=%u compid=%u",
						static_cast<unsigned int>(msg_received.magic),
						static_cast<unsigned int>(msg_received.msgid),
						mavlink_message_name(msg_received.msgid),
						static_cast<unsigned int>(msg_received.len),
						static_cast<unsigned int>(msg_received.seq),
						static_cast<unsigned int>(msg_received.sysid),
						static_cast<unsigned int>(msg_received.compid));
				}
				record_mavlink_message(msg_received);
					//printf("Received \n");
					switch (msg_received.msgid) {
						case MAVLINK_MSG_ID_HEARTBEAT:
            {
              mavlink_msg_heartbeat_decode(&msg_received, &heartbeat);
			  ROS_INFO_ONCE("Autopilot heartbeat: type=%u autopilot=%u base_mode=%u "
			    "custom_mode=%u mavlink_version=%u",
			    static_cast<unsigned int>(heartbeat.type),
			    static_cast<unsigned int>(heartbeat.autopilot),
			    static_cast<unsigned int>(heartbeat.base_mode),
			    static_cast<unsigned int>(heartbeat.custom_mode),
			    static_cast<unsigned int>(heartbeat.mavlink_version));
	              const double now=ros::WallTime::now().toSec();
              if(msg_received.sysid==static_cast<uint8_t>(fcu_target_system_id) &&
                 msg_received.compid==static_cast<uint8_t>(fcu_target_component_id) &&
                 heartbeat.autopilot!=MAV_AUTOPILOT_INVALID){
                last_fcu_heartbeat_wall=now;
                if(square_control_enabled) square_landing_gate.observe(
                  now, heartbeat.base_mode, heartbeat.custom_mode, heartbeat.system_status);
                std_msgs::UInt8 base_mode_message;
                base_mode_message.data=heartbeat.base_mode;
                fcu_base_mode_pub.publish(base_mode_message);
                std_msgs::UInt32 custom_mode_message;
                custom_mode_message.data=heartbeat.custom_mode;
                fcu_custom_mode_pub.publish(custom_mode_message);
                std_msgs::UInt8 system_status_message;
                system_status_message.data=heartbeat.system_status;
                fcu_system_status_pub.publish(system_status_message);
	              }
	              if(imu_stream_requested && now-imu_request_time>5.0 &&
	                 (!imu_message_received || now-imu_last_published>5.0)){
	                imu_stream_requested=false;
	                legacy_imu_stream_requested=false;
	              }
	              if(!imu_stream_requested &&
                 msg_received.sysid==static_cast<uint8_t>(fcu_target_system_id) &&
                 msg_received.compid==static_cast<uint8_t>(fcu_target_component_id) &&
                 heartbeat.autopilot!=MAV_AUTOPILOT_INVALID &&
	                 (msg_received.sysid!=mavlink_system.sysid ||
	                  msg_received.compid!=mavlink_system.compid)){
	                imu_target_system=msg_received.sysid;
	                imu_target_component=msg_received.compid;
	                const uint32_t interval_us=static_cast<uint32_t>(1000000.0/imu_rate_hz);
	                const bool scaled_imu_requested=request_message_interval(
	                  MAVLINK_MSG_ID_SCALED_IMU, interval_us);
	                const bool highres_imu_requested=request_message_interval(
	                  MAVLINK_MSG_ID_HIGHRES_IMU, interval_us);
	                request_message_interval(MAVLINK_MSG_ID_ATTITUDE_QUATERNION, interval_us);
	                imu_stream_requested=scaled_imu_requested && highres_imu_requested;
	                if(imu_stream_requested){
	                  imu_request_time=ros::WallTime::now().toSec();
	                  imu_message_received=false;
	                  send_mavlink_link_ping();
	                }
	              }
	              if(imu_stream_requested && !imu_message_received &&
	                 !legacy_imu_stream_requested && imu_request_time>0.0 &&
	                 ros::WallTime::now().toSec()-imu_request_time>=3.0){
	                legacy_imu_stream_requested=request_legacy_imu_stream(
	                  static_cast<uint16_t>(std::max(1.0, imu_rate_hz)));
	              }
              if(heartbeat_armed_state_reliable){
                if((heartbeat.base_mode&MAV_MODE_FLAG_SAFETY_ARMED)==0){
                  armed=false;
                  cmd_pub.data=2001;
                  if(!telemetry_only) command.publish(cmd_pub);
                }else{
                  if(!armed){
                    cmd_pub.data=1101;
                    if(!telemetry_only) command.publish(cmd_pub);
                  }
                  armed=true;
                  cmd_pub.data=2002;
                  if(!telemetry_only) command.publish(cmd_pub);
                }
              }else{
                ROS_WARN_ONCE("FCU heartbeat armed flag is configured as unreliable; "
                  "arming state will not be inferred from base_mode");
              }
						  printf("001 Received heartbeat time: %fs, voltage:%fV, current:%fA, sat:%d, gnss:%d\n", ros::Time::now().toSec()-time_start, (double)batt.voltages[1]/1000, (double)batt.current_battery/100, position.hdg&0xFF, position.hdg>>12);
							mav_send_heartbeat();
            }
							break;

						case MAVLINK_MSG_ID_COMMAND_ACK:
						  {
							mavlink_command_ack_t command_ack;
							mavlink_msg_command_ack_decode(&msg_received, &command_ack);
							ROS_INFO("COMMAND_ACK command=%u result=%u (%s) sysid=%u compid=%u",
								static_cast<unsigned int>(command_ack.command),
								static_cast<unsigned int>(command_ack.result),
								mav_result_name(command_ack.result),
								static_cast<unsigned int>(msg_received.sysid),
								static_cast<unsigned int>(msg_received.compid));
						  }
						  break;

						case MAVLINK_MSG_ID_PING:
						  {
							mavlink_ping_t ping;
							mavlink_msg_ping_decode(&msg_received, &ping);
							ROS_INFO("[MAVLink RX] PING response seq=%u target_system=%u "
								"target_component=%u sysid=%u compid=%u",
								static_cast<unsigned int>(ping.seq),
								static_cast<unsigned int>(ping.target_system),
								static_cast<unsigned int>(ping.target_component),
								static_cast<unsigned int>(msg_received.sysid),
								static_cast<unsigned int>(msg_received.compid));
						  }
						  break;

						case MAVLINK_MSG_ID_BATTERY_STATUS:
							mavlink_msg_battery_status_decode(&msg_received, &batt);
              batt_pub.header.stamp = ros::Time::now();
              batt_pub.header.frame_id = "battery";
              batt_pub.voltage = (double)batt.voltages[1]/1000;
              batt_pub.current = (double)batt.current_battery/100;
              battery.publish(batt_pub);
							break;
            case MAVLINK_MSG_ID_COMMAND_LONG:
              if(telemetry_only || flight_commands_only) break;
              mavlink_msg_command_long_decode(&msg_received, &cmd_long);
              switch(cmd_long.command){
                case MAV_CMD_DO_FOLLOW:
                  if(cmd_long.param1==1.0f){//前视追踪
                    if(offboard){
                      cmd_pub.data=1001;
                      command.publish(cmd_pub);
                    }
                  }else if(cmd_long.param1==2.0f){//下视追踪
                    if(offboard){
                      cmd_pub.data=1002;
                      command.publish(cmd_pub);
                    }
                  }else if(cmd_long.param1==3.0f){//停止追踪
                    if(offboard){
                      cmd_pub.data=1003;
                      command.publish(cmd_pub);
                    }
                  }else if(cmd_long.param1==5.0f){//自由追踪
                    if(offboard){
                      cmd_pub.data=1005;
                      command.publish(cmd_pub);
                    }
                  }
                  break;
                case MAV_CMD_CONDITION_DISTANCE:
                  //发布uwb_distance,最多6机距离
                  uwb_distance_pub.data[0] = (float)ros::Time::now().toSec();//时间戳s
                  uwb_distance_pub.data[(uint8_t)cmd_long.param1] = 0.0f;//当前飞机自己距离为0
                  uwb_distance_pub.data[(uint8_t)cmd_long.param2] = cmd_long.param3*0.01;//cm->m
                  uwb_distance.publish(uwb_distance_pub);
                  break;
                default:
                  break;
              }
              break;
						case MAVLINK_MSG_ID_SCALED_IMU:
							mavlink_msg_scaled_imu_decode(&msg_received, &imu);
							// Prefer HIGHRES_IMU while it is active to avoid publishing duplicates.
							if(ros::WallTime::now().toSec()-highres_imu_last_received>1.0){
								// Mcontroller-v7 sends these fields as mm/s^2 (verified
								// against gravity on the connected hardware), although the
								// common MAVLink definition labels them as mG.
								imu_pub.linear_acceleration.x =
									static_cast<double>(imu.xacc)*scaled_imu_accel_scale;
									imu_pub.linear_acceleration.y =
									-static_cast<double>(imu.yacc)*scaled_imu_accel_scale;
								imu_pub.linear_acceleration.z =
									-static_cast<double>(imu.zacc)*scaled_imu_accel_scale;
								imu_pub.angular_velocity.x = static_cast<double>(imu.xgyro)/1000.0;
								imu_pub.angular_velocity.y = -static_cast<double>(imu.ygyro)/1000.0;
								imu_pub.angular_velocity.z = -static_cast<double>(imu.zgyro)/1000.0;
								publish_imu();
							}
							// printf("acc0,acc1,acc2,gyr0,gyr1,gyr2: %f %f %f %f %f %f\n",
							//     (double)imu.xacc/1000,-(double)imu.yacc/1000,-(double)imu.zacc/1000,
							//     (double)imu.xgyro/1000,-(double)imu.ygyro/1000,-(double)imu.zgyro/1000);
							break;

						case MAVLINK_MSG_ID_RAW_IMU:
							// RAW_IMU does not specify physical units in this dialect.
							ROS_WARN_THROTTLE(5.0, "RAW_IMU received without defined physical units; waiting for SCALED_IMU/HIGHRES_IMU");
							break;

						case MAVLINK_MSG_ID_HIGHRES_IMU:
							{
								mavlink_highres_imu_t highres_imu;
								mavlink_msg_highres_imu_decode(&msg_received, &highres_imu);
								imu_pub.linear_acceleration.x = highres_imu.xacc;
								imu_pub.linear_acceleration.y = -highres_imu.yacc;
								imu_pub.linear_acceleration.z = -highres_imu.zacc;
								imu_pub.angular_velocity.x = highres_imu.xgyro;
								imu_pub.angular_velocity.y = -highres_imu.ygyro;
								imu_pub.angular_velocity.z = -highres_imu.zgyro;
								if(publish_imu()){
									highres_imu_last_received=imu_last_published;
								}
							}
							break;

						case	MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
              mavlink_msg_global_position_int_decode(&msg_received, &position);
              gnss_pub.header.frame_id = "gnss_global";
              gnss_pub.header.stamp = ros::Time::now();
              gnss_pub.latitude = (double)position.lat*1e-7;
              gnss_pub.longitude = (double)position.lon*1e-7;
              gnss_pub.altitude = (double)position.alt*1e-3;
              gnss_pub.status.service = position.hdg;
              gnss_global.publish(gnss_pub);
              break;

            case MAVLINK_MSG_ID_SET_GPS_GLOBAL_ORIGIN:
              if(telemetry_only || flight_commands_only) break;
              mavlink_msg_set_gps_global_origin_decode(&msg_received, &set_gps_global_origin);
              if(set_gps_global_origin.latitude==gps_global_origin.latitude&&
                 set_gps_global_origin.longitude==gps_global_origin.longitude&&
                 set_gps_global_origin.altitude==gps_global_origin.altitude ){
                get_gnss_origin=true;
                cmd_pub.data=2003;
                command.publish(cmd_pub);
              }
              break;

						case  MAVLINK_MSG_ID_GLOBAL_VISION_POSITION_ESTIMATE:
							mavlink_msg_global_vision_position_estimate_decode(&msg_received, &pose);
              // This controller bundles its attitude in message 101. Opt in
              // for Mcontroller; generic vision poses need not be IMU attitude.
              if(use_vision_attitude){
                vision_orientation_received=std::isfinite(pose.roll) &&
                  std::isfinite(pose.pitch) && std::isfinite(pose.yaw);
                if(vision_orientation_received){
                  float quaternion[4];
                  mavlink_euler_to_quaternion(pose.roll, pose.pitch, pose.yaw, quaternion);
                  vision_attitude.q1=quaternion[0];
                  vision_attitude.q2=quaternion[1];
                  vision_attitude.q3=quaternion[2];
                  vision_attitude.q4=quaternion[3];
                  vision_orientation_last_received=ros::SteadyTime::now().toSec();
                }
              }
              if(!std::isfinite(pose.roll) || !std::isfinite(pose.pitch) ||
                 !std::isfinite(pose.yaw) || !std::isfinite(pose.x) ||
                 !std::isfinite(pose.y) || !std::isfinite(pose.z)){
                ROS_WARN_THROTTLE(1.0, "Dropping pose message with non-finite values");
                break;
              }
							odom_pub.header.frame_id = "map";
							odom_pub.header.stamp = ros::Time::now();
							float quaternion_odom[4];
							mavlink_euler_to_quaternion(pose.roll, -pose.pitch, -pose.yaw, quaternion_odom);
							odom_pub.pose.pose.orientation.w=quaternion_odom[0];
							odom_pub.pose.pose.orientation.x=quaternion_odom[1];
							odom_pub.pose.pose.orientation.y=quaternion_odom[2];
							odom_pub.pose.pose.orientation.z=quaternion_odom[3];
							odom_pub.pose.pose.position.x=pose.x*0.01;
							odom_pub.pose.pose.position.y=-pose.y*0.01;
              odom_pub.pose.pose.position.z=pose.z*0.01;
              last_fcu_pose_wall=ros::WallTime::now().toSec();
              odom_pub.twist.twist.linear.x=position.vx*0.01;
              odom_pub.twist.twist.linear.y=-position.vy*0.01;
              odom_pub.twist.twist.linear.z=position.vz*0.01;
              odom_global.publish(odom_pub);
							if(use_uwb&&(position.lat==0||position.lon==0)){
								break;
							}
              if(br != nullptr) {
                  tf::Transform transform;
                  transform.setOrigin(tf::Vector3(odom_pub.pose.pose.position.x, 
                                                odom_pub.pose.pose.position.y, 
                                                odom_pub.pose.pose.position.z));
                  tf::Quaternion q(odom_pub.pose.pose.orientation.x,
                                  odom_pub.pose.pose.orientation.y,
                                  odom_pub.pose.pose.orientation.z,
                                  odom_pub.pose.pose.orientation.w);
                  transform.setRotation(q);
                  
                  br->sendTransform(tf::StampedTransform(transform, 
                                                        odom_pub.header.stamp, 
                                                        "world", 
                                                        "drone1_base_link"));
              }
							odomPose.header = odom_pub.header;
							odomPose.pose = odom_pub.pose.pose;
							path_pub.header.stamp = odom_pub.header.stamp;
							path_pub.poses.push_back(odomPose);
							path_pub.header.frame_id = "map";
							path_global.publish(path_pub);
							break;

            case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED://仅机载电脑接收该数据包
              if(telemetry_only || flight_commands_only) break;
              mavlink_msg_set_position_target_local_ned_decode(&msg_received, &set_position_target);
              if(set_position_target.coordinate_frame==MAV_FRAME_MISSION){//设置自主飞行的goal point,把前右上坐标转换为前左上
                goal_pub.header.frame_id = "map";
                goal_pub.header.stamp = ros::Time::now();
                goal_pub.pose.position.x=set_position_target.x;
                goal_pub.pose.position.y=-set_position_target.y;
                goal_pub.pose.position.z=set_position_target.z;
                goal.publish(goal_pub);
              }
              break;

						case MAVLINK_MSG_ID_ATTITUDE_QUATERNION:
							mavlink_msg_attitude_quaternion_decode(&msg_received, &attitude_quaternion);
							{
							  const double norm=orientation_norm(attitude_quaternion);
							  imu_orientation_received=std::isfinite(norm) && norm>1.0e-6;
							  if(imu_orientation_received) imu_orientation_last_received=ros::SteadyTime::now().toSec();
							}
							// printf("q1,q2,q3,q4,g1,g2,g3: %f %f %f %f %f %f %f\n",attitude_quaternion.q1, attitude_quaternion.q2, attitude_quaternion.q3, attitude_quaternion.q4,
							// 																																																								attitude_quaternion.rollspeed, attitude_quaternion.pitchspeed, attitude_quaternion.yawspeed );
							break;

						default:
							// printf("msgid: %d\n", msg_received.msgid);
							break;
					}
			}
		}
	}
}

void odomHandler(const nav_msgs::Odometry::ConstPtr& odom)
{
	if(time_odom<=time_start||mav_chan == MAVLINK_COMM_0){//USB传输无需降频
		time_odom=ros::Time::now().toSec();
	}else{
		if(ros::Time::now().toSec()-time_odom<0.1){//用网络通信，如果odom频率过高进行降频，降至10hz以下
			return;
		}
		time_odom=ros::Time::now().toSec();
	}

  Eigen::Vector3f position_map ((float)odom->pose.pose.position.x+odom_init_x, -((float)odom->pose.pose.position.y+odom_init_y), -((float)odom->pose.pose.position.z+odom_init_z)) ;
  float quaternion_odom[4]={(float)odom->pose.pose.orientation.w,
                            (float)odom->pose.pose.orientation.x,
                            (float)odom->pose.pose.orientation.y,
                            (float)odom->pose.pose.orientation.z};

  float roll, pitch, yaw;
  mavlink_quaternion_to_euler(quaternion_odom, &roll, &pitch, &yaw);
  printf("x:%f,y:%f,z:%f,yaw:%f\n",position_map.x(),position_map.y(),position_map.z(),-yaw);

  mavlink_message_t msg_local_position_ned, msg_attitude;
  mavlink_attitude_t attitude;
  mavlink_local_position_ned_t local_position_ned;

  attitude.yaw = -yaw;
  mavlink_msg_attitude_encode(mavlink_system.sysid, mavlink_system.compid, &msg_attitude, &attitude);
  mavlink_send_msg(mav_chan, &msg_attitude);

  local_position_ned.x=position_map.x();
  local_position_ned.y=position_map.y();
  local_position_ned.z=position_map.z();
  mavlink_msg_local_position_ned_encode(mavlink_system.sysid, mavlink_system.compid, &msg_local_position_ned, &local_position_ned);
  mavlink_send_msg(mav_chan, &msg_local_position_ned);
}

void motionHandler(const geometry_msgs::PoseStamped::ConstPtr& odom)
{
	if(time_odom<=time_start||mav_chan == MAVLINK_COMM_0){//USB传输无需降频
		time_odom=ros::Time::now().toSec();
	}else{
		if(ros::Time::now().toSec()-time_odom<0.1){//用网络通信，如果odom频率过高进行降频，降至10hz以下
			return;
		}
		time_odom=ros::Time::now().toSec();
	}

  Eigen::Vector3f position_map ((float)odom->pose.position.x, -(float)odom->pose.position.y, -(float)odom->pose.position.z) ;
  float quaternion_odom[4]={(float)odom->pose.orientation.w,
                            (float)odom->pose.orientation.x,
                            (float)odom->pose.orientation.y,
                            (float)odom->pose.orientation.z};

  float roll, pitch, yaw;
  mavlink_quaternion_to_euler(quaternion_odom, &roll, &pitch, &yaw);
  printf("x:%f,y:%f,z:%f,yaw:%f\n",position_map.x(),position_map.y(),position_map.z(),-yaw);
  //动捕一般为前左上坐标系，需要改为前右下坐标系发给飞控
  mavlink_message_t msg_local_position_ned, msg_attitude;
  mavlink_attitude_t attitude;
  mavlink_local_position_ned_t local_position_ned;

  attitude.yaw = -yaw;
  mavlink_msg_attitude_encode(mavlink_system.sysid, mavlink_system.compid, &msg_attitude, &attitude);
  mavlink_send_msg(mav_chan, &msg_attitude);

  local_position_ned.x=position_map.x();
  local_position_ned.y=position_map.y();
  local_position_ned.z=position_map.z();
  mavlink_msg_local_position_ned_encode(mavlink_system.sysid, mavlink_system.compid, &msg_local_position_ned, &local_position_ned);
  mavlink_send_msg(mav_chan, &msg_local_position_ned);
}

void cmdHandler(const std_msgs::Int16::ConstPtr& cmd){
  switch(cmd->data){
    case 1:
        mav_send_arm();
        break;
    case 2:
        mav_send_disarm();
        break;
    case 3:
        mav_send_takeoff();
        break;
    case 4:
        mav_send_land();
        break;
    case 1011:
        mav_send_follow(1.0f);
        break;
    case 1012:
        mav_send_follow(2.0f);
        break;
    case 1013:
        mav_send_follow(3.0f);
        break;
    case 1015:
        mav_send_follow(5.0f);
        break;
    default:
        break;
  }
}

void missionHandler(const std_msgs::Float32MultiArray::ConstPtr& mission){
    float yaw=0.0f, yaw_rate=0.0f;
    float px=0.0f, py=0.0f, pz=0.0f;
    float vx=0.0f, vy=0.0f, vz=0.0f;
    float ax=0.0f, ay=0.0f, az=0.0f;
    if (mission->data.size() == 11){
      yaw=mission->data[0];
      yaw_rate=mission->data[1];
      px=mission->data[2];
      py=mission->data[3];
      pz=mission->data[4];
      vx=mission->data[5];
      vy=mission->data[6];
      vz=mission->data[7];
      ax=mission->data[8];
      ay=mission->data[9];
      az=mission->data[10];
      mav_send_target(
        px, py, pz,
        vx, vy, vz,
        ax, ay, az,
        yaw, yaw_rate
      );
    }
}

void gnssHandler(const sensor_msgs::NavSatFix::ConstPtr& gnss){
  if(gnss->latitude==0.0f||gnss->longitude==0.0f||get_gnss_origin||offboard){
    return;
  }
  mavlink_message_t msg_gnss_origin;
	gps_global_origin.latitude=gnss->latitude*1e7;
	gps_global_origin.longitude=gnss->longitude*1e7;
	gps_global_origin.altitude=gnss->altitude*100;//m->cm
	mavlink_msg_set_gps_global_origin_encode(mavlink_system.sysid, mavlink_system.compid, &msg_gnss_origin, &gps_global_origin);
	mavlink_send_msg(mav_chan, &msg_gnss_origin);//远程电脑发给飞控
}

void originHandler(const sensor_msgs::NavSatFix::ConstPtr& gnss){
  mavlink_message_t msg_gnss_origin;
	gps_global_origin.latitude=gnss->latitude*1e7;
	gps_global_origin.longitude=gnss->longitude*1e7;
	gps_global_origin.altitude=gnss->altitude*100;//m->cm
	mavlink_msg_set_gps_global_origin_encode(mavlink_system.sysid, mavlink_system.compid, &msg_gnss_origin, &gps_global_origin);
	mavlink_send_msg(mav_chan, &msg_gnss_origin);//机载电脑发给飞控
}

int main(int argc, char **argv) {

  ros::init(argc, argv, "fcu_bridge_001");
  ros::NodeHandle nh("~");
  nh.param("DRONE_IP", drone_ip, string("192.168.0.201"));
  nh.param("DRONE_PORT", drone_port, 333);
  nh.param("USB_PORT", usb_port, string("/dev/ttyACM0"));
  nh.param("BANDRATE", bandrate, 460800);
  nh.param("channel", channel, 1);
  nh.param("offboard", offboard, false);
  nh.param("use_uwb", use_uwb, true);
  nh.param("set_goal", set_goal, false);
  nh.param("simple_target", simple_target, true);
  nh.param("telemetry_only", telemetry_only, false);
  nh.param("flight_commands_only", flight_commands_only, false);
  nh.param("square_control_enabled", square_control_enabled, false);
  nh.param("square_max_radius", square_max_radius, 6.8);
  nh.param("heartbeat_as_onboard_controller", heartbeat_as_onboard_controller, false);
  nh.param("mavlink_system_id", mavlink_system_id, 254);
  nh.param("fcu_target_system_id", fcu_target_system_id, 1);
  nh.param("fcu_target_component_id", fcu_target_component_id, 1);
  nh.param("heartbeat_armed_state_reliable", heartbeat_armed_state_reliable, true);
  nh.param("vendor_legacy_command_ack", vendor_legacy_command_ack, false);
  nh.param("imu_rate_hz", imu_rate_hz, 50.0);
  nh.param("scaled_imu_accel_scale", scaled_imu_accel_scale, 0.001);
  nh.param("imu_frame_id", imu_frame_id, string("imu_link"));
  nh.param("imu_orientation_timeout", imu_orientation_timeout, 1.0);
  nh.param("use_vision_attitude", use_vision_attitude, false);
  if((channel!=0 && channel!=1) || bandrate<=0 ||
     mavlink_system_id<1 || mavlink_system_id>255 ||
     fcu_target_system_id<1 || fcu_target_system_id>255 ||
     fcu_target_component_id<1 || fcu_target_component_id>255 ||
     !std::isfinite(imu_rate_hz) || imu_rate_hz<1.0 || imu_rate_hz>1000.0 ||
     !std::isfinite(scaled_imu_accel_scale) || scaled_imu_accel_scale<=0.0 ||
     !std::isfinite(imu_orientation_timeout) || imu_orientation_timeout<=0.0 || imu_frame_id.empty() ||
     !std::isfinite(square_max_radius) || square_max_radius<=0.0){
    ROS_FATAL("Invalid serial/IMU parameters: channel must be 0/1, baud positive, "
      "sender/target ids 1..255, rate 1..1000 Hz, scale/timeout positive, frame nonempty");
    return 1;
  }
  if(telemetry_only){
    offboard=false;
    set_goal=false;
    if(mavlink_system_id==254){
      ROS_WARN("telemetry_only overrides MAVLink sysid 254 with 253 to avoid vendor force-autonomy behavior");
      mavlink_system_id=253;
    }
  }
  if(flight_commands_only){
    if(telemetry_only || channel!=0 || mavlink_system_id==254){
      ROS_FATAL("flight_commands_only requires serial, telemetry_only=false, and sender sysid other than 254");
      return 1;
    }
    offboard=false;
    set_goal=false;
    heartbeat_armed_state_reliable=false;
  }
  if(square_control_enabled && !flight_commands_only){
    ROS_FATAL("square_control_enabled requires flight_commands_only");
    return 1;
  }
  nh.param("odom_init_x", odom_init_x, float(0.0));
  nh.param("odom_init_y", odom_init_y, float(0.0));
  nh.param("odom_init_z", odom_init_z, float(0.0));
  nh.param("log_all_mavlink_msgids", log_all_mavlink_msgids, false);
  nh.param("log_mavlink_tx", log_mavlink_tx, false);
  mav_chan=(mavlink_channel_t)channel;
  ROS_INFO("FCU transport=%s telemetry_only=%s flight_commands_only=%s requested_imu_rate=%.1f Hz",
    channel==0 ? "serial" : "TCP", telemetry_only ? "true" : "false",
    flight_commands_only ? "true" : "false", imu_rate_hz);
  mavlink_system.sysid=static_cast<uint8_t>(mavlink_system_id);
  mavlink_system.compid=MAV_COMP_ID_MISSIONPLANNER;
  const bool onboard_heartbeat=offboard || heartbeat_as_onboard_controller;
  ROS_INFO("MAVLink heartbeat identity: sysid=%u type=%s (%u), offboard_control=%s, "
    "target=%d/%d, heartbeat_armed_state_reliable=%s",
    static_cast<unsigned int>(mavlink_system.sysid),
    onboard_heartbeat ? "ONBOARD_CONTROLLER" : "GCS",
    static_cast<unsigned int>(onboard_heartbeat ? MAV_TYPE_ONBOARD_CONTROLLER : MAV_TYPE_GCS),
    offboard ? "true" : "false", fcu_target_system_id, fcu_target_component_id,
    heartbeat_armed_state_reliable ? "true" : "false");

  ros::Rate loop_rate(200);
  gnss_global = nh.advertise<sensor_msgs::NavSatFix>("gnss_global_001",100);
  battery = nh.advertise<sensor_msgs::BatteryState>("battery_state", 10);
  fcu_base_mode_pub = nh.advertise<std_msgs::UInt8>("fcu_base_mode", 10);
  fcu_custom_mode_pub = nh.advertise<std_msgs::UInt32>("fcu_custom_mode", 10);
  fcu_system_status_pub = nh.advertise<std_msgs::UInt8>("fcu_system_status", 10);
  imu_global = nh.advertise<sensor_msgs::Imu>("imu_global_001",100);
  odom_global = nh.advertise<nav_msgs::Odometry>("odom_global_001",100);
  path_global = nh.advertise<nav_msgs::Path>("path_global_001", 100);
  goal=nh.advertise<geometry_msgs::PoseStamped>("goal_001", 100);
  if(flight_commands_only){
    arm_service=nh.advertiseService("arm", arm_service_handler);
    takeoff_service=nh.advertiseService("takeoff", takeoff_service_handler);
    land_service=nh.advertiseService("land", land_service_handler);
    disarm_service=nh.advertiseService("disarm", disarm_service_handler);
    if(square_control_enabled){
      square_target_sub=nh.subscribe<geometry_msgs::PointStamped>(
        "square_target", 10, squareTargetHandler,
        ros::TransportHints().tcpNoDelay());
    }
  }else if(!telemetry_only){
    gnss_origin=nh.subscribe<sensor_msgs::NavSatFix>("gnss_origin",100, originHandler, ros::TransportHints().tcpNoDelay());
    gnss_001=nh.subscribe<sensor_msgs::NavSatFix>("gnss_global_001", 100, gnssHandler, ros::TransportHints().tcpNoDelay());
    odom=nh.subscribe<nav_msgs::Odometry>("odometry_001", 100, odomHandler, ros::TransportHints().tcpNoDelay());
    cmd=nh.subscribe<std_msgs::Int16>("command", 100, cmdHandler, ros::TransportHints().tcpNoDelay());
    mission=nh.subscribe<std_msgs::Float32MultiArray>("mission_001", 100, missionHandler, ros::TransportHints().tcpNoDelay());
    motion=nh.subscribe<geometry_msgs::PoseStamped>("motion_001", 100, motionHandler, ros::TransportHints().tcpNoDelay());
  }
  command = nh.advertise<std_msgs::Int16>("command",100);
  path_target_pub = nh.advertise<nav_msgs::Path>("path_target_001", 100);
  uwb_distance = nh.advertise<std_msgs::Float32MultiArray>("uwb_distance",100);
  uwb_distance_pub.layout.dim.push_back(std_msgs::MultiArrayDimension());
  uwb_distance_pub.layout.dim[0].label = "uwb_distance";
  uwb_distance_pub.layout.dim[0].size = 7;
  uwb_distance_pub.layout.dim[0].stride = 1;
  uwb_distance_pub.data.resize(7);
  ros::Duration(1.0).sleep();
  if(set_goal){
    cmd_pub.data=101;
    command.publish(cmd_pub);
  }
  if(offboard){
    cmd_pub.data=102;
    command.publish(cmd_pub);
  }

  rbInit(&mav_buf_send, TxBuffer, BUF_SIZE);
	rbInit(&mav_buf_receive, RxBuffer, BUF_SIZE);
  br = new tf::TransformBroadcaster;
  if(mav_chan==MAVLINK_COMM_0){
    open_serial_link();
  }else{
    socket_cli=socket(AF_INET, SOCK_STREAM, 0);
    if(socket_cli < 0){
      printf("socket error!\n");
      return -1;
    }

    memset(&drone_addr, 0, sizeof(drone_addr));
    drone_addr.sin_family      = AF_INET;
    drone_addr.sin_port        = htons(drone_port);
    drone_addr.sin_addr.s_addr = inet_addr(drone_ip.c_str());
    printf("fcu_bridge 001 connecting...\n");

    get_drone=connect(socket_cli, (struct sockaddr*)&drone_addr, sizeof(drone_addr));

	    if(get_drone<0){
	      printf("fcu_bridge 001 connect error!\n");
	      return -1;
	    }else{
	      printf("fcu_bridge 001 connect succeed!\n");
	    }
	    int tcp_delay=1;
	    setsockopt(socket_cli, IPPROTO_TCP, TCP_NODELAY,
	      (void*)&tcp_delay, sizeof(tcp_delay));
	    int flag = fcntl(socket_cli,F_GETFL,0);//获取socket_cli当前的状态
	    if(flag<0){
	      printf("fcntl F_GETFL fail");
	      close(socket_cli);
	      return -1;
	    }
	    fcntl(socket_cli, F_SETFL, flag | O_NONBLOCK);//设置为非阻塞态
	  }

	time_start=ros::Time::now().toSec();

  int n=0;
  while (ros::ok()) {
    ros::spinOnce();
		if(square_session_active){
		  const double elapsed=ros::WallTime::now().toSec()-square_last_target_wall;
		  const double limit=square_targets_started ? 1.5 : 20.0;
		  if(elapsed>limit){
		    ROS_ERROR("Square target watchdog expired; requesting FCU land");
		    request_square_land();
		    square_session_active=false;
		  }
		}
    if(square_control_enabled) dispatch_square_land_if_ready();
		if(mav_chan==MAVLINK_COMM_0){
      if(!ser.isOpen() && !open_serial_link()){
        loop_rate.sleep();
        continue;
      }
      try{
        const size_t available=std::min(ser.available(), sizeof(buffer)-1);
        n=available ? static_cast<int>(ser.read(buffer, available)) : 0;
      }catch(const std::exception& e){
        ROS_WARN("Serial receive failed; reconnecting: %s", e.what());
        close_serial_link();
        loop_rate.sleep();
        continue;
      }
    }else{
      n=recv(socket_cli, buffer, sizeof(buffer), 0);
    }
    if(n>0){
	      for(uint16_t i=0; i<n; i++){
	        rbPush(&mav_buf_receive, buffer[i]);
	        if(mav_buf_receive.flagOverflow){
	          ROS_WARN_THROTTLE(1.0, "[MAVLink RX buffer] overflow; incoming bytes are being dropped");
	          mav_buf_receive.flagOverflow=0;
	        }
	      }
	    }
 	  parse_data();
    try{ flush_data(); }
    catch(const std::exception& e){
      if(mav_chan!=MAVLINK_COMM_0) throw;
      ROS_WARN("Serial send failed; reconnecting: %s", e.what());
      close_serial_link();
    }
    loop_rate.sleep();
  }
	if(mav_chan==MAVLINK_COMM_0){
	  close_serial_link();
	}else{
	  close(socket_cli);
	}
  return 0;
}
