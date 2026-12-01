"""Compile actual serial bridge framing/parsing methods against minimal IO stubs.
This tests application logic, not ROS2 ABI or Linux serial drivers.
Run: python tests/test_host_serial.py (g++ required).
"""
from pathlib import Path
import re, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[1]
s=(ROOT/'jetson_code/COSRM-pkg-master/stm32_serial/src/motor_angle_set.cpp').read_text()
def method(name):
    m=re.search(r'^    (?:static )?[\w:<>]+ '+name+r'\([^;]*?\)(?: const)?\s*\{',s,re.M)
    assert m,name
    end=s.index('{',m.start())+1;depth=1
    while depth:
        if s[end]=='{':depth+=1
        elif s[end]=='}':depth-=1
        end+=1
    return s[m.start():end]
pre=r"""
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <cassert>
#include <iostream>
#define RCLCPP_ERROR_THROTTLE(...) ((void)0)
struct MotorState {std::vector<int32_t> position,torque;};
namespace std_msgs { namespace msg {
 struct String {std::string data;};struct UInt8{uint8_t data;};
 struct Float64MultiArray {std::vector<double> data;};
}}
template<class T>struct Publisher {std::vector<T> output;void publish(T m){output.push_back(m);}};
struct Serial {
 std::string incoming;std::vector<uint8_t> outgoing; bool fail=false,partial=false;
 size_t write(const std::vector<uint8_t>& f){if(fail)throw std::runtime_error("TX failure");outgoing=f;return partial?1:f.size();}
 size_t available(){return incoming.size();}
 std::string read(size_t n){auto v=incoming.substr(0,n);incoming.erase(0,n);return v;}
};
struct Bridge {
 using Clock=std::chrono::steady_clock;
 Serial serial_;std::string buffer_;std::vector<int32_t> pending_position_;
 Clock::time_point last_byte_=Clock::now(),last_packet_{},last_control_{},control_sent_{},stats_time_=Clock::now();
 int frame_timeout_ms_=1000,motor_count_=9,firmware_count_=0,firmware_state_=3,firmware_result_=0,pending_action_=0,requested_count_=9;
 uint16_t sequence_=0;bool configured_=false,pending_=false,locked_=true;
 uint64_t tx_frames_=0,rx_frames_=0,io_errors_=0,command_frames_=0,tx_bytes_=0,rx_bytes_=0;
 std::shared_ptr<Publisher<MotorState>> state_pub_=std::make_shared<Publisher<MotorState>>();
 std::shared_ptr<Publisher<std_msgs::msg::String>> control_pub_=std::make_shared<Publisher<std_msgs::msg::String>>(),pause_pub_=std::make_shared<Publisher<std_msgs::msg::String>>();
 std::shared_ptr<Publisher<std_msgs::msg::UInt8>> count_pub_=std::make_shared<Publisher<std_msgs::msg::UInt8>>();
 std::shared_ptr<Publisher<std_msgs::msg::Float64MultiArray>> stats_pub_=std::make_shared<Publisher<std_msgs::msg::Float64MultiArray>>();
"""
methods='\n'.join(method(n) for n in ['online','motionAllowed','publishStats','publishControl','requestControl','append16','writeFrame','sendChecked','sendAngles','numbers','handleControl','readSerial'])

tests=r"""
};
static std::string feedback(int count) {
 std::string p="Position:[",t="Torque:[";
 for(int i=1;i<=count;i++){if(i>1){p+=",";t+=",";}p+=std::to_string(i);t+=std::to_string(-i);}
 return p+"]\n"+t+"]\n";
}
static void ack(Bridge& b,int n,int state,int result=0) {b.handleControl({1,n,state,b.sequence_,result});}
int main(){
 Bridge b;std::vector<int16_t> q(9,4000);assert(b.sendAngles(q)==-1);
 assert(b.requestControl(0,9));assert(b.pending_ && b.serial_.outgoing.size()==6 && b.serial_.outgoing[0]==5);
 assert(b.serial_.outgoing[1]==0 && b.serial_.outgoing[2]==9 && b.serial_.outgoing[4]==1);
 assert(b.pause_pub_->output.back().data=="p");
 unsigned sum=0;for(auto x:b.serial_.outgoing)sum+=x;assert((sum&255)==255);
 b.handleControl({1,9,3,0,0});assert(b.pending_ && !b.configured_); // stale ACK
 assert(!b.requestControl(3,9));ack(b,9,3);assert(!b.pending_ && b.configured_ && !b.motionAllowed());
 assert(b.count_pub_->output.back().data==9);
 assert(b.requestControl(3,9));ack(b,9,0);assert(!b.motionAllowed()); // need actual feedback
 const auto pair=feedback(9);
 for(char c:pair){b.serial_.incoming+=c;b.readSerial();}
 assert(b.rx_frames_==1 && b.state_pub_->output[0].torque[8]==-9 && b.motionAllowed());
 auto tx=b.tx_frames_;assert(b.sendAngles(q)>=0 && b.command_frames_==1 && b.tx_frames_==tx+1);
 assert(b.serial_.outgoing.size()==20 && b.serial_.outgoing[0]==1);
 sum=0;for(auto x:b.serial_.outgoing)sum+=x;assert((sum&255)==255);
 assert(!b.requestControl(0,4)); // active gate blocks count change
 tx=b.tx_frames_;q.resize(4);assert(b.sendAngles(q)==-1 && b.tx_frames_==tx);
 q.resize(9,4000);q[0]=-1;assert(b.sendAngles(q)==-1);q[0]=4000;
 b.last_packet_-=std::chrono::seconds(2);assert(b.sendAngles(q)==-1);
 b.serial_.incoming=pair;b.readSerial();assert(b.motionAllowed());
 b.serial_.fail=true;assert(b.sendAngles(q)==-1 && b.io_errors_==1 && b.locked_);b.serial_.fail=false;
 assert(b.requestControl(1,9));assert(!b.motionAllowed());ack(b,9,1);assert(b.locked_);
 assert(b.requestControl(3,9));ack(b,9,0);assert(b.sendAngles(q)>=0);
 b.serial_.partial=true;assert(b.sendAngles(q)==-1 && b.io_errors_==2 && b.locked_);b.serial_.partial=false;
 assert(b.requestControl(2,9));ack(b,9,2);assert(b.locked_);
 auto rx=b.rx_frames_;
 b.serial_.incoming=pair+pair+pair;b.readSerial();assert(b.rx_frames_==rx+3);
 b.serial_.incoming="Torque:[1,2,3,4,5,6,7,8,9]";b.readSerial();assert(b.rx_frames_==rx+3);
 b.serial_.incoming="Position:[1,2,3,4]Torque:[1,2,3,4,5,6,7,8,9]";b.readSerial();assert(b.rx_frames_==rx+3);
 b.serial_.incoming="Position:[1,2,3,4,5,6,7,8,9]";b.readSerial();
 b.last_byte_-=std::chrono::seconds(2);b.serial_.incoming="Torque:[1,2,3,4,5,6,7,8,9]";b.readSerial();assert(b.rx_frames_==rx+3);
 assert(Bridge::numbers("Position:[1junk,2,3,4,5,6,7,8,9]",0).empty());
 b.serial_.incoming=std::string(5000,'x');b.readSerial();b.readSerial();assert(b.buffer_.empty());
 b.serial_.incoming=pair;b.readSerial();assert(b.rx_frames_==rx+4);
 for(int count: {1,4,31}) {
  assert(b.requestControl(0,count));ack(b,count,3);
  assert(b.motor_count_==count && b.configured_ && !b.motionAllowed() && b.last_packet_==Bridge::Clock::time_point{});
  assert(b.requestControl(3,count));ack(b,count,0);assert(!b.motionAllowed());
  b.serial_.incoming=feedback(count);b.readSerial();assert(b.motionAllowed());
  q.assign(count,4000);assert(b.sendAngles(q)>=0 && b.serial_.outgoing.size()==2U*count+2);
  assert(b.requestControl(1,count));ack(b,count,1);
 }
 assert(!b.requestControl(0,0) && !b.requestControl(0,32));
 assert(b.requestControl(0,4));assert(b.requestControl(1,31)); // stop preempts pending config
 ack(b,31,1,3);assert(b.locked_ && !b.pending_ && !b.motionAllowed());
 assert(b.requestControl(0,4));ack(b,4,3);assert(b.configured_);
 assert(b.requestControl(3,4));ack(b,4,0);b.serial_.incoming=feedback(4);b.readSerial();assert(b.motionAllowed());
 b.last_control_-=std::chrono::seconds(2);assert(!b.motionAllowed());
 b.handleControl({1,9,3,b.sequence_,0});assert(!b.configured_ && b.locked_); // firmware reset/count mismatch
 b.command_frames_=40;b.rx_frames_=100;b.tx_bytes_=800;b.rx_bytes_=12000;b.io_errors_=3;
 b.publishStats(b.stats_time_+std::chrono::seconds(2));
 const auto& rates=b.stats_pub_->output.back().data;
 assert(rates[0]==20 && rates[1]==50 && rates[2]==400 && rates[3]==6000 && rates[4]==3);
 assert(b.command_frames_==0 && b.rx_frames_==0 && b.tx_bytes_==0 && b.rx_bytes_==0 && b.io_errors_==3);
 b.publishStats(b.stats_time_+std::chrono::seconds(1));assert(b.stats_pub_->output.back().data[0]==0);
 assert(b.control_pub_->output.back().data.find("\"sequence\":")!=std::string::npos);
 std::cout<<"PASS: firmware handshake, stale ACK, dynamic counts, motion gates/stop/preemption, TX failures, fragmented/malformed/stale feedback, actual elapsed-time rates\n";
}
"""
with tempfile.TemporaryDirectory(prefix='arm_host_test_') as d:
    p=Path(d)/'test.cpp';exe=Path(d)/'test.exe';p.write_text(pre+methods+tests)
    subprocess.run(['g++','-std=c++14','-O2',str(p),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
