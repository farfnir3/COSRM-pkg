"""Compile actual serial bridge framing/parsing methods against minimal IO stubs.
This tests application logic, not ROS2 ABI or Linux serial drivers.
Run: python tests/test_host_serial.py (g++ required).
"""
from pathlib import Path
import re, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[1]
s=(ROOT/'jetson_code/COSRM-pkg-master/stm32_serial/src/motor_angle_set.cpp').read_text()
def method(name):
    m=re.search(r'^    (?:static )?[\w:<>]+ '+name+r'\([^;]*?\)\s*\{',s,re.M)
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
struct Publisher {std::vector<MotorState> output; void publish(MotorState m){output.push_back(m);}};
struct Serial {
 std::string incoming;std::vector<uint8_t> outgoing; bool fail=false;
 size_t write(const std::vector<uint8_t>& f){if(fail)throw std::runtime_error("TX failure");outgoing=f;return f.size();}
 size_t available(){return incoming.size();}
 std::string read(size_t n){auto v=incoming.substr(0,n);incoming.erase(0,n);return v;}
};
struct Bridge {
 using Clock=std::chrono::steady_clock;
 Serial serial_;std::string buffer_;std::vector<int32_t> pending_position_;
 Clock::time_point last_byte_=Clock::now(),last_packet_=Clock::now();
 int frame_timeout_ms_=1000;uint64_t tx_frames_=0,rx_frames_=0,io_errors_=0;
 std::shared_ptr<Publisher> state_pub_=std::make_shared<Publisher>();
"""
methods='\n'.join(method(n) for n in ['append16','writeFrame','sendChecked','sendAngles','numbers','readSerial'])
tests=r"""
};
int main(){
 Bridge b;std::vector<int16_t> q(9,4000);assert(b.sendAngles(q)>=0);
 assert(b.serial_.outgoing.size()==20 && b.serial_.outgoing[0]==1);
 unsigned sum=0;for(auto x:b.serial_.outgoing)sum+=x;assert((sum&255)==255);
 q.resize(4);assert(b.sendAngles(q)==-1 && b.tx_frames_==1);
 q.resize(9,4000);q[0]=-1;assert(b.sendAngles(q)==-1);
 q[0]=4000;b.serial_.fail=true;assert(b.sendAngles(q)==-1 && b.io_errors_==1);b.serial_.fail=false;
 const std::string pair="Position:[1, 2, 3, 4, 5, 6, 7, 8, 9]\nTorque:[-1,-2,-3,-4,-5,-6,-7,-8,-9]\n";
 for(char c:pair){b.serial_.incoming+=c;b.readSerial();}
 assert(b.rx_frames_==1 && b.state_pub_->output[0].torque[8]==-9);
 b.serial_.incoming=pair+pair+pair;b.readSerial();assert(b.rx_frames_==4);
 b.serial_.incoming="Torque:[1,2,3,4,5,6,7,8,9]";b.readSerial();assert(b.rx_frames_==4);
 b.serial_.incoming="Position:[1,2,3,4]Torque:[1,2,3,4,5,6,7,8,9]";b.readSerial();assert(b.rx_frames_==4);
 b.serial_.incoming="Position:[1,2,3,4,5,6,7,8,9]";b.readSerial();
 b.last_byte_-=std::chrono::seconds(2);b.serial_.incoming="Torque:[1,2,3,4,5,6,7,8,9]";b.readSerial();assert(b.rx_frames_==4);
 assert(Bridge::numbers("Position:[1junk,2,3,4,5,6,7,8,9]",0).empty());
 b.serial_.incoming=std::string(5000,'x');b.readSerial();b.readSerial();assert(b.buffer_.empty());
 b.serial_.incoming=pair;b.readSerial();assert(b.rx_frames_==5);
 std::cout<<"PASS: host 20-byte frame/checksum, 9-motor validation, TX failure, byte fragmentation, multi-scan reads, signed torque, incomplete/invalid/stale feedback, buffer recovery\n";
}
"""
with tempfile.TemporaryDirectory(prefix='arm_host_test_') as d:
    p=Path(d)/'test.cpp';exe=Path(d)/'test.exe';p.write_text(pre+methods+tests)
    subprocess.run(['g++','-std=c++14','-O2',str(p),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
