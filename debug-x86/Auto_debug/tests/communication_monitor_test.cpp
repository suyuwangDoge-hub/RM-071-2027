#include "io/cboard.hpp"
#include "tools/plotter.hpp"
#include <arpa/inet.h>
#include <fcntl.h>
#include <pty.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>

using namespace std::chrono_literals;
static uint16_t test_udp_port;
static void check(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}
static void frame(int fd, uint32_t id, uint8_t flags, std::array<uint8_t,8> data = {})
{
  std::array<uint8_t,16> bytes{0xaa,0x11,flags};
  for (int i=0;i<4;++i) bytes[3+i]=id>>(8*i);
  std::copy(data.begin(),data.end(),bytes.begin()+7);
  bytes[15]=0x55;
  check(::write(fd,bytes.data(),bytes.size())==16,"PTY input write");
}
static nlohmann::json wait_for(io::CBoard & board, std::function<bool(const nlohmann::json &)> ready)
{
  for (int i=0;i<200;++i) {
    auto data=board.status();
    if (!data.empty() && ready(data)) return data;
    std::this_thread::sleep_for(10ms);
  }
  throw std::runtime_error("Timed out waiting for monitor snapshot");
}
static std::string config(const char * port, bool verified)
{
  char path[]="/tmp/can-monitor-test-XXXXXX";
  int fd=mkstemp(path); check(fd>=0,"mkstemp"); ::close(fd);
  std::ofstream out(path);
  out << "quaternion_canid: 256\nbullet_speed_canid: 257\nsend_canid: 255\n"
      << "can_backend: damiao_usb\ndamiao_port: " << port << "\n"
      << "damiao_serial_baud: 921600\ndamiao_can_bitrate: 0\n"
      << "can_tx_enabled: " << (verified?"true":"false") << "\n"
      << "can_protocol_verified: " << (verified?"true":"false") << "\n"
      << "can_telemetry_port: " << test_udp_port << "\n"
      << "feedback_timeout_ms: 5000\nimu_timeout_ms: 50\n";
  return path;
}
int main()
{
  try {
    // Serialization compatibility, null omission, and one group per UDP datagram.
    int udp=socket(AF_INET,SOCK_DGRAM,0);
    sockaddr_in addr{}; addr.sin_family=AF_INET; addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    check(bind(udp,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0,"UDP bind");
    socklen_t length=sizeof(addr); getsockname(udp,reinterpret_cast<sockaddr*>(&addr),&length);
    test_udp_port=ntohs(addr.sin_port);
    timeval timeout{1,0}; setsockopt(udp,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
    auto receive=[&] { char bytes[2048]; auto n=recv(udp,bytes,sizeof(bytes),0); check(n>0,"UDP receive"); return std::string(bytes,n); };
    tools::Plotter json("127.0.0.1",ntohs(addr.sin_port));
    json.plot({{"value",42}}); check(nlohmann::json::parse(receive())["value"]==42,"JSON compatibility");
    tools::Plotter influx("127.0.0.1",ntohs(addr.sin_port),"influx","project");
    influx.plot({{"comm",{{"count",2},{"yaw",nullptr}}},{"can",{{"std_0x201_rtr0",{{"rate_hz",3}}}}}});
    auto wire=receive()+"\n"+receive();
    check(wire.find("project/comm count=2")!=std::string::npos,"Influx comm");
    check(wire.find("project/can/std_0x201_rtr0 rate_hz=3")!=std::string::npos,"Influx ID");
    check(wire.find("yaw") == std::string::npos,"Unknown angle omitted");
    int master,slave; char port[128];
    check(openpty(&master,&slave,port,nullptr,nullptr)==0,"openpty");
    auto path=config(port,false);
    {
      io::CBoard board(path);
      bool busy=false;
      try { io::CBoard second(path); } catch (const std::exception &) { busy=true; }
      check(busy,"Second reader must be rejected");
      for(int i=0;i<20;++i) frame(master,0x201,8);
      for(int i=0;i<10;++i) frame(master,0x202,8);
      frame(master,0x201,0x48); frame(master,0x201,0x80);
      auto data=wait_for(board,[](auto & d){return d["comm"]["rx_frames"]==32;});
      check(data["can"].empty(),"Unconfirmed IDs must not enter PlotJuggler telemetry");
      check(data["feedback"]["yaw"].is_null() && data["feedback"]["mode"].is_null(),"Unknown protocol");
      board.send({});
      wait_for(board,[](auto & d){return d["comm"]["tx_attempted"]==1 && d["comm"]["tx_blocked"]==1;});
      wait_for(board,[](auto & d){return d["comm"]["rx_active"]==0;});
      bool bounded=false;
      try { board.imu_at(std::chrono::steady_clock::now()); } catch (const std::runtime_error &) { bounded=true; }
      check(bounded,"Missing IMU must time out");
      fcntl(master,F_SETFL,O_NONBLOCK); char byte;
      check(read(master,&byte,1)<0,"Receive-only config must not transmit");
    }
    unlink(path.c_str()); close(master); close(slave);
    check(openpty(&master,&slave,port,nullptr,nullptr)==0,"TX openpty");
    path=config(port,true);
    {
      io::CBoard board(path);
      frame(master,0x100,8,{0,0,0,0,0,0,0x27,0x10});
      frame(master,0x101,6);
      auto received=wait_for(board,[](auto & d){return d["feedback"]["valid"]==1;});
      check(received["can"]["std_0x101_rtr0"]["dlc"]==6,"Six-byte status feedback");
      check(received["can"]["std_0x100_rtr0"]["direction"]=="mcu_to_vision","Feedback direction");
      check(received["feedback"]["yaw"].is_number() && received["feedback"]["roll"].is_number() &&
            received["feedback"]["mode"]==0,
            "Decoded feedback");
      io::Command command{};
      command.control=true; command.shoot=true;
      command.yaw=0.1234; command.pitch=-0.2345; command.horizon_distance=1.2345;
      board.send(command);
      auto submitted=wait_for(board,[](auto & d){return d["comm"]["tx_submitted"]==1;});
      check(submitted["tx"]["control"]==1 && submitted["tx"]["shoot"]==1 &&
              std::abs(submitted["tx"]["yaw"].get<double>()-0.1234)<1e-9 &&
              std::abs(submitted["tx"]["pitch"].get<double>()+0.2345)<1e-9 &&
              std::abs(submitted["tx"]["horizon_distance"].get<double>()-1.2345)<1e-9,
            "Named TX telemetry");
      fcntl(master,F_SETFL,O_NONBLOCK); std::array<uint8_t,30> transmitted{};
      check(read(master,transmitted.data(),30)==30,"Successful write must reach PTY");
      check(transmitted[0]==0x55 && transmitted[1]==0xaa,"TX envelope");
      io::Command invalid{}; invalid.yaw=std::numeric_limits<double>::quiet_NaN(); board.send(invalid);
      wait_for(board,[](auto & d){return d["comm"]["tx_failed"]==1;});
      close(master); master=-1;
      // Force a transport write failure on the disconnected PTY.
      board.send({});
      auto data=wait_for(board,[](auto & d){return d["comm"]["tx_failed"]==2;});
      check(data["comm"]["tx_attempted"]==3 && data["comm"]["tx_submitted"]==1,"TX outcome accounting");
    }
    unlink(path.c_str()); close(slave); close(udp);
    std::cout << "PASS: PTY RX/TX, all-ID stats, stop/unknown/RTR, exclusive access, IMU timeout, UDP JSON/Influx\n";
  } catch (const std::exception & e) { std::cerr << e.what() << '\n'; return 1; }
}
