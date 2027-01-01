#include "ax_session.hpp"
#include <cstring>
#include <chrono>
int main(int argc,char** argv) try {
  if (argc!=3 || (std::string(argv[1])!="--probe" && std::string(argv[1])!="--check")) return 2;
  t75_ax::Session s(argv[2],std::string(argv[1])=="--probe");
  std::memset(s.input().pVirAddr,0,s.input().nSize);
  s.run();
  auto start=std::chrono::steady_clock::now();
  for(int i=0;i<10;++i) s.run();
  std::cout<<"AX_ENGINE 10 runs mean ms: "<<std::chrono::duration<double,std::milli>(
    std::chrono::steady_clock::now()-start).count()/10<<std::endl;
} catch(const std::exception& e) { std::cerr<<e.what()<<std::endl; return 1; }
