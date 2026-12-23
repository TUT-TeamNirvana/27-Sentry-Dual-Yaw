#include "tdt_navigation/map_loader.hpp"
#include <chrono>
#include <iostream>
int main(int argc,char**argv){auto m=tdt_navigation::loadMap(argv[1]);for(int i=0;i<5;++i){auto t=std::chrono::steady_clock::now();auto h=tdt_navigation::buildHardGrid(m,.35,.05);std::cout<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count()<<" ms\n";}}
