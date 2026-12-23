from pathlib import Path
import subprocess,json
root=Path('test_results/mindvision_tongji_2026-11-13');root.mkdir(exist_ok=True,parents=True)
(root/'camera.yaml').write_text('camera_name: "mindvision"\nexposure_ms: 2\ngamma: 0.5\nvid_pid: "f622:d132"\n')
(root/'official_chain.cpp').write_text(r'''
#include "io/camera.hpp"
#include <opencv2/imgcodecs.hpp>
#include <fstream>
#include <iostream>
#include <vector>
#include <chrono>
struct Row{double received_s,timestamp_s,age_ms;int width,height;double mean;};
int main(int argc,char**argv){
 if(argc!=4)return 2;
 const double duration=std::stod(argv[3]);
 std::vector<Row> rows;rows.reserve(50000);
 try{
  {io::Camera camera(argv[1]);auto start=std::chrono::steady_clock::now();bool sample=false;
   while(true){
    cv::Mat img;std::chrono::steady_clock::time_point timestamp;
    camera.read(img,timestamp);auto now=std::chrono::steady_clock::now();
    double elapsed=std::chrono::duration<double>(now-start).count();
    if(img.empty()||img.type()!=CV_8UC3)throw std::runtime_error("invalid BGR image");
    if(rows.size()>=50000)throw std::runtime_error("bounded metric capacity exhausted");
    rows.push_back({elapsed,std::chrono::duration<double>(timestamp.time_since_epoch()).count(),std::chrono::duration<double,std::milli>(now-timestamp).count(),img.cols,img.rows,cv::mean(img)[0]});
    if(!sample){if(!cv::imwrite(std::string(argv[2])+"/sample.png",img))throw std::runtime_error("save failed");sample=true;}
    if(elapsed>=duration)break;
   }
  }
  std::ofstream f(std::string(argv[2])+"/frames.csv");f.precision(12);f<<"received_s,driver_host_timestamp_s,host_buffer_to_consumer_ms,width,height,mean_blue\n";
  for(auto&r:rows)f<<r.received_s<<','<<r.timestamp_s<<','<<r.age_ms<<','<<r.width<<','<<r.height<<','<<r.mean<<'\n';
  std::cout<<"DONE frames="<<rows.size()<<std::endl;return rows.size()>1?0:3;
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}
}
''')
(root/'device_probe.cpp').write_bytes(Path('../chenjun_rm_vision/camera_test/mindvision/device_probe.cpp').read_bytes())
Path('build/mindvision-tongji').mkdir(parents=True,exist_ok=True)
lib=Path('io/mindvision/lib/arm64').resolve();hik=Path('io/hikrobot/lib/arm64').resolve()
flags=subprocess.check_output(['pkg-config','--cflags','--libs','opencv4','yaml-cpp','spdlog','libusb-1.0'],text=True).split()
common=['g++','-O2','-std=c++17','-I.','-Iio/mindvision/include','-Iio/hikrobot/include','-L'+str(lib),'-Wl,-rpath,'+str(lib)]
cmds=[common+[str(root/'device_probe.cpp'),'-lMVSDK','-o','build/mindvision-tongji/device_probe'],common+[str(root/'official_chain.cpp'),'io/camera.cpp','io/mindvision/mindvision.cpp','io/hikrobot/hikrobot.cpp','tools/logger.cpp','-L'+str(hik),'-Wl,-rpath,'+str(hik),'-lMVSDK','-lMvCameraControl',*flags,'-pthread','-o','build/mindvision-tongji/official_chain']]
records=[]
for i,cmd in enumerate(cmds):
 with (root/f'build{i}.log').open('w') as f:r=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
 records.append({'command':cmd,'exit_code':r.returncode});print('Build',i,'exit',r.returncode,flush=True)
 if r.returncode:print((root/f'build{i}.log').read_text());break
(root/'build_commands.json').write_text(json.dumps(records,indent=2)+'\n')
