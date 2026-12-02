#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <cmath>

// Raw observation points are in the sensor frame, before robot/world transforms.
bool inRoof(float x, float y, float z, double length, double width, double drop) {
  return x >= -length-.10 && x <= .10 && std::abs(y) <= width/2+.10 &&
         z >= -drop-.10 && z <= .03;
}

mrpt::maps::CGenericPointsMap::Ptr filtered(const mrpt::maps::CPointsMap& source,
                                         double length, double width, double drop) {
  auto target = mrpt::maps::CGenericPointsMap::Create();
  if (!target->registerPointFieldsFrom(source)) throw std::runtime_error("Cannot preserve fields");
  target->reserve(source.size());
  auto ctx = target->prepareForInsertPointsFrom(source);
  for (size_t n=0; n<source.size(); ++n) {
    float x,y,z; source.getPoint(n,x,y,z);
    if (!inRoof(x,y,z,length,width,drop)) target->insertPointFrom(n,ctx);
  }
  return target;
}

int main(int argc, char** argv) try {
  if (argc==2 && std::string(argv[1])=="--self-test") {
    mrpt::maps::CGenericPointsMap p;
    p.registerField_float("t"); p.registerField_double("stamp");
    p.registerField_uint16("ring"); p.registerField_uint8("color_r"); p.resize(3);
    p.setPointFast(0,-1,0,-.1); p.setPointFast(1,-1,0,-1.0); p.setPointFast(2,2,0,0);
    for(size_t i=0;i<3;++i) {
      p.setPointField_float(i,"t",.01f*i); p.setPointField_double(i,"stamp",1e9+i);
      p.setPointField_uint16(i,"ring",100+i); p.setPointField_uint8(i,"color_r",10+i);
    }
    auto q=filtered(p,1.4732,1.016,.1016);
    if(q->size()!=2 || q->getPointField_double(0,"stamp")!=1e9+1 ||
       q->getPointField_uint16(1,"ring")!=102 || q->getPointField_uint8(0,"color_r")!=11 ||
       q->getPointField_float(1,"t")!=.02f || inRoof(0,.7f,-.1f,1.4732,1.016,.1016))
      throw std::runtime_error("Roof/field preservation test failed");
    std::cout<<"PASS: roof removed; ground, forward and lateral scenery retained; all field types preserved\n";
    return 0;
  }
  if(argc!=3 && argc!=6) {
    std::cerr<<"Usage: filter_cart_roof INPUT.simplemap NEW_OUTPUT.simplemap [length_m width_m max_drop_m]\n";
    return 1;
  }
  if(std::filesystem::exists(argv[2])) throw std::runtime_error("Output already exists");
  double length=1.4732,width=1.016,drop=.1016;
  if(argc==6) { length=std::stod(argv[3]); width=std::stod(argv[4]); drop=std::stod(argv[5]); }
  if(!std::isfinite(length)||!std::isfinite(width)||!std::isfinite(drop)||length<=0||width<=0||drop<0)
    throw std::runtime_error("Invalid roof dimensions");
  mrpt::maps::CSimpleMap sm;
  if(!sm.loadFromFile(argv[1])) throw std::runtime_error("Cannot load input");
  size_t before=0,after=0,scans=0;
  for(size_t k=0;k<sm.size();++k) for(auto& observation:*sm.get(k).sf) {
    auto obs=std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(observation);
    if(!obs) continue;
    obs->load(); if(!obs->pointcloud) continue;
    // External storage would otherwise retain references to the unfiltered original.
    if(obs->isExternallyStored()) throw std::runtime_error("External clouds unsupported; embed first");
    before+=obs->pointcloud->size();
    obs->pointcloud=filtered(*obs->pointcloud,length,width,drop);
    after+=obs->pointcloud->size(); ++scans;
  }
  if(scans==0) throw std::runtime_error("No PointCloud observations found");
  if(!sm.saveToFile(argv[2])) throw std::runtime_error("Cannot save output");
  std::cout<<"keyframes="<<sm.size()<<" scans="<<scans<<" before="<<before<<" after="<<after
           <<" removed="<<(before-after)<<"\n";
  return 0;
} catch(const std::exception& e) { std::cerr<<e.what()<<"\n"; return 2; }
