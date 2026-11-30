#include "registration.hpp"
#include <pcl/io/pcd_io.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
int main(int argc,char** argv){
  try{
    std::map<std::string,std::string> args;
    for(int i=1;i+1<argc;i+=2)args[argv[i]]=argv[i+1];
    auto target=walker::Cloud::Ptr(new walker::Cloud),source=walker::Cloud::Ptr(new walker::Cloud);
    for(auto name:{"--target","--source"})if(!args.count(name)||std::filesystem::file_size(args[name])>64*1024*1024)throw std::runtime_error("invalid PCD file");
    if(pcl::io::loadPCDFile(args["--target"],*target)<0||pcl::io::loadPCDFile(args["--source"],*source)<0)throw std::runtime_error("PCD load failed");
    Eigen::Matrix4f guess;Eigen::Matrix4f* initial=nullptr;
    if(args.count("--guess")){
      std::ifstream in(args["--guess"]);for(int i=0;i<16;i++)if(!(in>>guess(i/4,i%4)))throw std::runtime_error("invalid transform");initial=&guess;
    }
    unsigned seed=args.count("--seed")?std::stoul(args["--seed"]):42;
    std::cout<<walker::result_json(walker::register_clouds(target,source,initial,seed,args["--cache"]))<<std::endl;
    return 0;
  }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
}
