#include <pcl/io/pcd_io.h>

#include <cstdlib>
#include <iostream>
#include <string>

#include "storeyloc_map_server/strataslam_map.hpp"

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::cerr << "usage: export_floor_pcd <map_dir> <floor> <out.pcd> "
                 "[--frame fused|placement|floor_local] [--voxel 0.1] [--min-component-keyframes 20]\n";
    return 2;
  }
  storeyloc::LoadOptions opts;
  try {
    for (int i = 4; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--frame" && i + 1 < argc) {
        opts.frame_source = storeyloc::parseFrameSource(argv[++i]);
      } else if (a == "--voxel" && i + 1 < argc) {
        opts.voxel_leaf = std::stod(argv[++i]);
      } else if (a == "--min-component-keyframes" && i + 1 < argc) {
        opts.min_component_keyframes = std::stoi(argv[++i]);
      } else {
        std::cerr << "unknown argument: " << a << "\n";
        return 2;
      }
    }
    const int floor = std::stoi(argv[2]);
    const auto map = storeyloc::StrataMap::load(argv[1], opts);
    if (floor < 0 || floor >= static_cast<int>(map.floors().size())) {
      std::cerr << "floor " << floor << " out of range [0," << map.floors().size() - 1 << "]\n";
      return 1;
    }
    const auto & fl = map.floors()[floor];
    const auto & c = *fl.cloud;
    std::cout << "floor " << floor << ": " << fl.keyframes.size() << " keyframes kept, "
              << fl.dropped_keyframes.size() << " dropped\n";
    if (pcl::io::savePCDFileBinary(argv[3], c) < 0) {
      std::cerr << "failed to write " << argv[3] << "\n";
      return 1;
    }
    std::cout << "wrote " << c.size() << " points (frame "
              << storeyloc::toString(map.effectiveFrameSource()) << ") to " << argv[3] << "\n";
    if (!map.warnings().empty()) {std::cerr << "warning: " << map.warnings() << "\n";}
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
