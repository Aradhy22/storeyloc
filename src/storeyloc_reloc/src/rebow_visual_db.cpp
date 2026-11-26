// rebow_visual_db <in_dir> <out_dir> <vocabulary.bin>: recompute the BoW vectors of an existing DB with another vocabulary.
#include <filesystem>
#include <iostream>

#include "storeyloc_reloc/features.hpp"
#include "storeyloc_reloc/visual_db.hpp"

using namespace storeyloc_reloc;

int main(int argc, char** argv) {
  if (argc < 4) { std::cerr << "usage: rebow_visual_db <in_dir> <out_dir> <vocabulary.bin>\n"; return 2; }
  VisualDb db;
  std::string err;
  if (!VisualDb::load(std::string(argv[1]) + "/visual_db.bin", &db, &err)) { std::cerr << err << "\n"; return 1; }
  auto r = strataslam::BowVocabulary::load(argv[3]);
  if (!r.ok()) { std::cerr << r.error().message << "\n"; return 1; }
  for (auto& f : db.floors)
    for (auto& k : f.keyframes) k.bow = r.value().transform(toDescriptors(k.descriptors));
  std::filesystem::create_directories(argv[2]);
  std::filesystem::copy_file(argv[3], std::string(argv[2]) + "/vocabulary.bin", std::filesystem::copy_options::overwrite_existing);
  if (!db.save(std::string(argv[2]) + "/visual_db.bin", &err)) { std::cerr << err << "\n"; return 1; }
  std::cout << "ok (" << r.value().words() << " words)\n";
  return 0;
}
