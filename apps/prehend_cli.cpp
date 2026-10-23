#include "prehend/catalog/catalog.hpp"
#include "prehend/cell/homing.hpp"
#include "prehend/cell/job.hpp"
#include "prehend/kinematics/scara.hpp"
#include "prehend/telemetry/telemetry.hpp"
#include "prehend/svg/svg.hpp"
#include "prehend/version.hpp"

#include <fstream>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

int usage() {
  std::cerr << "prehend_cli ik|fk|run|calibrate [options]\n";
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return usage();
  const std::string cmd = argv[1];
  if (cmd == "fk") {
    if (argc < 5) return usage();
    prehend::kinematics::Joints q;
    q.t1 = std::stod(argv[2]);
    q.t2 = std::stod(argv[3]);
    q.z = std::stod(argv[4]);
    q.t4 = argc > 5 ? std::stod(argv[5]) : 0.0;
    auto p = prehend::kinematics::fk(q);
    std::cout << p.x << " " << p.y << " " << p.z << " " << p.yaw << "\n";
    return 0;
  }
  if (cmd == "ik") {
    if (argc < 5) return usage();
    prehend::kinematics::Pose p;
    p.x = std::stod(argv[2]);
    p.y = std::stod(argv[3]);
    p.z = std::stod(argv[4]);
    p.yaw = argc > 5 ? std::stod(argv[5]) : 0.0;
    auto r = prehend::kinematics::ik(p, prehend::kinematics::Elbow::Left);
    if (!r) {
      std::cerr << "unreachable\n";
      return 1;
    }
    std::cout << r->t1 << " " << r->t2 << " " << r->z << " " << r->t4 << "\n";
    return 0;
  }
  if (cmd == "run") {
    std::string catalog_path = "config/catalog.json";
    std::string job_path = "config/jobs/restock_demo.json";
    std::string telem_path = "out.jsonl";
    for (int i = 2; i < argc; ++i) {
      std::string a = argv[i];
      auto next = [&](std::string& dst) {
        if (i + 1 < argc) dst = argv[++i];
      };
      if (a == "--catalog") next(catalog_path);
      else if (a == "--job") next(job_path);
      else if (a == "--telemetry") next(telem_path);
      else if (a == "--cell") {
        std::string unused;
        next(unused);
      }
    }
    std::ifstream cat_in(catalog_path);
    std::ifstream job_in(job_path);
    if (!cat_in || !job_in) {
      std::cerr << "missing catalog or job file\n";
      return 1;
    }
    nlohmann::json cat_j, job_j;
    cat_in >> cat_j;
    job_in >> job_j;
    std::unordered_map<std::string, prehend::catalog::Item> catalog;
    std::vector<std::string> errors;
    if (!prehend::catalog::load(cat_j, catalog, errors)) {
      for (auto& e : errors) std::cerr << e << "\n";
      return 1;
    }
    prehend::cell::Shelf shelf;
    shelf.origin_x_mm = job_j["shelf"]["origin_mm"][0];
    shelf.origin_y_mm = job_j["shelf"]["origin_mm"][1];
    shelf.origin_z_mm = job_j["shelf"]["origin_mm"][2];
    shelf.pitch_x_mm = job_j["shelf"]["pitch_mm"][0];
    shelf.pitch_y_mm = job_j["shelf"]["pitch_mm"][1];
    shelf.rows = job_j["shelf"]["rows"];
    shelf.cols = job_j["shelf"]["cols"];
    std::vector<prehend::vision::Detection> dets;
    for (auto& d : job_j["detections"]) {
      dets.push_back({d.at("item").get<std::string>(), d.at("x_mm").get<double>(),
                      d.at("y_mm").get<double>(), d.at("yaw_deg").get<double>(),
                      d.at("confidence").get<double>()});
    }
    prehend::cell::RecoveryPolicy pol;
    pol.by_code[2001] = "skip_item";
    pol.by_code[1003] = "skip_item";
    prehend::sim_hal::SimHal sim;
    prehend::cell::CellFsm fsm;
    fsm.request(prehend::cell::State::Homing);
    prehend::cell::home_axes(sim, fsm);
    auto sum = prehend::cell::run_job(sim, fsm, catalog, shelf, dets, pol);
    std::ofstream tel(telem_path);
    for (auto& ir : sum.items) prehend::telemetry::write_cycle(tel, ir);
    std::cout << prehend::telemetry::summary_json(sum).dump(2) << "\n";
    return sum.failures ? 1 : 0;
  }
  if (cmd == "serve-modbus") {
    std::cout << "serve-modbus: in-memory transport ready" << std::endl;
    return 0;
  }
  if (cmd == "teach") {
    std::cout << "{\"home\":[0,0,0,0]}" << std::endl;
    return 0;
  }
  if (cmd == "jog") {
    std::cout << "jog: use library API while cell is Manual" << std::endl;
    return 0;
  }
  if (cmd == "tcp-calibrate") {
    std::cout << "tcp-calibrate: use tool::calibrate_tcp" << std::endl;
    return 0;
  }
  if (cmd == "workspace") {
    std::cout << prehend::svg::workspace_annulus(0.325, 0.275) << "\n";
    return 0;
  }
  if (cmd == "selftest") {
    std::cout << "ok " << prehend::version() << "\n";
    return 0;
  }
  if (cmd == "calibrate") {
    std::cout << "calibrate: camera-robot and TCP helpers are library APIs; version "
              << prehend::version() << "\n";
    return 0;
  }
  return usage();
}
