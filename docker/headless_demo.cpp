// Headless version of examples/demo.cpp for the Docker replication.
//
// Same pipeline as the upstream demo (load target GMM, plane flags, plane priors,
// register a source scan with Register::run(), compare with the ground truth),
// but without the PCLVisualizer window, and looping over several source scans.
//
// Usage: structreg_headless <base_path> [max_angle_deg] [max_trans_m] [test ids...]
//   base_path      folder with GMM.txt, PlaneFlag.txt, Planes.txt, <id>.pcd, <id>.txt
//   max_angle_deg  rotation error threshold for PASS (default 2.0)
//   max_trans_m    translation error threshold for PASS (default 0.10)
//   test ids       scans to register (default: 0 1 2 3 4 5 6)
// Prints one line per scan and a final "[demo] RESULT: PASS|FAIL" line.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include "Register.h"
#include "utils.h"

int main(int argc, char** argv)
{
    if (argc < 2) {
        std::fprintf(stderr, "Usage: %s base_path [max_angle_deg] [max_trans_m] [ids...]\n", argv[0]);
        return 2;
    }
    std::string base = argv[1];
    if (!base.empty() && base.back() != '/') base += "/";
    const double max_angle = argc > 2 ? std::atof(argv[2]) : 2.0;
    const double max_trans = argc > 3 ? std::atof(argv[3]) : 0.10;
    std::vector<std::string> ids;
    for (int i = 4; i < argc; ++i) ids.push_back(argv[i]);
    if (ids.empty()) ids = {"0", "1", "2", "3", "4", "5", "6"};

    int passed = 0;
    double sum_angle = 0.0, sum_trans = 0.0, sum_time = 0.0;
    for (const std::string& id : ids) {
        Eigen::Matrix4f gt;
        LoadPoseGroundtruth(base + id + ".txt", gt);

        pcl::PointCloud<pcl::PointXYZ>::Ptr source(new pcl::PointCloud<pcl::PointXYZ>());
        if (pcl::io::loadPCDFile(base + id + ".pcd", *source)) {
            std::fprintf(stderr, "[demo] failed to load %s%s.pcd\n", base.c_str(), id.c_str());
            return 1;
        }

        Register reg(base + "GMM.txt", base + "PlaneFlag.txt", base + "Planes.txt");
        reg.SetInputCloud(source);
        const auto t1 = std::chrono::steady_clock::now();
        reg.run();
        const auto t2 = std::chrono::steady_clock::now();
        const double secs = std::chrono::duration<double>(t2 - t1).count();

        // Same accuracy metric as examples/demo.cpp (acos argument clamped to avoid NaN).
        const Eigen::Matrix4f err = reg.mPose * gt;
        const double err_t = err.block<3, 1>(0, 3).norm();
        const double c = std::max(-1.0, std::min(1.0, (err.block<3, 3>(0, 0).trace() - 1.0) / 2.0));
        const double err_angle = std::acos(c) * 180.0 / M_PI;

        // Initial misalignment (identity guess vs ground truth) for context.
        const Eigen::Matrix4f init = gt;
        const double c0 = std::max(-1.0, std::min(1.0, (init.block<3, 3>(0, 0).trace() - 1.0) / 2.0));
        const double init_angle = std::acos(c0) * 180.0 / M_PI;
        const double init_t = init.block<3, 1>(0, 3).norm();

        const bool ok = err_angle <= max_angle && err_t <= max_trans;
        passed += ok ? 1 : 0;
        sum_angle += err_angle;
        sum_trans += err_t;
        sum_time += secs;
        std::printf("[demo] scan %s: %zu pts, initial offset %.2f deg / %.3f m -> "
                    "Err_angle %.3f deg, Err_t %.4f m, time %.3f s  %s\n",
                    id.c_str(), source->size(), init_angle, init_t, err_angle, err_t, secs,
                    ok ? "OK" : "FAIL");
        std::fflush(stdout);
    }

    const double n = static_cast<double>(ids.size());
    std::printf("[demo] %d/%zu scans registered within %.2f deg / %.3f m; "
                "mean Err_angle %.3f deg, mean Err_t %.4f m, mean time %.3f s\n",
                passed, ids.size(), max_angle, max_trans, sum_angle / n, sum_trans / n, sum_time / n);
    std::printf("[demo] RESULT: %s\n", passed == static_cast<int>(ids.size()) ? "PASS" : "FAIL");
    return passed == static_cast<int>(ids.size()) ? 0 : 1;
}
