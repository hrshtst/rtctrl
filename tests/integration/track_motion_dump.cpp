// track_motion_dump: the recorded motion x7_pd --track follows, as the app
// builds it (model::ZvsTrajectory on the model's joint map, then
// model::SplineTrajectory::fromZvs, and gravity/track_support.hpp's
// trackColumn per arm joint), printed with %.17g so that
// track_motion_port_test.py can compare tests/integration/track_motion.py
// (check_float_log.py's replay of an arm-pd track log) with it double for
// double. A test helper with no bus contact: it reads the model and the
// .zvs file and prints.
//
//   track_motion_dump FILE.zvs SPEED WINDOW PASSES REST [T...]
//
// prints "frames N", "spacing DT", "spline_frames M", "duration D", one
// "column J first last min max peak_speed peak_accel" line per arm joint
// (0..6), then one "sample T q0..q7 dq0..dq7 ddq0..ddq7" line per time T
// given. Any exception: its text on stderr, exit 1.
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>

#include "gravity/track_support.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/spline_trajectory.hpp"
#include "rtctrl/model/zvector.hpp"
#include "rtctrl/model/zvs_trajectory.hpp"

namespace model = rtctrl::model;

int main(int argc, char** argv) {
  if (argc < 6) {
    std::fprintf(stderr,
                 "usage: track_motion_dump FILE.zvs SPEED WINDOW PASSES "
                 "REST [T...]\n");
    return 2;
  }
  try {
    model::SplineTrajectory::Options options;
    options.speed = std::strtod(argv[2], nullptr);
    options.smooth_window = std::atoi(argv[3]);
    options.smooth_passes = std::atoi(argv[4]);
    options.rest_frames = std::atoi(argv[5]);
    model::ChainModel chain("models/crane_x7/crane_x7.ztk");
    model::JointMap map(chain);
    const model::ZvsTrajectory zvs(argv[1], map);
    const model::SplineTrajectory motion =
        model::SplineTrajectory::fromZvs(zvs, options);
    std::printf("frames %zu\n", zvs.frames());
    std::printf("spacing %.17g\n",
                model::SplineTrajectory::evenSpacing(zvs.frameTimes()));
    std::printf("spline_frames %zu\n", motion.frames());
    std::printf("duration %.17g\n", motion.duration());
    for (int j = 0; j < model::kCanonicalDof - 1; ++j) {
      const x7::gravity::TrackColumn c = x7::gravity::trackColumn(motion, j);
      std::printf("column %d %.17g %.17g %.17g %.17g %.17g %.17g\n", j,
                  c.first_rad, c.last_rad, c.min_rad, c.max_rad,
                  c.peak_speed_rad_s, c.peak_accel_rad_s2);
    }
    const int n = motion.size();
    model::ZVector q(n), dq(n), ddq(n);
    for (int a = 6; a < argc; ++a) {
      const double t = std::strtod(argv[a], nullptr);
      motion.sample(t, q.get(), dq.get(), ddq.get());
      std::printf("sample %.17g", t);
      for (const model::ZVector* v : {&q, &dq, &ddq}) {
        for (int j = 0; j < n; ++j) std::printf(" %.17g", (*v)[j]);
      }
      std::printf("\n");
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }
  return 0;
}
