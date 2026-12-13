// x7_pd: a joint PD on the float's skeleton. The wrist rotation joint
// (canonical joint 6, rtctrl::arm::tuning::wrist_pd; the default) or with
// --joint elbow the elbow (canonical joint 3, rtctrl::arm::tuning::elbow_pd)
// runs arm::JointPd at one of its table's gain levels; every other joint
// floats exactly as in x7_float. One implementation for both: see
// gravity/float_app.cpp.
#include "gravity/float_app.hpp"

int main(int argc, char* argv[]) {
  return x7::floatAppMain(argc, argv, x7::FloatApp::kWristPd);
}
