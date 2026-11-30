// x7_pd: the wrist PD on the float's skeleton. The wrist rotation joint
// (canonical joint 6) runs arm::JointPd at one of the gain levels of
// rtctrl::arm::tuning::wrist_pd; every other joint floats exactly as in
// x7_float. One implementation for both: see gravity/float_app.cpp.
#include "gravity/float_app.hpp"

int main(int argc, char* argv[]) {
  return x7::floatAppMain(argc, argv, x7::FloatApp::kWristPd);
}
