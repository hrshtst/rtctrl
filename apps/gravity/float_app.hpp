// The gravity float's one implementation (gravity/float_app.cpp), behind two
// binaries: x7_float (the float) and x7_pd (a joint PD on the float's
// skeleton: canonical joint 6, or with --joint elbow joint 3, under
// arm::JointPd, every other joint floating as in x7_float). Each binary's
// main is one call.
#pragma once

namespace x7 {

enum class FloatApp {
  kFloat,    // x7_float
  kWristPd,  // x7_pd
};

int floatAppMain(int argc, char* argv[], FloatApp app);

}  // namespace x7
