// x7_float: gravity compensation on the real arm (see gravity/float_app.cpp,
// which holds the whole program; x7_pd is its wrist-PD variant).
#include "gravity/float_app.hpp"

int main(int argc, char* argv[]) {
  return x7::floatAppMain(argc, argv, x7::FloatApp::kFloat);
}
