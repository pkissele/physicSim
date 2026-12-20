#pragma once
#include <string>
#include <Eigen/Dense>
#include <vector>
#include <random>

#include "bodies.h"

using Vec2 = Eigen::Vector2d;

extern std::mt19937_64 rngBody;
extern std::uniform_real_distribution<double> dist01;

void setRng();

void randDisk(Bodies& b, double maxRad, double minRad);

void randVels(Bodies& b, double maxRad);

void setOrbitalVel(Bodies& b, float cx, float cy);
void setParams(int argc, char** argv);
