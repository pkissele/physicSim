#include "utils.h"

#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <random>
#include <map>
#include <variant>

#include <GLFW/glfw3.h>

#include "bodies.h"
#include "consts.h"

using namespace Consts;

using namespace std;

using Vec2 = Eigen::Vector2d;


mt19937_64 rngBody;

uniform_real_distribution<double> dist01(0.0, 1.0);

void setRng() {
    if(SEED == -1) {
        rngBody.seed(random_device{}());

    } else {
        rngBody.seed(SEED);
    }
}


void randDisk(Bodies& b, double maxRad, double minRad) {
    setRng();

    for(int i = 0; i < b.N; ++i) {
        double theta = dist01(rngBody) * 2.0 * M_PI;
        // double r = (maxRad-minRad) * pow(dist01(rngBody), 1) + minRad;
        // tapered edge, same draw out to 3 widths past maxRad, kept with gaussian probability there
        double outRad = maxRad + 3.0 * DISK_TAPER;
        double r = (outRad-minRad) * pow(dist01(rngBody), 0.5) + minRad;
        // exponential profile kept with probability exp(-(r - minRad) / DISK_SCALE)
        while ((r > maxRad && dist01(rngBody) > exp(-sq((r - maxRad) / DISK_TAPER))) || (DISK_SCALE > 0.0f && dist01(rngBody) > exp(-(r - minRad) / DISK_SCALE)))
            r = (outRad-minRad) * pow(dist01(rngBody), 0.5) + minRad;

        Vec2 pos(r * cos(theta), r * sin(theta));

        b.px[i] = pos[0];
        b.py[i] = pos[1];
    }
}


void randVels(Bodies& b, double maxRad) {
    setRng();

    for(int i = 0; i < b.N; i++) {
        Vec2 nVel(dist01(rngBody) * maxRad, dist01(rngBody) * maxRad);
        b.vx[i] = nVel[0];
        b.vy[i] = nVel[1];
    }
}


void setOrbitalVel(Bodies& b, float cx, float cy) {
    for(int i = 0; i < b.N; i++) {
        Vec2 pos(b.px[i],b.py[i]);
        Vec2 centPos(cx, cy);
        Vec2 r = pos - centPos;
        Vec2 acc(b.ax[i], b.ay[i]);
        double radAccel = acc.dot(r.normalized());

        Vec2 nVel(-r[1], r[0]);
        nVel = sqrt(abs(r.norm()*radAccel)) * nVel.normalized();
        b.vx[i] = nVel[0];
        b.vy[i] = nVel[1];
    }
}




// run parameters as NAME=value arguments, unknown names stop the run
void setParams(int argc, char** argv) {
    const map<string, variant<int*, float*, double*, bool*>> params = {
        {"N", &N}, {"mass", &mass}, {"gravEpsilon", &gravEpsilon}, {"centMass", &centMass}, {"runSteps", &runSteps}, {"SEED", &SEED},
        {"DENS_TO_PRESS", &DENS_TO_PRESS}, {"SF_ELL", &SF_ELL}, {"SF_ACCRETE_FRAC", &SF_ACCRETE_FRAC}, {"STAR_EPS", &STAR_EPS}, {"STAR_SINK", &STAR_SINK},
        {"STAR_ACC_RAD", &STAR_ACC_RAD}, {"GAS_H_MIN", &GAS_H_MIN}, {"THICK_DISK", &THICK_DISK}, {"HALO_V", &HALO_V},
        {"HALO_CORE", &HALO_CORE}, {"DISK_TAPER", &DISK_TAPER}, {"DISK_SCALE", &DISK_SCALE},
        {"INFLOW_RATE", &INFLOW_RATE}, {"INFLOW_R_IN", &INFLOW_R_IN}, {"INFLOW_R_OUT", &INFLOW_R_OUT}, {"INFLOW_VR", &INFLOW_VR}, {"LOG_ENERGY", &LOG_ENERGY},
        {"OUTPUT_INTERVAL", &OUTPUT_INTERVAL}, {"SNAP_INTERVAL", &SNAP_INTERVAL}};
    for (int i = 1; i < argc; i++) {
        string arg = argv[i];
        size_t eq = arg.find('=');
        if (eq == string::npos) continue;
        auto it = params.find(arg.substr(0, eq));
        if (it == params.end()) { cerr << "unknown parameter " << arg << endl; exit(1); }
        string val = arg.substr(eq + 1);
        visit([&](auto* p) {
            using T = remove_pointer_t<decltype(p)>;
            if constexpr (is_same_v<T, bool>) *p = val == "true" || val == "1";
            else *p = (T)stod(val);
        }, it->second);
        cout << arg << endl;
    }
    gravEpsilonSq = sq(gravEpsilon);
}
