#pragma once

namespace Consts {
    //
    // Functions
    //
    template<typename T> inline constexpr T sq(T x) { return x * x; }

    //
    // Physical constants
    //
    constexpr float G = 1;
    constexpr float kB = 1;
    constexpr float adiaGamma = 1.4;
    constexpr float PI = 3.1415926;


    //
    // Simulation constants, inline ones are run parameters set at startup as NAME=value (setParams)
    //

    inline int N = 100000;
    inline double mass = 5e-5;
    inline double centMass = 1;
    constexpr double bodySize = 5;
    inline int runSteps = 1600;

    constexpr float theta = 0.7;
    constexpr float init_theta = 0.4; // more accurate initialization

    inline float gravEpsilon = 0.5;
    inline float gravEpsilonSq = gravEpsilon*gravEpsilon; // follows gravEpsilon in setParams
    constexpr bool ADAPTIVE_SOFT = true; // gas softens with its own h, others with gravEpsilon
    constexpr float SOFT_PER_H = 1.0f;
    inline bool THICK_DISK = false; // gas softens with its scale height, c_s^2 / (pi G Sigma + c_s Omega), finite thickness in 2D

    constexpr float ESCAPE_CULL_RAD = 8.0f;
    constexpr float ACCRETION_RAD = 0.3f; // matches initial disk inner edge
    inline float HALO_V = 0.0f; // circular velocity of a static cored isothermal dark matter halo, 0 for none
    inline float HALO_CORE = 1.0f;
    inline float DISK_TAPER = 0.0f; // gaussian width of the disk outer edge, 0 for a sharp edge
    inline float DISK_SCALE = 0.0f; // exponential scale length of the disk surface density, 0 for none
    inline float INFLOW_RATE = 0.0f; // gas mass added per unit time on circular orbits between INFLOW_R_IN and INFLOW_R_OUT, 0 for none
    inline float INFLOW_R_IN = 11.0f;
    inline float INFLOW_R_OUT = 12.0f;
    inline float INFLOW_VR = 0.0f; // inward radial velocity of added gas as a fraction of circular

    constexpr int LEAF_CAPACITY = 32;
    constexpr int BUILD_TASK_SIZE = 4096;

    constexpr float MIN_NODE_SIZE = 1e-6f;

    constexpr float INIT_TEMP = 1;
    constexpr float NEIGHBOR_SKIN = 0.3f;
    inline float DENS_TO_PRESS = 0.006f;
    inline float GAS_H_MIN = 0.0f; // floor on gas h, hydro below the star softening is unresolved anyway, 0 for none
    constexpr bool GRAD_H = true; // grad-h correction to the pressure force
    inline float SF_ELL = 0.2f; // collapse wavelength is SF_ELL * h / pi, sets the star formation threshold
    inline float SF_ACCRETE_FRAC = 0.5f; // fraction of gas neighbors merged whole into a new star
    // stars soften with STAR_EPS, as sinks (Bate et al. 1995) with their formation h floored at it and accrete bound gas within STAR_ACC_PER_H * h
    inline float STAR_EPS = 0.05f;
    inline bool STAR_SINK = false;
    constexpr float STAR_ACC_PER_H = 2.0f;
    inline float STAR_ACC_RAD = 0.0f; // point stars accrete bound gas inside this radius, unresolved below their softening, 0 for none
    constexpr float SOFT_BOOK_RAD = 0.5f; // binding changed by a merge is booked out to this distance
    constexpr bool STAR_ACC_STRICT = true; // also require infall and too little angular momentum to orbit outside the sink

    // artificial viscosity (Monaghan 1992, Balsara 1995)
    constexpr bool VISC_ON = true;
    constexpr bool BALSARA_ON = true;
    constexpr float VISC_ALPHA = 1.0f;
    constexpr float VISC_BETA = 2.0f;
    constexpr float VISC_ETA = 0.1f;
    constexpr float BALSARA_EPS = 1e-4f;
    constexpr float CFL_VISC = 1.2f;


    //
    // Engine constants
    //
    inline int SEED = 1;
    constexpr bool HEADLESS = false;
    constexpr int FPS_TARGET = 30;
    constexpr double FRAME_TARGET = 1000.0/FPS_TARGET;
    constexpr double relaxTime = 0.0; // resolved collapse starts well before 100 frames
    constexpr float CFL = 0.3f;
    // block timesteps, each body steps dtMax / 2^bin
    constexpr int MAX_TIME_BIN = 20;
    constexpr long long TICKS_PER_BLOCK = 1LL << MAX_TIME_BIN;
    constexpr int BIN_LIMIT = 2; // neighbors at most 2^BIN_LIMIT apart in step
    constexpr int TREE_REBUILD_BIN = 2; // full tree rebuild on steps of this bin or coarser, refit between


    // view
    constexpr double viewW = 30.0;
    constexpr double viewH = 30.0;

    // window parameters
    constexpr int screenW = 1000;
    constexpr int screenH = 1000;

    // basic logging
    constexpr bool LOG_GUI_TIME = false; 
    constexpr int LOG_GUI_TIME_INTERVAL = 30;
    constexpr bool LOG_SIM_TIME = false;
    constexpr int LOG_SIM_TIME_INTERVAL = 5;
    inline bool LOG_ENERGY = false; 
    constexpr int LOG_ENERGY_INTERVAL = 1;
    inline int OUTPUT_INTERVAL = 300; // frames between rewrites of the output files, a run cut short keeps its output
    inline int SNAP_INTERVAL = 0; // frames between binary snapshots, 0 for none

    constexpr int MASS_DISPLAY_THRESHOLD = 5;
    constexpr float VISIBILITY = 0.1;
}
