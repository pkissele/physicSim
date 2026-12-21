#include "tree.h"

#include <cassert>
#include <numeric>
#include <random>
#include <string>
#include <vector>
#include <cmath>
#include <iostream>
#include <algorithm>
#include <execution>
#include <unordered_set>
#include <sstream>
#include <fstream>
#include <filesystem>

#include <Eigen/Dense>

#include "utils.h"
#include "bodies.h"
#include "node.h"
#include "timer.h"

#include "consts.h"


using namespace Consts;
using namespace std;

// set in the constructor, after the run parameters
static float cs;



static inline long long stepTicks(int bin) { return TICKS_PER_BLOCK >> bin; }


// advances one block of dtMax, in substeps where only bodies finishing their own step are updated
bool quadTreeSim::step(double dtMax, int curStep, bool LOG_ENERGY, bool LOG_TIME) {
    buffer << simTime << " ";
    cout << curStep << endl;
    logEnergy = LOG_ENERGY;
    double tick = dtMax / TICKS_PER_BLOCK;
    long long blockEnd = simTick + TICKS_PER_BLOCK;
    int deepestBin = 0, substeps = 0;

    if (INFLOW_RATE > 0.0f && binsReady) injectGas(dtMax);

    // first half-step velocity (kick) for every body
    if (!binsReady) {
        active.assign(N, 1);
        activeList.resize(N);
        iota(activeList.begin(), activeList.end(), 0);
        assignBins(dtMax, true);
        binsReady = true;
    }

    while (simTick < blockEnd) {
        // next time any body finishes its step
        long long next = blockEnd;
        #pragma omp parallel for reduction(min:next)
        for (int i = 0; i < N; i++) next = min(next, bodies.tStart[i] + stepTicks(bodies.bin[i]));
        double dt = (next - simTick) * tick;

        // full-step position (drift), predict density and h of gas not updated this substep
        {
            ScopedTimer t("drift", LOG_TIME);
            #pragma omp parallel for
            for (int i = 0; i < N; i++) {
                bodies.px[i] += bodies.vx[i] * dt;
                bodies.py[i] += bodies.vy[i] * dt;
                if (bodies.diffuse[i] && bodies.h[i] > 0.0f && bodies.tStart[i] + stepTicks(bodies.bin[i]) != next) {
                    float f = exp(-bodies.divV[i] * dt);
                    bodies.dens[i] *= f;
                    bodies.h[i] /= sqrt(f);
                }
            }
        }
        simTick = next;
        simTime = simTick * tick;
        substeps++;

        {
            ScopedTimer t("build tree", LOG_TIME);
            // full rebuild on coarse steps or after bodies were merged, refit otherwise
            if (treeDirty || simTick % stepTicks(TREE_REBUILD_BIN) == 0) buildTree();
            else refitTree();
            treeDirty = false;
        }

        // active bodies finish their step now, velocities of all predicted to now
        active.resize(N);
        #pragma omp parallel for
        for (int i = 0; i < N; i++) {
            long long len = stepTicks(bodies.bin[i]);
            active[i] = bodies.tStart[i] + len == simTick;
            double tMid = (bodies.tStart[i] + 0.5 * len) * tick;
            bodies.vxPred[i] = bodies.vx[i] + bodies.ax[i] * (simTime - tMid);
            bodies.vyPred[i] = bodies.vy[i] + bodies.ay[i] * (simTime - tMid);
        }
        activeList.clear();
        for (int i = 0; i < N; i++) if (active[i]) activeList.push_back(i);
        int nActive = activeList.size();

        {
            ScopedTimer t("neighbor build", LOG_TIME);
            buildNeighborList();
        }

        {
            ScopedTimer t("gravity accel step", LOG_TIME);
            #pragma omp parallel for
            for (int a = 0; a < nActive; a++) computeAccel(activeList[a], theta, bodies.axNew, bodies.ayNew, logEnergy, bodies.phi.data());
        }
        instabilities.clear();
        usedNbrs.clear();
        {
            ScopedTimer t("density solve", LOG_TIME);
            #pragma omp parallel for
            for (int a = 0; a < nActive; a++) {
                int i = activeList[a];
                findDensity(i);
                findVelocityDerivs(i);
            }
        }
        {
            ScopedTimer t("pressure accel step", LOG_TIME);
            #pragma omp parallel
            {
                vector<int> unstable;
                #pragma omp for nowait
                for (int a = 0; a < nActive; a++) computePressureAccel(activeList[a], unstable);
                #pragma omp critical
                instabilities.insert(instabilities.end(), unstable.begin(), unstable.end());
            }
            // fixed order keeps star formation deterministic
            sort(instabilities.begin(), instabilities.end());
        }

        if (simTime > relaxTime) {
            for(int i = 0; i < instabilities.size(); i++) {
                int starInd = instabilities[i];
                if(usedNbrs.find(starInd) == usedNbrs.end()) {
                    formStar(starInd);
                }
            }
            // active sinks accrete, in order so each gas body goes to one star
            if (STAR_SINK || STAR_ACC_RAD > 0.0f) for (int a = 0; a < nActive; a++) {
                int i = activeList[a];
                if (!bodies.diffuse[i] && bodies.h[i] > 0.0f && bodies.mass[i] > 0.0f) accreteStar(i);
            }
        }

        // half-step velocity (kick) closing the active steps, viscous work booked from the kick itself
        double viscE = 0.0;
        #pragma omp parallel for reduction(+:viscE)
        for (int a = 0; a < nActive; a++) {
            int i = activeList[a];
            float half = 0.5f * stepTicks(bodies.bin[i]) * tick;
            viscE -= bodies.mass[i] * half * ((bodies.vx[i] + 0.5f * bodies.axNew[i] * half) * bodies.axVisc[i] + (bodies.vy[i] + 0.5f * bodies.ayNew[i] * half) * bodies.ayVisc[i]);
            bodies.vx[i] += bodies.axNew[i] * half;
            bodies.vy[i] += bodies.ayNew[i] * half;
            bodies.ax[i] = bodies.axNew[i];
            bodies.ay[i] = bodies.ayNew[i];
        }
        viscLoss += viscE;

        // every body is synchronized at the block end
        if (LOG_ENERGY && simTick == blockEnd) {
            double kinEnergy = 0, potEnergy = 0, intEnergy = 0, momX = 0, momY = 0, totMass = 0;
            #pragma omp parallel for reduction(+:kinEnergy,potEnergy,intEnergy,momX,momY,totMass)
            for (int i = 0; i < N; i++) {
                kinEnergy += 0.5 * bodies.mass[i] * (sq(bodies.vx[i]) + sq(bodies.vy[i]));
                potEnergy += 0.5 * bodies.mass[i] * bodies.phi[i];
                // isothermal internal energy, c_s^2 ln(rho) per mass
                if (bodies.diffuse[i] && bodies.dens[i] > 0.0f) intEnergy += bodies.mass[i] * DENS_TO_PRESS * log(bodies.dens[i]);
                momX += bodies.mass[i] * bodies.vx[i];
                momY += bodies.mass[i] * bodies.vy[i];
                totMass += bodies.mass[i];
            }
            // t, bodies left, K, W, px, py, M, smallest dt, accreted mass, U, removed by visc, accretion, star formation, substeps, adaptive softening
            diagBuffer.precision(10);
            diagBuffer << simTime << " " << N << " " << kinEnergy << " " << potEnergy << " "
                       << momX << " " << momY << " " << totMass << " " << stepTicks(deepestBin) * tick << " " << accretedMass << " "
                       << intEnergy << " " << viscLoss << " " << accLoss << " " << sfLoss << " " << substeps << " " << softLoss << endl;
        }

        // new steps for active bodies, half-step velocity (kick) opening them
        {
            ScopedTimer t("assign timesteps", LOG_TIME);
            assignBins(dtMax, false);
            #pragma omp parallel for reduction(max:deepestBin)
            for (int a = 0; a < nActive; a++) deepestBin = max(deepestBin, bodies.bin[activeList[a]]);
        }
    }

    // stars have h, the black hole doesn't
    int starCounter = 0;
    double starMass = 0.0;
    #pragma omp parallel for reduction(+:starCounter,starMass)
    for(int i = 0; i < N; i++) {
        if(bodies.diffuse[i] == 0 && bodies.h[i] > 0.0f) {
            starCounter += 1;
            starMass += bodies.mass[i];
        } else if (bodies.diffuse[i] == 0 && bodies.mass[i] > 0.0f) {
            bhX = bodies.px[i];
            bhY = bodies.py[i];
        }
    }
    buffer << starCounter << " " << starMass << endl;

    bool done = simTime >= runSteps / (double)FPS_TARGET;
    ostringstream mName;
    mName << centMass;
    string runName = "M" + mName.str() + "_s" + to_string(SEED) + "_e" + to_string(gravEpsilon);
    if (done || curStep % OUTPUT_INTERVAL == 0) {
        filesystem::create_directories("output/sf");
        std::ofstream file("output/counter" + runName + ".txt");
        file << buffer.str();
        std::ofstream sfFile("output/sf/sf" + runName + ".txt");
        sfFile << sfBuffer.str();
        if (LOG_ENERGY) {
            filesystem::create_directories("output/diag");
            std::ofstream diagFile("output/diag/diag" + runName + ".txt");
            diagFile << diagBuffer.str();
        }
        if (done) cout << "wrote file" << endl;
    }
    // N, time, then px py vx vy mass h as float arrays and diffuse as bytes
    if (SNAP_INTERVAL > 0 && curStep % SNAP_INTERVAL == 0) {
        filesystem::create_directories("output/snap");
        std::ofstream snap("output/snap/snap" + runName + "_" + to_string(curStep) + ".bin", ios::binary);
        snap.write((char*)&N, sizeof(int));
        snap.write((char*)&simTime, sizeof(double));
        for (auto* arr : {&bodies.px, &bodies.py, &bodies.vx, &bodies.vy, &bodies.mass, &bodies.h})
            snap.write((char*)arr->data(), N * sizeof(float));
        snap.write((char*)bodies.diffuse.data(), N);
    }
    return done;
}


double quadTreeSim::computeTimestep(int i) {
    float len = bodies.h[i] > 0.0f ? bodies.h[i] : gravEpsilon;
    float acc = sqrt(sq(bodies.ax[i]) + sq(bodies.ay[i]));
    float vSig = cs;
    if (VISC_ON && bodies.diffuse[i]) vSig += CFL_VISC * (VISC_ALPHA * cs + VISC_BETA * bodies.muMax[i]);
    double dtI = CFL * len / vSig;
    if (acc > 0.0f) dtI = min(dtI, (double)(CFL * sqrt(len / acc)));
    // density may change little over one step, keeps predicted rho and h bounded
    if (bodies.diffuse[i] && bodies.divV[i] != 0.0f) dtI = min(dtI, (double)(CFL / abs(bodies.divV[i])));
    return dtI;
}


void quadTreeSim::assignBins(double dtMax, bool first) {
    static std::vector<int> newBin;
    newBin.resize(N);
    #pragma omp parallel for
    for (int a = 0; a < activeList.size(); a++) {
        int i = activeList[a];
        double dtI = computeTimestep(i);
        int b = dtI >= dtMax ? 0 : min(MAX_TIME_BIN, (int)ceil(log2(dtMax / dtI)));
        // limiter, no neighbor steps much longer than ours
        if (!first) for (int j : neighbors[i]) b = max(b, bodies.bin[j] - BIN_LIMIT);
        // longer steps only one level at a time, and only when aligned
        if (!first && b < bodies.bin[i]) b = simTick % stepTicks(bodies.bin[i] - 1) == 0 ? bodies.bin[i] - 1 : bodies.bin[i];
        newBin[i] = b;
    }
    double tick = dtMax / TICKS_PER_BLOCK;

    // wake-up, shorten steps of mid-step neighbors that are now too long
    if (!first) {
        // wakeBin stays zero outside this block, only touched bodies are visited
        static std::vector<int> wakeBin, woken;
        wakeBin.resize(N, 0);
        woken.clear();
        #pragma omp parallel
        {
            vector<int> mine;
            #pragma omp for nowait
            for (int a = 0; a < activeList.size(); a++) {
                int i = activeList[a];
                int target = newBin[i] - BIN_LIMIT;
                for (int j : neighbors[i]) {
                    if (active[j] || target <= bodies.bin[j]) continue;
                    mine.push_back(j);
                    #pragma omp atomic compare
                    if (wakeBin[j] < target) { wakeBin[j] = target; }
                }
            }
            #pragma omp critical
            woken.insert(woken.end(), mine.begin(), mine.end());
        }
        for (int j : woken) {
            if (wakeBin[j] == 0) continue;
            // new end must still lie ahead
            int b = wakeBin[j];
            wakeBin[j] = 0;
            while (bodies.tStart[j] + stepTicks(b) <= simTick) b--;
            if (b <= bodies.bin[j]) continue;
            // take back the part of the opening kick past the new end
            float back = 0.5f * (stepTicks(bodies.bin[j]) - stepTicks(b)) * tick;
            viscLoss += bodies.mass[j] * back * ((bodies.vx[j] - 0.5f * bodies.ax[j] * back) * bodies.axVisc[j] + (bodies.vy[j] - 0.5f * bodies.ay[j] * back) * bodies.ayVisc[j]);
            bodies.vx[j] -= bodies.ax[j] * back;
            bodies.vy[j] -= bodies.ay[j] * back;
            bodies.bin[j] = b;
        }
    }

    double viscE = 0.0;
    #pragma omp parallel for reduction(+:viscE)
    for (int a = 0; a < activeList.size(); a++) {
        int i = activeList[a];
        bodies.bin[i] = newBin[i];
        bodies.tStart[i] = simTick;
        float half = 0.5f * stepTicks(newBin[i]) * tick;
        viscE -= bodies.mass[i] * half * ((bodies.vx[i] + 0.5f * bodies.ax[i] * half) * bodies.axVisc[i] + (bodies.vy[i] + 0.5f * bodies.ay[i] * half) * bodies.ayVisc[i]);
        bodies.vx[i] += bodies.ax[i] * half;
        bodies.vy[i] += bodies.ay[i] * half;
    }
    viscLoss += viscE;
}


inline float wendlandC2(float q, float kernelNorm) {
    float t = 1.0f - 0.5f * q;
    float t2 = t * t;
    return kernelNorm * t2 * t2 * (1.0f + 2.0f * q);
}


inline float wendlandC2Grad(float q, float gradNorm) {
    float t = 1.0f - 0.5f * q;
    return gradNorm * q * t * t * t;
}


void quadTreeSim::buildNeighborList() {
    neighbors.resize(N);
    hAtBuild.resize(N);
    #pragma omp parallel for
    for (int a = 0; a < activeList.size(); a++) {
        int i = activeList[a];
        neighbors[i].clear();
        if (bodies.diffuse[i] == 0) continue;

        // radius from last h, leaf size before the first density pass
        float h = bodies.h[i] > 0.0f ? bodies.h[i] : tree[bodyToLeaf[i]].size * 0.5f;
        hAtBuild[i] = h;
        float skinR2 = sq(2.0f * (1.0f + NEIGHBOR_SKIN) * h);
        float bX = bodies.px[i], bY = bodies.py[i];
        // pairs interact within 2 max(h_i, h_j), so also gather bodies whose own h reaches us

        int nInd = 0;
        while (nInd != -1) {
            const Node& node = tree[nInd];
            float halfSize = node.size * 0.5f;
            float dxN = std::max(0.0f, std::abs(bX - treeCold[nInd].cx) - halfSize);
            float dyN = std::max(0.0f, std::abs(bY - treeCold[nInd].cy) - halfSize);
            if (sq(dxN) + sq(dyN) > max(skinR2, sq(2.0f * (1.0f + NEIGHBOR_SKIN) * treeCold[nInd].hMax))) { nInd = node.next; continue; }
            if (node.firstChild == -1) {
                for (int j = node.lo; j < node.hi; j++) {
                    float d2 = sq(bodies.px[j]-bX) + sq(bodies.py[j]-bY);
                    if (bodies.diffuse[j] && (d2 < skinR2 || d2 < sq(2.0f * (1.0f + NEIGHBOR_SKIN) * bodies.h[j])))
                        neighbors[i].push_back(j);
                }
                nInd = node.next;
            } else {
                nInd = node.firstChild;
            }
        }
    }
}


void quadTreeSim::findDensity2(int bInd) {
    if (bodies.diffuse[bInd] == 0) { bodies.dens[bInd] = 0.0f; return; }
    int leafInd = bodyToLeaf[bInd];
    float h = tree[leafInd].size * 0.5f;
    if (h < 1e-8f) { bodies.dens[bInd] = 0.0f; return; }

    float invH = 1.0f / h;
    float invH2 = invH * invH;
    float kernelNorm = (7.0f / (4.0f * (float)M_PI)) * invH2;
    float searchR2 = sq(2.0f * h);
    float bX = bodies.px[bInd], bY = bodies.py[bInd];
    float densAccum = 0.0f;

    for (int j : neighbors[bInd]) {
        float dx = bodies.px[j] - bX;
        float dy = bodies.py[j] - bY;
        float d2 = sq(dx) + sq(dy);
        if (d2 < searchR2) {
            float q = std::sqrt(d2) * invH;
            float t = 1.0f - 0.5f * q;
            float t2 = t * t;
            densAccum += bodies.mass[j] * kernelNorm * t2 * t2 * (1.0f + 2.0f * q);
        }
    }
    bodies.dens[bInd] = densAccum;
}


void quadTreeSim::findDensity(int bInd) {
    // stars keep their sink h
    if (bodies.diffuse[bInd] == 0) { bodies.dens[bInd] = 0.0f; return; }

    constexpr float eta = 1.4f;

    float hLeaf = tree[bodyToLeaf[bInd]].size * 0.5f;
    float hMax = hAtBuild[bInd] * (1.0f + NEIGHBOR_SKIN * 0.5f);
    float hMin = max(hLeaf * 0.1f, GAS_H_MIN);
    // start from last step's h
    float h = bodies.h[bInd] > 0.0f ? min(max(bodies.h[bInd], hMin), hMax) : hLeaf;

    float bX = bodies.px[bInd], bY = bodies.py[bInd];
    float density = 0.0f, dRhoDh = 0.0f;

    for (int iter = 0; iter < 5; iter++) {
        float invH = 1.0f / h;
        float kernelNorm = (7.0f / (4.0f * (float)M_PI)) * invH * invH;
        float searchR2 = sq(2.0f * h);
        density = 0.0f;
        dRhoDh = 0.0f;

        for (int j : neighbors[bInd]) {
            float dx = bodies.px[j] - bX;
            float dy = bodies.py[j] - bY;
            float d2 = sq(dx) + sq(dy);
            if (d2 < searchR2 && bodies.diffuse[j]) {
                float q = std::sqrt(d2) * invH;
                float t = 1.0f - 0.5f * q;
                float w = wendlandC2(q, kernelNorm);
                density += bodies.mass[j] * w;
                // dW/dh = -(2W + q dW/dq) / h in 2D
                dRhoDh += bodies.mass[j] * (5.0f * kernelNorm * sq(q) * t * t * t - 2.0f * w) * invH;
            }
        }

        if (density < 1e-8f) break;

        // newton step on rho(h) = m (eta/h)^2, fixed-point step as fallback
        float target = bodies.mass[bInd] * sq(eta * invH);
        float slope = dRhoDh + 2.0f * target * invH;
        float hNew = slope > 0.0f ? h - (density - target) / slope : eta * std::sqrt(bodies.mass[bInd] / density);
        hNew = min(max(hNew, 0.5f * h), 2.0f * h);
        hNew = min(hNew, hMax);
        hNew = max(hNew, hMin);

        // keep the h the density was summed with, so rho, h and omega agree
        if (std::abs(hNew - h) < 1e-4f * h || iter == 4) break;
        h = hNew;
    }

    // softening follows h, book the binding change since the last solve (Price & Monaghan 2007 leave it out of the force)
    float hOld = bodies.hBooked[bInd];
    if (logEnergy && hOld > 0.0f && h != hOld) {
        double dw = 0.0;
        for (int j : neighbors[bInd]) {
            if (j == bInd || bodies.mass[j] == 0.0f) continue;
            float epsJ = std::sqrt(softSq(j));
            float a0 = max(SOFT_PER_H * hOld, epsJ), a1 = max(SOFT_PER_H * h, epsJ);
            if (a0 == a1) continue;
            float d2 = sq(bodies.px[j] - bX) + sq(bodies.py[j] - bY);
            dw -= G * bodies.mass[bInd] * bodies.mass[j] * (1.0 / std::sqrt(d2 + sq(a1)) - 1.0 / std::sqrt(d2 + sq(a0)));
        }
        #pragma omp atomic
        softLoss -= dw;
    }
    bodies.hBooked[bInd] = h;
    bodies.dens[bInd] = density;
    // scale height between the self-gravitating and black hole dominated limits
    if (THICK_DISK && density > 1e-8f) {
        float omega = sqrt(G * centMass / pow(sq(bX - bhX) + sq(bY - bhY) + gravEpsilonSq, 1.5f));
        bodies.thick[bInd] = DENS_TO_PRESS / (M_PI * G * density + cs * omega);
    }
    bodies.h[bInd] = h;
    // grad-h factor, 1 + (h / 2 rho) drho/dh in 2D
    float omega = density > 1e-8f ? 1.0f + 0.5f * h * dRhoDh / density : 1.0f;
    bodies.omega[bInd] = omega > 0.0f ? omega : 1.0f;
}


void quadTreeSim::findVelocityDerivs(int bInd) {
    float h = bodies.h[bInd];
    float rhoI = bodies.dens[bInd];
    if (bodies.diffuse[bInd] == 0 || h < 1e-8f || rhoI < 1e-8f) { bodies.divV[bInd] = 0.0f; bodies.balsara[bInd] = 1.0f; return; }

    float invH = 1.0f / h;
    float searchR2 = sq(2.0f * h);
    float gradNorm = (-35.0f / (4.0f * (float)M_PI)) * invH * invH * invH;
    float bX = bodies.px[bInd], bY = bodies.py[bInd];

    float divV = 0.0f, curlV = 0.0f;
    for (int j : neighbors[bInd]) {
        float dx = bodies.px[j] - bX;
        float dy = bodies.py[j] - bY;
        float d2 = sq(dx) + sq(dy);
        if (d2 >= searchR2 || d2 < 1e-16f || !bodies.diffuse[j]) continue;

        float r = sqrt(d2);
        float w = -bodies.mass[j] / rhoI * wendlandC2Grad(r * invH, gradNorm) / r;
        float dvx = bodies.vxPred[j] - bodies.vxPred[bInd];
        float dvy = bodies.vyPred[j] - bodies.vyPred[bInd];
        divV += w * (dvx*dx + dvy*dy);
        curlV += w * (dvx*dy - dvy*dx);
    }
    bodies.divV[bInd] = divV;
    // ~1 in compression, ~0 in shear
    bodies.balsara[bInd] = abs(divV) / (abs(divV) + abs(curlV) + BALSARA_EPS * cs * invH);
}


void quadTreeSim::computePressureAccel(int bInd, std::vector<int>& unstable) {
    bodies.axVisc[bInd] = bodies.ayVisc[bInd] = 0.0f;
    if (bodies.diffuse[bInd] == 0) return;

    float h = bodies.h[bInd];
    if (h < 1e-8f) return;

    float bX = bodies.px[bInd], bY = bodies.py[bInd];
    float rhoI = bodies.dens[bInd];

    float Pi = DENS_TO_PRESS * rhoI;

    float termI = Pi / sq(rhoI) / (GRAD_H ? bodies.omega[bInd] : 1.0f);
    float invH = 1.0f / h;
    float gradNormI = (-35.0f / (4.0f * (float)M_PI)) * invH * invH * invH;

    float fX = 0.0f, fY = 0.0f;

    // a self-gravitating layer of thickness c_s^2 / (pi G Sigma) doubles the critical surface density
    float densCritical = (THICK_DISK ? 2.0f : 1.0f) * M_PI * DENS_TO_PRESS / (SF_ELL * G * h); 
    // float densCritical = 1.1;
    bool passJeans = true;

    float muMax = 0.0f, vfX = 0.0f, vfY = 0.0f;
    for (int j : neighbors[bInd]) {
        float dx = bodies.px[j] - bX;
        float dy = bodies.py[j] - bY;
        float d2 = sq(dx) + sq(dy);

        float hJ = bodies.h[j];
        if (d2 >= sq(2.0f * max(h, hJ)) || d2 < 1e-16f || !bodies.diffuse[j]) continue;

        float rhoJ = bodies.dens[j];
        float Pj = DENS_TO_PRESS * rhoJ;
        float termJ = Pj / sq(rhoJ) / (GRAD_H ? bodies.omega[j] : 1.0f);

        // each side uses its own h, so pair forces are equal and opposite
        float r = sqrt(d2);
        float invHJ = 1.0f / hJ;
        float gradNormJ = (-35.0f / (4.0f * (float)M_PI)) * invHJ * invHJ * invHJ;
        float dWi = r < 2.0f * h ? wendlandC2Grad(r * invH, gradNormI) : 0.0f;
        float dWj = r < 2.0f * hJ ? wendlandC2Grad(r * invHJ, gradNormJ) : 0.0f;
        float dWdr = 0.5f * (dWi + dWj);
        float hBar = 0.5f * (h + hJ);
        float invR = 1.0f / r;

        // viscosity, approaching pairs only
        float visc = 0.0f;
        float vr = (bodies.vxPred[j] - bodies.vxPred[bInd]) * dx + (bodies.vyPred[j] - bodies.vyPred[bInd]) * dy;
        if (VISC_ON && vr < 0.0f) {
            float mu = hBar * vr / (d2 + sq(VISC_ETA * hBar));
            float fBar = BALSARA_ON ? 0.5f * (bodies.balsara[bInd] + bodies.balsara[j]) : 1.0f;
            visc = fBar * (-VISC_ALPHA * cs * mu + VISC_BETA * sq(mu)) / (0.5f * (rhoI + rhoJ));
            muMax = max(muMax, -mu);
        }

        float coeff = -bodies.mass[j] * (termI * dWi + termJ * dWj + visc * dWdr) * invR;
        fX += coeff * dx;
        fY += coeff * dy;
        vfX += bodies.mass[j] * visc * dWdr * invR * dx;
        vfY += bodies.mass[j] * visc * dWdr * invR * dy;
    }
    bodies.muMax[bInd] = muMax;
    if(rhoI > densCritical && bodies.divV[bInd] < 0) {
    // if(passJeans) {
        unstable.push_back(bInd);
    }

    if (rhoI > 1e-8f) {
        bodies.axNew[bInd] += -fX;
        bodies.ayNew[bInd] += -fY;
        bodies.axVisc[bInd] = vfX;
        bodies.ayVisc[bInd] = vfY;
    }
}

void quadTreeSim::formStar(int bInd) {
    // neighbors inside our own kernel can't form stars this substep, already merged ones have no mass
    float r2 = sq(2.0f * bodies.h[bInd]);
    auto inKernel = [&](int j) { return sq(bodies.px[j] - bodies.px[bInd]) + sq(bodies.py[j] - bodies.py[bInd]) < r2; };
    int avail = 0;
    for (int j : neighbors[bInd]) {
        if (!inKernel(j)) continue;
        usedNbrs.insert(j);
        avail += j != bInd && bodies.diffuse[j] && bodies.mass[j] > 0.0f;
    }
    int want = round(SF_ACCRETE_FRAC * avail);

    // uniform sample of whole gas neighbors (selection sampling)
    static vector<int> merged;
    merged.assign(1, bInd);
    for (int j : neighbors[bInd]) {
        if (want == 0) break;
        if (j == bInd || !bodies.diffuse[j] || bodies.mass[j] == 0.0f || !inKernel(j)) continue;
        if (dist01(rngBody) * avail-- >= want) continue;
        want--;
        merged.push_back(j);
    }

    // stars keep a fixed softening, or their formation h as a sink, black hole has none
    float hStar = STAR_SINK ? max(bodies.h[bInd], STAR_EPS) : STAR_EPS;
    // binding to the bodies around changes with the new position and softening
    double bindBefore = logEnergy ? localBinding(merged) : 0.0;
    mergeBodies(bInd, merged);
    bodies.size[bInd] *= 2;
    bodies.diffuse[bInd] = 0;
    bodies.h[bInd] = hStar;
    if (logEnergy) sfLoss += bindBefore - localBinding(merged);
    // formation time, radius from the black hole, mass
    sfBuffer << simTime << " " << sqrt(sq(bodies.px[bInd] - bhX) + sq(bodies.py[bInd] - bhY)) << " " << bodies.mass[bInd] << endl;
}


// gas inflow, new bodies join at the block boundary where every body is synchronized
void quadTreeSim::injectGas(double dtMax) {
    inflowCarry += INFLOW_RATE * dtMax / mass;
    int k = (int)inflowCarry;
    if (k == 0) return;
    inflowCarry -= k;

    int bh = 0;
    double totMass = 0.0;
    for (int i = 0; i < N; i++) {
        totMass += bodies.mass[i];
        if (bodies.mass[i] > bodies.mass[bh]) bh = i;
    }
    int n0 = N;
    N += k;
    bodies.N = N;
    std::apply([&](auto*... arrPtrs) { ((arrPtrs->size() < (size_t)N ? arrPtrs->resize(N) : void()), ...); }, bodies.arrays());
    if (tree.size() < (size_t)N * 8) { tree.resize(N * 8); treeCold.resize(N * 8); }
    if (buildIndices.size() < (size_t)N) buildIndices.resize(N);
    if (bodies.vxPred.size() < (size_t)N) { bodies.vxPred.resize(N); bodies.vyPred.resize(N); }

    // circular orbits about the black hole in the enclosed mass, deepest bin so the first step is short
    for (int i = n0; i < N; i++) {
        double r = INFLOW_R_IN + (INFLOW_R_OUT - INFLOW_R_IN) * dist01(rngBody);
        double phi = 2.0 * M_PI * dist01(rngBody);
        double v = sqrt(G * totMass / r);
        bodies.mass[i] = mass;
        bodies.size[i] = bodies.size[bh] / 5;
        bodies.diffuse[i] = 1;
        bodies.px[i] = bodies.px[bh] + r * cos(phi);
        bodies.py[i] = bodies.py[bh] + r * sin(phi);
        bodies.vx[i] = bodies.vx[bh] - v * (sin(phi) + INFLOW_VR * cos(phi));
        bodies.vy[i] = bodies.vy[bh] + v * (cos(phi) - INFLOW_VR * sin(phi));
        bodies.vxPred[i] = bodies.vx[i];
        bodies.vyPred[i] = bodies.vy[i];
        bodies.ax[i] = bodies.ay[i] = 0.0f;
        bodies.h[i] = bodies.hBooked[i] = bodies.thick[i] = bodies.dens[i] = 0.0f;
        bodies.omega[i] = 1.0f;
        bodies.bin[i] = MAX_TIME_BIN;
        bodies.tStart[i] = simTick;
    }
    treeDirty = true;
}


// sink accretion of bound gas inside the accretion radius
void quadTreeSim::accreteStar(int sInd) {
    static vector<int> merged;
    merged.assign(1, sInd);
    float rAcc2 = sq(STAR_SINK ? STAR_ACC_PER_H * bodies.h[sInd] : STAR_ACC_RAD);
    float sX = bodies.px[sInd], sY = bodies.py[sInd];

    int nInd = 0;
    while (nInd != -1) {
        const Node& node = tree[nInd];
        float halfSize = node.size * 0.5f;
        float dxN = std::max(0.0f, std::abs(sX - treeCold[nInd].cx) - halfSize);
        float dyN = std::max(0.0f, std::abs(sY - treeCold[nInd].cy) - halfSize);
        if (sq(dxN) + sq(dyN) > rAcc2) { nInd = node.next; continue; }
        if (node.firstChild == -1) {
            for (int j = node.lo; j < node.hi; j++) {
                float d2 = sq(bodies.px[j] - sX) + sq(bodies.py[j] - sY);
                if (!bodies.diffuse[j] || bodies.mass[j] == 0.0f || d2 >= rAcc2) continue;
                float dx = bodies.px[j] - sX, dy = bodies.py[j] - sY;
                float dvx = bodies.vxPred[j] - bodies.vxPred[sInd], dvy = bodies.vyPred[j] - bodies.vyPred[sInd];
                float gm = G * (bodies.mass[sInd] + bodies.mass[j]);
                if (0.5f * (sq(dvx) + sq(dvy)) >= gm / sqrt(d2 + max(softSq(sInd), softSq(j)))) continue;
                // infalling, and angular momentum below a circular orbit at the accretion radius
                if (STAR_ACC_STRICT && (dx * dvx + dy * dvy > 0.0f || sq(dx * dvy - dy * dvx) > gm * sqrt(rAcc2))) continue;
                merged.push_back(j);
            }
            nInd = node.next;
        } else {
            nInd = node.firstChild;
        }
    }
    if (merged.size() > 1) {
        double bindBefore = logEnergy ? localBinding(merged) : 0.0;
        float mBefore = bodies.mass[sInd];
        mergeBodies(sInd, merged);
        if (logEnergy) sfLoss += bindBefore - localBinding(merged);
        // accreted gas is logged as formed mass at the star
        sfBuffer << simTime << " " << sqrt(sq(bodies.px[sInd] - bhX) + sq(bodies.py[sInd] - bhY)) << " " << bodies.mass[sInd] - mBefore << endl;
    }
}


// binding of a merging group to the bodies around it, merged-away bodies have no mass
double quadTreeSim::localBinding(const std::vector<int>& group) {
    float gX = bodies.px[group[0]], gY = bodies.py[group[0]];
    float r2 = sq(SOFT_BOOK_RAD);
    double w = 0.0;

    int nInd = 0;
    while (nInd != -1) {
        const Node& node = tree[nInd];
        float halfSize = node.size * 0.5f;
        float dxN = std::max(0.0f, std::abs(gX - treeCold[nInd].cx) - halfSize);
        float dyN = std::max(0.0f, std::abs(gY - treeCold[nInd].cy) - halfSize);
        if (sq(dxN) + sq(dyN) > r2) { nInd = node.next; continue; }
        if (node.firstChild == -1) {
            for (int k = node.lo; k < node.hi; k++) {
                if (bodies.mass[k] == 0.0f || sq(bodies.px[k] - gX) + sq(bodies.py[k] - gY) >= r2) continue;
                if (std::find(group.begin(), group.end(), k) != group.end()) continue;
                for (int i : group) {
                    if (bodies.mass[i] == 0.0f) continue;
                    float d2 = sq(bodies.px[i] - bodies.px[k]) + sq(bodies.py[i] - bodies.py[k]) + max(softSq(i), softSq(k));
                    w -= G * bodies.mass[i] * bodies.mass[k] / sqrt(d2);
                }
            }
            nInd = node.next;
        } else {
            nInd = node.firstChild;
        }
    }
    return w;
}


void quadTreeSim::mergeBodies(int bInd, const std::vector<int>& merged) {
    // merge conserving mass, momentum and center of mass, velocities relative to now so mid-step ones stay consistent
    double m = 0.0, mx = 0.0, my = 0.0, mvx = 0.0, mvy = 0.0;
    for (int j : merged) {
        float mj = bodies.mass[j];
        m += mj;
        mx += mj * bodies.px[j];
        my += mj * bodies.py[j];
        mvx += mj * (bodies.vxPred[j] - bodies.vxPred[bInd]);
        mvy += mj * (bodies.vyPred[j] - bodies.vyPred[bInd]);
    }

    // energy lost in the merge: relative motion, binding between merged bodies, internal energy of the gas
    if (logEnergy) {
        double e = -0.5 * (sq(mvx) + sq(mvy)) / m;
        for (int a = 0; a < merged.size(); a++) {
            int i = merged[a];
            e += 0.5 * bodies.mass[i] * (sq(bodies.vxPred[i] - bodies.vxPred[bInd]) + sq(bodies.vyPred[i] - bodies.vyPred[bInd]));
            if (bodies.dens[i] > 0.0f) e += bodies.mass[i] * DENS_TO_PRESS * log(bodies.dens[i]);
            for (int c = a + 1; c < merged.size(); c++) {
                int j = merged[c];
                float d2 = sq(bodies.px[i] - bodies.px[j]) + sq(bodies.py[i] - bodies.py[j]) + max(softSq(i), softSq(j));
                e -= G * bodies.mass[i] * bodies.mass[j] / sqrt(d2);
            }
        }
        sfLoss += e;
    }

    // culled at the next tree build
    for (int j : merged) if (j != bInd) bodies.mass[j] = 0.0f;
    treeDirty = true;
    bodies.px[bInd] = mx / m;
    bodies.py[bInd] = my / m;
    bodies.vx[bInd] += mvx / m;
    bodies.vy[bInd] += mvy / m;
    bodies.vxPred[bInd] += mvx / m;
    bodies.vyPred[bInd] += mvy / m;
    bodies.mass[bInd] = m;
}


// larger of the pair's softenings keeps forces symmetric
float quadTreeSim::softSq(int bInd) {
    // gas and sink stars soften with h, black hole with gravEpsilon
    if (ADAPTIVE_SOFT && bodies.h[bInd] > 0.0f) return sq(max(SOFT_PER_H * bodies.h[bInd], bodies.thick[bInd]));
    return gravEpsilonSq;
}


void quadTreeSim::computeAccel(int bInd, float thetaIn, vector<float>& axOut, vector<float>& ayOut, bool DO_INFO, double* potEnergy) {
    float totAccX = 0.0f, totAccY = 0.0f;
    double pot = 0.0;

    float thetaInSq = sq(thetaIn);
    float epsSqI = softSq(bInd);
    int nInd = 0;
    while (nInd != -1) {
        Node node = tree[nInd];

        float rX = node.comx - bodies.px[bInd];
        float rY = node.comy - bodies.py[bInd];
        float distSq = sq(rX) + sq(rY);
        float s = node.size;

        if (sq(s) < thetaInSq * distSq) {
            float distSqSoft = distSq + max(epsSqI, node.epsSq);
            float invDist = 1.0f / sqrt(distSqSoft);
            float accelMag = G * node.mass * sq(invDist) * invDist;
            totAccX += accelMag * rX;
            totAccY += accelMag * rY;
            if (DO_INFO) pot += -G * node.mass * invDist;
            nInd = node.next;

        } else if (node.firstChild == -1) {
            for (int j = node.lo; j < node.hi; j++) {
                float dX = bodies.px[j] - bodies.px[bInd];
                float dY = bodies.py[j] - bodies.py[bInd];
                float dSq = sq(dX) + sq(dY) + max(epsSqI, softSq(j));
                float invDist = 1.0f / sqrt(dSq);
                float accelMag = G * bodies.mass[j] * sq(invDist) * invDist;
                totAccX += accelMag * dX;
                totAccY += accelMag * dY;
                if (DO_INFO && j != bInd) pot += -G * bodies.mass[j] * invDist;
            }
            nInd = node.next;
        } else {
            nInd = node.firstChild;
        }
    }
    // static cored isothermal halo centered on the black hole, doubled potential since energies are summed as m phi / 2
    if (HALO_V > 0.0f) {
        float hX = bodies.px[bInd] - bhX, hY = bodies.py[bInd] - bhY;
        float d2 = sq(hX) + sq(hY) + sq(HALO_CORE);
        totAccX -= sq(HALO_V) * hX / d2;
        totAccY -= sq(HALO_V) * hY / d2;
        if (DO_INFO) pot += sq(HALO_V) * log(d2);
    }
    axOut[bInd] = totAccX;
    ayOut[bInd] = totAccY;
    if (DO_INFO && potEnergy) potEnergy[bInd] = pot;
}


void quadTreeSim::buildTree() {
    float minX = std::numeric_limits<float>::max(), minY = std::numeric_limits<float>::max();
    float maxX = std::numeric_limits<float>::lowest(), maxY = std::numeric_limits<float>::lowest();

    static std::vector<uint8_t> keep;
    keep.resize(N);
    int totalKeep = 0;

    // central black hole is the heaviest body
    int bh = 0;
    #pragma omp parallel
    {
        int b = 0;
        #pragma omp for nowait
        for (int i = 1; i < N; i++) if (bodies.mass[i] > bodies.mass[b]) b = i;
        #pragma omp critical
        if (bodies.mass[b] > bodies.mass[bh] || (bodies.mass[b] == bodies.mass[bh] && b < bh)) bh = b;
    }
    float bhX = bodies.px[bh], bhY = bodies.py[bh];
    float accR2 = sq(ACCRETION_RAD);
    float bhM = bodies.mass[bh], bhVx = bodies.vx[bh], bhVy = bodies.vy[bh];
    double accM = 0.0, accPx = 0.0, accPy = 0.0, accE = 0.0;

    // mark for culling and accretion
    float cx = viewW / 2.0f, cy = viewH / 2.0f;
    float maxR2 = sq(ESCAPE_CULL_RAD * std::min(viewW, viewH));
    #pragma omp parallel for reduction(min:minX,minY) reduction(max:maxX,maxY) reduction(+:totalKeep,accM,accPx,accPy,accE)
    for (int i = 0; i < N; i++) {
        float px = bodies.px[i], py = bodies.py[i];
        float dx = px - cx, dy = py - cy;
        bool acc = i != bh && sq(px - bhX) + sq(py - bhY) < accR2;
        bool k = i == bh || (!acc && bodies.mass[i] > 0.0f && sq(dx) + sq(dy) < maxR2);
        keep[i] = k;
        totalKeep += k;
        if (acc) {
            accM += bodies.mass[i];
            accPx += bodies.mass[i] * bodies.vx[i];
            accPy += bodies.mass[i] * bodies.vy[i];
            // orbital energy relative to the black hole, lost in the merge
            float m = bodies.mass[i];
            float d2 = sq(px - bhX) + sq(py - bhY) + max(softSq(i), softSq(bh));
            accE += 0.5 * m * bhM / (m + bhM) * (sq(bodies.vx[i] - bhVx) + sq(bodies.vy[i] - bhVy)) - G * bhM * m / sqrt(d2);
        }
        if (k) {
            minX = min(minX, px);
            maxX = max(maxX, px);
            minY = min(minY, py);
            maxY = max(maxY, py);
        }
    }
    // accrete, conserving mass and momentum
    if (accM > 0.0) {
        double newM = bodies.mass[bh] + accM;
        bodies.vx[bh] = (bodies.mass[bh] * bodies.vx[bh] + accPx) / newM;
        bodies.vy[bh] = (bodies.mass[bh] * bodies.vy[bh] + accPy) / newM;
        bodies.mass[bh] = newM;
        accretedMass += accM;
        accLoss += accE;
    }
    // do culling
    if (totalKeep < N) compactArrays(keep, totalKeep);

    std::iota(buildIndices.begin(), buildIndices.end(), 0);
    treeCold[0].cx = (maxX + minX) / 2.0f;
    treeCold[0].cy = (maxY + minY) / 2.0f;
    tree[0].size = max(abs(maxX - minX), abs(maxY - minY));
    tree[0].lo = 0;
    tree[0].hi = N;
    tree[0].next = -1;

    nodeCnt.store(1, std::memory_order_relaxed);

    #pragma omp parallel
    {
        #pragma omp single nowait
        buildSubtree(0);
    }
    reorderBodies();

    bodyToLeaf.resize(N);
    for (int n = 0; n < nodeCnt; n++) {
        if (tree[n].firstChild == -1) {
            for (int i = tree[n].lo; i < tree[n].hi; i++) {
                bodyToLeaf[i] = n;
            }
        }
    }

    computeMassDistribution();
}


void quadTreeSim::compactArrays(const std::vector<uint8_t>& keep, int totalKeep) {
    static std::vector<int> newIdx;
    newIdx.resize(N);
    int running = 0;
    for (int i = 0; i < N; i++) {
        newIdx[i] = running;
        running += keep[i];
    }

    auto compact = [&](auto& arr) {
        using T = typename std::remove_reference_t<decltype(arr)>::value_type;
        static std::vector<T> tmp;   // one per type instantiation, shared across threads
        tmp.resize(arr.size());
        #pragma omp parallel for
        for (int i = 0; i < N; i++) {
            if (keep[i]) tmp[newIdx[i]] = arr[i];
        }
        std::swap(arr, tmp);
    };

    std::apply([&](auto*... arrPtrs) {
        (compact(*arrPtrs), ...);
    }, bodies.arrays());

    N = totalKeep;
    bodies.N = totalKeep;
}


void quadTreeSim::buildSubtree(int nInd) {
    int cnt = tree[nInd].hi - tree[nInd].lo;
    if (cnt <= LEAF_CAPACITY || tree[nInd].size < MIN_NODE_SIZE) { makeLeaf(nInd); return; }

    partitionNode(nInd);
    int fc = tree[nInd].firstChild;

    if (cnt >= BUILD_TASK_SIZE) {
        // Big subtree, do tasks
        for (int c = 0; c < 4; c++) {
            if (tree[fc+c].hi > tree[fc+c].lo) {
                int child = fc + c;
                #pragma omp task firstprivate(child)
                buildSubtree(child);
            }
        }
        #pragma omp taskwait
    } else {
        // Small subtree, task overhead not worth
        for (int c = 0; c < 4; c++) {
            if (tree[fc+c].hi > tree[fc+c].lo)
                buildSubtree(fc + c);
        }
    }
}


void quadTreeSim::makeLeaf(int nInd, bool fitBox) {
    int lo = tree[nInd].lo;
    int hi = tree[nInd].hi;
    float m = 0, wx = 0, wy = 0, epsSq = 0, hMax = 0;
    float minX = bodies.px[buildIndices[lo]], maxX = minX, minY = bodies.py[buildIndices[lo]], maxY = minY;
    for (int ii = lo; ii < hi; ii++) {
        int i = buildIndices[ii];
        m += bodies.mass[i];
        wx += bodies.mass[i] * bodies.px[i];
        wy += bodies.mass[i] * bodies.py[i];
        epsSq = max(epsSq, softSq(i));
        if (bodies.diffuse[i]) hMax = max(hMax, bodies.h[i]);
        minX = min(minX, bodies.px[i]); maxX = max(maxX, bodies.px[i]);
        minY = min(minY, bodies.py[i]); maxY = max(maxY, bodies.py[i]);
    }
    // tight box on refits, bodies may have drifted out of the built one
    if (fitBox) {
        treeCold[nInd].cx = 0.5f * (minX + maxX);
        treeCold[nInd].cy = 0.5f * (minY + maxY);
        tree[nInd].size = max(maxX - minX, maxY - minY);
    }
    tree[nInd].mass = m;
    tree[nInd].epsSq = epsSq;
    treeCold[nInd].hMax = hMax;
    tree[nInd].comx = m > 0 ? wx / m : 0;
    tree[nInd].comy = m > 0 ? wy / m : 0;
}


void quadTreeSim::partitionNode(int nInd) {
    float cx = treeCold[nInd].cx;
    float cy = treeCold[nInd].cy;
    int lo = tree[nInd].lo;
    int hi = tree[nInd].hi;
    int* idx = buildIndices.data();

    auto midIt = std::partition(idx + lo, idx + hi,  [&](int i) { return bodies.py[i] < cy; });
    int mid = midIt - idx;
    auto q01It = std::partition(idx + lo, idx + mid, [&](int i) { return bodies.px[i] < cx; });
    auto q23It = std::partition(idx + mid, idx + hi, [&](int i) { return bodies.px[i] < cx; });
    int splits[5] = { lo, (int)(q01It - idx), mid, (int)(q23It - idx), hi };

    subdivide(nInd);
    int fc = tree[nInd].firstChild;
    for (int c = 0; c < 4; c++) {
        tree[fc + c].lo = splits[c];
        tree[fc + c].hi = splits[c + 1];
    }
}


void quadTreeSim::reorderBodies() {
    auto reorderArray = [&](auto& arr) {
        using T = typename std::remove_reference_t<decltype(arr)>::value_type;
        static std::vector<T> tmp;     // ← was thread_local
        tmp.resize(N);
        #pragma omp parallel for
        for (int i = 0; i < N; i++) tmp[i] = arr[buildIndices[i]];
        std::swap(arr, tmp);
    };

    std::apply([&](auto*... arrPtrs) {
        (reorderArray(*arrPtrs), ...);
    }, bodies.arrays());

    std::iota(buildIndices.begin(), buildIndices.end(), 0);
}


void quadTreeSim::subdivide(int nInd) {
    int base = nodeCnt.fetch_add(4, std::memory_order_relaxed);
    tree[nInd].firstChild = base;
    for (int i = 0; i < 4; i++) {
        tree[base+i] = Node();
        tree[base+i].size = tree[nInd].size / 2;
        tree[base+i].next = (i < 3) ? base + i + 1 : tree[nInd].next;
        treeCold[base+i].cx = treeCold[nInd].cx + (tree[nInd].size/4) * ((i & 1) ? 1 : -1);
        treeCold[base+i].cy = treeCold[nInd].cy + (tree[nInd].size/4) * ((i & 2) ? 1 : -1);
    }
}


void quadTreeSim::computeMassDistribution(bool fitBox) {
    for (int i = nodeCnt - 1; i >= 0; i--) {
        if (tree[i].firstChild == -1) continue;

        float totMass = 0, weightSumX = 0, weightSumY = 0, epsSq = 0, hMax = 0;
        float minX = std::numeric_limits<float>::max(), minY = minX, maxX = std::numeric_limits<float>::lowest(), maxY = maxX;
        for (int c = 0; c < 4; c++) {
            int child = tree[i].firstChild + c;
            if (tree[child].hi == tree[child].lo) continue;
            float half = 0.5f * tree[child].size;
            minX = min(minX, treeCold[child].cx - half); maxX = max(maxX, treeCold[child].cx + half);
            minY = min(minY, treeCold[child].cy - half); maxY = max(maxY, treeCold[child].cy + half);
            totMass += tree[child].mass;
            weightSumX += tree[child].comx * tree[child].mass;
            weightSumY += tree[child].comy * tree[child].mass;
            epsSq = max(epsSq, tree[child].epsSq);
            hMax = max(hMax, treeCold[child].hMax);
        }
        if (fitBox) {
            treeCold[i].cx = 0.5f * (minX + maxX);
            treeCold[i].cy = 0.5f * (minY + maxY);
            tree[i].size = max(maxX - minX, maxY - minY);
        }
        tree[i].mass = totMass;
        tree[i].epsSq = epsSq;
        treeCold[i].hMax = hMax;
        tree[i].comx = totMass > 0 ? weightSumX / totMass : 0;
        tree[i].comy = totMass > 0 ? weightSumY / totMass : 0;
    }
}


// same tree, moments and boxes from drifted positions
void quadTreeSim::refitTree() {
    #pragma omp parallel for
    for (int n = 0; n < nodeCnt; n++) if (tree[n].firstChild == -1 && tree[n].hi > tree[n].lo) makeLeaf(n, true);
    computeMassDistribution(true);
}






quadTreeSim::quadTreeSim(int N_, double mass, double size, double viewW_, double viewH_) : N(N_), viewW(viewW_), viewH(viewH_), bodies(N_) {
    // Initialize 
    cs = std::sqrt(DENS_TO_PRESS);
    nodeCnt = 0;
    bodyCost.assign(N, 1.0f);
    tree.resize(N * 8);
    treeCold.resize(N * 8);
    buildIndices.resize(N);
    std::iota(buildIndices.begin(), buildIndices.end(), 0);

    neighbors.resize(N);

    // Base body fill
    for(int i = 0; i < N; i++) {
        bodies.mass[i] = mass;
        bodies.size[i] = size;
        bodies.energy[i] = kB * INIT_TEMP / ((adiaGamma - 1) * mass);
        bodies.diffuse[i] = 1;
    }

    // Disk settings
    double screenFracScale = 2.5;
    double diskScale = min(viewW, viewH)/screenFracScale;
    randDisk(bodies, diskScale, 0.3);

    // Create massive central body
    bodies.mass[0] = centMass;
    bodies.size[0] = 5 * size;
    bodies.px[0] = 0.0f;
    bodies.py[0] = 0.0f;
    bodies.diffuse[0] = 0;
    

    // for (int i = 1; i < 7; i++) {
    //     bodies.mass[i] = 0.5;
    //     bodies.size[i] = 2 * size;
    //     bodies.diffuse[i] = 0;
    // }

    // Initialize into stable orbit, gas softening from its starting h
    buildTree();
    active.assign(N, 1);
    activeList.resize(N);
    iota(activeList.begin(), activeList.end(), 0);
    buildNeighborList();
    #pragma omp parallel for
    for (int i = 0; i < N; i++) findDensity(i);
    buildTree();
    for(int i = 0; i < N; i++) {
        computeAccel(i, init_theta, bodies.ax, bodies.ay, false, nullptr);
    }
    setOrbitalVel(bodies, 0, 0);

    // Center to avoid drift
    double totMass = 0;
    Eigen::Vector4d com(0.0, 0.0, 0.0, 0.0);
    Eigen::Vector2f cent(viewW/2, viewH/2);
    for (int i = 0; i < N; i++) {
        com[0] += bodies.px[i] * bodies.mass[i];
        com[1] += bodies.py[i] * bodies.mass[i];
        com[2] += bodies.vx[i] * bodies.mass[i];
        com[3] += bodies.vy[i] * bodies.mass[i];
        totMass += bodies.mass[i];
    }
    com /= totMass;
    for (int i = 0; i < N; i++) {
        bodies.px[i] += -com[0] + cent[0];
        bodies.py[i] += -com[1] + cent[1];
        bodies.vx[i] += -com[2];
        bodies.vy[i] += -com[3];
    }
    bhX = bodies.px[0];
    bhY = bodies.py[0];

    // Remove central body velocity
    int centralIdx = 0;
    for (int i = 0; i < N; i++)
        if (bodies.mass[i] > 10.0f) { centralIdx = i; break; }
    bodies.vx[centralIdx] = 0; bodies.vy[centralIdx] = 0;
}


