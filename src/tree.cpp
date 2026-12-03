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

static const float cs = std::sqrt(DENS_TO_PRESS);



bool quadTreeSim::step(double dtMax, int curStep, bool LOG_ENERGY, bool LOG_TIME) {
    double dt = computeTimestep(dtMax);
    buffer << simTime << endl;
    cout << curStep << endl;
    logEnergy = LOG_ENERGY;
    if (logEnergy) bodyPhi.assign(N, 0.0);
    viscPower = 0.0;

    // half-step velocity (kick)
    for (int i = 0; i < N; i++) {
        bodies.vx[i] += 0.5f * bodies.ax[i] * dt;
        bodies.vy[i] += 0.5f * bodies.ay[i] * dt;
    }
    // full-step position (drift)
    for (int i = 0; i < N; i++) {
        bodies.px[i] += bodies.vx[i] * dt;
        bodies.py[i] += bodies.vy[i] * dt;
    }

    {
        ScopedTimer t("build tree", LOG_TIME);
        buildTree();
    }

    if (neighborsDirty || neighborsNeedRebuild()){
        ScopedTimer t("neighbor build", LOG_TIME);
        buildNeighborList();
    }

    {
        ScopedTimer t("gravity accel step", LOG_TIME);
        #pragma omp parallel
        {
            #pragma omp single nowait
            computeAccelSubtree(0);
        }
    }
    instabilities.clear();
    usedNbrs.clear();
    {
        ScopedTimer t("density solve", LOG_TIME);
        #pragma omp parallel for
        for (int i = 0; i < N; i++) {
            findDensity(i);
            findVelocityDerivs(i);
        }
    }
    {
        ScopedTimer t("pressure accel step", LOG_TIME);
        for (int i = 0; i < N; i++) {
            computePressureAccel(i);
        }
    }
    viscLoss += viscPower * dt;

    if (simTime > relaxTime) {
        for(int i = 0; i < instabilities.size(); i++) {
            int starInd = instabilities[i];
            if(usedNbrs.find(starInd) == usedNbrs.end()) {
                formStar(starInd);
            }
        }
    }
    int starCounter = 0;
    for(int i = 0; i < N; i++) {
        if(bodies.diffuse[i] == 0) {
            starCounter += 1;
        }
    }
    buffer << starCounter << endl;


    // half-step velocity (kick)
    for (int i = 0; i < N; i++) {
        bodies.vx[i] += 0.5f * bodies.axNew[i] * dt;
        bodies.vy[i] += 0.5f * bodies.ayNew[i] * dt;
    }

    if (LOG_ENERGY) {
        double kinEnergy = 0, potEnergy = 0, intEnergy = 0, momX = 0, momY = 0, totMass = 0;
        #pragma omp parallel for reduction(+:kinEnergy,potEnergy,intEnergy,momX,momY,totMass)
        for (int i = 0; i < N; i++) {
            kinEnergy += 0.5 * bodies.mass[i] * (sq(bodies.vx[i]) + sq(bodies.vy[i]));
            potEnergy += 0.5 * bodies.mass[i] * bodyPhi[i];
            // isothermal internal energy, c_s^2 ln(rho) per mass
            if (bodies.diffuse[i] && bodies.dens[i] > 0.0f) intEnergy += bodies.mass[i] * DENS_TO_PRESS * log(bodies.dens[i]);
            momX += bodies.mass[i] * bodies.vx[i];
            momY += bodies.mass[i] * bodies.vy[i];
            totMass += bodies.mass[i];
        }
        // t, bodies left, K, W, px, py, M, dt, accreted mass, U, removed by visc, accretion, star formation
        diagBuffer.precision(10);
        diagBuffer << simTime + dt << " " << N << " " << kinEnergy << " " << potEnergy << " "
                   << momX << " " << momY << " " << totMass << " " << dt << " " << accretedMass << " "
                   << intEnergy << " " << viscLoss << " " << accLoss << " " << sfLoss << endl;
    }
    swap(bodies.ax, bodies.axNew);
    swap(bodies.ay, bodies.ayNew);
    simTime += dt;

    if (simTime >= runTime) {
        string runName = "M" + to_string((int)centMass) + "_s" + to_string(SEED) + "_e" + to_string(gravEpsilon);
        std::ofstream file("output/counter" + runName + ".txt");
        cout << "wrote file" << endl;
        file << buffer.str();
        if (LOG_ENERGY) {
            filesystem::create_directories("output/diag");
            std::ofstream diagFile("output/diag/diag" + runName + ".txt");
            diagFile << diagBuffer.str();
        }
        return true;
    }
    return false;
}


double quadTreeSim::computeTimestep(double dtMax) {
    double dt = dtMax;
    #pragma omp parallel for reduction(min:dt)
    for (int i = 0; i < N; i++) {
        float len = (bodies.diffuse[i] && bodies.h[i] > 0.0f) ? bodies.h[i] : gravEpsilon;
        float acc = sqrt(sq(bodies.ax[i]) + sq(bodies.ay[i]));
        float vSig = cs;
        if (VISC_ON && bodies.diffuse[i]) vSig += CFL_VISC * (VISC_ALPHA * cs + VISC_BETA * bodies.muMax[i]);
        double dtI = CFL * len / vSig;
        if (acc > 0.0f) dtI = min(dtI, (double)(CFL * sqrt(len / acc)));
        dt = min(dt, dtI);
    }
    return dt;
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
    hAtBuild.assign(N, 0.0f);
    #pragma omp parallel for
    for (int i = 0; i < N; i++) {
        neighbors[i].clear();
        if (bodies.diffuse[i] == 0) continue;

        // radius from last h, leaf size before the first density pass
        float h = bodies.h[i] > 0.0f ? bodies.h[i] : tree[bodyToLeaf[i]].size * 0.5f;
        hAtBuild[i] = h;
        float skinR2 = sq(2.0f * (1.0f + NEIGHBOR_SKIN) * h);
        float bX = bodies.px[i], bY = bodies.py[i];

        int nInd = 0;
        while (nInd != -1) {
            const Node& node = tree[nInd];
            float halfSize = node.size * 0.5f;
            float dxN = std::max(0.0f, std::abs(bX - treeCold[nInd].cx) - halfSize);
            float dyN = std::max(0.0f, std::abs(bY - treeCold[nInd].cy) - halfSize);
            if (sq(dxN) + sq(dyN) > skinR2) { nInd = node.next; continue; }
            if (node.firstChild == -1) {
                for (int j = node.lo; j < node.hi; j++)
                    if (bodies.diffuse[j] && sq(bodies.px[j]-bX) + sq(bodies.py[j]-bY) < skinR2)
                        neighbors[i].push_back(j);
                nInd = node.next;
            } else {
                nInd = node.firstChild;
            }
        }
    }

    pxAtBuild.assign(bodies.px.begin(), bodies.px.begin() + N);
    pyAtBuild.assign(bodies.py.begin(), bodies.py.begin() + N);
    neighborsDirty = false;
}


bool quadTreeSim::neighborsNeedRebuild() {
    // moved half a skin, or h grew past what the list covers
    bool rebuild = false;
    #pragma omp parallel for reduction(||:rebuild)
    for (int i = 0; i < N; i++) {
        float hB = hAtBuild[i];
        if (hB <= 0.0f) continue;
        float d2 = sq(bodies.px[i] - pxAtBuild[i]) + sq(bodies.py[i] - pyAtBuild[i]);
        rebuild = rebuild || d2 > sq(0.5f * NEIGHBOR_SKIN * hB) || bodies.h[i] >= (1.0f + 0.5f * NEIGHBOR_SKIN) * hB * 0.999f;
    }
    return rebuild;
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
    if (bodies.diffuse[bInd] == 0) { bodies.dens[bInd] = 0.0f; bodies.h[bInd] = 0.0f; return; }

    constexpr float eta = 1.4f;

    float hLeaf = tree[bodyToLeaf[bInd]].size * 0.5f;
    float hMax = hAtBuild[bInd] * (1.0f + NEIGHBOR_SKIN * 0.5f);
    float hMin = hLeaf * 0.1f;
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

        if (std::abs(hNew - h) < 1e-4f * h) { h = hNew; break; }
        h = hNew;
    }

    bodies.dens[bInd] = density;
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
        float dvx = bodies.vx[j] - bodies.vx[bInd];
        float dvy = bodies.vy[j] - bodies.vy[bInd];
        divV += w * (dvx*dx + dvy*dy);
        curlV += w * (dvx*dy - dvy*dx);
    }
    bodies.divV[bInd] = divV;
    // ~1 in compression, ~0 in shear
    bodies.balsara[bInd] = abs(divV) / (abs(divV) + abs(curlV) + BALSARA_EPS * cs * invH);
}


void quadTreeSim::computePressureAccel(int bInd) {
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

    float densCritical = M_PI * DENS_TO_PRESS / (0.2 * G * h); 
    // float densCritical = 1.1;
    bool passJeans = true;

    float muMax = 0.0f, heat = 0.0f;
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
        float vr = (bodies.vx[j] - bodies.vx[bInd]) * dx + (bodies.vy[j] - bodies.vy[bInd]) * dy;
        if (VISC_ON && vr < 0.0f) {
            float mu = hBar * vr / (d2 + sq(VISC_ETA * hBar));
            float fBar = BALSARA_ON ? 0.5f * (bodies.balsara[bInd] + bodies.balsara[j]) : 1.0f;
            visc = fBar * (-VISC_ALPHA * cs * mu + VISC_BETA * sq(mu)) / (0.5f * (rhoI + rhoJ));
            muMax = max(muMax, -mu);
            heat += 0.5f * bodies.mass[j] * visc * vr * dWdr * invR;
        }

        float coeff = -bodies.mass[j] * (termI * dWi + termJ * dWj + visc * dWdr) * invR;
        fX += coeff * dx;
        fY += coeff * dy;
    }
    bodies.muMax[bInd] = muMax;
    viscPower += bodies.mass[bInd] * heat;
    if(rhoI > densCritical && bodies.divV[bInd] < 0) {
    // if(passJeans) {
        instabilities.push_back(bInd);
    }

    if (rhoI > 1e-8f) {
        bodies.axNew[bInd] += -fX;
        bodies.ayNew[bInd] += -fY;
    }
}

// kinetic + potential + internal energy of one body, potential from the last gravity pass
double quadTreeSim::bodyEnergy(int bInd) {
    double e = bodies.mass[bInd] * (0.5 * (sq(bodies.vx[bInd]) + sq(bodies.vy[bInd])) + bodyPhi[bInd]);
    if (bodies.diffuse[bInd] && bodies.dens[bInd] > 0.0f) e += bodies.mass[bInd] * DENS_TO_PRESS * log(bodies.dens[bInd]);
    return e;
}


void quadTreeSim::formStar(int bInd) {
    double eBefore = 0.0;
    if (logEnergy) {
        eBefore = bodyEnergy(bInd);
        for (int j : neighbors[bInd]) if (j != bInd) eBefore += bodyEnergy(j);
    }

    float massAccum = 0;
    for (int j : neighbors[bInd]) {
        if (!bodies.diffuse[j]) continue;
        usedNbrs.insert(j);
        bodies.mass[j] = bodies.mass[j] / 2.0f;
        massAccum += bodies.mass[j];
    }

    bodies.size[bInd] *= 2;
    bodies.mass[bInd] += massAccum;
    bodies.diffuse[bInd] = 0;

    if (logEnergy) {
        double eAfter = bodyEnergy(bInd);
        for (int j : neighbors[bInd]) if (j != bInd) eAfter += bodyEnergy(j);
        sfLoss += eBefore - eAfter;
    }
    // cout << "Spawned star" << endl;
}


// larger of the pair's softenings keeps forces symmetric
float quadTreeSim::softSq(int bInd) {
    if (ADAPTIVE_SOFT && bodies.diffuse[bInd] && bodies.h[bInd] > 0.0f) return sq(SOFT_PER_H * bodies.h[bInd]);
    return gravEpsilonSq;
}


void quadTreeSim::computeAccelSubtree(int nInd) {
    int cnt = tree[nInd].hi - tree[nInd].lo;
    if (cnt <= ACCEL_TASK_SIZE || tree[nInd].firstChild == -1) {
        for (int i = tree[nInd].lo; i < tree[nInd].hi; i++)
            computeAccel(i, theta, bodies.axNew, bodies.ayNew, logEnergy, bodyPhi.data());
        return;
    }
    int fc = tree[nInd].firstChild;
    for (int c = 0; c < 4; c++) {
        int child = fc + c;
        if (tree[child].hi > tree[child].lo) {
            #pragma omp task firstprivate(child)
            computeAccelSubtree(child);
        }
    }
    #pragma omp taskwait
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
    for (int i = 1; i < N; i++) if (bodies.mass[i] > bodies.mass[bh]) bh = i;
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
        bool k = i == bh || (!acc && sq(dx) + sq(dy) < maxR2);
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
    neighborsDirty = true;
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


void quadTreeSim::makeLeaf(int nInd) {
    int lo = tree[nInd].lo;
    int hi = tree[nInd].hi;
    float m = 0, wx = 0, wy = 0, epsSq = 0;
    for (int ii = lo; ii < hi; ii++) {
        int i = buildIndices[ii];
        m += bodies.mass[i];
        wx += bodies.mass[i] * bodies.px[i];
        wy += bodies.mass[i] * bodies.py[i];
        epsSq = max(epsSq, softSq(i));
    }
    tree[nInd].mass = m;
    tree[nInd].epsSq = epsSq;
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

    // carry neighbor lists through the reorder
    if (!neighborsDirty) {
        static std::vector<int> oldToNew;
        static std::vector<std::vector<int>> tmpNbrs;
        oldToNew.resize(N);
        tmpNbrs.resize(N);
        #pragma omp parallel for
        for (int i = 0; i < N; i++) oldToNew[buildIndices[i]] = i;
        #pragma omp parallel for
        for (int i = 0; i < N; i++) {
            tmpNbrs[i] = std::move(neighbors[buildIndices[i]]);
            for (int& j : tmpNbrs[i]) j = oldToNew[j];
        }
        std::swap(neighbors, tmpNbrs);
        reorderArray(pxAtBuild);
        reorderArray(pyAtBuild);
        reorderArray(hAtBuild);
    }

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


void quadTreeSim::computeMassDistribution() {
    for (int i = nodeCnt - 1; i >= 0; i--) {
        if (tree[i].firstChild == -1) continue;

        float totMass = 0, weightSumX = 0, weightSumY = 0, epsSq = 0;
        for (int c = 0; c < 4; c++) {
            int child = tree[i].firstChild + c;
            totMass += tree[child].mass;
            weightSumX += tree[child].comx * tree[child].mass;
            weightSumY += tree[child].comy * tree[child].mass;
            epsSq = max(epsSq, tree[child].epsSq);
        }
        tree[i].mass = totMass;
        tree[i].epsSq = epsSq;
        tree[i].comx = totMass > 0 ? weightSumX / totMass : 0;
        tree[i].comy = totMass > 0 ? weightSumY / totMass : 0;
    }
}






quadTreeSim::quadTreeSim(int N_, double mass, double size, double viewW_, double viewH_) : N(N_), viewW(viewW_), viewH(viewH_), bodies(N_) {
    // Initialize 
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

    // Remove central body velocity
    int centralIdx = 0;
    for (int i = 0; i < N; i++)
        if (bodies.mass[i] > 10.0f) { centralIdx = i; break; }
    bodies.vx[centralIdx] = 0; bodies.vy[centralIdx] = 0;
}


