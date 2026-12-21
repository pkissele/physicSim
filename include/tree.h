#pragma once
#include <atomic>
#include <sstream>
#include <vector>
#include <unordered_set>

#include "bodies.h"
#include "node.h"

class quadTreeSim {
    public:
        quadTreeSim(int N, double mass, double size, double viewW, double viewH);

        bool step(double dtMax, int curStep, bool LOG_ENERGY, bool LOG_TIME);

        double computeTimestep(int bInd);

        void assignBins(double dtMax, bool first);

        void findDensity2(int bInd);

        void findDensity(int bInd);

        void findVelocityDerivs(int bInd);

        void computePressureAccel(int bInd, std::vector<int>& unstable);

        void formStar(int bInd);
        void injectGas(double dtMax);

        void accreteStar(int sInd);

        void mergeBodies(int bInd, const std::vector<int>& merged);
        double localBinding(const std::vector<int>& group);

        void buildNeighborList();

        void computeAccel(int bInd, float thetaIn, std::vector<float>& axOut, std::vector<float>& ayOut, bool DO_INFO, double* potEnergy);

        void buildTree();

        void buildSubtree(int nInd);

        void partitionNode(int nInd);

        void cullEscape(float maxRadius);

        void compactArrays(const std::vector<uint8_t>& keep, int totalKeep);

        void makeLeaf(int nInd, bool fitBox = false);

        void reorderBodies();

        void subdivide(int nInd);

        void computeMassDistribution(bool fitBox = false);

        void refitTree();

        float softSq(int bInd);


        Bodies& getBodies() { return bodies; }

        const int getN() const { return N; }

        double viewW, viewH;
        int N;
        // int nodeCnt;
        std::atomic<int> nodeCnt;

    private:
        Bodies bodies;

        std::vector<Node> tree;
        std::vector<NodeCold> treeCold;

        std::vector<int> buildIndices;

        std::vector<float> bodyCost;
        std::vector<int> bodyToLeaf;

        std::vector<std::vector<int>> neighbors;
        std::vector<float> hAtBuild;
        std::vector<uint8_t> active;
        std::vector<int> activeList;
        std::vector<int> instabilities;
        std::unordered_set<int> usedNbrs;

        std::ostringstream buffer;
        std::ostringstream diagBuffer;
        std::ostringstream sfBuffer;
        bool logEnergy = false;
        double simTime = 0.0;
        long long simTick = 0;
        bool binsReady = false;
        bool treeDirty = false;
        double accretedMass = 0.0;
        double inflowCarry = 0.0;
        float bhX = 0.0f, bhY = 0.0f;
        // energy removed by viscosity, accretion, star formation, adaptive softening
        double viscLoss = 0.0, accLoss = 0.0, sfLoss = 0.0, softLoss = 0.0;
};
