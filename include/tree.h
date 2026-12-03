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

        double computeTimestep(double dtMax);

        void findDensity2(int bInd);

        void findDensity(int bInd);

        void findVelocityDerivs(int bInd);

        void computePressureAccel(int bInd);

        void formStar(int bInd);

        double bodyEnergy(int bInd);

        void buildNeighborList();

        bool neighborsNeedRebuild();

        void computeAccelSubtree(int nInd);

        void computeAccel(int bInd, float thetaIn, std::vector<float>& axOut, std::vector<float>& ayOut, bool DO_INFO, double* potEnergy);

        void buildTree();

        void buildSubtree(int nInd);

        void partitionNode(int nInd);

        void cullEscape(float maxRadius);

        void compactArrays(const std::vector<uint8_t>& keep, int totalKeep);

        void makeLeaf(int nInd);

        void reorderBodies();

        void subdivide(int nInd);

        void computeMassDistribution();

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
        std::vector<float> pxAtBuild, pyAtBuild, hAtBuild;
        bool neighborsDirty = true;
        std::vector<int> instabilities;
        std::unordered_set<int> usedNbrs;

        std::ostringstream buffer;
        std::ostringstream diagBuffer;
        std::vector<double> bodyPhi;
        bool logEnergy = false;
        double simTime = 0.0;
        double accretedMass = 0.0;
        // energy removed by viscosity, accretion, star formation
        double viscPower = 0.0, viscLoss = 0.0, accLoss = 0.0, sfLoss = 0.0;
};
