#pragma once

#include <cstdint>
#include <vector>

struct Bodies { int N; std::vector<float> mass;
    std::vector<float> size;

    std::vector<float> px;
    std::vector<float> py;
    std::vector<float> vx;
    std::vector<float> vy;
    std::vector<float> ax;
    std::vector<float> ay;
    std::vector<float> axNew;
    std::vector<float> ayNew;
    std::vector<float> axVisc;
    std::vector<float> ayVisc;


    std::vector<uint8_t> diffuse; 
    std::vector<float> press;
    std::vector<float> dens;
    std::vector<float> densNew;
    std::vector<float> energy;
    std::vector<float> h;
    std::vector<float> hBooked; // h the gravitational energy was last booked with
    std::vector<float> thick; // gas scale height, softens self-gravity with THICK_DISK
    std::vector<float> divV;
    std::vector<float> balsara;
    std::vector<float> muMax;
    std::vector<float> omega;
    std::vector<int> bin;
    std::vector<long long> tStart;
    std::vector<double> phi;
    std::vector<float> vxPred;
    std::vector<float> vyPred;


    Bodies(int nVal) : N(nVal){
        mass.resize(N, 0.0f);
        size.resize(N, 0.0f);

        px.resize(N, 0.0f);
        py.resize(N, 0.0f);
        vx.resize(N, 0.0f);
        vy.resize(N, 0.0f);
        ax.resize(N, 0.0f);
        ay.resize(N, 0.0f);
        axNew.resize(N, 0.0f);
        ayNew.resize(N, 0.0f);
        axVisc.resize(N, 0.0f);
        ayVisc.resize(N, 0.0f);

        diffuse.resize(N, 0);
        press.resize(N, 0.0f);
        dens.resize(N, 0.0f);
        densNew.resize(N, 0.0f);
        energy.resize(N, 0.0f);
        h.resize(N, 0.0f);
        hBooked.resize(N, 0.0f);
        thick.resize(N, 0.0f);
        divV.resize(N, 0.0f);
        balsara.resize(N, 0.0f);
        muMax.resize(N, 0.0f);
        omega.resize(N, 1.0f);
        bin.resize(N, 0);
        tStart.resize(N, 0);
        phi.resize(N, 0.0);
        vxPred.resize(N, 0.0f);
        vyPred.resize(N, 0.0f);
    }
    //
    // std::vector<std::vector<float>*> arrays() {
    //     return {&mass, &size, &px, &py, &vx, &vy, &ax, &ay, &axNew, &ayNew, &diffuse, &press, &dens, &densNew, &energy};
    // }
    auto arrays() {
        return std::make_tuple(
            &mass, &size, &px, &py, &vx, &vy, &ax, &ay, &axNew, &ayNew, &axVisc, &ayVisc,
            &diffuse, &press, &dens, &densNew, &energy, &h, &hBooked, &thick, &divV, &balsara, &muMax, &omega, &bin, &tStart, &phi
        );
    }
};
