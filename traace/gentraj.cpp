/*
Uses the Unitair planner to solve a trajectory optimization and saves the result to a CSV.
*/
#include <fstream>
#include "guidance/planner.hpp"

using namespace unitair;
using namespace guidance;

//////////////////////////////////////////////////

int main(int argc, char** argv) {
    bool success = true;

    // Load configuration
    Str const cfg_path = (argc > 1) ? argv[1] : "../cfg.yaml";
    YAML::Node const cfg = YAML::LoadFile(cfg_path);

    // Construct solver and initial state
    Planner planner(tools::yget("planner", cfg));
    planner.set_reference(tools::yget("reference", cfg));
    State const state0(tools::yget("initial_state", cfg));

    // Solve for trajectory
    success = planner.optimize(state0);
    Seq<Event> const& plan = planner.get_plan();
    Seq<RealMat<Action::DIM,State::DIM>> const& policy = planner.get_policy();

    // Record trajectory
    std::ofstream file;
    file.open("traj.csv");
    file << "TIME"
         << ",REF_X,REF_Y,REF_Z"
         << ",POS_X,POS_Y,POS_Z"
         << ",VEL_X,VEL_Y,VEL_Z"
         << ",ORI_W,ORI_X,ORI_Y,ORI_Z"
         << ",THR,AVL_X,AVL_Y,AVL_Z"
         << ",A00,A01,A02,A03,A04,A05,A06,A07,A08,A10,A11,A12,A13,A14,A15,A16,A17,A18,A20,A21,A22,A23,A24,A25,A26,A27,A28,A30,A31,A32,A33,A34,A35,A36,A37,A38,A40,A41,A42,A43,A44,A45,A46,A47,A48,A50,A51,A52,A53,A54,A55,A56,A57,A58,A60,A61,A62,A63,A64,A65,A66,A67,A68,A70,A71,A72,A73,A74,A75,A76,A77,A78,A80,A81,A82,A83,A84,A85,A86,A87,A88"
         << ",B00,B01,B02,B03,B10,B11,B12,B13,B20,B21,B22,B23,B30,B31,B32,B33,B40,B41,B42,B43,B50,B51,B52,B53,B60,B61,B62,B63,B70,B71,B72,B73,B80,B81,B82,B83"
         << ",K00,K01,K02,K03,K04,K05,K06,K07,K08,K10,K11,K12,K13,K14,K15,K16,K17,K18,K20,K21,K22,K23,K24,K25,K26,K27,K28,K30,K31,K32,K33,K34,K35,K36,K37,K38"
         << std::endl;
    for (Nat t=0; t<plan.size(); ++t) {
        RealVec<3> const r = planner.get_reference().at(plan[t].when);
        State const& x = plan[t].state;
        Action const& u = plan[t].action;
        RealMat<State::DIM,State::DIM> const& A = plan[t].dpredict_dstate;
        RealMat<State::DIM,Action::DIM> const& B = plan[t].dpredict_daction;
        RealMat<Action::DIM,State::DIM> const& K = policy[t];
        file << plan[t].when
             << ',' << r(0) << ',' << r(1) << ',' << r(2)
             << ',' << x.pos(0) << ',' << x.pos(1) << ',' << x.pos(2)
             << ',' << x.vel(0) << ',' << x.vel(1) << ',' << x.vel(2)
             << ',' << x.ori.w() << ',' << x.ori.x() << ',' << x.ori.y() << ',' << x.ori.z()
             << ',' << u.thrust << ',' << u.angvel(0) << ',' << u.angvel(1) << ',' << u.angvel(2);
        for (Nat i=0; i<State::DIM;  ++i) {for (Nat j=0; j<State::DIM;  ++j) {file << ',' << A(i,j);}}
        for (Nat i=0; i<State::DIM;  ++i) {for (Nat j=0; j<Action::DIM; ++j) {file << ',' << B(i,j);}}
        for (Nat i=0; i<Action::DIM; ++i) {for (Nat j=0; j<State::DIM;  ++j) {file << ',' << K(i,j);}}
        file << std::endl;
    }
    file.close();

    // Exit
    std::cout << (success ? "\033[1;32m" : "\033[1;31m") << "GENTRAJ: complete\033[0m" << std::endl;
    return !success;
}

//////////////////////////////////////////////////
