/*
Testing out ACADO on a Newton-Euler system.
*/

// Dependencies
#include <ctime>
#include <acado_toolkit.hpp>
#include <acado_gnuplot.hpp>

// Aliases
using Scalar = double;
using namespace ACADO;

// Program entry
int main(/*int argc, char** argv*/) {

    // Declare optimal control problem
    Scalar horizon = 10.0;
    uint mesh = 20;
    OCP ocp(0.0, horizon, mesh);

    // Declare variables for the problem
    // (the order of declaration here will determine their ordering in later functionality)
    uint state_dim = 10;
    DifferentialState p("position", 3, 1);
    DifferentialState v("velocity", 3, 1);
    DifferentialState q("attitude", 4, 1);
    Control u("thrust", 1, 1);
    Control w("angvel", 3, 1);
    DVector g(3); // gravity
    Scalar m; // mass

    // Assign any known values or expressions to the problem variables
    g(0) = 0.0; g(1) = 0.0; g(2) = -10.0; // m/s^2
    m = 2.0; // kg

    // Define intermediate variables for the problem
    IntermediateState Q("attitude_op", 3, 3);
    Q(0,0) = 1 - 2*(q(2)*q(2) + q(3)*q(3)); Q(0,1) =     2*(q(1)*q(2) - q(0)*q(3)); Q(0,2) =     2*(q(1)*q(3) + q(0)*q(2));
    Q(1,0) =     2*(q(1)*q(2) + q(0)*q(3)); Q(1,1) = 1 - 2*(q(1)*q(1) + q(3)*q(3)); Q(1,2) =     2*(q(2)*q(3) - q(0)*q(1));
    Q(2,0) =     2*(q(1)*q(3) - q(0)*q(2)); Q(2,1) =     2*(q(2)*q(3) + q(0)*q(1)); Q(2,2) = 1 - 2*(q(1)*q(1) + q(2)*q(2));
    IntermediateState W("angvel_op", 4, 4);
    W(0,0) =     0; W(0,1) = -w(0); W(0,2) = -w(1); W(0,3) = -w(2);
    W(1,0) =  w(0); W(1,1) =     0; W(1,2) =  w(2); W(1,3) = -w(1);
    W(2,0) =  w(1); W(2,1) = -w(2); W(2,2) =     0; W(2,3) =  w(0);
    W(3,0) =  w(2); W(3,1) =  w(1); W(3,2) = -w(0); W(3,3) =     0;

    // Provide the problem with differential equations that define the states over the horizon
    DifferentialEquation dynamic(0.0, horizon);
    dynamic << dot(p) == v;
    dynamic << dot(v) == g + (u/m)*Q.getCol(2);
    dynamic << dot(q) == 0.5*(W*q);
    ocp.subjectTo(dynamic);
    ocp.subjectTo(q(0)*q(0) + q(1)*q(1) + q(2)*q(2) + q(3)*q(3) == 1); // sadly this seems necessary even when shooting

    // Provide the problem with an objective
    DVector r(3); r(0) = 1.0; r(1) = 0.0; r(2) = 0.0; // desired position
    Function error; uint error_dim = 7;
    DMatrix weight(error_dim, error_dim);
    error << r - p; weight(0,0) = 1.0; weight(1,1) = 1.0; weight(2,2) = 1.0;
    error << u; weight(3,3) = 0.05;
    error << w; weight(4,4) = 0.05; weight(5,5) = 0.05; weight(6,6) = 0.05;
    ocp.minimizeLSQ(weight, error, DVector(error_dim));

    // Define a solver for this problem
    Scalar mpc_rate = 10.0; // Hz
    RealTimeAlgorithm solver(ocp, 1/mpc_rate);
    solver.set(PRINT_COPYRIGHT, false);
    solver.set(PRINTLEVEL, 0);
    solver.set(INTEGRATOR_TYPE, INT_RK45);
    solver.set(HESSIAN_APPROXIMATION, GAUSS_NEWTON);
    solver.set(DISCRETIZATION_TYPE, SINGLE_SHOOTING);

    // For convenience, add a plot to our solver for later viewing of the solutions
    GnuplotWindow plot(PLOT_NEVER); // we will manually trigger the plotting
    plot.addSubplot(p(0), "p_x | t");
    plot.addSubplot(p(1), "p_y | t");
    plot.addSubplot(p(2), "p_z | t");
    plot.addSubplot(v(0), "v_x | t");
    plot.addSubplot(v(1), "v_y | t");
    plot.addSubplot(v(2), "v_z | t");
    plot.addSubplot(u,    "  u | t");
    plot.addSubplot(w(0), "w_x | t");
    plot.addSubplot(w(1), "w_y | t");
    plot.addSubplot(w(2), "w_z | t");
    solver << plot;
    solver.set(PLOT_RESOLUTION, HIGH);

    // Initial condition vector (the order here is the order of 'DifferentialState' declarations)
    DVector s0(state_dim);
    s0(0) = 0.0; // p_x, m
    s0(1) = 0.0; // p_y, m
    s0(2) = 0.0; // p_z, m
    s0(3) = 0.0; // v_x, m/s
    s0(4) = 0.0; // v_y, m/s
    s0(5) = 0.0; // v_z, m/s
    s0(6) = 1.0; // q_1, rad
    s0(7) = 0.0; // q_i, rad
    s0(8) = 0.0; // q_j, rad
    s0(9) = 0.0; // q_k, rad

    // Each call to 'solve' does one iteration of optimization,
    // so loop it to watch a solution converge, and modify s0
    // using a state estimator for online applications
    bool failed = false;
    uint max_iters = 10;
    std::cout << std::endl;
    for(uint i=0; i<max_iters; ++i) {
        // Run solve step and time it
        std::clock_t begin_time = std::clock();
        failed = solver.solve(0.0, s0);
        std::clock_t end_time = std::clock();
        // Print status
        std::cout << "Iter: " << i << " | "
                  << "Cost: " << solver.getObjectiveValue() << " | "
                  << "Delay: " << 1000*double(end_time-begin_time)/CLOCKS_PER_SEC << " ms" << std::endl;
        // Error handling
        if(failed) {
            std::cout << "Solve failed! (ACADO prints the full details)" << std::endl;
            break;
        }
        std::cout << std::endl;
        // How to get info out of the solver:
        //solver.getDifferentialStates(states); // put state info into a VariablesGrid
        //s0 = states.getVector(1); // "simulate" by assigning predicted next state to current state
        //solver.getU(u); // put control info into a DVector, in the order of Control declarations
    }

    // Plots will remain visible as they are run by a separate GNUplot process
    solver.plot(); // non-blocking
    return 0;
}
