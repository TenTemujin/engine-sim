#ifndef ATG_ENGINE_SIM_IMPULSE_SOLVER_H
#define ATG_ENGINE_SIM_IMPULSE_SOLVER_H

#include "scs.h"

#include <vector>

// Projected Gauss-Seidel for the constraints of the mechanism. Runs the same
// iteration as atg_scs::GaussSeidelSleSolver, but instead of building the
// matrix J W J^T, whose entries are nearly all zero, it keeps track of what the
// impulses found so far do to every body. A row then only costs the two bodies
// it holds together.
class ImpulseSolver : public atg_scs::SleSolver {
    public:
        ImpulseSolver();
        virtual ~ImpulseSolver();

        virtual bool solveWithLimits(
            atg_scs::SparseMatrix<3> &J,
            atg_scs::Matrix &W,
            atg_scs::Matrix &right,
            atg_scs::Matrix &limits,
            atg_scs::Matrix *result,
            atg_scs::Matrix *previous) override;

        int m_maxIterations = 128;
        double m_minDelta = 1E-1;

    protected:
        struct Row {
            double J[6];
            double WJ[6];
            double invDiagonal;
            double right, limitMin, limitMax;
            double lambda;
            int body[2];
        };

        std::vector<Row> m_rows;
        std::vector<double> m_motion;       // W J^T lambda, three numbers per body
};

#endif /* ATG_ENGINE_SIM_IMPULSE_SOLVER_H */
