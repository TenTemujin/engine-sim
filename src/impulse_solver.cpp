#include "../include/impulse_solver.h"

#include <algorithm>
#include <cmath>

namespace {
    // The matrix has no accessor for the body a block belongs to
    struct BlockAccess : public atg_scs::SparseMatrix<3> {
        static const uint8_t *blocks(const atg_scs::SparseMatrix<3> &matrix) {
            return matrix.*(&BlockAccess::m_blockData);
        }
    };
}

ImpulseSolver::ImpulseSolver() : atg_scs::SleSolver(true) {
    /* void */
}

ImpulseSolver::~ImpulseSolver() {
    /* void */
}

bool ImpulseSolver::solveWithLimits(
    atg_scs::SparseMatrix<3> &J,
    atg_scs::Matrix &W,
    atg_scs::Matrix &right,
    atg_scs::Matrix &limits,
    atg_scs::Matrix *result,
    atg_scs::Matrix *previous)
{
    const int n = right.getHeight();
    if (result->getHeight() != n) {
        result->initialize(1, n);
    }

    if (previous != nullptr && previous != result && previous->getHeight() == n) {
        result->set(previous);
    }

    // One body past the end takes the place of the missing one in rows that
    // only hold a single body
    const int bodyCount = W.getHeight() / 3;
    m_rows.resize(n);
    m_motion.assign((size_t)(bodyCount + 1) * 3, 0.0);

    const uint8_t *blocks = BlockAccess::blocks(J);
    for (int i = 0; i < n; ++i) {
        Row &row = m_rows[i];
        row.lambda = result->get(0, i);
        row.right = right.get(0, i);
        row.limitMin = limits.get(0, i);
        row.limitMax = limits.get(1, i);

        double diagonal = 0;
        for (int k = 0; k < 2; ++k) {
            const uint8_t block = blocks[i * 2 + k];
            const bool empty = block == 0xFF;
            row.body[k] = (empty ? bodyCount : block) * 3;
            for (int l = 0; l < 3; ++l) {
                const double j = empty ? 0.0 : J.get(i, k, l);
                const double wj = empty ? 0.0 : j * W.get(0, block * 3 + l);
                row.J[k * 3 + l] = j;
                row.WJ[k * 3 + l] = wj;
                m_motion[row.body[k] + l] += wj * row.lambda;
                diagonal += j * wj;
            }
        }

        row.invDiagonal = 1 / diagonal;
    }

    bool converged = false;
    for (int iteration = 0; iteration < m_maxIterations && !converged; ++iteration) {
        converged = true;
        for (Row &row : m_rows) {
            double *a = &m_motion[row.body[0]], *b = &m_motion[row.body[1]];
            const double current =
                (row.J[0] * a[0] + row.J[1] * a[1] + row.J[2] * a[2])
                + (row.J[3] * b[0] + row.J[4] * b[1] + row.J[5] * b[2]);

            double lambda = row.lambda + (row.right - current) * row.invDiagonal;
            lambda = lambda < row.limitMax ? lambda : row.limitMax;
            lambda = lambda > row.limitMin ? lambda : row.limitMin;
            const double step = lambda - row.lambda;
            for (int l = 0; l < 3; ++l) {
                a[l] += row.WJ[l] * step;
                b[l] += row.WJ[3 + l] * step;
            }

            const double size = std::max(1E-3, std::abs(row.lambda));
            converged &= std::abs(step) < m_minDelta * size;
            row.lambda = lambda;
        }
    }

    for (int i = 0; i < n; ++i) result->set(0, i, m_rows[i].lambda);
    return converged;
}
