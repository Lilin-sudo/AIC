#ifndef AIC_OCP_SOLVER_H
#define AIC_OCP_SOLVER_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ocp_solver ocp_solver;

typedef struct {
    double *x;
    double *u;
    double *p;
} ocp_solution;

typedef struct {
    int nx;
    int nu;
    int N;
    int nbx;
    int nbu;
    int nh;
    int npar;
} ocp_dims;

typedef enum {
    OCP_SOLVER_SQP,
    OCP_SOLVER_SQP_RTI,
    OCP_SOLVER_SENS
} ocp_solver_type;

typedef enum {
    SOLVED,
    SOLVER_FAILED,
    MAX_ITER_EXCEEDED,
    UNBOUNDED,
    INFEASIBLE
} ocp_solver_status;

ocp_solver *ocp_solver_create(ocp_dims *dims, ocp_solver_type type);

void ocp_solver_destroy(ocp_solver *solver);

void ocp_solver_set(ocp_solver *solver, int stage, char *field, void *value);

void ocp_solver_get(ocp_solver *solver, int stage, char *field, void *value);

ocp_solver_status ocp_solver_solve(ocp_solver *solver);

void ocp_solver_print(ocp_solver *solver);

int ocp_solver_get_iter(ocp_solver *solver);

double ocp_solver_get_time(ocp_solver *solver);

#ifdef __cplusplus
}
#endif

#endif
