#ifndef AIC_OCP_H
#define AIC_OCP_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ocp ocp;

typedef struct {
    double *Q;
    double *R;
    double *xref;
    double *uref;
} cost_config;

typedef struct {
    double *lbx;
    double *ubx;
    double *lbu;
    double *ubu;
} constraints_config;

ocp *ocp_create(int nx, int nu, int N);

void ocp_destroy(ocp * ocp);

void ocp_set_cost(ocp * ocp, cost_config *cost);

void ocp_set_constraints(ocp * ocp, constraints_config *constraints);

void ocp_set_model(ocp * ocp, char *model_name, void *model_ptr);

void ocp_print(ocp * ocp);

#ifdef __cplusplus
}
#endif

#endif
