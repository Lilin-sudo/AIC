#ifndef AIC_INTEGRATOR_H
#define AIC_INTEGRATOR_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct integrator integrator;

typedef struct {
    int nx;
    int nu;
    double t0;
    double tf;
} integrator_config;

typedef enum {
    INTEGRATOR_FORWARD_EULER,
    INTEGRATOR_RK4,
    INTEGRATOR_GAUSS_LEGENDRE,
    INTEGRATOR_IRK
} integrator_type;

integrator *integrator_create(int nx, int nu, integrator_type type);

void integrator_destroy(integrator * integrator);

void integrator_set(integrator * integrator, char *field, void *value);

int integrator_step(integrator * integrator, double *x, double *u, double *x_out);

void integrator_print(integrator * integrator);

double integrator_get_time(integrator * integrator);

#ifdef __cplusplus
}
#endif

#endif
