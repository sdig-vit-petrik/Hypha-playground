/*
 * Copyright (c) The acados authors.
 *
 * This file is part of acados.
 *
 * Licensed under the 2-Clause BSD License.
 */

#ifndef ACADOS_SOLVER_slung_load_ocp_H_
#define ACADOS_SOLVER_slung_load_ocp_H_

#include "acados/utils/types.h"

#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"

#define SLUNG_LOAD_OCP_NX     53
#define SLUNG_LOAD_OCP_NZ     0
#define SLUNG_LOAD_OCP_NU     16
#define SLUNG_LOAD_OCP_NP     4
#define SLUNG_LOAD_OCP_NP_GLOBAL     0
#define SLUNG_LOAD_OCP_NBX    0
#define SLUNG_LOAD_OCP_NBX0   53
#define SLUNG_LOAD_OCP_NBU    16
#define SLUNG_LOAD_OCP_NSBX   0
#define SLUNG_LOAD_OCP_NSBU   0
#define SLUNG_LOAD_OCP_NSH    26
#define SLUNG_LOAD_OCP_NSH0   0
#define SLUNG_LOAD_OCP_NSG    0
#define SLUNG_LOAD_OCP_NSPHI  0
#define SLUNG_LOAD_OCP_NSHN   26
#define SLUNG_LOAD_OCP_NSGN   0
#define SLUNG_LOAD_OCP_NSPHIN 0
#define SLUNG_LOAD_OCP_NSPHI0 0
#define SLUNG_LOAD_OCP_NSBXN  0
#define SLUNG_LOAD_OCP_NS     26
#define SLUNG_LOAD_OCP_NS0    0
#define SLUNG_LOAD_OCP_NSN    26
#define SLUNG_LOAD_OCP_NG     0
#define SLUNG_LOAD_OCP_NBXN   0
#define SLUNG_LOAD_OCP_NGN    0
#define SLUNG_LOAD_OCP_NY0    68
#define SLUNG_LOAD_OCP_NY     68
#define SLUNG_LOAD_OCP_NYN    52
#define SLUNG_LOAD_OCP_N      40
#define SLUNG_LOAD_OCP_NH     26
#define SLUNG_LOAD_OCP_NHN    26
#define SLUNG_LOAD_OCP_NH0    0
#define SLUNG_LOAD_OCP_NPHI0  0
#define SLUNG_LOAD_OCP_NPHI   0
#define SLUNG_LOAD_OCP_NPHIN  0
#define SLUNG_LOAD_OCP_NR     0

#ifdef __cplusplus
extern "C" {
#endif


// ** capsule for solver data **
typedef struct slung_load_ocp_solver_capsule
{
    // acados objects
    ocp_nlp_in *nlp_in;
    ocp_nlp_out *nlp_out;
    ocp_nlp_out *sens_out;
    ocp_nlp_solver *nlp_solver;
    void *nlp_opts;
    ocp_nlp_plan_t *nlp_solver_plan;
    ocp_nlp_config *nlp_config;
    ocp_nlp_dims *nlp_dims;

    // number of expected runtime parameters
    unsigned int nlp_np;

    /* external functions */

    // dynamics

    external_function_external_param_casadi *expl_vde_forw;
    external_function_external_param_casadi *expl_vde_forw_p;
    external_function_external_param_casadi *expl_ode_fun;
    external_function_external_param_casadi *expl_vde_adj;




    // cost

    external_function_external_param_casadi *cost_y_fun;
    external_function_external_param_casadi *cost_y_fun_jac_ut_xt;







    external_function_external_param_casadi cost_y_0_fun;
    external_function_external_param_casadi cost_y_0_fun_jac_ut_xt;



    external_function_external_param_casadi cost_y_e_fun;
    external_function_external_param_casadi cost_y_e_fun_jac_ut_xt;


    // constraints
    external_function_external_param_casadi *nl_constr_h_fun_jac;
    external_function_external_param_casadi *nl_constr_h_fun;









    external_function_external_param_casadi nl_constr_h_e_fun_jac;
    external_function_external_param_casadi nl_constr_h_e_fun;




} slung_load_ocp_solver_capsule;

ACADOS_SYMBOL_EXPORT slung_load_ocp_solver_capsule * slung_load_ocp_acados_create_capsule(void);
ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_free_capsule(slung_load_ocp_solver_capsule *capsule);

ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_create(slung_load_ocp_solver_capsule * capsule);

ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_reset(slung_load_ocp_solver_capsule* capsule, int reset_qp_solver_mem, int reset_numerical_values, int reset_solver_options, int reset_x_to_x0_bar);

/**
 * Generic version of slung_load_ocp_acados_create which allows to use a different number of shooting intervals than
 * the number used for code generation. If new_time_steps=NULL and n_time_steps matches the number used for code
 * generation, the time-steps from code generation is used.
 */
ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_create_with_discretization(slung_load_ocp_solver_capsule * capsule, int n_time_steps, double* new_time_steps);
/**
 * Update the time step vector. Number N must be identical to the currently set number of shooting nodes in the
 * nlp_solver_plan. Returns 0 if no error occurred and a otherwise a value other than 0.
 */
ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_update_time_steps(slung_load_ocp_solver_capsule * capsule, int N, double* new_time_steps);
/**
 * This function is used for updating an already initialized solver with a different number of qp_cond_N.
 */
ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_update_qp_solver_cond_N(slung_load_ocp_solver_capsule * capsule, int qp_solver_cond_N);
ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_update_params(slung_load_ocp_solver_capsule * capsule, int stage, double *value, int np);
ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_update_params_sparse(slung_load_ocp_solver_capsule * capsule, int stage, int *idx, double *p, int n_update);
ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_set_p_global_and_precompute_dependencies(slung_load_ocp_solver_capsule* capsule, double* data, int data_len);

ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_solve(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_setup_qp_matrices_and_factorize(slung_load_ocp_solver_capsule* capsule);



ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_free(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT void slung_load_ocp_acados_print_stats(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT int slung_load_ocp_acados_custom_update(slung_load_ocp_solver_capsule* capsule, double* data, int data_len);

ACADOS_SYMBOL_EXPORT ocp_nlp_in *slung_load_ocp_acados_get_nlp_in(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_out *slung_load_ocp_acados_get_nlp_out(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_out *slung_load_ocp_acados_get_sens_out(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_solver *slung_load_ocp_acados_get_nlp_solver(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_config *slung_load_ocp_acados_get_nlp_config(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT void *slung_load_ocp_acados_get_nlp_opts(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_dims *slung_load_ocp_acados_get_nlp_dims(slung_load_ocp_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_plan_t *slung_load_ocp_acados_get_nlp_plan(slung_load_ocp_solver_capsule * capsule);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif  // ACADOS_SOLVER_slung_load_ocp_H_
