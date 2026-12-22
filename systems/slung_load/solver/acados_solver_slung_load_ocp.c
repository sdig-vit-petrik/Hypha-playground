/*
 * Copyright (c) The acados authors.
 *
 * This file is part of acados.
 *
 * Licensed under the 2-Clause BSD License.
 */

// standard
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include <string.h> // memcpy
// acados
// #include "acados/utils/print.h"
#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"

// example specific

#include "slung_load_mpc_model/slung_load_mpc_model.h"


#include "slung_load_mpc_constraints/slung_load_mpc_constraints.h"
#include "slung_load_mpc_cost/slung_load_mpc_cost.h"



#include "acados_solver_slung_load_ocp.h"

#define NX     SLUNG_LOAD_OCP_NX
#define NZ     SLUNG_LOAD_OCP_NZ
#define NU     SLUNG_LOAD_OCP_NU
#define NP     SLUNG_LOAD_OCP_NP
#define NP_GLOBAL     SLUNG_LOAD_OCP_NP_GLOBAL
#define NY0    SLUNG_LOAD_OCP_NY0
#define NY     SLUNG_LOAD_OCP_NY
#define NYN    SLUNG_LOAD_OCP_NYN

#define NBX    SLUNG_LOAD_OCP_NBX
#define NBX0   SLUNG_LOAD_OCP_NBX0
#define NBU    SLUNG_LOAD_OCP_NBU
#define NG     SLUNG_LOAD_OCP_NG
#define NBXN   SLUNG_LOAD_OCP_NBXN
#define NGN    SLUNG_LOAD_OCP_NGN

#define NH     SLUNG_LOAD_OCP_NH
#define NHN    SLUNG_LOAD_OCP_NHN
#define NH0    SLUNG_LOAD_OCP_NH0
#define NPHI   SLUNG_LOAD_OCP_NPHI
#define NPHIN  SLUNG_LOAD_OCP_NPHIN
#define NPHI0  SLUNG_LOAD_OCP_NPHI0
#define NR     SLUNG_LOAD_OCP_NR

#define NS     SLUNG_LOAD_OCP_NS
#define NS0    SLUNG_LOAD_OCP_NS0
#define NSN    SLUNG_LOAD_OCP_NSN

#define NSBX   SLUNG_LOAD_OCP_NSBX
#define NSBU   SLUNG_LOAD_OCP_NSBU
#define NSH0   SLUNG_LOAD_OCP_NSH0
#define NSH    SLUNG_LOAD_OCP_NSH
#define NSHN   SLUNG_LOAD_OCP_NSHN
#define NSG    SLUNG_LOAD_OCP_NSG
#define NSPHI0 SLUNG_LOAD_OCP_NSPHI0
#define NSPHI  SLUNG_LOAD_OCP_NSPHI
#define NSPHIN SLUNG_LOAD_OCP_NSPHIN
#define NSGN   SLUNG_LOAD_OCP_NSGN
#define NSBXN  SLUNG_LOAD_OCP_NSBXN
// initial value of stagewise parameters
static const double p_init[] = {1,0,0,0,2,0,0,0,};





// ** solver data **

slung_load_ocp_solver_capsule * slung_load_ocp_acados_create_capsule(void)
{
    void* capsule_mem = malloc(sizeof(slung_load_ocp_solver_capsule));
    slung_load_ocp_solver_capsule *capsule = (slung_load_ocp_solver_capsule *) capsule_mem;

    return capsule;
}


int slung_load_ocp_acados_free_capsule(slung_load_ocp_solver_capsule *capsule)
{
    free(capsule);
    return 0;
}


int slung_load_ocp_acados_create(slung_load_ocp_solver_capsule* capsule)
{
    int N_shooting_intervals = SLUNG_LOAD_OCP_N;
    double* new_time_steps = NULL; // NULL -> don't alter the code generated time-steps
    return slung_load_ocp_acados_create_with_discretization(capsule, N_shooting_intervals, new_time_steps);
}


int slung_load_ocp_acados_update_time_steps(slung_load_ocp_solver_capsule* capsule, int N, double* new_time_steps)
{

    if (N != capsule->nlp_solver_plan->N) {
        fprintf(stderr, "slung_load_ocp_acados_update_time_steps: given number of time steps (= %d) " \
            "differs from the currently allocated number of " \
            "time steps (= %d)!\n" \
            "Please recreate with new discretization and provide a new vector of time_stamps!\n",
            N, capsule->nlp_solver_plan->N);
        return 1;
    }

    ocp_nlp_config * nlp_config = capsule->nlp_config;
    ocp_nlp_dims * nlp_dims = capsule->nlp_dims;
    ocp_nlp_in * nlp_in = capsule->nlp_in;

    for (int i = 0; i < N; i++)
    {
        ocp_nlp_in_set(nlp_config, nlp_dims, nlp_in, i, "Ts", &new_time_steps[i]);
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, i, "scaling", &new_time_steps[i]);
    }
    return 0;

}

/**
 * Internal function for slung_load_ocp_acados_create: step 1
 */
void slung_load_ocp_acados_create_set_plan(ocp_nlp_plan_t* nlp_solver_plan, const int N)
{
    assert(N == nlp_solver_plan->N);

    /************************************************
    *  plan
    ************************************************/

    nlp_solver_plan->nlp_solver = SQP_RTI;

    nlp_solver_plan->ocp_qp_solver_plan.qp_solver = PARTIAL_CONDENSING_HPIPM;
    nlp_solver_plan->relaxed_ocp_qp_solver_plan.qp_solver = PARTIAL_CONDENSING_HPIPM;
    nlp_solver_plan->nlp_cost[0] = NONLINEAR_LS;
    for (int i = 1; i < N; i++)
        nlp_solver_plan->nlp_cost[i] = NONLINEAR_LS;

    nlp_solver_plan->nlp_cost[N] = NONLINEAR_LS;

    for (int i = 0; i < N; i++)
    {
        nlp_solver_plan->nlp_dynamics[i] = CONTINUOUS_MODEL;
        nlp_solver_plan->sim_solver_plan[i].sim_solver = ERK;
    }

    nlp_solver_plan->nlp_constraints[0] = BGH;

    for (int i = 1; i < N; i++)
    {
        nlp_solver_plan->nlp_constraints[i] = BGH;
    }
    nlp_solver_plan->nlp_constraints[N] = BGH;

    nlp_solver_plan->regularization = NO_REGULARIZE;

    nlp_solver_plan->globalization = FIXED_STEP;
}


static ocp_nlp_dims* slung_load_ocp_acados_create_setup_dimensions(slung_load_ocp_solver_capsule* capsule)
{
    ocp_nlp_plan_t* nlp_solver_plan = capsule->nlp_solver_plan;
    const int N = nlp_solver_plan->N;
    ocp_nlp_config* nlp_config = capsule->nlp_config;

    /************************************************
    *  dimensions
    ************************************************/
    #define NINTNP1MEMS 18
    int* intNp1mem = (int*)malloc( (N+1)*sizeof(int)*NINTNP1MEMS );

    int* nx    = intNp1mem + (N+1)*0;
    int* nu    = intNp1mem + (N+1)*1;
    int* nbx   = intNp1mem + (N+1)*2;
    int* nbu   = intNp1mem + (N+1)*3;
    int* nsbx  = intNp1mem + (N+1)*4;
    int* nsbu  = intNp1mem + (N+1)*5;
    int* nsg   = intNp1mem + (N+1)*6;
    int* nsh   = intNp1mem + (N+1)*7;
    int* nsphi = intNp1mem + (N+1)*8;
    int* ns    = intNp1mem + (N+1)*9;
    int* ng    = intNp1mem + (N+1)*10;
    int* nh    = intNp1mem + (N+1)*11;
    int* nphi  = intNp1mem + (N+1)*12;
    int* nz    = intNp1mem + (N+1)*13;
    int* ny    = intNp1mem + (N+1)*14;
    int* nr    = intNp1mem + (N+1)*15;
    int* nbxe  = intNp1mem + (N+1)*16;
    int* np  = intNp1mem + (N+1)*17;

    for (int i = 0; i < N+1; i++)
    {
        // common
        nx[i]     = NX;
        nu[i]     = NU;
        nz[i]     = NZ;
        ns[i]     = NS;
        // cost
        ny[i]     = NY;
        // constraints
        nbx[i]    = NBX;
        nbu[i]    = NBU;
        nsbx[i]   = NSBX;
        nsbu[i]   = NSBU;
        nsg[i]    = NSG;
        nsh[i]    = NSH;
        nsphi[i]  = NSPHI;
        ng[i]     = NG;
        nh[i]     = NH;
        nphi[i]   = NPHI;
        nr[i]     = NR;
        nbxe[i]   = 0;
        np[i]     = NP;
    }

    // for initial state
    nbx[0] = NBX0;
    nsbx[0] = 0;
    ns[0] = NS0;
    
    nbxe[0] = 53;
    
    ny[0] = NY0;
    nh[0] = NH0;
    nsh[0] = NSH0;
    nsphi[0] = NSPHI0;
    nphi[0] = NPHI0;


    // terminal - common
    nu[N]   = 0;
    nz[N]   = 0;
    ns[N]   = NSN;
    // cost
    ny[N]   = NYN;
    // constraint
    nbx[N]   = NBXN;
    nbu[N]   = 0;
    ng[N]    = NGN;
    nh[N]    = NHN;
    nphi[N]  = NPHIN;
    nr[N]    = 0;

    nsbx[N]  = NSBXN;
    nsbu[N]  = 0;
    nsg[N]   = NSGN;
    nsh[N]   = NSHN;
    nsphi[N] = NSPHIN;

    /* create and set ocp_nlp_dims */
    ocp_nlp_dims * nlp_dims = ocp_nlp_dims_create(nlp_config);

    ocp_nlp_dims_set_opt_vars(nlp_config, nlp_dims, "nx", nx);
    ocp_nlp_dims_set_opt_vars(nlp_config, nlp_dims, "nu", nu);
    ocp_nlp_dims_set_opt_vars(nlp_config, nlp_dims, "nz", nz);
    ocp_nlp_dims_set_opt_vars(nlp_config, nlp_dims, "ns", ns);
    ocp_nlp_dims_set_opt_vars(nlp_config, nlp_dims, "np", np);

    ocp_nlp_dims_set_global(nlp_config, nlp_dims, "np_global", 0);
    ocp_nlp_dims_set_global(nlp_config, nlp_dims, "n_global_data", 0);

    for (int i = 0; i <= N; i++)
    {
        ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, i, "nbx", &nbx[i]);
        ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, i, "nbu", &nbu[i]);
        ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, i, "nsbx", &nsbx[i]);
        ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, i, "nsbu", &nsbu[i]);
        ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, i, "ng", &ng[i]);
        ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, i, "nsg", &nsg[i]);
        ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, i, "nbxe", &nbxe[i]);
    }
    ocp_nlp_dims_set_cost(nlp_config, nlp_dims, 0, "ny", &ny[0]);
    for (int i = 1; i < N; i++)
        ocp_nlp_dims_set_cost(nlp_config, nlp_dims, i, "ny", &ny[i]);
    ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, 0, "nh", &nh[0]);
    ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, 0, "nsh", &nsh[0]);

    for (int i = 1; i < N; i++)
    {
        ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, i, "nh", &nh[i]);
        ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, i, "nsh", &nsh[i]);
    }
    ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, N, "nh", &nh[N]);
    ocp_nlp_dims_set_constraints(nlp_config, nlp_dims, N, "nsh", &nsh[N]);
    ocp_nlp_dims_set_cost(nlp_config, nlp_dims, N, "ny", &ny[N]);
    free(intNp1mem);

    return nlp_dims;
}


/**
 * Internal function for slung_load_ocp_acados_create: step 3
 */
void slung_load_ocp_acados_create_setup_functions(slung_load_ocp_solver_capsule* capsule)
{
    const int N = capsule->nlp_solver_plan->N;

    /************************************************
    *  external functions
    ************************************************/

#define MAP_CASADI_FNC(__CAPSULE_FNC__, __MODEL_BASE_FNC__) do{ \
        capsule->__CAPSULE_FNC__.casadi_fun = & __MODEL_BASE_FNC__ ;\
        capsule->__CAPSULE_FNC__.casadi_n_in = & __MODEL_BASE_FNC__ ## _n_in; \
        capsule->__CAPSULE_FNC__.casadi_n_out = & __MODEL_BASE_FNC__ ## _n_out; \
        capsule->__CAPSULE_FNC__.casadi_sparsity_in = & __MODEL_BASE_FNC__ ## _sparsity_in; \
        capsule->__CAPSULE_FNC__.casadi_sparsity_out = & __MODEL_BASE_FNC__ ## _sparsity_out; \
        capsule->__CAPSULE_FNC__.casadi_work = & __MODEL_BASE_FNC__ ## _work; \
        external_function_external_param_casadi_create(&capsule->__CAPSULE_FNC__, &ext_fun_opts); \
    } while(false)

    external_function_opts ext_fun_opts;
    external_function_opts_set_to_default(&ext_fun_opts);


    ext_fun_opts.external_workspace = true;
    if (N > 0)
    {
        // constraints.constr_type == "BGH" and dims.nh > 0
        capsule->nl_constr_h_fun_jac = (external_function_external_param_casadi *) malloc(sizeof(external_function_external_param_casadi)*(N-1));
        for (int i = 0; i < N-1; i++) {
            MAP_CASADI_FNC(nl_constr_h_fun_jac[i], slung_load_mpc_constr_h_fun_jac_uxt_zt);
        }
        capsule->nl_constr_h_fun = (external_function_external_param_casadi *) malloc(sizeof(external_function_external_param_casadi)*(N-1));
        for (int i = 0; i < N-1; i++) {
            MAP_CASADI_FNC(nl_constr_h_fun[i], slung_load_mpc_constr_h_fun);
        }
    
        // nonlinear least squares function
        MAP_CASADI_FNC(cost_y_0_fun, slung_load_mpc_cost_y_0_fun);
        MAP_CASADI_FNC(cost_y_0_fun_jac_ut_xt, slung_load_mpc_cost_y_0_fun_jac_ut_xt);


    
        // explicit ode
        capsule->expl_vde_forw = (external_function_external_param_casadi *) malloc(sizeof(external_function_external_param_casadi)*N);
        for (int i = 0; i < N; i++) {
            MAP_CASADI_FNC(expl_vde_forw[i], slung_load_mpc_expl_vde_forw);
        }

        

        capsule->expl_ode_fun = (external_function_external_param_casadi *) malloc(sizeof(external_function_external_param_casadi)*N);
        for (int i = 0; i < N; i++) {
            MAP_CASADI_FNC(expl_ode_fun[i], slung_load_mpc_expl_ode_fun);
        }

        capsule->expl_vde_adj = (external_function_external_param_casadi *) malloc(sizeof(external_function_external_param_casadi)*N);
        for (int i = 0; i < N; i++) {
            MAP_CASADI_FNC(expl_vde_adj[i], slung_load_mpc_expl_vde_adj);
        }

    
        // nonlinear least squares cost
        capsule->cost_y_fun = (external_function_external_param_casadi *) malloc(sizeof(external_function_external_param_casadi)*(N-1));
        for (int i = 0; i < N-1; i++)
        {
            MAP_CASADI_FNC(cost_y_fun[i], slung_load_mpc_cost_y_fun);
        }

        capsule->cost_y_fun_jac_ut_xt = (external_function_external_param_casadi *) malloc(sizeof(external_function_external_param_casadi)*(N-1));
        for (int i = 0; i < N-1; i++)
        {
            MAP_CASADI_FNC(cost_y_fun_jac_ut_xt[i], slung_load_mpc_cost_y_fun_jac_ut_xt);
        }
    } // N > 0
    MAP_CASADI_FNC(nl_constr_h_e_fun_jac, slung_load_mpc_constr_h_e_fun_jac_uxt_zt);
    MAP_CASADI_FNC(nl_constr_h_e_fun, slung_load_mpc_constr_h_e_fun);
    
    
    
    // nonlinear least square function
    MAP_CASADI_FNC(cost_y_e_fun, slung_load_mpc_cost_y_e_fun);
    MAP_CASADI_FNC(cost_y_e_fun_jac_ut_xt, slung_load_mpc_cost_y_e_fun_jac_ut_xt);

#undef MAP_CASADI_FNC
}


/**
 * Internal function for slung_load_ocp_acados_create: step 5
 */
void slung_load_ocp_acados_create_set_default_parameters(slung_load_ocp_solver_capsule* capsule)
{

    const int N = capsule->nlp_solver_plan->N;

    // initialize parameters to initial value
    
    double* p = malloc(NP*sizeof(double));
    memcpy(p, p_init, NP*sizeof(double));

    for (int i = 0; i <= N; i++) {
        slung_load_ocp_acados_update_params(capsule, i, p, NP);
    }
    free(p);


    // no global parameters defined
}


/**
 * Internal function for slung_load_ocp_acados_create: step 5
 */
void slung_load_ocp_acados_create_setup_nlp_in_numerical_values(slung_load_ocp_solver_capsule* capsule, const int N, double* new_time_steps)
{
    assert(N == capsule->nlp_solver_plan->N);
    ocp_nlp_config* nlp_config = capsule->nlp_config;
    ocp_nlp_dims* nlp_dims = capsule->nlp_dims;

    int tmp_int = 0;

    /************************************************
    *  nlp_in
    ************************************************/
    ocp_nlp_in * nlp_in = capsule->nlp_in;
    /************************************************
    *  nlp_out
    ************************************************/
    ocp_nlp_out * nlp_out = capsule->nlp_out;

    // set up time_steps and cost_scaling

    if (new_time_steps)
    {
        // NOTE: this sets scaling and time_steps
        slung_load_ocp_acados_update_time_steps(capsule, N, new_time_steps);
    }
    else
    {
        // set time_steps
    
        double time_step = 0.05;
        for (int i = 0; i < N; i++)
        {
            ocp_nlp_in_set(nlp_config, nlp_dims, nlp_in, i, "Ts", &time_step);
        }
        // set cost scaling
        double* cost_scaling = malloc((N+1)*sizeof(double));
        cost_scaling[0] = 0.05;
        cost_scaling[1] = 0.05;
        cost_scaling[2] = 0.05;
        cost_scaling[3] = 0.05;
        cost_scaling[4] = 0.05;
        cost_scaling[5] = 0.05;
        cost_scaling[6] = 0.05;
        cost_scaling[7] = 0.05;
        cost_scaling[8] = 0.05;
        cost_scaling[9] = 0.05;
        cost_scaling[10] = 0.05;
        cost_scaling[11] = 0.05;
        cost_scaling[12] = 0.05;
        cost_scaling[13] = 0.05;
        cost_scaling[14] = 0.05;
        cost_scaling[15] = 0.05;
        cost_scaling[16] = 0.05;
        cost_scaling[17] = 0.05;
        cost_scaling[18] = 0.05;
        cost_scaling[19] = 0.05;
        cost_scaling[20] = 0.05;
        cost_scaling[21] = 0.05;
        cost_scaling[22] = 0.05;
        cost_scaling[23] = 0.05;
        cost_scaling[24] = 0.05;
        cost_scaling[25] = 0.05;
        cost_scaling[26] = 0.05;
        cost_scaling[27] = 0.05;
        cost_scaling[28] = 0.05;
        cost_scaling[29] = 0.05;
        cost_scaling[30] = 0.05;
        cost_scaling[31] = 0.05;
        cost_scaling[32] = 0.05;
        cost_scaling[33] = 0.05;
        cost_scaling[34] = 0.05;
        cost_scaling[35] = 0.05;
        cost_scaling[36] = 0.05;
        cost_scaling[37] = 0.05;
        cost_scaling[38] = 0.05;
        cost_scaling[39] = 0.05;
        cost_scaling[40] = 1;
        for (int i = 0; i <= N; i++)
        {
            ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, i, "scaling", &cost_scaling[i]);
        }
        free(cost_scaling);
    }



    /**** Cost ****/
    double* yref_0 = calloc(NY0, sizeof(double));
    // change only the non-zero elements:
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, 0, "yref", yref_0);
    free(yref_0);

   double* W_0 = calloc(NY0*NY0, sizeof(double));
    // change only the non-zero elements:
    W_0[0+(NY0) * 0] = 120;
    W_0[1+(NY0) * 1] = 120;
    W_0[2+(NY0) * 2] = 120;
    W_0[3+(NY0) * 3] = 30;
    W_0[4+(NY0) * 4] = 30;
    W_0[5+(NY0) * 5] = 30;
    W_0[6+(NY0) * 6] = 10;
    W_0[7+(NY0) * 7] = 10;
    W_0[8+(NY0) * 8] = 10;
    W_0[9+(NY0) * 9] = 2;
    W_0[10+(NY0) * 10] = 2;
    W_0[11+(NY0) * 11] = 2;
    W_0[12+(NY0) * 12] = 20;
    W_0[13+(NY0) * 13] = 20;
    W_0[14+(NY0) * 14] = 20;
    W_0[15+(NY0) * 15] = 20;
    W_0[16+(NY0) * 16] = 20;
    W_0[17+(NY0) * 17] = 20;
    W_0[18+(NY0) * 18] = 20;
    W_0[19+(NY0) * 19] = 20;
    W_0[20+(NY0) * 20] = 20;
    W_0[21+(NY0) * 21] = 20;
    W_0[22+(NY0) * 22] = 20;
    W_0[23+(NY0) * 23] = 20;
    W_0[24+(NY0) * 24] = 2;
    W_0[25+(NY0) * 25] = 2;
    W_0[26+(NY0) * 26] = 2;
    W_0[27+(NY0) * 27] = 2;
    W_0[28+(NY0) * 28] = 2;
    W_0[29+(NY0) * 29] = 2;
    W_0[30+(NY0) * 30] = 2;
    W_0[31+(NY0) * 31] = 2;
    W_0[32+(NY0) * 32] = 2;
    W_0[33+(NY0) * 33] = 2;
    W_0[34+(NY0) * 34] = 2;
    W_0[35+(NY0) * 35] = 2;
    W_0[36+(NY0) * 36] = 0.05;
    W_0[37+(NY0) * 37] = 0.05;
    W_0[38+(NY0) * 38] = 0.05;
    W_0[39+(NY0) * 39] = 0.05;
    W_0[40+(NY0) * 40] = 0.05;
    W_0[41+(NY0) * 41] = 0.05;
    W_0[42+(NY0) * 42] = 0.05;
    W_0[43+(NY0) * 43] = 0.05;
    W_0[44+(NY0) * 44] = 0.05;
    W_0[45+(NY0) * 45] = 0.05;
    W_0[46+(NY0) * 46] = 0.05;
    W_0[47+(NY0) * 47] = 0.05;
    W_0[48+(NY0) * 48] = 0.2;
    W_0[49+(NY0) * 49] = 0.2;
    W_0[50+(NY0) * 50] = 0.2;
    W_0[51+(NY0) * 51] = 0.2;
    W_0[52+(NY0) * 52] = 0.001;
    W_0[53+(NY0) * 53] = 0.001;
    W_0[54+(NY0) * 54] = 0.001;
    W_0[55+(NY0) * 55] = 0.005;
    W_0[56+(NY0) * 56] = 0.001;
    W_0[57+(NY0) * 57] = 0.001;
    W_0[58+(NY0) * 58] = 0.001;
    W_0[59+(NY0) * 59] = 0.005;
    W_0[60+(NY0) * 60] = 0.001;
    W_0[61+(NY0) * 61] = 0.001;
    W_0[62+(NY0) * 62] = 0.001;
    W_0[63+(NY0) * 63] = 0.005;
    W_0[64+(NY0) * 64] = 0.001;
    W_0[65+(NY0) * 65] = 0.001;
    W_0[66+(NY0) * 66] = 0.001;
    W_0[67+(NY0) * 67] = 0.005;
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, 0, "W", W_0);
    free(W_0);
    double* yref = calloc(NY, sizeof(double));
    // change only the non-zero elements:

    for (int i = 1; i < N; i++)
    {
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, i, "yref", yref);
    }
    free(yref);
    double* W = calloc(NY*NY, sizeof(double));
    // change only the non-zero elements:
    W[0+(NY) * 0] = 120;
    W[1+(NY) * 1] = 120;
    W[2+(NY) * 2] = 120;
    W[3+(NY) * 3] = 30;
    W[4+(NY) * 4] = 30;
    W[5+(NY) * 5] = 30;
    W[6+(NY) * 6] = 10;
    W[7+(NY) * 7] = 10;
    W[8+(NY) * 8] = 10;
    W[9+(NY) * 9] = 2;
    W[10+(NY) * 10] = 2;
    W[11+(NY) * 11] = 2;
    W[12+(NY) * 12] = 20;
    W[13+(NY) * 13] = 20;
    W[14+(NY) * 14] = 20;
    W[15+(NY) * 15] = 20;
    W[16+(NY) * 16] = 20;
    W[17+(NY) * 17] = 20;
    W[18+(NY) * 18] = 20;
    W[19+(NY) * 19] = 20;
    W[20+(NY) * 20] = 20;
    W[21+(NY) * 21] = 20;
    W[22+(NY) * 22] = 20;
    W[23+(NY) * 23] = 20;
    W[24+(NY) * 24] = 2;
    W[25+(NY) * 25] = 2;
    W[26+(NY) * 26] = 2;
    W[27+(NY) * 27] = 2;
    W[28+(NY) * 28] = 2;
    W[29+(NY) * 29] = 2;
    W[30+(NY) * 30] = 2;
    W[31+(NY) * 31] = 2;
    W[32+(NY) * 32] = 2;
    W[33+(NY) * 33] = 2;
    W[34+(NY) * 34] = 2;
    W[35+(NY) * 35] = 2;
    W[36+(NY) * 36] = 0.05;
    W[37+(NY) * 37] = 0.05;
    W[38+(NY) * 38] = 0.05;
    W[39+(NY) * 39] = 0.05;
    W[40+(NY) * 40] = 0.05;
    W[41+(NY) * 41] = 0.05;
    W[42+(NY) * 42] = 0.05;
    W[43+(NY) * 43] = 0.05;
    W[44+(NY) * 44] = 0.05;
    W[45+(NY) * 45] = 0.05;
    W[46+(NY) * 46] = 0.05;
    W[47+(NY) * 47] = 0.05;
    W[48+(NY) * 48] = 0.2;
    W[49+(NY) * 49] = 0.2;
    W[50+(NY) * 50] = 0.2;
    W[51+(NY) * 51] = 0.2;
    W[52+(NY) * 52] = 0.001;
    W[53+(NY) * 53] = 0.001;
    W[54+(NY) * 54] = 0.001;
    W[55+(NY) * 55] = 0.005;
    W[56+(NY) * 56] = 0.001;
    W[57+(NY) * 57] = 0.001;
    W[58+(NY) * 58] = 0.001;
    W[59+(NY) * 59] = 0.005;
    W[60+(NY) * 60] = 0.001;
    W[61+(NY) * 61] = 0.001;
    W[62+(NY) * 62] = 0.001;
    W[63+(NY) * 63] = 0.005;
    W[64+(NY) * 64] = 0.001;
    W[65+(NY) * 65] = 0.001;
    W[66+(NY) * 66] = 0.001;
    W[67+(NY) * 67] = 0.005;

    for (int i = 1; i < N; i++)
    {
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, i, "W", W);
    }
    free(W);
    double* yref_e = calloc(NYN, sizeof(double));
    // change only the non-zero elements:
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, N, "yref", yref_e);
    free(yref_e);

    double* W_e = calloc(NYN*NYN, sizeof(double));
    // change only the non-zero elements:
    W_e[0+(NYN) * 0] = 120;
    W_e[1+(NYN) * 1] = 120;
    W_e[2+(NYN) * 2] = 120;
    W_e[3+(NYN) * 3] = 30;
    W_e[4+(NYN) * 4] = 30;
    W_e[5+(NYN) * 5] = 30;
    W_e[6+(NYN) * 6] = 10;
    W_e[7+(NYN) * 7] = 10;
    W_e[8+(NYN) * 8] = 10;
    W_e[9+(NYN) * 9] = 2;
    W_e[10+(NYN) * 10] = 2;
    W_e[11+(NYN) * 11] = 2;
    W_e[12+(NYN) * 12] = 20;
    W_e[13+(NYN) * 13] = 20;
    W_e[14+(NYN) * 14] = 20;
    W_e[15+(NYN) * 15] = 20;
    W_e[16+(NYN) * 16] = 20;
    W_e[17+(NYN) * 17] = 20;
    W_e[18+(NYN) * 18] = 20;
    W_e[19+(NYN) * 19] = 20;
    W_e[20+(NYN) * 20] = 20;
    W_e[21+(NYN) * 21] = 20;
    W_e[22+(NYN) * 22] = 20;
    W_e[23+(NYN) * 23] = 20;
    W_e[24+(NYN) * 24] = 2;
    W_e[25+(NYN) * 25] = 2;
    W_e[26+(NYN) * 26] = 2;
    W_e[27+(NYN) * 27] = 2;
    W_e[28+(NYN) * 28] = 2;
    W_e[29+(NYN) * 29] = 2;
    W_e[30+(NYN) * 30] = 2;
    W_e[31+(NYN) * 31] = 2;
    W_e[32+(NYN) * 32] = 2;
    W_e[33+(NYN) * 33] = 2;
    W_e[34+(NYN) * 34] = 2;
    W_e[35+(NYN) * 35] = 2;
    W_e[36+(NYN) * 36] = 0.05;
    W_e[37+(NYN) * 37] = 0.05;
    W_e[38+(NYN) * 38] = 0.05;
    W_e[39+(NYN) * 39] = 0.05;
    W_e[40+(NYN) * 40] = 0.05;
    W_e[41+(NYN) * 41] = 0.05;
    W_e[42+(NYN) * 42] = 0.05;
    W_e[43+(NYN) * 43] = 0.05;
    W_e[44+(NYN) * 44] = 0.05;
    W_e[45+(NYN) * 45] = 0.05;
    W_e[46+(NYN) * 46] = 0.05;
    W_e[47+(NYN) * 47] = 0.05;
    W_e[48+(NYN) * 48] = 0.2;
    W_e[49+(NYN) * 49] = 0.2;
    W_e[50+(NYN) * 50] = 0.2;
    W_e[51+(NYN) * 51] = 0.2;
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, N, "W", W_e);
    free(W_e);



    // slacks
    double* zlumem = calloc(4*NS, sizeof(double));
    double* Zl = zlumem+NS*0;
    double* Zu = zlumem+NS*1;
    double* zl = zlumem+NS*2;
    double* zu = zlumem+NS*3;
    // change only the non-zero elements:
    Zl[0] = 50;
    Zl[1] = 50;
    Zl[2] = 50;
    Zl[3] = 50;
    Zl[4] = 50;
    Zl[5] = 50;
    Zl[6] = 50;
    Zl[7] = 50;
    Zl[8] = 2000;
    Zl[9] = 2000;
    Zl[10] = 2000;
    Zl[11] = 2000;
    Zl[12] = 2000;
    Zl[13] = 2000;
    Zl[14] = 2000;
    Zl[15] = 2000;
    Zl[16] = 2000;
    Zl[17] = 2000;
    Zl[18] = 1000;
    Zl[19] = 1000;
    Zl[20] = 1000;
    Zl[21] = 1000;
    Zl[22] = 1000;
    Zl[23] = 1000;
    Zl[24] = 1000;
    Zl[25] = 1000;
    Zu[0] = 50;
    Zu[1] = 50;
    Zu[2] = 50;
    Zu[3] = 50;
    Zu[4] = 500;
    Zu[5] = 500;
    Zu[6] = 500;
    Zu[7] = 500;
    Zu[8] = 2000;
    Zu[9] = 2000;
    Zu[10] = 2000;
    Zu[11] = 2000;
    Zu[12] = 2000;
    Zu[13] = 2000;
    Zu[14] = 2000;
    Zu[15] = 2000;
    Zu[16] = 2000;
    Zu[17] = 2000;
    Zu[18] = 1000;
    Zu[19] = 1000;
    Zu[20] = 1000;
    Zu[21] = 1000;
    Zu[22] = 1000;
    Zu[23] = 1000;
    Zu[24] = 1000;
    Zu[25] = 1000;
    zl[0] = 5;
    zl[1] = 5;
    zl[2] = 5;
    zl[3] = 5;
    zl[4] = 5;
    zl[5] = 5;
    zl[6] = 5;
    zl[7] = 5;
    zl[8] = 200;
    zl[9] = 200;
    zl[10] = 200;
    zl[11] = 200;
    zl[12] = 200;
    zl[13] = 200;
    zl[14] = 200;
    zl[15] = 200;
    zl[16] = 200;
    zl[17] = 200;
    zl[18] = 100;
    zl[19] = 100;
    zl[20] = 100;
    zl[21] = 100;
    zl[22] = 100;
    zl[23] = 100;
    zl[24] = 100;
    zl[25] = 100;
    zu[0] = 5;
    zu[1] = 5;
    zu[2] = 5;
    zu[3] = 5;
    zu[4] = 50;
    zu[5] = 50;
    zu[6] = 50;
    zu[7] = 50;
    zu[8] = 200;
    zu[9] = 200;
    zu[10] = 200;
    zu[11] = 200;
    zu[12] = 200;
    zu[13] = 200;
    zu[14] = 200;
    zu[15] = 200;
    zu[16] = 200;
    zu[17] = 200;
    zu[18] = 100;
    zu[19] = 100;
    zu[20] = 100;
    zu[21] = 100;
    zu[22] = 100;
    zu[23] = 100;
    zu[24] = 100;
    zu[25] = 100;

    for (int i = 1; i < N; i++)
    {
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, i, "Zl", Zl);
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, i, "Zu", Zu);
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, i, "zl", zl);
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, i, "zu", zu);
    }
    free(zlumem);


    // slacks terminal
    double* zluemem = calloc(4*NSN, sizeof(double));
    double* Zl_e = zluemem+NSN*0;
    double* Zu_e = zluemem+NSN*1;
    double* zl_e = zluemem+NSN*2;
    double* zu_e = zluemem+NSN*3;

    // change only the non-zero elements:
    Zl_e[0] = 50;
    Zl_e[1] = 50;
    Zl_e[2] = 50;
    Zl_e[3] = 50;
    Zl_e[4] = 50;
    Zl_e[5] = 50;
    Zl_e[6] = 50;
    Zl_e[7] = 50;
    Zl_e[8] = 2000;
    Zl_e[9] = 2000;
    Zl_e[10] = 2000;
    Zl_e[11] = 2000;
    Zl_e[12] = 2000;
    Zl_e[13] = 2000;
    Zl_e[14] = 2000;
    Zl_e[15] = 2000;
    Zl_e[16] = 2000;
    Zl_e[17] = 2000;
    Zl_e[18] = 1000;
    Zl_e[19] = 1000;
    Zl_e[20] = 1000;
    Zl_e[21] = 1000;
    Zl_e[22] = 1000;
    Zl_e[23] = 1000;
    Zl_e[24] = 1000;
    Zl_e[25] = 1000;
    Zu_e[0] = 50;
    Zu_e[1] = 50;
    Zu_e[2] = 50;
    Zu_e[3] = 50;
    Zu_e[4] = 500;
    Zu_e[5] = 500;
    Zu_e[6] = 500;
    Zu_e[7] = 500;
    Zu_e[8] = 2000;
    Zu_e[9] = 2000;
    Zu_e[10] = 2000;
    Zu_e[11] = 2000;
    Zu_e[12] = 2000;
    Zu_e[13] = 2000;
    Zu_e[14] = 2000;
    Zu_e[15] = 2000;
    Zu_e[16] = 2000;
    Zu_e[17] = 2000;
    Zu_e[18] = 1000;
    Zu_e[19] = 1000;
    Zu_e[20] = 1000;
    Zu_e[21] = 1000;
    Zu_e[22] = 1000;
    Zu_e[23] = 1000;
    Zu_e[24] = 1000;
    Zu_e[25] = 1000;
    zl_e[0] = 5;
    zl_e[1] = 5;
    zl_e[2] = 5;
    zl_e[3] = 5;
    zl_e[4] = 5;
    zl_e[5] = 5;
    zl_e[6] = 5;
    zl_e[7] = 5;
    zl_e[8] = 200;
    zl_e[9] = 200;
    zl_e[10] = 200;
    zl_e[11] = 200;
    zl_e[12] = 200;
    zl_e[13] = 200;
    zl_e[14] = 200;
    zl_e[15] = 200;
    zl_e[16] = 200;
    zl_e[17] = 200;
    zl_e[18] = 100;
    zl_e[19] = 100;
    zl_e[20] = 100;
    zl_e[21] = 100;
    zl_e[22] = 100;
    zl_e[23] = 100;
    zl_e[24] = 100;
    zl_e[25] = 100;
    zu_e[0] = 5;
    zu_e[1] = 5;
    zu_e[2] = 5;
    zu_e[3] = 5;
    zu_e[4] = 50;
    zu_e[5] = 50;
    zu_e[6] = 50;
    zu_e[7] = 50;
    zu_e[8] = 200;
    zu_e[9] = 200;
    zu_e[10] = 200;
    zu_e[11] = 200;
    zu_e[12] = 200;
    zu_e[13] = 200;
    zu_e[14] = 200;
    zu_e[15] = 200;
    zu_e[16] = 200;
    zu_e[17] = 200;
    zu_e[18] = 100;
    zu_e[19] = 100;
    zu_e[20] = 100;
    zu_e[21] = 100;
    zu_e[22] = 100;
    zu_e[23] = 100;
    zu_e[24] = 100;
    zu_e[25] = 100;

    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, N, "Zl", Zl_e);
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, N, "Zu", Zu_e);
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, N, "zl", zl_e);
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, N, "zu", zu_e);
    free(zluemem);

    /**** Constraints ****/

    // bounds for initial stage
    // x0
    int* idxbx0 = malloc(NBX0 * sizeof(int));
    idxbx0[0] = 0;
    idxbx0[1] = 1;
    idxbx0[2] = 2;
    idxbx0[3] = 3;
    idxbx0[4] = 4;
    idxbx0[5] = 5;
    idxbx0[6] = 6;
    idxbx0[7] = 7;
    idxbx0[8] = 8;
    idxbx0[9] = 9;
    idxbx0[10] = 10;
    idxbx0[11] = 11;
    idxbx0[12] = 12;
    idxbx0[13] = 13;
    idxbx0[14] = 14;
    idxbx0[15] = 15;
    idxbx0[16] = 16;
    idxbx0[17] = 17;
    idxbx0[18] = 18;
    idxbx0[19] = 19;
    idxbx0[20] = 20;
    idxbx0[21] = 21;
    idxbx0[22] = 22;
    idxbx0[23] = 23;
    idxbx0[24] = 24;
    idxbx0[25] = 25;
    idxbx0[26] = 26;
    idxbx0[27] = 27;
    idxbx0[28] = 28;
    idxbx0[29] = 29;
    idxbx0[30] = 30;
    idxbx0[31] = 31;
    idxbx0[32] = 32;
    idxbx0[33] = 33;
    idxbx0[34] = 34;
    idxbx0[35] = 35;
    idxbx0[36] = 36;
    idxbx0[37] = 37;
    idxbx0[38] = 38;
    idxbx0[39] = 39;
    idxbx0[40] = 40;
    idxbx0[41] = 41;
    idxbx0[42] = 42;
    idxbx0[43] = 43;
    idxbx0[44] = 44;
    idxbx0[45] = 45;
    idxbx0[46] = 46;
    idxbx0[47] = 47;
    idxbx0[48] = 48;
    idxbx0[49] = 49;
    idxbx0[50] = 50;
    idxbx0[51] = 51;
    idxbx0[52] = 52;

    double* lubx0 = calloc(2*NBX0, sizeof(double));
    double* lbx0 = lubx0;
    double* ubx0 = lubx0 + NBX0;
    // change only the non-zero elements:
    lbx0[2] = 5;
    ubx0[2] = 5;
    lbx0[3] = 1;
    ubx0[3] = 1;
    lbx0[13] = -0.34281217006065984;
    ubx0[13] = -0.34281217006065984;
    lbx0[14] = -0.34281217006065984;
    ubx0[14] = -0.34281217006065984;
    lbx0[15] = -0.8746197071393957;
    ubx0[15] = -0.8746197071393957;
    lbx0[22] = 5.608151702918636;
    ubx0[22] = 5.608151702918636;
    lbx0[23] = -0.34281217006065984;
    ubx0[23] = -0.34281217006065984;
    lbx0[24] = 0.34281217006065984;
    ubx0[24] = 0.34281217006065984;
    lbx0[25] = -0.8746197071393957;
    ubx0[25] = -0.8746197071393957;
    lbx0[32] = 5.608151702918636;
    ubx0[32] = 5.608151702918636;
    lbx0[33] = 0.34281217006065984;
    ubx0[33] = 0.34281217006065984;
    lbx0[34] = 0.34281217006065984;
    ubx0[34] = 0.34281217006065984;
    lbx0[35] = -0.8746197071393957;
    ubx0[35] = -0.8746197071393957;
    lbx0[42] = 5.608151702918636;
    ubx0[42] = 5.608151702918636;
    lbx0[43] = 0.34281217006065984;
    ubx0[43] = 0.34281217006065984;
    lbx0[44] = -0.34281217006065984;
    ubx0[44] = -0.34281217006065984;
    lbx0[45] = -0.8746197071393957;
    ubx0[45] = -0.8746197071393957;
    lbx0[52] = 5.608151702918636;
    ubx0[52] = 5.608151702918636;

    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "idxbx", idxbx0);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "lbx", lbx0);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "ubx", ubx0);
    free(idxbx0);
    free(lubx0);
    // idxbxe_0
    int* idxbxe_0 = malloc(53 * sizeof(int));
    idxbxe_0[0] = 0;
    idxbxe_0[1] = 1;
    idxbxe_0[2] = 2;
    idxbxe_0[3] = 3;
    idxbxe_0[4] = 4;
    idxbxe_0[5] = 5;
    idxbxe_0[6] = 6;
    idxbxe_0[7] = 7;
    idxbxe_0[8] = 8;
    idxbxe_0[9] = 9;
    idxbxe_0[10] = 10;
    idxbxe_0[11] = 11;
    idxbxe_0[12] = 12;
    idxbxe_0[13] = 13;
    idxbxe_0[14] = 14;
    idxbxe_0[15] = 15;
    idxbxe_0[16] = 16;
    idxbxe_0[17] = 17;
    idxbxe_0[18] = 18;
    idxbxe_0[19] = 19;
    idxbxe_0[20] = 20;
    idxbxe_0[21] = 21;
    idxbxe_0[22] = 22;
    idxbxe_0[23] = 23;
    idxbxe_0[24] = 24;
    idxbxe_0[25] = 25;
    idxbxe_0[26] = 26;
    idxbxe_0[27] = 27;
    idxbxe_0[28] = 28;
    idxbxe_0[29] = 29;
    idxbxe_0[30] = 30;
    idxbxe_0[31] = 31;
    idxbxe_0[32] = 32;
    idxbxe_0[33] = 33;
    idxbxe_0[34] = 34;
    idxbxe_0[35] = 35;
    idxbxe_0[36] = 36;
    idxbxe_0[37] = 37;
    idxbxe_0[38] = 38;
    idxbxe_0[39] = 39;
    idxbxe_0[40] = 40;
    idxbxe_0[41] = 41;
    idxbxe_0[42] = 42;
    idxbxe_0[43] = 43;
    idxbxe_0[44] = 44;
    idxbxe_0[45] = 45;
    idxbxe_0[46] = 46;
    idxbxe_0[47] = 47;
    idxbxe_0[48] = 48;
    idxbxe_0[49] = 49;
    idxbxe_0[50] = 50;
    idxbxe_0[51] = 51;
    idxbxe_0[52] = 52;
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "idxbxe", idxbxe_0);
    free(idxbxe_0);












    /* constraints that are the same for initial and intermediate */
    // u
    int* idxbu = malloc(NBU * sizeof(int));
    idxbu[0] = 0;
    idxbu[1] = 1;
    idxbu[2] = 2;
    idxbu[3] = 3;
    idxbu[4] = 4;
    idxbu[5] = 5;
    idxbu[6] = 6;
    idxbu[7] = 7;
    idxbu[8] = 8;
    idxbu[9] = 9;
    idxbu[10] = 10;
    idxbu[11] = 11;
    idxbu[12] = 12;
    idxbu[13] = 13;
    idxbu[14] = 14;
    idxbu[15] = 15;
    double* lubu = calloc(2*NBU, sizeof(double));
    double* lbu = lubu;
    double* ubu = lubu + NBU;
    lbu[0] = -200;
    ubu[0] = 200;
    lbu[1] = -200;
    ubu[1] = 200;
    lbu[2] = -200;
    ubu[2] = 200;
    lbu[3] = -100;
    ubu[3] = 100;
    lbu[4] = -200;
    ubu[4] = 200;
    lbu[5] = -200;
    ubu[5] = 200;
    lbu[6] = -200;
    ubu[6] = 200;
    lbu[7] = -100;
    ubu[7] = 100;
    lbu[8] = -200;
    ubu[8] = 200;
    lbu[9] = -200;
    ubu[9] = 200;
    lbu[10] = -200;
    ubu[10] = 200;
    lbu[11] = -100;
    ubu[11] = 100;
    lbu[12] = -200;
    ubu[12] = 200;
    lbu[13] = -200;
    ubu[13] = 200;
    lbu[14] = -200;
    ubu[14] = 200;
    lbu[15] = -100;
    ubu[15] = 100;

    for (int i = 0; i < N; i++)
    {
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, i, "idxbu", idxbu);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, i, "lbu", lbu);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, i, "ubu", ubu);
    }
    free(idxbu);
    free(lubu);






    /* Path constraints */



    // set up nonlinear constraints for stage 1 to N-1
    double* luh = calloc(2*NH, sizeof(double));
    double* lh = luh;
    double* uh = luh + NH;
    lh[0] = 3;
    lh[1] = 3;
    lh[2] = 3;
    lh[3] = 3;
    lh[4] = 12;
    lh[5] = 12;
    lh[6] = 12;
    lh[7] = 12;
    lh[8] = 0.25881904510252074;
    lh[9] = 0.25881904510252074;
    lh[10] = 0.25881904510252074;
    lh[11] = 0.25881904510252074;
    lh[12] = 0.9;
    lh[13] = 0.9;
    lh[14] = 0.9;
    lh[15] = 0.9;
    lh[16] = 0.9;
    lh[17] = 0.9;
    lh[22] = 0.08715574274765817;
    lh[23] = 0.08715574274765817;
    lh[24] = 0.08715574274765817;
    lh[25] = 0.08715574274765817;
    uh[0] = 10000000000;
    uh[1] = 10000000000;
    uh[2] = 10000000000;
    uh[3] = 10000000000;
    uh[4] = 100;
    uh[5] = 100;
    uh[6] = 100;
    uh[7] = 100;
    uh[8] = 10000000000;
    uh[9] = 10000000000;
    uh[10] = 10000000000;
    uh[11] = 10000000000;
    uh[12] = 10000000000;
    uh[13] = 10000000000;
    uh[14] = 10000000000;
    uh[15] = 10000000000;
    uh[16] = 10000000000;
    uh[17] = 10000000000;
    uh[18] = 10000000000;
    uh[19] = 10000000000;
    uh[20] = 10000000000;
    uh[21] = 10000000000;
    uh[22] = 10000000000;
    uh[23] = 10000000000;
    uh[24] = 10000000000;
    uh[25] = 10000000000;

    for (int i = 1; i < N; i++)
    {
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, i, "lh", lh);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, i, "uh", uh);
    }
    free(luh);








    // set up soft bounds for nonlinear constraints
    int* idxsh = malloc(NSH * sizeof(int));
    idxsh[0] = 0;
    idxsh[1] = 1;
    idxsh[2] = 2;
    idxsh[3] = 3;
    idxsh[4] = 4;
    idxsh[5] = 5;
    idxsh[6] = 6;
    idxsh[7] = 7;
    idxsh[8] = 8;
    idxsh[9] = 9;
    idxsh[10] = 10;
    idxsh[11] = 11;
    idxsh[12] = 12;
    idxsh[13] = 13;
    idxsh[14] = 14;
    idxsh[15] = 15;
    idxsh[16] = 16;
    idxsh[17] = 17;
    idxsh[18] = 18;
    idxsh[19] = 19;
    idxsh[20] = 20;
    idxsh[21] = 21;
    idxsh[22] = 22;
    idxsh[23] = 23;
    idxsh[24] = 24;
    idxsh[25] = 25;
    double* lush = calloc(2*NSH, sizeof(double));
    double* lsh = lush;
    double* ush = lush + NSH;

    for (int i = 1; i < N; i++)
    {
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, i, "idxsh", idxsh);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, i, "lsh", lsh);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, i, "ush", ush);
    }
    free(idxsh);
    free(lush);



    /* terminal constraints */





    // set up nonlinear constraints for last stage
    double* luh_e = calloc(2*NHN, sizeof(double));
    double* lh_e = luh_e;
    double* uh_e = luh_e + NHN;
    lh_e[0] = 3;
    lh_e[1] = 3;
    lh_e[2] = 3;
    lh_e[3] = 3;
    lh_e[4] = 12;
    lh_e[5] = 12;
    lh_e[6] = 12;
    lh_e[7] = 12;
    lh_e[8] = 0.25881904510252074;
    lh_e[9] = 0.25881904510252074;
    lh_e[10] = 0.25881904510252074;
    lh_e[11] = 0.25881904510252074;
    lh_e[12] = 0.9;
    lh_e[13] = 0.9;
    lh_e[14] = 0.9;
    lh_e[15] = 0.9;
    lh_e[16] = 0.9;
    lh_e[17] = 0.9;
    lh_e[22] = 0.08715574274765817;
    lh_e[23] = 0.08715574274765817;
    lh_e[24] = 0.08715574274765817;
    lh_e[25] = 0.08715574274765817;
    uh_e[0] = 10000000000;
    uh_e[1] = 10000000000;
    uh_e[2] = 10000000000;
    uh_e[3] = 10000000000;
    uh_e[4] = 100;
    uh_e[5] = 100;
    uh_e[6] = 100;
    uh_e[7] = 100;
    uh_e[8] = 10000000000;
    uh_e[9] = 10000000000;
    uh_e[10] = 10000000000;
    uh_e[11] = 10000000000;
    uh_e[12] = 10000000000;
    uh_e[13] = 10000000000;
    uh_e[14] = 10000000000;
    uh_e[15] = 10000000000;
    uh_e[16] = 10000000000;
    uh_e[17] = 10000000000;
    uh_e[18] = 10000000000;
    uh_e[19] = 10000000000;
    uh_e[20] = 10000000000;
    uh_e[21] = 10000000000;
    uh_e[22] = 10000000000;
    uh_e[23] = 10000000000;
    uh_e[24] = 10000000000;
    uh_e[25] = 10000000000;

    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, N, "lh", lh_e);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, N, "uh", uh_e);
    free(luh_e);



    /* terminal soft constraints */








    // set up soft bounds for nonlinear constraints
    int* idxsh_e = malloc(NSHN * sizeof(int));
    idxsh_e[0] = 0;
    idxsh_e[1] = 1;
    idxsh_e[2] = 2;
    idxsh_e[3] = 3;
    idxsh_e[4] = 4;
    idxsh_e[5] = 5;
    idxsh_e[6] = 6;
    idxsh_e[7] = 7;
    idxsh_e[8] = 8;
    idxsh_e[9] = 9;
    idxsh_e[10] = 10;
    idxsh_e[11] = 11;
    idxsh_e[12] = 12;
    idxsh_e[13] = 13;
    idxsh_e[14] = 14;
    idxsh_e[15] = 15;
    idxsh_e[16] = 16;
    idxsh_e[17] = 17;
    idxsh_e[18] = 18;
    idxsh_e[19] = 19;
    idxsh_e[20] = 20;
    idxsh_e[21] = 21;
    idxsh_e[22] = 22;
    idxsh_e[23] = 23;
    idxsh_e[24] = 24;
    idxsh_e[25] = 25;
    double* lush_e = calloc(2*NSHN, sizeof(double));
    double* lsh_e = lush_e;
    double* ush_e = lush_e + NSHN;

    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, N, "idxsh", idxsh_e);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, N, "lsh", lsh_e);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, N, "ush", ush_e);
    free(idxsh_e);
    free(lush_e);





}

// this function only sets external functions, numerical values are set in slung_load_ocp_acados_create_setup_nlp_in_numerical_values
void slung_load_ocp_acados_create_setup_nlp_in(slung_load_ocp_solver_capsule* capsule, const int N)
{
    assert(N == capsule->nlp_solver_plan->N);
    ocp_nlp_config* nlp_config = capsule->nlp_config;
    ocp_nlp_dims* nlp_dims = capsule->nlp_dims;

    /************************************************
    *  nlp_in
    ************************************************/
    ocp_nlp_in * nlp_in = capsule->nlp_in;
    /************************************************
    *  nlp_out
    ************************************************/
    ocp_nlp_out * nlp_out = capsule->nlp_out;


    /**** Dynamics ****/
    for (int i = 0; i < N; i++)
    {
        ocp_nlp_dynamics_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, i, "expl_vde_forw", &capsule->expl_vde_forw[i]);
        
        ocp_nlp_dynamics_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, i, "expl_ode_fun", &capsule->expl_ode_fun[i]);
        ocp_nlp_dynamics_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, i, "expl_vde_adj", &capsule->expl_vde_adj[i]);
    }

    /**** Cost ****/
    ocp_nlp_cost_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, 0, "nls_y_fun", &capsule->cost_y_0_fun);
    ocp_nlp_cost_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, 0, "nls_y_fun_jac", &capsule->cost_y_0_fun_jac_ut_xt);
    for (int i = 1; i < N; i++)
    {
        ocp_nlp_cost_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, i, "nls_y_fun", &capsule->cost_y_fun[i-1]);
        ocp_nlp_cost_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, i, "nls_y_fun_jac", &capsule->cost_y_fun_jac_ut_xt[i-1]);
    }
    ocp_nlp_cost_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, N, "nls_y_fun", &capsule->cost_y_e_fun);
    ocp_nlp_cost_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, N, "nls_y_fun_jac", &capsule->cost_y_e_fun_jac_ut_xt);

    /**** Constraints ****/

    // bounds for initial stage



    // set up nonlinear constraints for stage 1 to N-1
    for (int i = 1; i < N; i++)
    {
        ocp_nlp_constraints_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, i, "nl_constr_h_fun_jac",
                                      &capsule->nl_constr_h_fun_jac[i-1]);
        ocp_nlp_constraints_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, i, "nl_constr_h_fun",
                                      &capsule->nl_constr_h_fun[i-1]);
        
        
      
        
    }



    /* terminal constraints */

    // set up nonlinear constraints for last stage

    ocp_nlp_constraints_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, N, "nl_constr_h_fun_jac", &capsule->nl_constr_h_e_fun_jac);
    ocp_nlp_constraints_model_set_external_param_fun(nlp_config, nlp_dims, nlp_in, N, "nl_constr_h_fun", &capsule->nl_constr_h_e_fun);
    
    
  
    }


static void slung_load_ocp_acados_create_set_opts(slung_load_ocp_solver_capsule* capsule)
{
    const int N = capsule->nlp_solver_plan->N;
    ocp_nlp_config* nlp_config = capsule->nlp_config;
    void *nlp_opts = capsule->nlp_opts;

    /************************************************
    *  opts
    ************************************************/



    int fixed_hess = 0;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "fixed_hess", &fixed_hess);

    double globalization_fixed_step_length = 1;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "globalization_fixed_step_length", &globalization_fixed_step_length);




    int with_solution_sens_wrt_params_forw = false;
    ocp_nlp_solver_opts_set(nlp_config, capsule->nlp_opts, "with_solution_sens_wrt_params_forw", &with_solution_sens_wrt_params_forw);

    int with_solution_sens_wrt_params_adj = false;
    ocp_nlp_solver_opts_set(nlp_config, capsule->nlp_opts, "with_solution_sens_wrt_params_adj", &with_solution_sens_wrt_params_adj);

    int with_value_sens_wrt_params = false;
    ocp_nlp_solver_opts_set(nlp_config, capsule->nlp_opts, "with_value_sens_wrt_params", &with_value_sens_wrt_params);

    double solution_sens_qp_t_lam_min = 0.000000001;
    ocp_nlp_solver_opts_set(nlp_config, capsule->nlp_opts, "solution_sens_qp_t_lam_min", &solution_sens_qp_t_lam_min);

    int globalization_full_step_dual = 0;
    ocp_nlp_solver_opts_set(nlp_config, capsule->nlp_opts, "globalization_full_step_dual", &globalization_full_step_dual);

    // set collocation type (relevant for implicit integrators)
    sim_collocation_type collocation_type = GAUSS_LEGENDRE;
    for (int i = 0; i < N; i++)
        ocp_nlp_solver_opts_set_at_stage(nlp_config, nlp_opts, i, "dynamics_collocation_type", &collocation_type);

    // set up sim_method_num_steps
    // all sim_method_num_steps are identical
    int sim_method_num_steps = 1;
    for (int i = 0; i < N; i++)
        ocp_nlp_solver_opts_set_at_stage(nlp_config, nlp_opts, i, "dynamics_num_steps", &sim_method_num_steps);

    // set up sim_method_num_stages
    // all sim_method_num_stages are identical
    int sim_method_num_stages = 4;
    for (int i = 0; i < N; i++)
        ocp_nlp_solver_opts_set_at_stage(nlp_config, nlp_opts, i, "dynamics_num_stages", &sim_method_num_stages);

    int newton_iter_val = 3;
    for (int i = 0; i < N; i++)
        ocp_nlp_solver_opts_set_at_stage(nlp_config, nlp_opts, i, "dynamics_newton_iter", &newton_iter_val);

    double newton_tol_val = 0;
    for (int i = 0; i < N; i++)
        ocp_nlp_solver_opts_set_at_stage(nlp_config, nlp_opts, i, "dynamics_newton_tol", &newton_tol_val);

    bool tmp_bool;
    // set up sim_method_jac_reuse
    tmp_bool = (bool) 0;
    for (int i = 0; i < N; i++)
        ocp_nlp_solver_opts_set_at_stage(nlp_config, nlp_opts, i, "dynamics_jac_reuse", &tmp_bool);

    // set up sim_method_exploit_singly_implicit
    tmp_bool = (bool) true;
    for (int i = 0; i < N; i++)
        ocp_nlp_solver_opts_set_at_stage(nlp_config, nlp_opts, i, "dynamics_exploit_singly_implicit", &tmp_bool);

    double levenberg_marquardt = 0;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "levenberg_marquardt", &levenberg_marquardt);

    /* options QP solver */
    int qp_solver_cond_N;const int qp_solver_cond_N_ori = 40;
    qp_solver_cond_N = N < qp_solver_cond_N_ori ? N : qp_solver_cond_N_ori; // use the minimum value here
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_cond_N", &qp_solver_cond_N);

    int nlp_solver_ext_qp_res = 0;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "ext_qp_res", &nlp_solver_ext_qp_res);

    bool store_iterates = false;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "store_iterates", &store_iterates);
    // set HPIPM mode: should be done before setting other QP solver options
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_hpipm_mode", "SPEED");



    int qp_solver_t0_init = 2;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_t0_init", &qp_solver_t0_init);








    int as_rti_iter = 1;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "as_rti_iter", &as_rti_iter);

    int as_rti_level = 4;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "as_rti_level", &as_rti_level);

    int rti_log_residuals = 0;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "rti_log_residuals", &rti_log_residuals);

    int rti_log_only_available_residuals = 0;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "rti_log_only_available_residuals", &rti_log_only_available_residuals);

    bool with_anderson_acceleration = false;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "with_anderson_acceleration", &with_anderson_acceleration);

    double anderson_activation_threshold = 10;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "anderson_activation_threshold", &anderson_activation_threshold);

    int qp_solver_iter_max = 50;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_iter_max", &qp_solver_iter_max);


    double qp_solver_tol_stat = 0.0001;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_tol_stat", &qp_solver_tol_stat);
    double qp_solver_tol_eq = 0.0001;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_tol_eq", &qp_solver_tol_eq);
    double qp_solver_tol_ineq = 0.0001;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_tol_ineq", &qp_solver_tol_ineq);
    double qp_solver_tol_comp = 0.0001;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_tol_comp", &qp_solver_tol_comp);

    int print_level = 0;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "print_level", &print_level);
    int qp_solver_cond_ric_alg = 1;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_cond_ric_alg", &qp_solver_cond_ric_alg);

    int qp_solver_ric_alg = 1;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "qp_ric_alg", &qp_solver_ric_alg);


    int ext_cost_num_hess = 0;
}


/**
 * Internal function for slung_load_ocp_acados_create: step 7
 */
void slung_load_ocp_acados_set_nlp_out(slung_load_ocp_solver_capsule* capsule)
{
    const int N = capsule->nlp_solver_plan->N;
    ocp_nlp_config* nlp_config = capsule->nlp_config;
    ocp_nlp_dims* nlp_dims = capsule->nlp_dims;
    ocp_nlp_out* nlp_out = capsule->nlp_out;
    ocp_nlp_in* nlp_in = capsule->nlp_in;

    // initialize primal solution
    double* xu0 = calloc(NX+NU, sizeof(double));
    double* x0 = xu0;

    // initialize with x0
    x0[2] = 5;
    x0[3] = 1;
    x0[13] = -0.34281217006065984;
    x0[14] = -0.34281217006065984;
    x0[15] = -0.8746197071393957;
    x0[22] = 5.608151702918636;
    x0[23] = -0.34281217006065984;
    x0[24] = 0.34281217006065984;
    x0[25] = -0.8746197071393957;
    x0[32] = 5.608151702918636;
    x0[33] = 0.34281217006065984;
    x0[34] = 0.34281217006065984;
    x0[35] = -0.8746197071393957;
    x0[42] = 5.608151702918636;
    x0[43] = 0.34281217006065984;
    x0[44] = -0.34281217006065984;
    x0[45] = -0.8746197071393957;
    x0[52] = 5.608151702918636;


    double* u0 = xu0 + NX;

    for (int i = 0; i < N; i++)
    {
        // x0
        ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, i, "x", x0);
        // u0
        ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, i, "u", u0);
    }
    ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, N, "x", x0);
    free(xu0);
}


/**
 * Internal function for slung_load_ocp_acados_create: step 9
 */
int slung_load_ocp_acados_create_precompute(slung_load_ocp_solver_capsule* capsule) {
    int status = ocp_nlp_precompute(capsule->nlp_solver, capsule->nlp_in, capsule->nlp_out);

    if (status != ACADOS_SUCCESS) {
        printf("\nocp_nlp_precompute failed!\n\n");
        exit(1);
    }

    return status;
}


int slung_load_ocp_acados_create_with_discretization(slung_load_ocp_solver_capsule* capsule, int N, double* new_time_steps)
{
    // If N does not match the number of shooting intervals used for code generation, new_time_steps must be given.
    if (N != SLUNG_LOAD_OCP_N && !new_time_steps) {
        fprintf(stderr, "slung_load_ocp_acados_create_with_discretization: new_time_steps is NULL " \
            "but the number of shooting intervals (= %d) differs from the number of " \
            "shooting intervals (= %d) during code generation! Please provide a new vector of time_stamps!\n", \
             N, SLUNG_LOAD_OCP_N);
        return 1;
    }

    // number of expected runtime parameters
    capsule->nlp_np = NP;

    // 1) create and set nlp_solver_plan; create nlp_config
    capsule->nlp_solver_plan = ocp_nlp_plan_create(N);
    slung_load_ocp_acados_create_set_plan(capsule->nlp_solver_plan, N);
    capsule->nlp_config = ocp_nlp_config_create(*capsule->nlp_solver_plan);

    // 2) create and set dimensions
    capsule->nlp_dims = slung_load_ocp_acados_create_setup_dimensions(capsule);

    // 3) create and set nlp_opts
    capsule->nlp_opts = ocp_nlp_solver_opts_create(capsule->nlp_config, capsule->nlp_dims);
    slung_load_ocp_acados_create_set_opts(capsule);

    // 4) create and set nlp_out
    // 4.1) nlp_out
    capsule->nlp_out = ocp_nlp_out_create(capsule->nlp_config, capsule->nlp_dims);
    // 4.2) sens_out
    capsule->sens_out = ocp_nlp_out_create(capsule->nlp_config, capsule->nlp_dims);
    slung_load_ocp_acados_set_nlp_out(capsule);

    // 5) create nlp_in
    capsule->nlp_in = ocp_nlp_in_create(capsule->nlp_config, capsule->nlp_dims);

    // 6) setup functions, nlp_in and default parameters
    slung_load_ocp_acados_create_setup_functions(capsule);
    slung_load_ocp_acados_create_setup_nlp_in(capsule, N);
    slung_load_ocp_acados_create_setup_nlp_in_numerical_values(capsule, N, new_time_steps);
    slung_load_ocp_acados_create_set_default_parameters(capsule);

    // 7) create solver
    capsule->nlp_solver = ocp_nlp_solver_create(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_opts, capsule->nlp_in);


    // 8) do precomputations
    int status = slung_load_ocp_acados_create_precompute(capsule);

    return status;
}

/**
 * This function is for updating an already initialized solver with a different number of qp_cond_N. It is useful for code reuse after code export.
 */
int slung_load_ocp_acados_update_qp_solver_cond_N(slung_load_ocp_solver_capsule* capsule, int qp_solver_cond_N)
{
    // 1) destroy solver
    ocp_nlp_solver_destroy(capsule->nlp_solver);

    // 2) set new value for "qp_cond_N"
    const int N = capsule->nlp_solver_plan->N;
    if(qp_solver_cond_N > N)
        printf("Warning: qp_solver_cond_N = %d > N = %d\n", qp_solver_cond_N, N);
    ocp_nlp_solver_opts_set(capsule->nlp_config, capsule->nlp_opts, "qp_cond_N", &qp_solver_cond_N);

    // 3) continue with the remaining steps from slung_load_ocp_acados_create_with_discretization(...):
    // -> 8) create solver
    capsule->nlp_solver = ocp_nlp_solver_create(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_opts, capsule->nlp_in);

    // -> 9) do precomputations
    int status = slung_load_ocp_acados_create_precompute(capsule);
    return status;
}


int slung_load_ocp_acados_reset(slung_load_ocp_solver_capsule* capsule, int reset_qp_solver_mem, int reset_numerical_values, int reset_solver_options, int reset_x_to_x0_bar)
{
    // set initialization to all zeros
    const int N = capsule->nlp_solver_plan->N;
    ocp_nlp_config* nlp_config = capsule->nlp_config;
    ocp_nlp_dims* nlp_dims = capsule->nlp_dims;
    ocp_nlp_out* nlp_out = capsule->nlp_out;
    ocp_nlp_in* nlp_in = capsule->nlp_in;
    ocp_nlp_solver* nlp_solver = capsule->nlp_solver;

    // sets primal and dual iterates to zero
    ocp_nlp_out_set_values_to_zero(nlp_config, nlp_dims, nlp_out);

    // reset integrator memory
    ocp_nlp_solver_reset_integrator_memory(nlp_solver, nlp_in, nlp_out);
    // get qp_status: if NaN -> reset memory
    int qp_status;
    ocp_nlp_get(capsule->nlp_solver, "qp_status", &qp_status);
    if (reset_qp_solver_mem || (qp_status == 3))
    {
        // printf("\nin reset qp_status %d -> resetting QP memory\n", qp_status);
        ocp_nlp_solver_reset_qp_memory(nlp_solver, nlp_in, nlp_out);
    }

    if (reset_numerical_values)
    {
        // reset parameters to initial values
        slung_load_ocp_acados_create_set_default_parameters(capsule);

        // reset numerical values in nlp_in
        slung_load_ocp_acados_create_setup_nlp_in_numerical_values(capsule, N, NULL);
    }

    if (reset_solver_options)
    {
        // reset solver options to initial values
        slung_load_ocp_acados_create_set_opts(capsule);
    }

    if (reset_x_to_x0_bar)
    {double* buffer = calloc(NX, sizeof(double));
        ocp_nlp_constraints_model_get(nlp_config, nlp_dims, nlp_in, 0, "lbx", buffer);
        for (int i=0; i<N+1; i++)
        {
            ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, i, "x", buffer);
        }
        free(buffer);
    }
    return 0;
}




int slung_load_ocp_acados_update_params(slung_load_ocp_solver_capsule* capsule, int stage, double *p, int np)
{
    int solver_status = 0;

    int casadi_np = 8;
    if (casadi_np != np) {
        printf("acados_update_params: trying to set %i parameters for external functions."
            " External function has %i parameters. Exiting.\n", np, casadi_np);
        exit(1);
    }
    ocp_nlp_in_set(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_in, stage, "parameter_values", p);

    return solver_status;
}


int slung_load_ocp_acados_update_params_sparse(slung_load_ocp_solver_capsule * capsule, int stage, int *idx, double *p, int n_update)
{
    ocp_nlp_in_set_params_sparse(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_in, stage, idx, p, n_update);

    return 0;
}


int slung_load_ocp_acados_set_p_global_and_precompute_dependencies(slung_load_ocp_solver_capsule* capsule, double* data, int data_len)
{

    // printf("No global_data, slung_load_ocp_acados_set_p_global_and_precompute_dependencies does nothing.\n");
    return 0;
}




int slung_load_ocp_acados_solve(slung_load_ocp_solver_capsule* capsule)
{
    // solve NLP
    int solver_status = ocp_nlp_solve(capsule->nlp_solver, capsule->nlp_in, capsule->nlp_out);

    return solver_status;
}



int slung_load_ocp_acados_setup_qp_matrices_and_factorize(slung_load_ocp_solver_capsule* capsule)
{
    int solver_status = ocp_nlp_setup_qp_matrices_and_factorize(capsule->nlp_solver, capsule->nlp_in, capsule->nlp_out);

    return solver_status;
}






int slung_load_ocp_acados_free(slung_load_ocp_solver_capsule* capsule)
{
    // before destroying, keep some info
    const int N = capsule->nlp_solver_plan->N;
    // free memory
    ocp_nlp_solver_opts_destroy(capsule->nlp_opts);
    ocp_nlp_in_destroy(capsule->nlp_in);
    ocp_nlp_out_destroy(capsule->nlp_out);
    ocp_nlp_out_destroy(capsule->sens_out);
    ocp_nlp_solver_destroy(capsule->nlp_solver);
    ocp_nlp_dims_destroy(capsule->nlp_dims);
    ocp_nlp_config_destroy(capsule->nlp_config);
    ocp_nlp_plan_destroy(capsule->nlp_solver_plan);

    /* free external function */
    // dynamics
    for (int i = 0; i < N; i++)
    {
        external_function_external_param_casadi_free(&capsule->expl_vde_forw[i]);
        
        external_function_external_param_casadi_free(&capsule->expl_ode_fun[i]);
        external_function_external_param_casadi_free(&capsule->expl_vde_adj[i]);
    }
    free(capsule->expl_vde_adj);
    free(capsule->expl_vde_forw);
    
    free(capsule->expl_ode_fun);

    // cost
    external_function_external_param_casadi_free(&capsule->cost_y_0_fun);
    external_function_external_param_casadi_free(&capsule->cost_y_0_fun_jac_ut_xt);
    for (int i = 0; i < N - 1; i++)
    {
        external_function_external_param_casadi_free(&capsule->cost_y_fun[i]);
        external_function_external_param_casadi_free(&capsule->cost_y_fun_jac_ut_xt[i]);
    }
    free(capsule->cost_y_fun);
    free(capsule->cost_y_fun_jac_ut_xt);
    external_function_external_param_casadi_free(&capsule->cost_y_e_fun);
    external_function_external_param_casadi_free(&capsule->cost_y_e_fun_jac_ut_xt);

    // constraints
    for (int i = 0; i < N-1; i++)
    {
        external_function_external_param_casadi_free(&capsule->nl_constr_h_fun_jac[i]);
        external_function_external_param_casadi_free(&capsule->nl_constr_h_fun[i]);
    }
    free(capsule->nl_constr_h_fun_jac);
    free(capsule->nl_constr_h_fun);
    external_function_external_param_casadi_free(&capsule->nl_constr_h_e_fun_jac);
    external_function_external_param_casadi_free(&capsule->nl_constr_h_e_fun);



    return 0;
}


void slung_load_ocp_acados_print_stats(slung_load_ocp_solver_capsule* capsule)
{
    int nlp_iter, stat_m, stat_n, tmp_int;
    ocp_nlp_get(capsule->nlp_solver, "nlp_iter", &nlp_iter);
    ocp_nlp_get(capsule->nlp_solver, "stat_n", &stat_n);
    ocp_nlp_get(capsule->nlp_solver, "stat_m", &stat_m);


    int stat_n_max = 16;
    if (stat_n > stat_n_max)
    {
        printf("stat_n_max = %d is too small, increase it in the template!\n", stat_n_max);
        exit(1);
    }
    double stat[1616];
    ocp_nlp_get(capsule->nlp_solver, "statistics", stat);

    int nrow = nlp_iter+1 < stat_m ? nlp_iter+1 : stat_m;


    printf("iter\tqp_stat\tqp_iter\n");
    for (int i = 0; i < nrow; i++)
    {
        for (int j = 0; j < stat_n + 1; j++)
        {
            tmp_int = (int) stat[i + j * nrow];
            printf("%d\t", tmp_int);
        }
        printf("\n");
    }
}

int slung_load_ocp_acados_custom_update(slung_load_ocp_solver_capsule* capsule, double* data, int data_len)
{
    (void)capsule;
    (void)data;
    (void)data_len;
    printf("\ndummy function that can be called in between solver calls to update parameters or numerical data efficiently in C.\n");
    printf("nothing set yet..\n");
    return 1;

}



ocp_nlp_in *slung_load_ocp_acados_get_nlp_in(slung_load_ocp_solver_capsule* capsule) { return capsule->nlp_in; }
ocp_nlp_out *slung_load_ocp_acados_get_nlp_out(slung_load_ocp_solver_capsule* capsule) { return capsule->nlp_out; }
ocp_nlp_out *slung_load_ocp_acados_get_sens_out(slung_load_ocp_solver_capsule* capsule) { return capsule->sens_out; }
ocp_nlp_solver *slung_load_ocp_acados_get_nlp_solver(slung_load_ocp_solver_capsule* capsule) { return capsule->nlp_solver; }
ocp_nlp_config *slung_load_ocp_acados_get_nlp_config(slung_load_ocp_solver_capsule* capsule) { return capsule->nlp_config; }
void *slung_load_ocp_acados_get_nlp_opts(slung_load_ocp_solver_capsule* capsule) { return capsule->nlp_opts; }
ocp_nlp_dims *slung_load_ocp_acados_get_nlp_dims(slung_load_ocp_solver_capsule* capsule) { return capsule->nlp_dims; }
ocp_nlp_plan_t *slung_load_ocp_acados_get_nlp_plan(slung_load_ocp_solver_capsule* capsule) { return capsule->nlp_solver_plan; }
