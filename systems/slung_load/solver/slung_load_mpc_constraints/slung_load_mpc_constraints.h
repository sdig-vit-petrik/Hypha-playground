/*
 * Copyright (c) The acados authors.
 *
 * This file is part of acados.
 *
 * Licensed under the 2-Clause BSD License.
 */

#ifndef slung_load_mpc_CONSTRAINTS
#define slung_load_mpc_CONSTRAINTS

#ifdef __cplusplus
extern "C" {
#endif









int slung_load_mpc_constr_h_fun_jac_uxt_zt(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int slung_load_mpc_constr_h_fun_jac_uxt_zt_work(int *, int *, int *, int *);
const int *slung_load_mpc_constr_h_fun_jac_uxt_zt_sparsity_in(int);
const int *slung_load_mpc_constr_h_fun_jac_uxt_zt_sparsity_out(int);
int slung_load_mpc_constr_h_fun_jac_uxt_zt_n_in(void);
int slung_load_mpc_constr_h_fun_jac_uxt_zt_n_out(void);

int slung_load_mpc_constr_h_fun(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int slung_load_mpc_constr_h_fun_work(int *, int *, int *, int *);
const int *slung_load_mpc_constr_h_fun_sparsity_in(int);
const int *slung_load_mpc_constr_h_fun_sparsity_out(int);
int slung_load_mpc_constr_h_fun_n_in(void);
int slung_load_mpc_constr_h_fun_n_out(void);














int slung_load_mpc_constr_h_e_fun_jac_uxt_zt(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int slung_load_mpc_constr_h_e_fun_jac_uxt_zt_work(int *, int *, int *, int *);
const int *slung_load_mpc_constr_h_e_fun_jac_uxt_zt_sparsity_in(int);
const int *slung_load_mpc_constr_h_e_fun_jac_uxt_zt_sparsity_out(int);
int slung_load_mpc_constr_h_e_fun_jac_uxt_zt_n_in(void);
int slung_load_mpc_constr_h_e_fun_jac_uxt_zt_n_out(void);

int slung_load_mpc_constr_h_e_fun(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int slung_load_mpc_constr_h_e_fun_work(int *, int *, int *, int *);
const int *slung_load_mpc_constr_h_e_fun_sparsity_in(int);
const int *slung_load_mpc_constr_h_e_fun_sparsity_out(int);
int slung_load_mpc_constr_h_e_fun_n_in(void);
int slung_load_mpc_constr_h_e_fun_n_out(void);











#ifdef __cplusplus
} /* extern "C" */
#endif

#endif  // slung_load_mpc_CONSTRAINTS
