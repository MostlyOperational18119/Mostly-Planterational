// Keep MuJoCo's version-dependent struct layouts on the C side.
#include <mujoco/mujoco.h>
#include <stdlib.h>
#include <string.h>

typedef struct { mjModel* m; mjData* d; } Sim;
Sim* sim_new(const char* xml, char* error, int cap) {
    mjVFS vfs;
    mj_defaultVFS(&vfs);
    mj_addBufferVFS(&vfs, "field.xml", xml, (int)strlen(xml));
    mjModel* m = mj_loadXML("field.xml", &vfs, error, cap);
    mj_deleteVFS(&vfs);
    if (!m) return NULL;
    Sim* s = calloc(1, sizeof(Sim));
    if (!s || !(s->d = mj_makeData(m))) {
        free(s);
        mj_deleteModel(m);
        return NULL;
    }
    s->m = m;
    return s;
}
void sim_free(Sim* s) { mj_deleteData(s->d); mj_deleteModel(s->m); free(s); }
int sim_geom(Sim* s, const char* n) { return mj_name2id(s->m, mjOBJ_GEOM, n); }
int sim_joint(Sim* s, const char* n) { return mj_name2id(s->m, mjOBJ_JOINT, n); }
int sim_count(Sim* s) { return s->m->nq; }
double sim_q(Sim* s, int i) { return s->d->qpos[i]; }
double sim_v(Sim* s, int i) { return s->d->qvel[i]; }
void sim_setq(Sim* s, int i, double x) { s->d->qpos[i] = x; }
void sim_setv(Sim* s, int i, double x) { s->d->qvel[i] = x; }
void sim_ctrl(Sim* s, int i, double x) { s->d->ctrl[i] = x; }
void sim_force(Sim* s, int i, double x) { s->d->qfrc_applied[i] = x; }
void sim_forward(Sim* s) { mj_forward(s->m, s->d); }
void sim_step(Sim* s, double dt) { s->m->opt.timestep = dt; mj_step(s->m, s->d); }
int sim_contacts(Sim* s, int* out, int cap) {
    for (int i = 0; i < s->d->ncon && i < cap; i++) {
        memcpy(out + 2*i, s->d->contact[i].geom, 2*sizeof(int));
    }
    return s->d->ncon;
}
void sim_pos(Sim* s, int id, double* out) { memcpy(out, s->d->geom_xpos+3*id, 3*sizeof(double)); }
