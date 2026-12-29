// 一个物理步只调用一次 mj_step。预求支撑和试算切向力均不走时。
// 只交换接触坐标、力和速度。轮胎特性以及施力上限由 Java 计算。
#include "world.h"
#include <math.h>

// 在接触点沿给定方向施加单位力。同方向加速度的倒数就是轮胎模型用的有效质量。
static double effectiveMass(
    const mjModel* m, mjData* d, const mjContact* c, int body, const double direction[3],
    double* accel) {
  mj_markStack(d);
  double* unit = mj_stackAllocNum(d, m->nv);
  double* response = mj_stackAllocNum(d, m->nv);

  mju_zero(unit, m->nv);
  mj_applyFT(m, d, direction, NULL, c->pos, body, unit);
  mj_solveM(m, d, response, unit, 1);

  if (accel) {
    *accel = mju_dot(response, d->qfrc_actuator, m->nv);
  }

  double inverse = mju_dot(unit, response, m->nv);
  mj_freeStack(d);

  return inverse > 0 ? 1 / inverse : 0;
}

static void readPatch(World* w, int index, double* row) {
  const mjModel* m = w->model;
  mjData* d = w->data;
  const mjContact* c = d->contact + index;
  Patch* patch = w->patches + index;
  int g = patch->geom;
  int b = m->geom_bodyid[g];
  double force[6], velocity[6], offset[3], spin[3];

  mj_contactForce(m, d, index, force);

  // velocity 前三项是角速度，后三项是线速度。轮面滑速取接触点速度 v + ω × r，不能只看轮心。
  mj_objectVelocity(m, d, mjOBJ_GEOM, g, velocity, 0);
  mju_sub3(offset, c->pos, d->geom_xpos + 3 * g);
  mju_cross(spin, velocity, offset);
  mju_addTo3(spin, velocity + 3);

  // 自转时不变的是轮轴方向，不能拿随车轮翻过来的局部前向量求滚动方向。
  mju_scl3(patch->normal, c->frame, c->geom[0] == g ? -1 : 1);
  const double* mat = d->xmat + 9 * b;
  const double axle[3] = {mat[1], mat[4], mat[7]};

  mju_cross(patch->along, axle, patch->normal);

  if (mju_normalize3(patch->along) < 1e-9) {
    mju_zero3(patch->along);
  }

  mju_cross(patch->across, patch->normal, patch->along);

  row[0] = w->wheel[g];
  row[1] = force[0];
  row[2] = mju_dot3(spin, patch->along);
  row[3] = mju_dot3(spin, patch->across);
  row[4] = effectiveMass(m, d, c, b, patch->along, row + 10);
  row[5] = effectiveMass(m, d, c, b, patch->across, NULL);
}

JNIEXPORT jint JNICALL Java_org_frcsim_physics_Mujoco_forward(
    JNIEnv* env, jclass cls, jlong instance, jobject controls, jobject tires) {
  World* w = (World*)(intptr_t)instance;
  const mjModel* m = w->model;
  mjData* d = w->data;
  double* command = rows(env, controls, m->nu);

  if (!command) {
    return 0;
  }

  double* out = rows(env, tires, MAX_CONTACTS * TIRE);

  if (!out) {
    return 0;
  }

  for (int a = 0; a < m->nu; a++) {
    if (mju_isBad(command[a])) {
      fail(env, "Invalid torque for MuJoCo actuator");
      return 0;
    }
  }

  mju_copy(d->ctrl, command, m->nu);
  mju_zero(d->qfrc_applied, m->nv);
  mj_forward(m, d);

  if (d->ncon > MAX_CONTACTS) {
    fail(env, "Too many contacts in a single MuJoCo step");
    return 0;
  }

  w->prepared = d->ncon;

  for (int i = 0; i < d->ncon; i++, out += TIRE) {
    const mjContact* c = d->contact + i;
    int a = c->geom[0], b = c->geom[1];

    w->patches[i].geom = -1;
    mju_zero(out, TIRE);
    out[0] = -1;

    if (a < 0 || b < 0) {
      continue;
    }

    int g = m->geom_group[a] == SURFACE ? b : a;

    if (w->wheel[g] < 0 || m->geom_group[g == a ? b : a] != SURFACE) {
      continue;
    }

    // 轮地接触只让 MuJoCo 解法向支撑，纵向和侧向力由 Java 轮胎模型给出。否则摩擦会算两遍。
    if (c->dim != 1) {
      fail(env, "Wheel/surface contact has additional native friction");
      return 0;
    }

    w->patches[i].geom = g;
    out[0] = w->wheel[g];

    if (c->efc_address >= 0) {
      readPatch(w, i, out);
    }
  }

  return d->ncon;
}

JNIEXPORT void JNICALL
Java_org_frcsim_physics_Mujoco_preview(JNIEnv* env, jclass cls, jlong instance, jobject tires) {
  World* w = (World*)(intptr_t)instance;
  const mjModel* m = w->model;
  mjData* d = w->data;
  double* rowsIn = rows(env, tires, MAX_CONTACTS * TIRE);

  if (!rowsIn) {
    return;
  }

  // 重新填充本步的轮胎力。上一轮试算和两台车都使用同一份外力缓冲。
  mju_zero(d->qfrc_applied, m->nv);

  for (int i = 0; i < w->prepared; i++) {
    const Patch* p = w->patches + i;

    if (p->geom < 0 || d->contact[i].efc_address < 0) {
      continue;
    }

    const double* row = rowsIn + TIRE * i;
    double f[3], torque[3];

    mju_scl3(f, p->along, row[6]);
    mju_addToScl3(f, p->across, row[7]);
    mju_scl3(torque, p->normal, row[8]);
    mj_applyFT(m, d, f, torque, d->contact[i].pos, m->geom_bodyid[p->geom], d->qfrc_applied);
  }
  // 多体车辆出现整面侧撞时，复用本步上一次预求的加速度作为起点。
  // 预求只改外力，不走时。最终仍用相同容差做完整接触求解。
  if (w->jointCount) {
    mju_copy(d->qacc_warmstart, d->qacc, m->nv);
  }

  mj_forwardSkip(m, d, mjSTAGE_VEL, 1);

  for (int i = 0; i < w->prepared; i++) {
    if (w->patches[i].geom < 0) {
      continue;
    }

    double f[6];
    mj_contactForce(m, d, i, f);
    rowsIn[TIRE * i + 9] = f[0];
  }
}

JNIEXPORT jdouble JNICALL Java_org_frcsim_physics_Mujoco_advance(
    JNIEnv* env, jclass cls, jlong instance, jobject contacts) {
  World* w = (World*)(intptr_t)instance;
  const mjModel* m = w->model;
  mjData* d = w->data;
  double* out = rows(env, contacts, MAX_CONTACTS * CONTACT);

  if (!out) {
    return 0;
  }

  double before = d->time;
  mj_step(m, d);

  if (!(d->time > before)) {
    fail(env, "MuJoCo clock was reset");
  }

  for (int i = 0; i < mjNWARNING; i++) {
    if (d->warning[i].number) {
      fail(env, mju_warningText(i, d->warning[i].lastinfo));
      return 0;
    }
  }

  if (!w->count) {
    return d->time;
  }

  if (w->prepared != d->ncon) {
    fail(env, "MuJoCo changed the contact set during solve");
    return 0;
  }

  for (int i = 0; i < d->ncon; i++, out += CONTACT) {
    const mjContact* c = d->contact + i;
    int g = w->patches[i].geom;

    if (g >= 0 && g != c->geom[0] && g != c->geom[1]) {
      fail(env, "MuJoCo reordered tire contacts");
      return 0;
    }

    double f[6];
    mj_contactForce(m, d, i, f);

    out[0] = c->geom[0];
    out[1] = c->geom[1];
    mju_copy3(out + 2, c->pos);
    mju_copy3(out + 5, c->frame);
    out[8] = c->dist;
    out[9] = f[0];
    out[10] = hypot(f[1], f[2]);
  }

  return d->time;
}
