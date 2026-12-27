// 将关节名称固定到编译后的地址。只设置开局初速度，运行期间只回读已积分的状态。
// 关节的 qpos 和 qvel 地址分别查询，车体和整车质心分开观测。
#include "world.h"
#include <stdio.h>
#include <stdlib.h>

static int bindVehicle(const mjModel* m, World* w, int i) {
  char name[64];
  Vehicle* v = w->cars + i;

  snprintf(name, sizeof name, "v%d", i);
  v->root = mj_name2id(m, mjOBJ_BODY, name);
  v->origin = mj_name2id(m, mjOBJ_SITE, name);

  if (v->origin < 0 || v->root <= 0 || m->body_jntnum[v->root] != 1 ||
      m->jnt_type[m->body_jntadr[v->root]] != mjJNT_FREE) {
    return 0;
  }

  for (int k = 0; k < 8; k++) {
    snprintf(name, sizeof name, "v%d_%c%d", i, k % 2 ? 's' : 'w', k / 2);
    int j = mj_name2id(m, mjOBJ_JOINT, name);
    int a = mj_name2id(m, mjOBJ_ACTUATOR, name);

    if (j < 0 || m->jnt_type[j] != mjJNT_HINGE || m->body_rootid[m->jnt_bodyid[j]] != v->root ||
        a != i * 8 + k || m->actuator_trntype[a] != mjTRN_JOINT ||
        m->actuator_trnid[2 * a] != j || m->actuator_gear[6 * a] != 1) {
      return 0;
    }

    v->axis[k] = j;

    if (k % 2 == 0) {
      int g = mj_name2id(m, mjOBJ_GEOM, name);

      if (g < 0 || m->geom_group[g] != WHEEL || m->geom_bodyid[g] != m->jnt_bodyid[j]) {
        return 0;
      }

      w->wheel[g] = i * 4 + k / 2;
    }
  }

  return 1;
}

JNIEXPORT jint JNICALL Java_org_frcsim_physics_Mujoco_configure(
    JNIEnv* env, jclass cls, jlong instance, jdoubleArray initial) {
  World* w = (World*)(intptr_t)instance;
  const mjModel* m = w->model;
  mjData* d = w->data;
  int count = (*env)->GetArrayLength(env, initial) / 3;

  // 车身位姿用 3 个位置分量和 4 个四元数分量，速度只需 6 项。再各加 8 个单轴关节的读数。
  if (w->cars || count < 1 || m->nq != 15 * count || m->nv != 14 * count ||
      m->nu != 8 * count || m->njnt != 9 * count) {
    fail(env, "Expected one free joint and eight actuated hinges per car");
    return 0;
  }

  w->cars = calloc(count, sizeof(Vehicle));
  w->wheel = calloc(m->ngeom, sizeof(int));

  if (!w->cars || !w->wheel) {
    fail(env, "Cannot allocate vehicle indices");
    return 0;
  }

  for (int g = 0; g < m->ngeom; g++) {
    w->wheel[g] = -1;
  }

  w->count = count;

  mj_fwdPosition(m, d);

  mj_markStack(d);
  double* yaw = mj_stackAllocNum(d, m->nv);
  double* momentum = mj_stackAllocNum(d, m->nv);

  for (int i = 0; i < count; i++) {
    if (!bindVehicle(m, w, i)) {
      mj_freeStack(d);
      fail(env, "Missing or miswired vehicle joint, motor or wheel");
      return 0;
    }

    Vehicle* v = w->cars + i;
    int start = m->body_dofadr[v->root];
    double speed[3];

    (*env)->GetDoubleArrayRegion(env, initial, 3 * i, 3, speed);
    d->qvel[start] = speed[0];
    d->qvel[start + 1] = speed[1];
    d->qvel[start + 5] = speed[2];

    // 用单位偏航角速度乘质量矩阵，取同一轴上的动量分量，得到整车偏航惯量。
    mju_zero(yaw, m->nv);
    yaw[start + 5] = 1;
    mj_mulM(m, d, momentum, yaw);
    v->inertia = momentum[start + 5];
  }

  mj_freeStack(d);

  return m->ngeom;
}

JNIEXPORT jint JNICALL
Java_org_frcsim_physics_Mujoco_lookup(JNIEnv* env, jclass cls, jlong instance, jstring name) {
  World* w = (World*)(intptr_t)instance;
  const char* key = (*env)->GetStringUTFChars(env, name, NULL);

  if (!key) {
    return -1;
  }

  int g = mj_name2id(w->model, mjOBJ_GEOM, key);
  (*env)->ReleaseStringUTFChars(env, name, key);

  if (g < 0) {
    fail(env, "Unknown contact geometry");
  }

  return g;
}

JNIEXPORT void JNICALL Java_org_frcsim_physics_Mujoco_read(
    JNIEnv* env, jclass cls, jlong instance, jobject body, jobject gaps) {
  World* w = (World*)(intptr_t)instance;
  const mjModel* m = w->model;
  mjData* d = w->data;
  double* out = rows(env, body, w->count * BODY);

  if (!out) {
    return;
  }

  double* gap = rows(env, gaps, m->ngeom);

  if (!gap) {
    return;
  }

  // mj_step 留下的是积分前的派生量。接触已经另存，此处按步末姿态刷新几何和速度。
  mj_fwdPosition(m, d);
  mj_comVel(m, d);
  mj_subtreeVel(m, d);

  for (int i = 0; i < w->count; i++, out += BODY) {
    const Vehicle* v = w->cars + i;
    int b = v->root;
    double vel[6];

    mj_objectVelocity(m, d, mjOBJ_SITE, v->origin, vel, 0);
    mju_copy3(out, d->site_xpos + 3 * v->origin);
    mju_copy4(out + 3, d->xquat + 4 * b);
    mju_copy3(out + 7, vel + 3);
    mju_copy3(out + 10, vel);
    mju_copy3(out + 13, d->subtree_com + 3 * b);
    mju_copy3(out + 16, d->subtree_linvel + 3 * b);
    mju_copy3(out + 19, d->subtree_angmom + 3 * b);

    for (int k = 0; k < 8; k++) {
      out[22 + 2 * k] = d->qpos[m->jnt_qposadr[v->axis[k]]];
      out[23 + 2 * k] = d->qvel[m->jnt_dofadr[v->axis[k]]];
    }

    out[38] = m->body_subtreemass[b];
    out[39] = v->inertia;
  }

  // 按 MuJoCo 的几何对查询步末距离，不给世界本身增加带检测裕量的接触点。
  // 查询时按形状编号排序，只有地毯、直坡可作为支撑面。超过 1 m 的间隙记 1 m。
  mjPreContact candidates[mjMAXCONPAIR];

  for (int g = 0; g < m->ngeom; g++) {
    if (m->geom_group[g] != WHEEL && m->geom_group[g] != PART) {
      continue;
    }

    gap[g] = 1;

    for (int s = 0; s < m->ngeom; s++) {
      if (m->geom_group[s] != SURFACE) {
        continue;
      }

      if (m->geom_type[s] != mjGEOM_PLANE &&
          mju_dist3(d->geom_xpos + 3 * g, d->geom_xpos + 3 * s) >
              m->geom_rbound[s] + m->geom_rbound[g] + 1) {
        continue;
      }

      int first = g, second = s;

      if (m->geom_type[s] < m->geom_type[g]) {
        first = s;
        second = g;
      }

      mjfCollision query = mjCOLLISIONFUNC[m->geom_type[first]][m->geom_type[second]];

      if (!query) {
        fail(env, "No MuJoCo collision query for support geometry");
        return;
      }

      int n = 0;

      if (m->geom_type[s] != mjGEOM_PLANE) {
        n = query(m, d, candidates, first, second, .003);
      }

      if (!n) {
        n = query(m, d, candidates, first, second, mju_max(0, gap[g]));
      }

      for (int k = 0; k < n; k++) {
        if (candidates[k].dist < gap[g]) {
          gap[g] = candidates[k].dist;
        }
      }
    }
  }
}
