// 将关节名称固定到编译后的地址。只设置开局初速度，运行期间只回读已积分的状态。
// 关节的 qpos 和 qvel 地址分别查询，车体和整车质心分开观测。
#include "world.h"
#include <stdio.h>
#include <stdlib.h>

// 只在启动时查名字。自由关节、从动轴和马达各占不同数量的地址。
static int bindAxis(const mjModel* m, Axis* axis, const char* name, int root, int kind, int driven) {
  int j = mj_name2id(m, mjOBJ_JOINT, name);
  int a = mj_name2id(m, mjOBJ_ACTUATOR, name);
  if (j < 0 || m->jnt_type[j] != kind || m->body_rootid[m->jnt_bodyid[j]] != root) {
    return 0;
  }
  if (driven) {
    if (a < 0 || m->actuator_trntype[a] != mjTRN_JOINT || m->actuator_trnid[2 * a] != j ||
        m->actuator_gear[6 * a] != 1) {
      return 0;
    }
  } else if (a >= 0) {
    return 0;
  }

  axis->position = m->jnt_qposadr[j];
  axis->velocity = m->jnt_dofadr[j];
  axis->actuator = a;
  return axis->position >= 0 && axis->position < m->nq && axis->velocity >= 0 && axis->velocity < m->nv;
}

static int bindVehicle(const mjModel* m, World* w, int i) {
  char name[64];
  Vehicle* v = w->cars + i;

  snprintf(name, sizeof name, "v%d", i);
  v->root = mj_name2id(m, mjOBJ_BODY, name);
  v->origin = mj_name2id(m, mjOBJ_SITE, name);

  if (v->origin < 0 || v->root <= 0 || m->site_bodyid[v->origin] != v->root ||
      m->body_jntnum[v->root] != 1 || m->jnt_type[m->body_jntadr[v->root]] != mjJNT_FREE) {
    return 0;
  }

  for (int k = 0; k < 8; k++) {
    snprintf(name, sizeof name, "v%d_%c%d", i, k % 2 ? 's' : 'w', k / 2);
    if (!bindAxis(m, &v->axis[k], name, v->root, mjJNT_HINGE, 1)) {
      return 0;
    }
    int j = mj_name2id(m, mjOBJ_JOINT, name);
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

JNIEXPORT jintArray JNICALL Java_org_frcsim_physics_Mujoco_configure(
    JNIEnv* env, jclass cls, jlong instance, jint count, jint joints) {
  World* w = (World*)(intptr_t)instance;
  const mjModel* m = w->model;

  // 每台车含一个自由关节和八个舵轮轴。额外的滑动或转动轴各占一个位置和速度。
  if (w->cars || count < 1 || count > 30 || joints < 0 || m->njnt != 9 * count + joints ||
      m->nq != 15 * count + joints || m->nv != 14 * count + joints) {
    fail(env, "Expected one free joint, eight swerve hinges and the declared single axes per car");
    return NULL;
  }
  w->cars = calloc(count, sizeof(Vehicle));
  w->wheel = calloc(m->ngeom, sizeof(int));
  w->jointCount = joints;
  if (joints) {
    w->joints = calloc(joints, sizeof(Axis));
  }
  if (!w->cars || !w->wheel || (joints && !w->joints)) {
    fail(env, "Cannot allocate vehicle indices");
    return NULL;
  }
  for (int g = 0; g < m->ngeom; g++) {
    w->wheel[g] = -1;
  }
  w->count = count;
  jint ids[2 + 30 * 8] = {m->ngeom, m->nu};
  for (int i = 0; i < count; i++) {
    if (!bindVehicle(m, w, i)) {
      fail(env, "Missing or miswired vehicle joint, motor or wheel");
      return NULL;
    }
    for (int k = 0; k < 8; k++) {
      ids[2 + i * 8 + k] = w->cars[i].axis[k].actuator;
    }
  }
  w->driven = count * 8;
  jintArray result = (*env)->NewIntArray(env, 2 + count * 8);
  if (result) {
    (*env)->SetIntArrayRegion(env, result, 0, 2 + count * 8, ids);
  }
  return result;
}

JNIEXPORT jint JNICALL Java_org_frcsim_physics_Mujoco_bindJoint(
    JNIEnv* env, jclass cls, jlong instance, jint car, jstring key, jstring parent,
    jboolean slide, jboolean driven, jdouble initial) {
  World* w = (World*)(intptr_t)instance;
  const mjModel* m = w->model;
  if (car < 0 || car >= w->count || w->bound >= w->jointCount) {
    fail(env, "Out of range vehicle or axis");
    return -1;
  }
  const char* name = (*env)->GetStringUTFChars(env, key, NULL);
  if (!name) {
    return -1;
  }
  Axis* axis = w->joints + w->bound;
  int ok = bindAxis(m, axis, name, w->cars[car].root, slide ? mjJNT_SLIDE : mjJNT_HINGE, driven);
  int b = mj_name2id(m, mjOBJ_BODY, name);
  int j = mj_name2id(m, mjOBJ_JOINT, name);
  (*env)->ReleaseStringUTFChars(env, key, name);
  const char* owner = (*env)->GetStringUTFChars(env, parent, NULL);
  if (!owner) {
    return -1;
  }
  int expected = mj_name2id(m, mjOBJ_BODY, owner);
  (*env)->ReleaseStringUTFChars(env, parent, owner);
  if (!ok || b <= 0 || m->jnt_bodyid[j] != b || expected <= 0 || m->body_parentid[b] != expected ||
      !m->jnt_limited[j] || mju_isBad(initial) || initial < m->jnt_range[2 * j] || initial > m->jnt_range[2 * j + 1]) {
    fail(env, "Missing or miswired mechanism joint, parent, limit or actuator");
    return -1;
  }
  for (int i = 0; i < w->bound; i++) {
    if (w->joints[i].position == axis->position) {
      fail(env, "Duplicate mechanism joint");
      return -1;
    }
  }
  w->data->qpos[axis->position] = initial;
  w->bound++;
  if (driven) {
    w->driven++;
  }
  return axis->actuator;
}

JNIEXPORT void JNICALL Java_org_frcsim_physics_Mujoco_initialize(
    JNIEnv* env, jclass cls, jlong instance, jdoubleArray initial) {
  World* w = (World*)(intptr_t)instance;
  const mjModel* m = w->model;
  mjData* d = w->data;
  if (!w->cars || w->bound != w->jointCount || w->driven != m->nu ||
      (*env)->GetArrayLength(env, initial) != 3 * w->count) {
    fail(env, "Unbound axis, actuator or invalid initial velocity");
    return;
  }
  mj_fwdPosition(m, d);
  // 摆车外廓可能小于活动件的实际扫掠。拒绝开局相交，避免第一步产生虚假冲量。
  if (w->jointCount) {
    for (int i = 0; i < d->ncon; i++) {
      const mjContact* contact = d->contact + i;
      if (contact->dist >= -1e-6) {
        continue;
      }
      char msg[256];
      snprintf(msg, sizeof msg, "Initial overlap: %s / %s (%.4f m)",
               mj_id2name(m, mjOBJ_GEOM, contact->geom[0]),
               mj_id2name(m, mjOBJ_GEOM, contact->geom[1]), contact->dist);
      fail(env, msg);
      return;
    }
  }
  mj_markStack(d);
  double* yaw = mj_stackAllocNum(d, m->nv);
  double* momentum = mj_stackAllocNum(d, m->nv);
  for (int i = 0; i < w->count; i++) {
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
    JNIEnv* env, jclass cls, jlong instance, jobject body, jobject gaps, jobject joints) {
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
  if (w->jointCount) {
    double* state = rows(env, joints, 2 * w->jointCount);
    if (!state) {
      return;
    }
    for (int i = 0; i < w->jointCount; i++) {
      state[2 * i] = d->qpos[w->joints[i].position];
      state[2 * i + 1] = d->qvel[w->joints[i].velocity];
    }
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
      out[22 + 2 * k] = d->qpos[v->axis[k].position];
      out[23 + 2 * k] = d->qvel[v->axis[k].velocity];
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
