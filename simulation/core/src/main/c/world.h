// 每个世界单独持有关节索引、触点坐标系和 MuJoCo 自身的求解数据。
// 缓冲区布局取自 javac 生成的头文件，只有这一小层接触原生地址。
#pragma once
#include "org_frcsim_physics_Mujoco.h"
#include <mujoco/mujoco.h>
#include <stdint.h>

enum {
  TIRE = org_frcsim_physics_Mujoco_TIRE,
  CONTACT = org_frcsim_physics_Mujoco_CONTACT,
  BODY = org_frcsim_physics_Mujoco_BODY,
  MAX_CONTACTS = org_frcsim_physics_Mujoco_MAX_CONTACTS,
  SURFACE = 1,
  WHEEL = 2,
  PART = 3
};

typedef struct {
  int position, velocity, actuator;
} Axis;

typedef struct {
  int root, origin;
  Axis axis[8];
  double inertia;
} Vehicle;

typedef struct {
  int geom;
  double along[3], across[3], normal[3];
} Patch;

typedef struct {
  mjModel* model;
  mjData* data;
  Vehicle* cars;
  Axis* joints;
  int jointCount, bound, driven;
  int* wheel;
  int count;
  int prepared;
  Patch patches[MAX_CONTACTS];
} World;

void fail(JNIEnv* env, const char* message);
double* rows(JNIEnv* env, jobject buffer, int count);
