// MuJoCo 3.11.0 与 Java 之间的批量数据交换。模型和运行数据一起创建、一起释放。
// 所有地址通过头文件访问，不在 Java 侧复制 C 结构体布局。
#include "org_frcsim_physics_Mujoco.h"
#include <mujoco/mujoco.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
  mjModel* model;
  mjData* data;
} World;

static void fail(JNIEnv* env, const char* message) {
  (*env)->ThrowNew(env, (*env)->FindClass(env, "java/lang/IllegalStateException"), message);
}

JNIEXPORT jstring JNICALL Java_org_frcsim_physics_Mujoco_version(JNIEnv* env, jclass cls) {
  return (*env)->NewStringUTF(env, mj_versionString());
}

JNIEXPORT jlong JNICALL Java_org_frcsim_physics_Mujoco_create(JNIEnv* env, jclass cls, jstring xml) {
  if (mj_version() != mjVERSION_HEADER || mjVERSION_HEADER != 3011000) {
    fail(env, "MuJoCo header/runtime mismatch, expected 3.11.0");
    return 0;
  }
  const char* src = (*env)->GetStringUTFChars(env, xml, NULL);
  if (!src) return 0;
  char error[1024] = {0};
  mjSpec* spec = mj_parseXMLString(src, NULL, error, sizeof error);
  (*env)->ReleaseStringUTFChars(env, xml, src);
  if (!spec) {
    fail(env, error);
    return 0;
  }
  mjModel* model = mj_compile(spec, NULL);
  if (!model) fail(env, mjs_getError(spec));
  mj_deleteSpec(spec);
  if (!model) return 0;
  World* world = calloc(1, sizeof *world);
  if (!world || !(world->data = mj_makeData(model))) {
    free(world);
    mj_deleteModel(model);
    fail(env, "MuJoCo data allocation failed");
    return 0;
  }
  world->model = model;
  return (jlong)(intptr_t)world;
}

JNIEXPORT jdouble JNICALL Java_org_frcsim_physics_Mujoco_advance(JNIEnv* env, jclass cls, jlong instance) {
  World* w = (World*)(intptr_t)instance;
  mj_step(w->model, w->data);
  return w->data->time;
}

JNIEXPORT void JNICALL Java_org_frcsim_physics_Mujoco_destroy(JNIEnv* env, jclass cls, jlong instance) {
  World* w = (World*)(intptr_t)instance;
  mj_deleteData(w->data);
  mj_deleteModel(w->model);
  free(w);
}
