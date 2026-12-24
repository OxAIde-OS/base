/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Stand-in for nouveau's nouveau_svm.h (HMM shared virtual memory), which is not vendored: the file has
 * no licence notice and several authors. Redox has no HMM, so SVM is off; the ioctls answer -ENOSYS.
 */
#ifndef __NOUVEAU_SVM_H__
#define __NOUVEAU_SVM_H__
#include <nvif/os.h>

struct drm_device;
struct drm_file;
struct nouveau_drm;
struct nouveau_vmm;

struct nouveau_svmm {
	struct nouveau_vmm *vmm;
	struct {
		unsigned long start;
		unsigned long limit;
	} unmanaged;
	struct mutex mutex;
};

static inline void nouveau_svm_init(struct nouveau_drm *drm) {}
static inline void nouveau_svm_fini(struct nouveau_drm *drm) {}
static inline void nouveau_svm_suspend(struct nouveau_drm *drm) {}
static inline void nouveau_svm_resume(struct nouveau_drm *drm) {}
static inline int nouveau_svmm_init(struct drm_device *device, void *p, struct drm_file *file) { return -ENOSYS; }
static inline void nouveau_svmm_fini(struct nouveau_svmm **svmmp) {}
static inline int nouveau_svmm_join(struct nouveau_svmm *svmm, u64 inst) { return 0; }
static inline void nouveau_svmm_part(struct nouveau_svmm *svmm, u64 inst) {}
static inline int nouveau_svmm_bind(struct drm_device *device, void *p, struct drm_file *file) { return -ENOSYS; }
#endif
