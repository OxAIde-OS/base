#!/bin/sh
# Check render/nouveau_layouts.rs sizes and offsets against the vendored nouveau_drm.h (compiled for the host).
set -e
here=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
cat > "$tmp/c.c" <<'C'
#include <stdio.h>
#include <stddef.h>
#include <linux/types.h>
#include "nouveau_drm.h"
#define S(t) printf("size %s %zu\n", #t, sizeof(struct t))
#define O(t,f) printf("off %s.%s %zu\n", #t, #f, offsetof(struct t,f))
int main(void){
S(drm_nouveau_getparam);S(drm_nouveau_channel_alloc);S(drm_nouveau_channel_free);S(drm_nouveau_vm_init);
S(drm_nouveau_vm_bind);S(drm_nouveau_vm_bind_op);S(drm_nouveau_exec);S(drm_nouveau_exec_push);S(drm_nouveau_sync);
S(drm_nouveau_get_zcull_info);S(drm_nouveau_gem_new);S(drm_nouveau_gem_cpu_prep);S(drm_nouveau_gem_cpu_fini);S(drm_nouveau_gem_info);
O(drm_nouveau_vm_bind,op_count);O(drm_nouveau_vm_bind,wait_count);O(drm_nouveau_vm_bind,sig_count);O(drm_nouveau_vm_bind,wait_ptr);O(drm_nouveau_vm_bind,sig_ptr);O(drm_nouveau_vm_bind,op_ptr);
O(drm_nouveau_exec,push_count);O(drm_nouveau_exec,wait_count);O(drm_nouveau_exec,sig_count);O(drm_nouveau_exec,wait_ptr);O(drm_nouveau_exec,sig_ptr);O(drm_nouveau_exec,push_ptr);
return 0;}
C
gcc -D__user= -I "$here/src-drm/include/uapi/drm" -I "$here/../lkpi/vendor/drm-kmod/include/uapi/drm" "$tmp/c.c" -o "$tmp/c"
"$tmp/c" > "$tmp/got"
cat > "$tmp/want" <<'W'
size drm_nouveau_getparam 16
size drm_nouveau_channel_alloc 88
size drm_nouveau_channel_free 4
size drm_nouveau_vm_init 16
size drm_nouveau_vm_bind 40
size drm_nouveau_vm_bind_op 40
size drm_nouveau_exec 40
size drm_nouveau_exec_push 16
size drm_nouveau_sync 16
size drm_nouveau_get_zcull_info 48
size drm_nouveau_gem_new 48
size drm_nouveau_gem_cpu_prep 8
size drm_nouveau_gem_cpu_fini 4
size drm_nouveau_gem_info 40
off drm_nouveau_vm_bind.op_count 0
off drm_nouveau_vm_bind.wait_count 8
off drm_nouveau_vm_bind.sig_count 12
off drm_nouveau_vm_bind.wait_ptr 16
off drm_nouveau_vm_bind.sig_ptr 24
off drm_nouveau_vm_bind.op_ptr 32
off drm_nouveau_exec.push_count 4
off drm_nouveau_exec.wait_count 8
off drm_nouveau_exec.sig_count 12
off drm_nouveau_exec.wait_ptr 16
off drm_nouveau_exec.sig_ptr 24
off drm_nouveau_exec.push_ptr 32
W
diff "$tmp/want" "$tmp/got" && echo "render layouts match nouveau_drm.h"
rm -rf "$tmp"
