// SPDX-License-Identifier: GPL-2.0
#include "gpu-backend.h"
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef GPU_LIBRARY_PATH
#define GPU_LIBRARY_PATH "/usr/local/lib/xps7390/libipu4_gpu.so"
#endif
struct gpu_backend {
 void *library, *context;
 void *(*create)(void);
 void (*destroy)(void *);
 int (*process)(void *, const uint16_t *, const uint16_t *, const uint32_t *, uint8_t *);
 uint32_t params[8+4096+3072];
};
void gpu_backend_close(struct gpu_backend *b)
{
 if (!b) return;
 if (b->context) b->destroy(b->context);
 if (b->library) dlclose(b->library);
 free(b);
}
struct gpu_backend *gpu_backend_open(void)
{
 const char *mode=getenv("SOFTISP_BACKEND");
 if (mode && !strcmp(mode,"cpu")) return NULL;
 const char *path=getenv("SOFTISP_GPU_LIBRARY");
 if (!path) path=GPU_LIBRARY_PATH;
 struct gpu_backend *b=calloc(1,sizeof(*b));
 if (!b) return NULL;
 b->library=dlopen(path,RTLD_NOW|RTLD_LOCAL);
 if (!b->library) {
  if (mode && !strcmp(mode,"vulkan")) fprintf(stderr,"ipu4-softisp: %s; using CPU\n",dlerror());
  gpu_backend_close(b); return NULL;
 }
 uint32_t (*version)(void)=dlsym(b->library,"ipu4_gpu_abi_version");
 b->create=dlsym(b->library,"ipu4_gpu_create");
 b->destroy=dlsym(b->library,"ipu4_gpu_destroy");
 b->process=dlsym(b->library,"ipu4_gpu_process");
 if (!version || version()!=1 || !b->create || !b->destroy || !b->process || !(b->context=b->create())) {
  fprintf(stderr,"ipu4-softisp: Vulkan backend unavailable; using CPU\n");
  gpu_backend_close(b); return NULL;
 }
 return b;
}
int gpu_backend_process(struct gpu_backend *b,const uint16_t *current,const uint16_t *previous,
 const unsigned int sigma[4],bool denoise,const uint16_t weights[4][1024],
 const uint8_t red[1024],const uint8_t green[1024],const uint8_t blue[1024],uint8_t *output)
{
 for (int i=0;i<4;i++) b->params[i]=sigma[i];
 b->params[4]=(sigma[0]+sigma[1]+sigma[2]+sigma[3]+2)/4;
 b->params[5]=denoise;
 for (int p=0;p<4;p++) for (int i=0;i<1024;i++) b->params[8+p*1024+i]=weights[p][i];
 for (int i=0;i<1024;i++) {
  b->params[8+4096+i]=red[i];
  b->params[8+4096+1024+i]=green[i];
  b->params[8+4096+2048+i]=blue[i];
 }
 return b->process(b->context,current,previous,b->params,output);
}
