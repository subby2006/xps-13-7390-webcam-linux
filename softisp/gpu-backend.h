/* SPDX-License-Identifier: GPL-2.0 */
#ifndef IPU4_GPU_BACKEND_H
#define IPU4_GPU_BACKEND_H
#include <stdbool.h>
#include <stdint.h>
struct gpu_backend;
/* SOFTISP_BACKEND=cpu disables GPU use; SOFTISP_GPU_LIBRARY overrides its path. */
struct gpu_backend *gpu_backend_open(void);
void gpu_backend_close(struct gpu_backend *backend);
int gpu_backend_process(struct gpu_backend *backend, const uint16_t *current,
 const uint16_t *previous, const unsigned int sigma[4], bool denoise,
 const uint16_t weights[4][1024], const uint8_t red[1024],
 const uint8_t green[1024], const uint8_t blue[1024], uint8_t *output);
#endif
